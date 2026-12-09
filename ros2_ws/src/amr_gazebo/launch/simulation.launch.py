"""Spawn the approved description in a Gazebo Fortress test world."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.actions import RegisterEventHandler, Shutdown
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro
import yaml


def with_diff_drive(urdf, radius, separation):
    """Attach Gazebo-only systems after validating the drive joint geometry."""
    robot = ET.fromstring(urdf)
    if not all(math.isfinite(n) and n > 0 for n in (radius, separation)):
        raise ValueError('Simulation wheel radius and separation must be finite and positive')

    centers = []
    for name in ('left_wheel_joint', 'right_wheel_joint'):
        joint = robot.find(f"joint[@name='{name}']")
        child = joint.find('child').get('link') if joint is not None else None
        wheel = robot.find(f"link[@name='{child}']/collision/geometry/cylinder")
        if (joint is None or joint.get('type') != 'continuous'
                or joint.find('parent').get('link') != 'base_link'
                or joint.find('axis').get('xyz').split() != ['0', '1', '0']
                or wheel is None or not math.isclose(float(wheel.get('radius')), radius)):
            raise ValueError(f'Unexpected simulation wheel geometry for {name}')
        centers.append(tuple(map(float, joint.find('origin').get('xyz').split())))
    left, right = centers
    if (not math.isclose(left[1] - right[1], separation, abs_tol=1e-9)
            or not math.isclose(left[1], -right[1], abs_tol=1e-9)
            or not all(math.isclose(left[i], right[i], abs_tol=1e-9) for i in (0, 2))):
        raise ValueError('Simulation wheel separation or alignment disagrees with the URDF')

    gazebo = ET.SubElement(robot, 'gazebo')
    drive = ET.SubElement(gazebo, 'plugin', {
        'filename': 'ignition-gazebo-diff-drive-system',
        'name': 'ignition::gazebo::systems::DiffDrive',
    })
    for label, value in {
        'left_joint': 'left_wheel_joint',
        'right_joint': 'right_wheel_joint',
        'wheel_radius': str(radius),
        'wheel_separation': str(separation),
        'topic': '/model/amr_v2/cmd_vel',
    }.items():
        ET.SubElement(drive, label).text = value

    # Integrate joint measurements on the ROS side. Native odometry and TF stay in Gazebo.
    state = ET.SubElement(gazebo, 'plugin', {
        'filename': 'ignition-gazebo-joint-state-publisher-system',
        'name': 'ignition::gazebo::systems::JointStatePublisher',
    })
    ET.SubElement(state, 'topic').text = '/model/amr_v2/joint_state'
    return ET.tostring(robot, encoding='unicode')


def with_sensors(urdf, config, enable_lidar):
    """Add sensors at the approved URDF frames, including fixed-joint lumping."""
    robot = ET.fromstring(urdf)
    lidar = config['lidar']
    imu = config['imu']
    if (not isinstance(lidar['samples'], int) or lidar['samples'] < 3
            or not 0 < lidar['range_min'] < lidar['range_max']
            or not all(math.isfinite(lidar[k]) for k in ('range_min', 'range_max', 'rate', 'noise_stddev'))
            or not lidar['rate'] > 0 or lidar['noise_stddev'] < 0
            or not math.isfinite(imu['rate']) or imu['rate'] <= 0):
        raise ValueError('Invalid simulated sensor configuration')
    if enable_lidar:
        lidar_ref = ET.SubElement(robot, 'gazebo', reference='laser_frame')
        sensor = ET.SubElement(lidar_ref, 'sensor', name='amr_lidar', type='gpu_lidar')
        ET.SubElement(sensor, 'topic').text = '/model/amr_v2/lidar'
        ET.SubElement(sensor, 'update_rate').text = str(lidar['rate'])
        scan = ET.SubElement(sensor, 'lidar')
        horizontal = ET.SubElement(ET.SubElement(scan, 'scan'), 'horizontal')
        for tag, value in (('samples', lidar['samples']), ('resolution', 1),
                           ('min_angle', -math.pi), ('max_angle', math.pi)):
            ET.SubElement(horizontal, tag).text = str(value)
        bounds = ET.SubElement(scan, 'range')
        ET.SubElement(bounds, 'min').text = str(lidar['range_min'])
        ET.SubElement(bounds, 'max').text = str(lidar['range_max'])
        noise = ET.SubElement(scan, 'noise')
        ET.SubElement(noise, 'type').text = 'gaussian'
        ET.SubElement(noise, 'stddev').text = str(lidar['noise_stddev'])

    imu_ref = ET.SubElement(robot, 'gazebo', reference='imu_link')
    sensor = ET.SubElement(imu_ref, 'sensor', name='amr_imu', type='imu')
    ET.SubElement(sensor, 'topic').text = '/model/amr_v2/imu'
    ET.SubElement(sensor, 'update_rate').text = str(imu['rate'])
    return ET.tostring(robot, encoding='unicode')


def simulation_nodes(context, share, description):
    """Expand the installed description and start the simulator."""
    world_file = LaunchConfiguration('world').perform(context)
    params_file = LaunchConfiguration('params_file').perform(context)
    drive = LaunchConfiguration('drive').perform(context) == 'true'
    use_sensors = LaunchConfiguration('sensors').perform(context) == 'true'
    enable_lidar = use_sensors and LaunchConfiguration('lidar').perform(context) == 'true'
    ekf = LaunchConfiguration('ekf').perform(context) == 'true'
    if ekf and not (use_sensors and drive and LaunchConfiguration('wheel_odometry').perform(context) == 'true'):
        raise ValueError('EKF simulation requires sensors, drive, and wheel_odometry')
    urdf = xacro.process_file(
        str(description / 'urdf/amr.urdf.xacro'),
        mappings={
            'params_file': params_file,
            'enable_loading_rack': LaunchConfiguration('enable_loading_rack').perform(context),
        },
    ).toxml()
    # Resolve only the resource URI so Gazebo can load the same bevel mesh.
    simulator_urdf = urdf.replace('package://amr_description/', description.as_uri() + '/')
    if drive:
        with open(params_file, encoding='utf-8') as params:
            wheels = yaml.safe_load(params)['simulation']['drive_wheels']
        radius = wheels['diameter'] / 2.0
        separation = wheels['separation']
        simulator_urdf = with_diff_drive(simulator_urdf, radius, separation)
    if use_sensors:
        with open(LaunchConfiguration('sensor_config').perform(context), encoding='utf-8') as params:
            sensor_config = yaml.safe_load(params)
        simulator_urdf = with_sensors(simulator_urdf, sensor_config, enable_lidar)
    software = LaunchConfiguration('software_rendering').perform(context) == 'true'
    use_egl = LaunchConfiguration('headless_rendering').perform(context) == 'true'
    headless = ['--headless-rendering'] if enable_lidar and use_egl else []
    server = ExecuteProcess(
        cmd=['ign', 'gazebo', '-r', '-s', '-v', '3', *headless, world_file],
        additional_env={'LIBGL_ALWAYS_SOFTWARE': '1'} if enable_lidar and software else {},
        output='screen',
    )
    gui = ExecuteProcess(
        cmd=['ign', 'gazebo', '-g', '-v', '3'],
        additional_env={'LIBGL_ALWAYS_SOFTWARE': '1'} if software else {},
        condition=IfCondition(LaunchConfiguration('gui')),
        output='screen',
    )
    actions = [
        RegisterEventHandler(OnProcessExit(
            target_action=server,
            on_exit=[Shutdown(reason='Gazebo server exited')],
        )),
        server,
        gui,
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': urdf, 'use_sim_time': True}],
            output='screen',
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='amr_clock_bridge',
            parameters=[{'config_file': str(share / 'config/clock_bridge.yaml')}],
            output='screen',
        ),
        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-world', 'amr_empty', '-name', 'amr_v2',
                '-string', simulator_urdf, '-z', LaunchConfiguration('spawn_z'),
            ],
            output='screen',
        ),
    ]

    if drive:
        actions.extend([
            Node(
                package='ros_gz_bridge',
                executable='parameter_bridge',
                name='amr_drive_bridge',
                parameters=[{'config_file': str(share / 'config/drive_bridge.yaml')}],
                output='screen',
            ),
            Node(
                package='amr_gazebo',
                executable='sim_cmd_guard',
                parameters=[LaunchConfiguration('drive_config')],
                output='screen',
            ),
            Node(
                package='amr_gazebo',
                executable='wheel_odometry',
                condition=IfCondition(LaunchConfiguration('wheel_odometry')),
                parameters=[
                    LaunchConfiguration('odometry_config'),
                    {
                        'left_radius': radius,
                        'right_radius': radius,
                        'wheel_separation': separation,
                        'use_sim_time': True,
                        'publish_tf': False if ekf else ParameterValue(
                            LaunchConfiguration('publish_odom_tf'), value_type=bool),
                    },
                ],
                output='screen',
            ),
        ])
    if use_sensors:
        actions.extend([
            Node(
                package='ros_gz_bridge', executable='parameter_bridge', name='amr_sensor_bridge',
                parameters=[{'config_file': str(share / 'config/sensor_bridge.yaml')}],
                output='screen',
            ),
            Node(
                package='amr_gazebo', executable='sim_sensors',
                parameters=[{k: v for k, v in sensor_config['imu'].items() if k != 'rate'},
                            {'use_sim_time': True, 'lidar_rate': float(sensor_config['lidar']['rate'])}],
                output='screen',
            ),
            Node(
                package='amr_gazebo', executable='front_scan_filter',
                parameters=[{'use_sim_time': True}],
                output='screen',
            ),
        ])
    if ekf:
        localization = Path(get_package_share_directory('amr_localization'))
        ekf_config = LaunchConfiguration('ekf_config').perform(context)
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(localization / 'launch/ekf.launch.py')),
            launch_arguments={
                'use_sim_time': 'true',
                'ekf_config': ekf_config or str(localization / 'config/ekf.yaml'),
            }.items(),
        ))
    actions.append(Node(
        package='rviz2', executable='rviz2', name='amr_sim_rviz',
        arguments=['-d', str(share / 'rviz/sensors.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        additional_env={'LIBGL_ALWAYS_SOFTWARE': '1'} if software else {},
        output='screen',
    ))
    return actions


def generate_launch_description():
    """Expose the world, display options, and approved geometry input."""
    share = Path(get_package_share_directory('amr_gazebo'))
    description = Path(get_package_share_directory('amr_description'))
    return LaunchDescription([
        DeclareLaunchArgument(
            'world', default_value=str(share / 'worlds/empty_world.sdf'),
            description='SDF world path. The world must be named amr_empty.',
        ),
        DeclareLaunchArgument(
            'params_file', default_value=str(description / 'config/robot_parameters.yaml'),
            description='Absolute path to the approved robot YAML.',
        ),
        DeclareLaunchArgument('drive', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('sensors', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('lidar', default_value='true', choices=['true', 'false'],
                              description='Disable rendering for IMU/EKF-only diagnostics.'),
        DeclareLaunchArgument('ekf', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('sensor_config', default_value=str(share / 'config/sensors.yaml')),
        DeclareLaunchArgument('ekf_config', default_value='',
                              description='EKF YAML override when ekf is enabled.'),
        DeclareLaunchArgument('wheel_odometry', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('publish_odom_tf', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument(
            'odometry_config', default_value=str(share / 'config/wheel_odometry.yaml'),
            description='Wheel odometry rate, angle representation, and covariance ROS parameters.',
        ),
        DeclareLaunchArgument(
            'drive_config', default_value=str(share / 'config/drive_sim.yaml'),
            description='ROS parameter file for the simulation command guard.',
        ),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('headless_rendering', default_value='false', choices=['true', 'false'],
                              description='Use EGL for LiDAR rather than the desktop X display.'),
        DeclareLaunchArgument('software_rendering', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('enable_loading_rack', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('spawn_z', default_value='0.010', description='Initial height in m.'),
        OpaqueFunction(function=simulation_nodes, args=[share, description]),
    ])
