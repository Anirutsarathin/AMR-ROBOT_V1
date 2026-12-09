"""Spawn the approved description in a Gazebo Fortress test world."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.actions import RegisterEventHandler, Shutdown
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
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


def simulation_nodes(context, share, description):
    """Expand the installed description and start the simulator."""
    world_file = LaunchConfiguration('world').perform(context)
    params_file = LaunchConfiguration('params_file').perform(context)
    drive = LaunchConfiguration('drive').perform(context) == 'true'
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
    server = ExecuteProcess(
        cmd=['ign', 'gazebo', '-r', '-s', '-v', '3', world_file], output='screen',
    )
    software = LaunchConfiguration('software_rendering').perform(context) == 'true'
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
                        'publish_tf': ParameterValue(
                            LaunchConfiguration('publish_odom_tf'), value_type=bool),
                    },
                ],
                output='screen',
            ),
        ])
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
        DeclareLaunchArgument('software_rendering', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('enable_loading_rack', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('spawn_z', default_value='0.010', description='Initial height in m.'),
        OpaqueFunction(function=simulation_nodes, args=[share, description]),
    ])
