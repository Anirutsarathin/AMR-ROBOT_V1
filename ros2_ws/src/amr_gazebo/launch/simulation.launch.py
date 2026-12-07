"""Spawn the approved description in a Gazebo Fortress test world."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.actions import RegisterEventHandler, Shutdown
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def simulation_nodes(context, share, description):
    """Expand the installed description and start the simulator."""
    world_file = LaunchConfiguration('world').perform(context)
    urdf = xacro.process_file(
        str(description / 'urdf/amr.urdf.xacro'),
        mappings={
            'params_file': LaunchConfiguration('params_file').perform(context),
            'enable_loading_rack': LaunchConfiguration('enable_loading_rack').perform(context),
        },
    ).toxml()
    # Resolve only the resource URI so Gazebo can load the same bevel mesh.
    simulator_urdf = urdf.replace('package://amr_description/', description.as_uri() + '/')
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
    return [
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
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('software_rendering', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('enable_loading_rack', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('spawn_z', default_value='0.010', description='Initial height in m.'),
        OpaqueFunction(function=simulation_nodes, args=[share, description]),
    ])
