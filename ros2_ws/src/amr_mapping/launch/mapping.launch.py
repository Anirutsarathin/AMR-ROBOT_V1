"""Start AMR factory simulation, asynchronous SLAM and the map viewer."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, UnsetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    mapping = Path(get_package_share_directory('amr_mapping'))
    gazebo = Path(get_package_share_directory('amr_gazebo'))
    slam = Path(get_package_share_directory('slam_toolbox'))
    simulation_args = {
        'world': 'factory', 'sensors': 'true', 'lidar': 'true', 'ekf': 'true',
        'headless_rendering': 'false', 'rviz': 'false',
    }
    for name in ('gui', 'software_rendering', 'spawn_x', 'spawn_y', 'spawn_yaw'):
        simulation_args[name] = LaunchConfiguration(name)
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('software_rendering', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('spawn_x', default_value=''),
        DeclareLaunchArgument('spawn_y', default_value=''),
        DeclareLaunchArgument('spawn_yaw', default_value=''),
        DeclareLaunchArgument('slam_params_file', default_value=str(mapping / 'config/slam_toolbox.yaml')),
        GroupAction(scoped=True, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo / 'launch/simulation.launch.py')),
            launch_arguments=simulation_args.items(),
        )]),
        GroupAction(scoped=True, actions=[
            # The system ROS package can inherit VS Code's Snap directory and prepend it to map paths.
            UnsetEnvironmentVariable('SNAP_COMMON'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(slam / 'launch/online_async_launch.py')),
                launch_arguments={
                    'use_sim_time': 'true',
                    'slam_params_file': LaunchConfiguration('slam_params_file'),
                }.items(),
            ),
        ]),
        Node(
            package='rviz2', executable='rviz2', name='amr_mapping_rviz',
            arguments=['-d', str(mapping / 'rviz/mapping.rviz')],
            parameters=[{'use_sim_time': True}],
            additional_env={'LIBGL_ALWAYS_SOFTWARE': '1'},
            condition=IfCondition(LaunchConfiguration('rviz')),
            output='screen',
        ),
    ])
