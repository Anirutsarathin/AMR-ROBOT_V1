"""Localize against an installed occupancy map using the existing odom TF."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('amr_localization'))
    sim_time = {'use_sim_time': True}
    return LaunchDescription([
        DeclareLaunchArgument('map', description='Absolute path to an occupancy YAML.'),
        DeclareLaunchArgument('amcl_params_file', default_value=str(share / 'config/amcl.yaml')),
        DeclareLaunchArgument('localization_rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('software_rendering', default_value='true', choices=['true', 'false']),
        Node(
            package='nav2_map_server', executable='map_server', name='map_server',
            parameters=[sim_time, {'yaml_filename': LaunchConfiguration('map')}],
            output='screen',
        ),
        Node(
            package='nav2_amcl', executable='amcl', name='amcl',
            parameters=[LaunchConfiguration('amcl_params_file'), sim_time],
            output='screen',
        ),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            parameters=[sim_time, {'autostart': True, 'node_names': ['map_server', 'amcl']}],
            output='screen',
        ),
        Node(
            package='rviz2', executable='rviz2', name='amr_localization_rviz',
            arguments=['-d', str(share / 'rviz/localization.rviz')],
            parameters=[sim_time],
            additional_env={'LIBGL_ALWAYS_SOFTWARE': PythonExpression(
                ["1 if '", LaunchConfiguration('software_rendering'), "' == 'true' else 0"]
            )},
            condition=IfCondition(LaunchConfiguration('localization_rviz')),
            output='screen',
        ),
    ])
