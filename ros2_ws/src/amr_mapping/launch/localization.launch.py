"""Start the factory simulator and static-map AMCL localization."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    mapping = Path(get_package_share_directory('amr_mapping'))
    gazebo = Path(get_package_share_directory('amr_gazebo'))
    localization = Path(get_package_share_directory('amr_localization'))
    simulation_args = {
        'world': 'factory', 'drive': 'true', 'sensors': 'true', 'lidar': 'true',
        'wheel_odometry': 'true', 'ekf': 'true', 'rviz': 'false',
        'headless_rendering': 'false', 'enable_loading_rack': 'false',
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
        DeclareLaunchArgument(
            'map', default_value=str(mapping / 'maps/factory_v2/occupancy/factory_v2.yaml'),
        ),
        DeclareLaunchArgument(
            'amcl_params_file', default_value=str(localization / 'config/amcl.yaml'),
        ),
        GroupAction(scoped=True, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo / 'launch/simulation.launch.py')),
            launch_arguments=simulation_args.items(),
        )]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(localization / 'launch/amcl.launch.py')),
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'amcl_params_file': LaunchConfiguration('amcl_params_file'),
                'localization_rviz': LaunchConfiguration('rviz'),
                'software_rendering': LaunchConfiguration('software_rendering'),
            }.items(),
        ),
    ])
