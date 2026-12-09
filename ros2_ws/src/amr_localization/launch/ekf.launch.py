"""Run the AMR planar EKF on the shared wheel and IMU interfaces."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, Shutdown
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('amr_localization'))
    guard = Node(
        package='amr_localization',
        executable='clock_epoch_guard',
        condition=IfCondition(LaunchConfiguration('use_sim_time')),
        output='screen',
    )
    return LaunchDescription([
        DeclareLaunchArgument('ekf_config', default_value=str(share / 'config/ekf.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        RegisterEventHandler(OnProcessExit(
            target_action=guard,
            on_exit=[Shutdown(reason='EKF simulation clock guard stopped')],
        )),
        guard,
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='amr_ekf',
            parameters=[
                LaunchConfiguration('ekf_config'),
                {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)},
            ],
            output='screen',
        ),
    ])
