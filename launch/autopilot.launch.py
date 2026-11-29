import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('autopilot')
    params_path = os.path.join(pkg_dir, 'config', 'autopilot_params.yaml')
    
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=params_path),
    
        Node(
            package='autopilot',
            executable='obstacle_detector',
            name='obstacle_detector',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time}]
        ),
        Node(
            package='autopilot',
            executable='movement_controller',
            name='movement_controller',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time}]
        ),
        Node(
            package='autopilot',
            executable='exploration_manager',
            name='exploration_manager',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time}]
        ),
    ])
