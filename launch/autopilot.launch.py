from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
	return LaunchDescription([
	
	Node(
		package='autopilot',
		executable='obstacle_detector',
		name='obstacle_detector',
		parameters=[{"use_sim_time": True}]
	),
	Node(
		package='autopilot',
		executable='movement_controller',
		name='movement_controller',
		parameters=[{"use_sim_time": True}]
	),
	Node(
		package='autopilot',
		executable='exploration_manager',
		name='exploration_manager',
		parameters=[{"use_sim_time": True}]
	),
	Node(
                package='autopilot',
                executable='frontier_explorer',
                name='frontier_explorer',
                parameters=[{"use_sim_time": True}]
	),
	])
