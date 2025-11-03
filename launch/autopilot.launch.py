from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
	return LaunchDescription([
	
	Node(
		package='autopilot',
		executable='obstacle_detector',
		name='obstacle_detector'
	),
	Node(
		package='autopilot',
		executable='movement_controller',
		name='movement_controller'
	),
	Node(
		package='autopilot',
		executable='exploration_manager',
		name='exploration_manager'
	),
	])