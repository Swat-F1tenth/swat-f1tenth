from launch import LaunchDescription
from launch_ros.actions import Node

print('This launch file uses the follow_the_gap_node Jeffrey wrote, use \'gap_follow.launch.py\' for Sean\'s')

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='auto',
            executable='follow_the_gap_node'
        ),
        Node(
            package='auto',
            executable='aeb_node'
        ),
        Node(
            package='auto',
            executable='drive_node'
        )
    ])