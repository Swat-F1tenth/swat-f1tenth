from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Follow the gap behind the AEB gate:
    # planner -> /nav_drive -> drive_node (stops if /aeb) -> /drive -> mux
    planner = LaunchConfiguration('planner')
    v_max = LaunchConfiguration('v_max')
    a_brake = LaunchConfiguration('a_brake')
    return LaunchDescription([
        DeclareLaunchArgument(
            'planner', default_value='gap_follow_v2',
            description='gap_follow (v1 bubble) or gap_follow_v2 (disparity extender)'),
        DeclareLaunchArgument('v_max', default_value='3.0',
            description='gap_follow_v2 top speed in m/s (was 2.5; hardware limit ~5.5)'),
        DeclareLaunchArgument('a_brake', default_value='1.0',
            description='gap_follow_v2 braking assumed by the speed law, m/s^2 (was 1.5)'),
        Node(
            package='auto',
            executable=planner,
            parameters=[{'drive_topic': '/nav_drive', 'odom_topic': '/odom',
                         'v_max': v_max, 'a_brake': a_brake}]
        ),
        Node(
            package='auto',
            executable='aeb_node',
            parameters=[{'odom_topic': '/odom'}]
        ),
        Node(
            package='auto',
            executable='drive_node',
            parameters=[{'input_topic': '/nav_drive'}]
        ),
    ])
