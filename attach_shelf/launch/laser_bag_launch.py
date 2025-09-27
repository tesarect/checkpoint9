from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='attach_shelf',
            executable='laser_window',
            name='laser_analyzer',
            output='screen'
        ),
        ExecuteProcess(
            cmd=['ros2', 'bag', 'play', '-l', '/home/user/ros2_ws/src/checkpoint9/attach_shelf/rosbags/intensity_window'],
        )
    ])