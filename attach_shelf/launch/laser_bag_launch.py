from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


rviz_file = '/home/user/ros2_ws/src/checkpoint9/attach_shelf/rviz/approach_testing.rviz'

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='attach_shelf',
            executable='laser_window_midpoint',
            name='laser_analyzer_midpoint',
            output='screen'
        ),
        ExecuteProcess(
            cmd=['ros2', 'bag', 'play', '-l', '/home/user/ros2_ws/src/checkpoint9/attach_shelf/rosbags/intensity_window'],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            output='screen',
            name='rviz_node',
            parameters=[{'use_sim_time': True}],
            arguments=['-d', rviz_file])
    ])