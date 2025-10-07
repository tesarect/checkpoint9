from launch import LaunchDescription
from launch_ros.actions import Node, ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare
from os.path import join as pthJoin


def generate_launch_description():
    """Generate launch description with multiple components."""
    container = ComposableNodeContainer(
            name='my_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container',
            composable_node_descriptions=[
                ComposableNode(
                    package='my_components',
                    plugin='my_components::ApproachServer',
                    name='attach_server'),
                ComposableNode(
                    package='my_components',
                    plugin='my_components::ApproachClient',
                    name='attach_client'),
            ],
            output='screen',
    )

    # Find package share directory for rviz config
    pkg_share = FindPackageShare('my_components').find('my_components')
    rviz_config_file = pthJoin(pkg_share, 'rviz', 'warehouse_rb1.rviz')

    # RViz2 node
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        output='screen'
    )

    return LaunchDescription([
        container,
        rviz_node
    ])