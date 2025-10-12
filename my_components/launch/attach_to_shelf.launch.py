from launch import LaunchDescription
from launch_ros.actions import Node, ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare
from launch.actions import ExecuteProcess
from ament_index_python.packages import get_package_share_directory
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
                    plugin='my_components::PreApproach',
                    name='pre_approach'),
            ],
            emulate_tty=True,
            output='screen',
            prefix='bash -c \'sleep 3; $0 $@\''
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
        # output='screen'
    )

    # Manual composition (AttachServer, LaserScan & OdomSubscriber)
    manual_composition_node = Node(
        package='my_components',
        executable='manual_composition',
        emulate_tty=True,
        output='screen'
    )

    return LaunchDescription([
        rviz_node,
        container,
        manual_composition_node
    ])