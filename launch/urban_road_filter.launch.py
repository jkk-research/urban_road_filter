import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    package_name = 'urban_road_filter'
    package_share_directory = get_package_share_directory(package_name)
    config_file = os.path.join(package_share_directory, 'config', 'params.yaml')

    urban_road_filter_node = Node(
        package=package_name,
        executable='urban_road_filter_node',
        name='urban_road_filter',
        output='screen',
        parameters=[config_file]
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', os.path.join(package_share_directory, 'config', 'urban_road_filter.rviz')]
    )

    rqt_node = Node(
        package='rqt_reconfigure',
        executable='rqt_reconfigure',
        name='rqt_reconfigure',
        output='screen',
    )

    return LaunchDescription([
        urban_road_filter_node,
        rviz_node,
        # rqt_node
    ])