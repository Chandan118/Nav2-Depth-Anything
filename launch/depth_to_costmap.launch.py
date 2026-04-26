import os
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='nav2_depth_anything',
            executable='depth_node',
            name='depth_anything_node',
            output='screen',
            parameters=[{
                'model_type': 'vits',
                'image_topic': '/camera/image_raw',
                'camera_info_topic': '/camera/camera_info',
                'cloud_topic': '/depth_anything/pointcloud',
                'max_depth': 10.0
            }]
        )
    ])
