from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(package="abbsort_perception", executable="region_detector", output="screen",
             parameters=[{"plane_z": 0.18, "base_frame": "base_link"}]),
    ])
