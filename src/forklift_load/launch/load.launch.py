"""하중 노드만 실행: ros2 launch forklift_load load.launch.py (시뮬레이션과 함께 켜야 시작 정리를 받아 빈차가 됨)"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='forklift_load', executable='load_node', output='screen'),
    ])
