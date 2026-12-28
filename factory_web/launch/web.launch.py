"""웹 관제: ros2 launch factory_web web.launch.py → 브라우저에서 http://localhost:8000

세 서버 모두 이 컴퓨터에서만 열린다. rosbridge는 모든 토픽을 읽고 쓸 수 있어 외부에 열지 않는다 (D-130).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

LOCAL = '127.0.0.1'


def generate_launch_description():
    www = os.path.join(get_package_share_directory('factory_web'), 'www')
    return LaunchDescription([
        Node(package='rosbridge_server', executable='rosbridge_websocket', output='screen',
             parameters=[{'address': LOCAL, 'port': 9090}]),
        Node(package='web_video_server', executable='web_video_server', output='screen',
             parameters=[{'address': LOCAL, 'port': 8080}]),
        ExecuteProcess(cmd=['python3', '-m', 'http.server', '8000', '--bind', LOCAL, '--directory', www],
                       output='screen'),
    ])
