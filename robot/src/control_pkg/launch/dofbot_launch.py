from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node
import os

def generate_launch_description():
    venv_path = '/root/dev_ws/dofbot_venv'  # 너의 가상환경 경로를 정확히 써줘!

    return LaunchDescription([
        # 가상환경 관련 환경변수 설정
        SetEnvironmentVariable('VIRTUAL_ENV', venv_path),
        SetEnvironmentVariable('PATH', os.path.join(venv_path, 'bin') + ':' + os.environ['PATH']),
        SetEnvironmentVariable('PYTHONPATH', os.path.join(venv_path, 'lib/python3.12/site-packages') + ':' + os.environ.get('PYTHONPATH', '')),
        
        # 노드 실행
        Node(
            package='control_pkg',
            executable='control_server',
            output='screen',
        ),
        Node(
            package='control_pkg',
            executable='status_pub',
            output='screen',
        ),
        Node(
            package='v4l2_camera',
            executable='v4l2_camera_node',
            parameters=[
                {'video_device': '/dev/video0'},
                {'image_size': [600, 480]}               
            ],
            output='screen',
        )
    ])
