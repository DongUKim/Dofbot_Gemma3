from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node
import os

def generate_launch_description():
    venv_path = '/home/deeptree/dev_ws/venv/dobot'  # 너의 가상환경 경로를 정확히 써줘!

    return LaunchDescription([
        # 가상환경 관련 환경변수 설정
        SetEnvironmentVariable('VIRTUAL_ENV', venv_path),
        SetEnvironmentVariable('PATH', os.path.join(venv_path, 'bin') + ':' + os.environ['PATH']),
        SetEnvironmentVariable('PYTHONPATH', os.path.join(venv_path, 'lib/python3.12/site-packages') + ':' + os.environ.get('PYTHONPATH', '')),
        
        # 노드 실행
        Node(
            package='dofbot_pkg',
            executable='order',
            output='screen',
        ),
    ])
