'''
control_launch 는 control_pkg node를 실행시킬때 
필요한 가상환경 설정을 진행합니다.
control_pkg의 launch는 최종 결과물에선 쓰이지않고, 테스트 용도로만 사용합니다.
'''
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node
import os

def generate_launch_description():
    venv_path = '/home/deeptree/dev_ws/venv/dobot'  # 너의 가상환경 경로를 정확히 써줘!
    target_arg = DeclareLaunchArgument(
        'target',
        default_value='[0.1, -0.15, 0.15]',
        description='Target coordinates for the Dofbot arm (e.g., "[0.1, -0.15, 0.15]")' # 인자 설명
    )       
    end_close_arg = DeclareLaunchArgument(
        'end_close',
        default_value='open',
        description='Gripper state: "open" or "close"'
    )
    
    dofbot_node = Node(
    package='control_pkg',
    executable='control_client',
    output='screen',
    arguments=[
            TextSubstitution(text='target:='), LaunchConfiguration('target'),
            TextSubstitution(text='end_close:='), LaunchConfiguration('end_close')
        ],
    )                                                                                                                         
    return LaunchDescription([
        # 가상환경 관련 환경변수 설정
        SetEnvironmentVariable('VIRTUAL_ENV', venv_path),
        SetEnvironmentVariable('PATH', os.path.join(venv_path, 'bin') + ':' + os.environ['PATH']),
        SetEnvironmentVariable('PYTHONPATH', os.path.join(venv_path, 'lib/python3.12/site-packages') + ':' +\
                                os.environ.get('PYTHONPATH', '')),
        
        # 노드 실행
        target_arg,
        end_close_arg,
        dofbot_node,
    ])

