import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from interface_pkg.action import DofbotAction
from std_msgs.msg import Float32MultiArray

from ikpy.chain import Chain
import numpy as np


class DofbotClient(Node):

    def __init__(self):
        super().__init__('dof6_client')

        # URDF 파일 경로 지정
        urdf_file_path = "/home/deeptree/dev_ws/Dofbot/src/control_pkg/control_pkg/dofbot.urdf"

        try:
            # URDF 파일을 ikpy.Chain으로 열기
            self.my_chain = Chain.from_urdf_file(urdf_file_path)
            self.get_logger().info(f"'{urdf_file_path}' 파일 로드 성공.")
            self.get_logger().info(f"로봇의 링크 수: {len(self.my_chain.links)}")
            
        except FileNotFoundError:
            self.get_logger().info(f"오류: 지정된 경로에 URDF 파일이 없습니다: {urdf_file_path}")
            exit() # 파일이 없으면 스크립트 종료
        except Exception as e:
            self.get_logger().info(f"URDF 파일을 로드하는 중 오류 발생: {e}")
            exit() # 로드 중 오류 발생 시 스크립트 종료

        # DofbotAction 인터페이스로 'dof6_action' Action Client 생성
        self.action_client = ActionClient(self, DofbotAction, 'dof6_action')

        # # 카메라로 인식된 객체의 중앙점 topic을 subscribe
        # self.pickup_point_subscriber = \
        #     self.create_subscription(Float32MultiArray, 'pickup_points',self.trans_points, 10)


    def send_goal(self, dof_list):
        # Action 패키지의 Goal 객체 선언
        goal_msg = DofbotAction.Goal()

        # goal로 전송할 데이터 선언
        goal_msg.dof_goal = dof_list

        # server가 응답할때 까지 프로그램 대기
        self.action_client.wait_for_server()

        # action server의 feedback을 처리하기 위한 콜백함수
        def feedback_callback(feedback_msg):
            fb = feedback_msg.feedback
            self.get_logger().info(
                f"피드백 - 현재 관절각도: [{fb.dof1_now}, {fb.dof2_now}, {fb.dof3_now}, \
                    {fb.dof4_now}, {fb.dof5_now}, {fb.dof6_now}], 메시지: {fb.feedback}"
            )

        # 피드백 처리 콜백 함수를 포함한 goal을 server로 전송
        send_goal_future = self.action_client.send_goal_async(goal_msg, feedback_callback)

        # goal의 결과 수신 처리 함수
        def goal_response_callback(future):
            goal_handle = future.result()

            # goal이 비정상적으로 처리 됐을 경우
            if not goal_handle.accepted:
                self.get_logger().info("Goal이 거절되었습니다.")
                return 0
            
            # goal이 정상적으로 처리 되었을 경우
            else:
                self.get_logger().info("Goal이 수락되었습니다.")

                # goal이 완료가 되었을때, goal의 result를 비동기로 읽어옴.
                result_future = goal_handle.get_result_async()

            def result_callback(future_result):
                result = future_result.result().result
                self.get_logger().info(f"결과 수신: {result.goal}")
                rclpy.shutdown()

            # result_future 가 생성 되었을때 실행할 함수를 'result_callback'로 지정
            result_future.add_done_callback(result_callback)

        # send_goal_future 가 생성 되었을때 실행할 함수를 'goal_response_callback'로 지정
        send_goal_future.add_done_callback(goal_response_callback)

    def trans_points(self, msg):
        pickup_points = msg.data
        self.get_logger().info(f"현재 중앙점은:, pickup_points")
    
    # 역기구학 해석 target=목표로 하는 도착지점 (x,y,z)
    def ik_coord(self, target, end_close='open'):

        # 역기구학 해석을 위한 초기설정
        active_joints_count = sum(self.my_chain.active_links_mask) # URDF의 관절 갯수 파악
        initial_joint_angles_for_ik = [0.0] * active_joints_count # 역기구학 해를 저장한 list 초기화

        ik_solution_active = None

        # 역기구학 해석 실행
        ik_solution_active = self.my_chain.inverse_kinematics(
            target,
            initial_position = initial_joint_angles_for_ik,
            orientation_mode=None
        )

        # 라디안을 도(°) 로 변환
        ik_solution_degrees = np.degrees(ik_solution_active)

        # 역기구학 해를 DOFBOT 제어에 적합하게 값 변환
        ik_solution_degrees = [
            (90 + int(round(x))) if index == 1 else (90 - int(round(x)))
            for index, x in enumerate(ik_solution_degrees)
        ]
        ik_solution_degrees = ik_solution_degrees[1:]

        # 그리퍼의 상태를 지정
        # end_close가 문자열 'open'/'close' 또는 숫자인 경우 처리
        if isinstance(end_close, str):
            if end_close == 'open':
                ik_solution_degrees.append(int("1"))
            elif end_close == 'close':
                ik_solution_degrees.append(int("140"))
            else:
                self.get_logger().info(f"경고: 알 수 없는 그리퍼 상태 문자열입니다: '{end_close}'. 기본값 'open'으로 처리합니다.")
                ik_solution_degrees.append(int("1")) # 기본값으로 'open'
        elif isinstance(end_close, (int, float)):
            if 0 <= end_close < 176: # 0을 포함하도록 수정
                ik_solution_degrees.append(int(end_close))
            else:
                self.get_logger().info(f"잘못된 그리퍼 각도 설정입니다: {end_close}. 유효 범위는 0 ~ 175입니다.")
                ik_solution_degrees = None
        else:
            self.get_logger().info(f"경고: 알 수 없는 그리퍼 상태 타입입니다: {type(end_close)}. 'open'으로 처리합니다.")
            ik_solution_degrees.append(int(1)) # 기본값으로 'open'
            
        return ik_solution_degrees
    
def main(args=None):
    rclpy.init(args=args)

    dof6_client = DofbotClient()
    target = [ 0.0, -0.0763 , 0.1461]
    end_close_arg = 100
    
    goal_list = dof6_client.ik_coord(target, end_close=end_close_arg)
    
    if goal_list is not None:
        # future = dof6_client.send_goal(goal_list)
        # rclpy.spin_until_future_complete(dof6_client, future)
        dof6_client.send_goal(goal_list)
        rclpy.spin(dof6_client)
    else:
        rclpy.get_logger().info("유효하지 않은 목표 위치입니다.")
        rclpy.shutdown()

if __name__=='__main__':
    main()