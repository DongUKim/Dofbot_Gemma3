import rclpy
from rclpy.action import ActionServer
from rclpy.node import Node

from interface_pkg.action import DofbotAction
from control_pkg.FUNC_dofbot import DOFBOT

class DofbotServer(Node):

    def __init__(self):
        super().__init__('dof6_server')
        self.func_dofbot = DOFBOT()
        # 초기 자세 설정
        self.setup_joints = [90, 91, 20, -19, 89, 100]
        mili_sec = 5000
        self.func_dofbot.control_arm(self.setup_joints, mili_sec)
        self.action_server = ActionServer(
            self,
            DofbotAction,
            'dof6_action',
            self.action_dofbot
        )

    def action_dofbot(self, goal_handle):
        self.get_logger().info('Executing goal..')

        request_msg = goal_handle.request 

        # Action client로부터 수신된 로봇 관절 각을 저장
        dof6_angle = list(request_msg.dof_goal)
        self.get_logger().info(f"request_msg = {request_msg.dof_goal}")
        self.get_logger().info(f"dof6_angle = {dof6_angle}")

        # 5축까지의 관절 데이터를 dof5_angle로 저장
        dof5_angle = dof6_angle[:5]
        self.get_logger().info(f"dof5_angle = {dof5_angle}")
        '''
        확실한 pick&place를 위해 그리퍼를 열고 닫는 동작을 세분화 함
        '''
        dof6_close = dof5_angle + [170]
        dof6_open = dof5_angle + [10]
        dof6_grip = dof5_angle + [130]


        def feedback_callback():
            feedback_msg = DofbotAction.Feedback()
            joint_angles = self.func_dofbot.status_arm()

            # 피드백 값 설정
            feedback_msg.dof1_now = joint_angles[0]
            feedback_msg.dof2_now = joint_angles[1]
            feedback_msg.dof3_now = joint_angles[2]
            feedback_msg.dof4_now = joint_angles[3]
            feedback_msg.dof5_now = joint_angles[4]
            feedback_msg.dof6_now = joint_angles[5]
            feedback_msg.feedback = "현재 관절 상태"

            # 피드백 전송
            goal_handle.publish_feedback(feedback_msg)
            self.get_logger().info(f'Feedback: {feedback_msg.feedback}')


        self.get_logger().info(f"현재 목표관절은 = {dof6_open}")
        self.func_dofbot.control_arm(dof6_open, mili_sec= 2000)
        self.func_dofbot.sleep(1)
        feedback_callback()
        self.func_dofbot.control_arm(dof6_grip, mili_sec= 1000)
        self.func_dofbot.sleep(1)
        feedback_callback()

        self.func_dofbot.sleep(2)
        self.func_dofbot.control_arm([120, 101, 56, 39, 89, 127],mili_sec= 2000)
        feedback_callback()

        self.func_dofbot.sleep(2)
        self.func_dofbot.control_arm(self.setup_joints,mili_sec= 2000)
        feedback_callback()

        goal_handle.succeed()

        result = DofbotAction.Result()
        result.goal = "Goal Succeed"

        return result

def main():
    rclpy.init()

    dof6_server = DofbotServer()

    rclpy.spin(dof6_server)

    dof6_server.destroy_node()
    rclpy.shutdown()

if __name__=='__main__':
    main()

    