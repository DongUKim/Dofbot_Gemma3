'''
Dof6_status_pub은 DOFBOT의 관절각 데이터를 포함중인
'dof6_status' topic을 subscribe 하는 코드입니다.
'''
import rclpy
from rclpy.node import Node

from interface_pkg.msg import Dof6Status


class Dof6StatusSubscriber(Node):

    def __init__(self):
        super().__init__('dof6_sub')
        self.subscription = self.create_subscription(
            Dof6Status,
            'dof6_status',
            self.read_dof6,
            10
        )
    def read_dof6(self, msg):
        self.get_logger().info(
            f'DOF1 = {msg.dof1}',
            f'DOF2 = {msg.dof2}',
            f'DOF3 = {msg.dof3}',
            f'DOF4 = {msg.dof4}',
            f'DOF5 = {msg.dof5}',
            f'DOF6 = {msg.dof6}',
        )
def main(args=None):
    rclpy.init(args=args)

    dof6_sub = Dof6StatusSubscriber()
    rclpy.spin(dof6_sub)
    dof6_sub.destroy_node()
    rclpy.shutdown()

if __name__=='__main__':
    main()