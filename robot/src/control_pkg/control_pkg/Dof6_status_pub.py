import rclpy
from rclpy.node import Node

from interface_pkg.msg import Dof6Status

from Arm_Lib import Arm_Device
import time

class Dof6StatusPublisher(Node):
    def __init__(self):
        super().__init__('dof6_pub')
        self.arm = Arm_Device()
        self.publisher = self.create_publisher(
            Dof6Status,
            'dof6_status',
            10)

        timer_period = 0.5
        self.timer = self.create_timer(
            timer_period, 
            self.pub_dof6)

    def pub_dof6(self):
        msg = Dof6Status()
        self.joints_status = []
        for i in range(6):
            angle = self.arm.Arm_serial_servo_read(i + 1)
            time.sleep(0.05)
            self.joints_status.append(angle)

        # msg에 값 설정 (예: dof1~dof6 필드가 존재한다면)
        for i, val in enumerate(self.joints_status):
            try:
                setattr(msg, f'dof{i+1}', int(val))
            except:
                setattr(msg, f'dof{i+1}', val)

        self.publisher.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    dof6_pub = Dof6StatusPublisher()
    rclpy.spin(dof6_pub)
    dof6_pub.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
