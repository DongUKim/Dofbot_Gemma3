import rclpy
from rclpy.node import Node
from interface_pkg.msg import Dof6Status


class Dof6StatusSubscriber(Node):
    def __init__(self):
        super().__init__('dof6_sub')

        self.subscription = self.create_subscription(
            Dof6Status, # 수신할 메시지 타입 지정
            'dof6_status', # 구독할 토픽의 이름 지정
            self.status, # 메시지가 도착했을때 실행할 callback 함수 지정
            5 ) # 메세지를 저장하는 버퍼의 크기 설정
        self.subscription  

    def status(self, msg):
        for i in range(6):
            self.get_logger().info(f"{i+1}번째 관절 : {getattr(msg, f"dof{i+1}")}")
            if i == 5:
                print("\n---------------\n")

def main(args=None):
    rclpy.init(args=args)
    dof6_sub = Dof6StatusSubscriber()
    rclpy.spin(dof6_sub)
    dof6_sub.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

