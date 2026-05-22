import rclpy
from rclpy.node import Node
from cv_bridge import CvBridge, CvBridgeError
import cv2
from sensor_msgs.msg import CompressedImage

class Camera(Node):
    def __init__(self):
        super().__init__('camera') 
        self.bridge = CvBridge()
        self.subscription = self.create_subscription(
            CompressedImage, # 수신할 메시지 타입 지정
            'image_raw/compressed', # 구독할 토픽의 이름 지정
            self.CvImage, # 메시지가 도착했을때 실행할 callback 함수 지정
            5 ) # 메세지를 저장하는 버퍼의 크기 설정
        self.subscription 

    def CvImage(self,msg):
        try:
            # 'image_raw/compressed' 로부터 msg 데이터가 확인이 되면 출력
            img = self.bridge.compressed_imgmsg_to_cv2(msg, "bgr8")
        except CvBridgeError:
            print("Oops, CvBridge isn't working!")

        # 1 mili_sec 마다 키보드의 입력을 받음
        key = cv2.waitKey(1)

        # 키보드로 'q' 를 누르지 않으면
        if key != ord('q'):
            cv2.imshow('Camera', img)
        else:
            print("프로그램을 종료합니다.")
            rclpy.shutdown()

def main(args=None):
    rclpy.init(args=args)
    
    camera = Camera()
    rclpy.spin(camera)


if __name__ == "__main__":
    main()