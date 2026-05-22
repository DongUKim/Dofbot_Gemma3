'''
해당 파일은 python3로 직접 돌리기에 최적화된 코드입니다. launch로 실행되는 코드가 아닙니다.
'''
import rclpy
from rclpy.node import Node
import threading
from std_msgs.msg import Float32MultiArray 
from sensor_msgs.msg import Image
from sensor_msgs.msg import CompressedImage
from rclpy.duration import Duration
from cv_bridge import CvBridge, CvBridgeError
from ultralytics import YOLO
import cv2
from llm_order_ros2 import ORDER
import time


class ORDER_DETECT(Node):
    def __init__(self):
        super().__init__('order_detect')
        self.bridge = CvBridge()

        order = ORDER()
        self.menu = order.order_process()
        pt_address = '/home/deeptree/dev_ws/Dofbot/src/yolo_model/block_model.pt'
        self.model = YOLO(pt_address)

        # DOFBOT의 USB Camera로부터 CompressedImage를 전송받기 위한 ROS subscription 설정 
        self.subscription = self.create_subscription(
            CompressedImage, # 수신할 메시지 타입 지정
            'image_raw/compressed', # 구독할 토픽의 이름 지정
            self.CvImage, # 메시지가 도착했을때 실행할 callback 함수 지정
            5 ) # 메세지를 저장하는 버퍼의 크기 설정
        self.subscription  # prevent unused variable warning
        self.pickup_point_publisher = \
            self.create_publisher(Float32MultiArray, 'pickup_points', 10)
        
        self.get_logger().info("Ready to detecting!")
        
        
    # Callback 함수  
    def CvImage(self,msg):
        try:
            img = self.bridge.compressed_imgmsg_to_cv2(msg, "bgr8")
        except CvBridgeError:
            print("Oops, CvBridge isn't working!")
        
        # calc_coordinates 메서드를 실행시켜 block의 중앙 좌표값과 detect된 이미지를 출력한다.
        now_pickup_menu, pickup_point_list, results  = self.calc_coordinates(img)

        pickup_point = [coord for point_tuple in pickup_point_list for coord in point_tuple]
        key = cv2.waitKey(1)
        if key != ord('q'):
                    # 모델이 정상적으로 작동되면 detect 결과물을 출력
            if len(results) > 0:
                annotated_frame = results[0].plot()
                cv2.imshow('Detect_block', annotated_frame)
                print("블럭의 중앙점은", pickup_point)
                if pickup_point_list:
                    pickup_point = pickup_point_list[0]
                    msg = Float32MultiArray()
                    msg.data = [float(coord) for coord in pickup_point]
                    self.pickup_point_publisher.publish(msg)
                    '''
                    DOFBOT 팔렛타이징 함수 추가
                    '''
                    time.sleep(1)
                    # 좌표값 반환 후 process_list에서 처리된 주문 내역 삭제
                    count = self.process_detach(now_pickup_menu)
                    if count >= 4:
                        rclpy.shutdown()
                    else:
                        pass
                else:
                    pass
            
            # 모델이 작동이 안된다면 카메라의 녹화장면을 그대로 출력
            else:
                cv2.imshow('Detect_block', img)
        else:
            print("프로그램을 종료합니다.")
            rclpy.shutdown()

    # 주문 내역을 읽어와 옮겨야 하는 물건들을 차례대로 process_list 에 추가
    def process_append(self):
        order_menu = []
        menu = self.menu.copy()
        menu_col = ['계란초밥', '고등어초밥', '연어초밥', '우동']
        for col in menu_col:
            while (menu[col] != 0).any():  # 해당 열에 0이 아닌 값이 하나라도 있는지 확인
                order_menu.append(col)
                menu[col] -= 1
        process_list = []
        for i, name in enumerate(order_menu):
            if name == '계란초밥':
                process_list.append("yellow_block")
            elif name == '고등어초밥':
                process_list.append("blue_block")
            elif name == '연어초밥':
                process_list.append("red_block")
            elif name == '우동':
                process_list.append("green_block")
            else:
                print("잘못된 메뉴명입니다.")

        return process_list
    
    def process_detach(self, pickup_menu):
        col = None
        if pickup_menu == "yellow_block":
            col = '계란초밥'
        elif pickup_menu == "blue_block":
            col = '고등어초밥'
        elif pickup_menu == "red_block":
            col = '연어초밥'
        elif pickup_menu == "green_block":
            col = '우동'
        else:
            print("잘못된 메뉴명입니다.")
        self.menu[col] -= 1
        print("남아있는 주문은", self.menu)
        count = 0
        menu_col = ['계란초밥', '고등어초밥', '연어초밥', '우동']
        for col in menu_col:
            print(self.menu.iloc[0][col])
            if self.menu.iloc[0][col] == 0:
                count += 1
            else:
                count = 0
        return count
    
    def calc_coordinates(self, img):
        order_menu = self.process_append()
        print("주문 메뉴는", order_menu)
        results = self.model(img, conf = 0.9,
                         show_labels=True, show_conf=True,save=True)
        for i,det in enumerate(results):
            xyxy = det.boxes.xyxy.tolist()  # Bounding box coordinates
            cls = det.boxes.cls.tolist()
            # tolist() 를 실행시키지않으면 cls =  tensor([2., 2., 1., 3., 1.], device='cuda:0')이렇게
            names = det.names
            # print(f"Coordinates: {xyxy}")
            # print("cls = ", cls)
            # print("names = ", names)

        # 현재 카메라로 인식되는 재고 상태
        menu_stock = []
        for i,cls in enumerate(cls):
            menu_stock.append(names[cls])
        print("현재 인식중인 재고", menu_stock)

        # 집어야합 블럭의 중앙점 list
        pickup_point = []
        # 주문으로 들어온 메뉴와 재고로 있는 메뉴를 매칭시켜 좌표값 반환
        for i, name in enumerate(order_menu): # 주문된 음식중에서
            for j, menu in enumerate(menu_stock): 
                print(name, menu)
                if name == menu: # 확인된 재고리스트중에 주문된 음식과 같은 이름이 발견되면
                    print(f"주문된 {name}의 위치는 : {xyxy[j]} 입니다.") # 그 위치 값을 반환
                    x1, y1, x2, y2 = xyxy[j]
                    center_point = ((x1 + x2)/2, (y1 + y2)/2)
                    pickup_point.append(center_point)
                    del menu_stock[j], xyxy[j]
                else:
                    pass
                    # print("check2")

        return order_menu[0], pickup_point, results            

            
            

def main(args=None):
    rclpy.init(args=args)
    
    order_detect = ORDER_DETECT()
    rclpy.spin(order_detect)


if __name__ == "__main__":
    main()
    



