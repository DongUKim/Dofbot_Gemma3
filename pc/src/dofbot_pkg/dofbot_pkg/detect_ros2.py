'''
detect_ros2은 DOFBOT의 카메라 녹화화면을 ros2로 subscribe하여 주문이 들어온 메뉴를 
YOLO 바탕으로 detect 하고 OpenCV를 활용하여 중앙점을 계산하여 'pickup_points' Topic으로 발행합니다.(25년 5월 2일)
이후 이 Topic을 subscribe 하여 DOFBOT을 동작시키는 코드를 개발하여야 합니다.
'''
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray 
from sensor_msgs.msg import CompressedImage
from cv_bridge import CvBridge, CvBridgeError
from ultralytics import YOLO
import cv2
from llm_pkg.llm_order_ros2 import ORDER

import time
import pandas as pd
from sklearn.linear_model import LinearRegression
import numpy as np
from ikpy.chain import Chain
from rclpy.action import ActionClient

from interface_pkg.action import DofbotAction
from dofbot_pkg.FUNC_dofbot import Kinemetics

import sys

# 주문내역을 csv 파일로 저장하는 경로
ORDER_FILE_PATH = '/home/deeptree/dev_ws/Dofbot/src/dofbot_pkg/dofbot_pkg/df_order.csv'

class ORDER_DETECT(Node):
    def __init__(self):
        super().__init__('order_detect')

        # ROS2와 OpenCV를 연결해주는 CvBridge 객체 선언
        self.bridge = CvBridge()

        # FUNC_dofbot의 기구학 풀이기능인 Kinemetics 객체 선언
        self.kinemetics = Kinemetics()

        # ORDER 객체 선언
        order = ORDER()

        # ORDER의 init 함수 실행을 위한 spin_once
        rclpy.spin_once(order)

        # LLM을 실행하여 주문 입력
        self.menu = order.order_process()

        # 터미널 출력 문구에 대한 함수에 쓰는 변수 입니다.
        self.symbol_idx = 0

        # YOLO 모델 경로 지정 및 객체 선언
        pt_address = '/home/deeptree/dev_ws/Dofbot/src/yolo_model/block_model.pt'
        self.model = YOLO(pt_address)


        # DOFBOT의 USB Camera로부터 CompressedImage를 전송받기 위한 ROS subscription 설정 
        self.subscription = self.create_subscription(
            CompressedImage, # 수신할 메시지 타입 지정
            'image_raw/compressed', # 구독할 토픽의 이름 지정
            self.CvImage, # 메시지가 도착했을때 실행할 callback 함수 지정
            5 ) # 메세지를 저장하는 버퍼의 크기 설정
        self.subscription  

        # 주문된 메뉴의 위치 중앙값을 발행하기 위한 'pickup_points' Topic 발행
        self.pickup_point_publisher = \
            self.create_publisher(Float32MultiArray, 'pickup_points', 10)
        
        # DofbotAction 인터페이스로 'dof6_action' Action Client 생성
        self.action_client = ActionClient(self, DofbotAction, 'dof6_action')
        
        self.get_logger().info("Ready to detecting!")
        
        
    # 중앙값 계산을 위한 Callback 함수  
    def CvImage(self,msg):
        try:
            # 'image_raw/compressed' 로부터 msg 데이터가 확인이 되면 출력
            img = self.bridge.compressed_imgmsg_to_cv2(msg, "bgr8")
        except CvBridgeError:
            print("Oops, CvBridge isn't working!")
        
        '''
        calc_coordinates 메서드를 실행시켜 현재 pick_up중인 메뉴, 
        block의 중앙 좌표값과 detect된 이미지를 출력한다.
        '''
        now_pickup_menu, detect_point_list, results  = self.calc_coordinates(img)

        # 10 mili_sec 마다 키보드의 입력을 받음
        key = cv2.waitKey(10)

        # 키보드로 'q' 를 누르지 않으면
        if key != ord('q'):
                    
            # 모델이 정상적으로 작동되면
            if len(results) > 0:
                # detect 결과물을 출력
                annotated_frame = results[0].plot()
                cv2.imshow('Detect_block', annotated_frame)
                # detect된 물체가 있다면
                if detect_point_list:

                    # 먼저 detect 된 물체의 중앙값을 계산
                    detect_point = detect_point_list[0]
                    print("블럭의 중앙점은", detect_point)
                    ik_error = False

                    pickup_dof6 = self.trans_cam2dofbot(pickup_point=detect_point)

                    if pickup_dof6:
                        # send_goal_count = 0 # Action server에 좌표를 전송시도한 횟수를 의미합니다.
                        # while send_goal_count >= 0:
                        if pickup_dof6 == "ik_solution ERROR": 
                            self.print_progress(msg="DOFBOT이 집을 수 없는 위치입니다. 블럭의 위치를 바꿔주세요.")
                            now_pickup_menu, detect_point_list, results  = self.calc_coordinates(img)
                            ik_error = True
                            time.sleep(0.1)
                            cv2.putText(
                                img,
                                'Move Block !!',                 # 텍스트 내용
                                (50, 100),                    # 위치 (x, y)
                                cv2.FONT_HERSHEY_SIMPLEX,    # 폰트
                                2,                            # 글씨 크기 (scale)
                                (255, 255, 255),              # 색 (흰색)
                                3,                            # 두께
                                cv2.LINE_AA                   # 안티에일리어싱
                            )
                            cv2.imshow('Detect_block', img)
                            # break
                        else :
                            self.send_goal(pickup_dof6)
                            # send_goal_count += 1
                            # break
                    else:
                        self.get_logger().warn("역기구학 풀이가 진행되지 않았습니다.")
                    time.sleep(1)
                    # 좌표값 반환 후 process_list에서 처리된 주문 내역 삭제
                    if ik_error == False:
                        count = self.process_detach(now_pickup_menu)
                    else:
                        count = 0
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
        # detect 된 블럭을 그에 해당하는 메뉴로 변환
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
        # 주문처리한것으로 판단 후에 주문 리스트에서 해당 주문 메뉴에서 수량을 -1
        self.menu[col] -= 1
        print("남아있는 주문은", self.menu)
        count = 0
        menu_col = ['계란초밥', '고등어초밥', '연어초밥', '우동']
        # 현재 주문 리스트에서 수량이 0개인 열을 찾고, 0개인 열을 찾으면 count에 1을 더하여 count = 4가 되면 모든 주문을 처리한 것으로 인식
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

    def trans_cam2dofbot(self, pickup_point):
        # 카메라 픽셀 좌표 (u, v)
        camera_coords = np.array([
                    [10, 44],     # 좌측 상단
                    [617, 20],    # 우측 상단
                    [24, 370],    # 좌측 하단
                    [610, 352],   # 우측 하단
                    [320, 240]    # 중앙
        ])

        # 말단장치 3D 좌표 (x, y, z)
        end_effector_coords = np.array([
                [ 0.0576 , -0.1326 ],
                [-0.0383 , -0.1331 ],
                [ 0.0599 , -0.0980 ],
                [-0.0463,  -0.1045 ],
                [ 0.0091 , -0.1196 ]
        ])

        # 각각의 좌표(x, y, z)에 대해 독립적으로 선형 모델 학습
        models = []
        
        model = LinearRegression()
        model.fit(camera_coords, end_effector_coords)
        models.append(model)

        # 예측 함수
        def predict_xy(u, v):
            input_uv = np.array([[u, v]])
            predicted_xy = models[0].predict(input_uv)[0]
            return predicted_xy

        predicted_xy = predict_xy(*pickup_point)
        predicted_xyz = np.append(predicted_xy, 0.105)
        self.get_logger().info(f"주문을 pick 하기 위해 변환된 로봇 시점의 좌표: {predicted_xyz}")
        ik_solution_degrees = self.kinemetics.inverse_kinemetics(target_position= list(predicted_xyz),\
                                                                 end_close= 'grip')

        return ik_solution_degrees
            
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
                self.get_logger().warn("Goal이 거절되었습니다.")
                return 0
            
            # goal이 정상적으로 처리 되었을 경우
            else:
                self.get_logger().info("Goal이 수락되었습니다.")

                # goal이 완료가 되었을때, goal의 result를 비동기로 읽어옴.
                result_future = goal_handle.get_result_async()

            def result_callback(future_result):
                result = future_result.result().result
                self.get_logger().info(f"결과 수신: {result.goal}")

            # result_future 가 생성 되었을때 실행할 함수를 'result_callback'로 지정
            result_future.add_done_callback(result_callback)

        # send_goal_future 가 생성 되었을때 실행할 함수를 'goal_response_callback'로 지정
        send_goal_future.add_done_callback(goal_response_callback)


    def print_progress(self, msg=None):
        loading_symbols = [".", "..", "..."]
        symbol = loading_symbols[self.symbol_idx % len(loading_symbols)]
        if msg is None:
            msg = f"아직 모터가 이동중입니다{symbol}"
        else:
            msg = msg + f"{symbol}"
        self.get_logger().info("----------\n")
        self.get_logger().info(f"{msg}\n")
        self.get_logger().info("----------\n")

        sys.stdout.flush()
        if self.symbol_idx == 3:
            self.symbol_idx = 0
        else:
            self.symbol_idx += 1  

    # def imshow_thread(self):
    #     while rclpy.ok():
    #         if self.annotated_frame is not None:
    #             cv2.imshow('Detect_block', self.annotated_frame)
    #             key = cv2.waitKey(1)
    #             if key == ord('q'):
    #                 print("프로그램을 종료합니다.")
    #                 rclpy.shutdown()
    #                 break

            
            

def main(args=None):
    rclpy.init(args=args)
    
    order_detect = ORDER_DETECT()
    rclpy.spin(order_detect)
    # /home/deeptree/dev_ws/Dofbot/src/dofbot.urdf


if __name__ == "__main__":
    main()
    



