from ultralytics import YOLO
import cv2
from llm_order import ORDER
import pandas as pd
import os
import time

class DETECT():
    def __init__(self):
        order = ORDER()
        self.menu = order.order_process()
        pt_address = '/home/deeptree/dev_ws/dobot/src/block_model.pt'
        self.model = YOLO(pt_address)
        self.capture = cv2.VideoCapture(2)
        self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, 640)
        '''
        results = model("/home/deeptree/dev_ws/dobot/img/block/BlockImg_23.png", conf = 0.2,
                         show_labels=True, show_conf=True)
        for det in results:
            x1, y1, x2, y2 = det.boxes.xyxy  # Bounding box coordinates
            id = det.names[0]
            print(f"Coordinates: {x1}, {y1}, {x2}, {y2}")
            print("id = ", id)

        '''
    def menu_name(self):
        order_menu = []
        menu_col = ['계란초밥', '고등어초밥', '연어초밥', '우동']
        for col in menu_col:
            while (self.menu[col] != 0).any():  # 해당 열에 0이 아닌 값이 하나라도 있는지 확인
                order_menu.append(col)
                self.menu[col] -= 1
        block_menu = []
        for i, name in enumerate(order_menu):
            if name == '계란초밥':
                block_menu.append("yellow_block")
            elif name == '고등어초밥':
                block_menu.append("blue_block")
            elif name == '연어초밥':
                block_menu.append('red_block')
            elif name == '우동':
                block_menu.append('green_block')
            else:
                print("잘못된 메뉴명입니다.")

        return block_menu
    def calc_coordinates(self):
        order_menu = self.menu_name()
        # print("주문 들어온 메뉴는", order_menu)
        img_dir = "/home/deeptree/dev_ws/dobot/img/detect_block"
        # 해당 경로가 존재하지 않으며 폴더 생성
        if not os.path.exists(img_dir):
            os.makedirs(img_dir)

        # 이미지 저장
        ret, frame = self.capture.read()
        while True:
            if not ret:
                print("프레임을 읽을 수 없습니다. 다시 시도합니다.")
                ret, frame = self.capture.read()
                time.sleep(0.1)
            else:
                filename = os.path.join(img_dir, f"detect_menu.png")
                cv2.imwrite(filename, frame)
                print(f"촬영이 정상적으로 진행되었습니다.")
                break
        results = self.model(filename, conf = 0.9,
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
        # print("현재 인식중인 재고", menu_stock)

        # 집어야합 블럭의 중앙점 list
        pickup_point = []
        # 주문으로 들어온 메뉴와 재고로 있는 메뉴를 매칭시켜 좌표값 반환
        for i, name in enumerate(order_menu): # 주문된 음식중에서
            for j, menu in enumerate(menu_stock): 
                if name == menu: # 확인된 재고리스트중에 주문된 음식과 같은 이름이 발견되면
                    # print(f"주문된 {name}의 위치는 : {xyxy[j]} 입니다.") # 그 위치 값을 반환
                    x1, y1, x2, y2 = xyxy[j]
                    center_point = ((x1 + x2)/2, (y1 + y2)/2)
                    pickup_point.append(center_point)
                    del menu_stock[j], xyxy[j]
                else:
                    pass

        return pickup_point            
            
        

if __name__=="__main__":
    detect = DETECT()
    point_list = detect.calc_coordinates()
    print(point_list)
