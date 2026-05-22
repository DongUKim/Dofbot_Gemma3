from Arm_Lib import Arm_Device
import time
import sys
import cv2
import math
# from IPython.display import display, clear_output
from PIL import Image

from ikpy.chain import Chain
import numpy as np
import random


class DOFBOT():
    def __init__(self):
        self.arm = Arm_Device()
        self.joints_status = [] # 현재 로봇의 관절 각
        self.symbol_idx = 0


    def sleep(self, sleep_time):
        now_point = time.time()

        while True:
            if (time.time() - now_point) > sleep_time:
                break
            else:
                pass
        return 0
        
    '''
    현재 로봇의 관절각을 읽습니다.
    '''
    def status_arm(self):
        self.joints_status = []
        for i in range(6):
            angle = self.arm.Arm_serial_servo_read(i+1)
            self.sleep(0.05)
            self.joints_status.append(angle)
        return self.joints_status
    

    '''
    현재 모터값(self.joint_status) 와 목표한 모터값(joints)의 원소를 각각 비교해
    현재 모터값이 범위내이면 count_true 에 +1
    '''
    def check_angle(self, joints_target):
        check = self.status_arm()
        # print("현재 모터관절은", self.joints_status)
        # print("목표 관절 각은", joints_target)
        count_true = 0

        for i,angle in enumerate(self.joints_status):
            if not angle is None:
                if joints_target[i]-3 <= angle:
                    if angle <= joints_target[i]+3:
                        count_true += 1
                    else:
                        count_true = 0 
                else:
                    count_true = 0 
            else:
                pass
        # print("현재 카운트는", count_true)
        return count_true
        
    # 모터 작동중에 실행한 각도값만큼 이동하지않으면 다음 동작 지연
    def control_arm(self, joints_target, mili_sec):
        if joints_target is None:
            print("올바른 각도가 입력되지않았습니다. 로봇을 종료합니다.")
            return 0
        self.arm.Arm_serial_servo_write6_array(joints_target, mili_sec)
        self.sleep(0.2)

        count = 0
        start_time = time.time()
        while True:
            count = self.check_angle(joints_target=joints_target)
            if count >= 6:
                print("목표 위치로 도달하였습니다.")
                break
            else: 
                if (time.time()-start_time) < (mili_sec/1000)+5:
                    self.print_progress()
                else:
                    print("DOFBOT이 목표위치까지 도달하지 못하였습니다.\n")
                    print(f"현재 관절각도는 {self.joints_status}\n")
                    print(f"목표 관절각도는 {joints_target}")
                    print("다시 목표위치를 위해 동작합니다.")
                    self.arm.Arm_serial_servo_write6_array(joints_target, mili_sec)
                    start_time = time.time()
                    self.sleep(0.2)
            self.sleep(0.05)
        
        return 0
    
    def control_arm_single(self, id, angle, mili_sec):
        joints_target = self.status_arm()
        joints_target[id-1] = angle

        self.arm.Arm_serial_servo_write(id, angle, mili_sec)
        self.sleep(0.2)

        count = 0
        start_time = time.time()
        while True:
            count = self.check_angle(joints_target=joints_target)
            if count >= 6:
                print("목표 위치로 도달하였습니다.")
                break
            else: 
                if (time.time()-start_time) < (mili_sec/1000)+5:
                    self.print_progress()
                else:
                    print("DOFBOT이 목표위치까지 도달하지 못하였습니다.\n")
                    print(f"현재 관절각도는 {self.joints_status}\n")
                    print(f"목표 관절각도는 {joints_target}")
                    print("다시 목표위치를 위해 동작합니다.")
                    self.arm.Arm_serial_servo_write(id, angle, mili_sec)
                    start_time = time.time()
                    self.sleep(0.2)
            self.sleep(0.05)

    def print_progress(self):
        loading_symbols = [".", "..", "..."]
        symbol = loading_symbols[self.symbol_idx % len(loading_symbols)]
        msg = f"아직 모터가 이동중입니다{symbol}"
        print(msg.ljust(50), end='\r')
        sys.stdout.flush()
        if self.symbol_idx == 3:
            self.symbol_idx = 0
        else:
            self.symbol_idx += 1   

    def camera_open(self, mili_sec):
        from IPython.display import display, clear_output

        capture = cv2.VideoCapture('/dev/video0')
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

        start_time = time.time()
        while (time.time()- start_time) < mili_sec/1000:
            ret, frame = capture.read()
            if not ret:
                print("프레임을 읽을 수 없습니다. 카메라 연결을 확인하세요.")
                break

            # BGR -> RGB 변환
            frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

            # 프레임을 PIL 이미지로 변환
            img = Image.fromarray(frame_rgb)

            # 출력 초기화 후 표시
            clear_output(wait=True)
            display(img)    


class Kinemetics():
    def __init__(self):

        self.dofbot = DOFBOT()
        urdf_file_path = "/home/deeptree/dev_ws/dofbot_ws/src/dofbot.urdf"

        # URDF 파일로부터 로봇의 Kinematic Chain 생성
        try:
            self.my_chain = Chain.from_urdf_file(urdf_file_path)
            print(f"'{urdf_file_path}' 파일 로드 성공.")
            print("로봇의 링크 수:", len(self.my_chain.links))

        except FileNotFoundError:
            print(f"오류: 지정된 경로에 URDF 파일이 없습니다: {urdf_file_path}")
            exit() # 파일이 없으면 스크립트 종료
        except Exception as e:
            print(f"URDF 파일을 로드하는 중 오류 발생: {e}")
            exit() # 로드 중 오류 발생 시 스크립트 종료

    def forward_kinemetics(self):

        joints_status = self.dofbot.status_arm()
        print("현재 Dofbot의 관절각", joints_status)
        joints_angles_forward =[
            (int(round(x) - 90)) if index == 0 else (90 - int(round(x)))
            for index, x in enumerate(joints_status)
        ]
        joints_angles_radian = np.radians(joints_angles_forward[:5])
        joints_angles_radian = np.insert(joints_angles_radian,0,0)
        print(joints_angles_radian)
        end_effector_frame = self.my_chain.forward_kinematics(joints_angles_radian)
        self.end_effector_frame = np.round(end_effector_frame,4)
        end_effector_coordi = self.end_effector_frame[:3, 3]
        print("현재 Pose 에서의 말단장치 좌표 = ", end_effector_coordi)
        return end_effector_coordi

    def inverse_kinemetics(self, target_position = []):
        
        if target_position == []:
            target_position = self.forward_kinemetics()
        else:
            if target_position[1] < -0.25:
                print("y 좌표가 -0.25이하일때는 작동할 수 없습니다. 실행을 종료합니다.")
                return None
            elif target_position[1] > -0.09:
                print("y 좌표가 -0.09 이상일때는 작동할 수 없습니다.실행을 종료합니다.")
                return None
            else:
                pass

        active_joints_count = sum(self.my_chain.active_links_mask)
        initial_joint_angles_for_ik = [0.0] * active_joints_count # 활성 관절 수만큼 0으로 초기화

        ik_solution_active = None # 역기구학 솔루션을 저장할 변수 초기화

        try:
            print("역기구학 계산 중...")
            # inverse_kinematics의 결과는 활성 관절(active_links_mask=True인 링크)의 각도 리스트입니다.
            ik_solution_active = self.my_chain.inverse_kinematics(
                target_position,
                initial_position=initial_joint_angles_for_ik,
                orientation_mode=None # Dofbot은 일반적으로 위치만 타겟합니다.
                                    # 필요에 따라 "X", "Y", "Z", "all" 등으로 변경하거나 None으로 둡니다.
            )

            print("\n역기구학 계산 결과 (관절 각도, 라디안 단위):")
            print(ik_solution_active)

            # inverse_kinematics 결과(활성 관절 각도)를 plot 메서드를 위한 전체 각도 리스트로 변환
            # 전체 링크 수에 맞는 각도 리스트를 0으로 초기화합니다.
            full_angles_for_plot = [0.0] * len(self.my_chain.links)

            # active_links_mask를 사용하여 활성 관절 각도를 전체 각도 리스트의 올바른 위치에 삽입합니다.
            active_angle_index = 0
            for i, is_active in enumerate(self.my_chain.active_links_mask):
                if is_active:
                    # inverse_kinematics 결과는 NumPy 배열일 수 있으므로 인덱싱하여 삽입합니다.
                    full_angles_for_plot[i] = ik_solution_active[active_angle_index]
                    active_angle_index += 1

            # plot 메서드에 사용된 전체 각도의 Forward Kinematics 결과 확인 (선택 사항)
            # 이것이 목표 위치와 얼마나 가까운지 확인하는 데 도움이 됩니다.
            fk_result_matrix = self.my_chain.forward_kinematics(full_angles_for_plot)
            end_effector_pos_fk = fk_result_matrix[:3, 3]

            distance_target2inverse = 0.0
            print(f"{end_effector_pos_fk}")
            for i, val in enumerate(end_effector_pos_fk):
                print(f"목표 : {target_position[i]}, 계산결과 : {val}")
                distance_target2inverse += (target_position[i] - val)**2
            distance_target2inverse = math.sqrt(distance_target2inverse)
            print(f"현재 오차범위 : {distance_target2inverse}")

            # 목표지점과 역기구학 풀이해가 0.2 초과이면 역기구학 풀이를 재시도합니다.
            if distance_target2inverse > 0.07:
                print("로봇이 이동할 수 없는 위치입니다.\n")
                print("로봇이 이동할 수 있는 근사 좌표를 탐색합니다.")
                # self.print_progress()
                ik_solution_degrees = self.recalc_inverse(target_position)
                return ik_solution_degrees

        except Exception as e:
            # 역기구학 계산 중 오류가 발생했거나 해를 찾지 못한 경우
            print(f"\n역기구학 계산 중 오류가 발생했거나 해를 찾지 못했습니다.")
            print(f"오류 상세: {e}")
            print("입력된 목표 위치가 로봇의 작업 공간을 벗어났거나, 다른 문제로 인해 해를 찾을 수 없습니다.")
            ik_solution_active = None # 솔루션을 찾지 못했음을 명시

            # IK 솔루션을 찾지 못했으므로 시각화는 생략
            print("\nIK 솔루션을 찾지 못하여 로봇 자세를 시각화할 수 없습니다.")
            return None
        
        ik_solution_degrees_orin = np.degrees(ik_solution_active)
        ik_solution_degrees = [
            (90 + int(round(x))) if index == 1 else (90 - int(round(x)))
            for index, x in enumerate(ik_solution_degrees_orin)
        ]
        ik_solution_degrees = ik_solution_degrees[1:]
        ik_solution_degrees.append(int(170))
        print(f"\nPlot에 사용된 각도의 Forward Kinematics (end-effector 위치): {target_position}")
        print(f"{target_position} 으로부터 추정된 Dofbot의 관절각",ik_solution_degrees)
        # print(ik_solution_degrees_orin)

        return ik_solution_degrees
    
    def recalc_inverse(self, target_position):
        x, y, z, = target_position
        x_rand = random.uniform(x - 0.025, x + 0.025)
        y_rand = random.uniform(y - 0.025, y + 0.025)
        if y_rand > -0.09:
            y_rand = -0.09
        elif y_rand < -0.25:
            y_rand = -0.25
        else:
            pass
        z_rand = random.uniform(z - 0.025, z + 0.025)
        recalc_target = [x_rand, y_rand, z_rand]
        ik_solution_degrees = self.inverse_kinemetics(recalc_target)
        if ik_solution_degrees is not None:
            return ik_solution_degrees
        else:
            return None
        
    def print_progress(self):
        loading_symbols = [".", "..", "..."]
        symbol = loading_symbols[self.symbol_idx % len(loading_symbols)]
        msg = f"역기구학 풀이를 재시도 중입니다..{symbol}"
        print(msg.ljust(50), end='\r')
        sys.stdout.flush()
        if self.symbol_idx == 3:
            self.symbol_idx = 0
        else:
            self.symbol_idx += 1 




if __name__ == '__main__':
    dofbot = DOFBOT()
    kinemetics = Kinemetics()
    target_angle = [90, 164, 18, 0, 90, 90]
    mili_sec = 5000
    check = dofbot.status_arm()
    # print("시작 관절각:",  check)
    # dofbot.control_arm(target_angle, mili_sec)
    kinemetics.inverse_kinemetics()
        