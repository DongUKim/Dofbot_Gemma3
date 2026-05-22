# from Arm_Lib import Arm_Device
# import time
# import sys
# import cv2
# from IPython.display import display, clear_output
# from PIL import Image

from ikpy.chain import Chain
import numpy as np
import math
import rclpy
from rclpy.node import Node

# class DOFBOT():
#     def __init__(self):
#         self.arm = Arm_Device()
#         self.joints_status = [] # 현재 로봇의 관절 각
#         self.symbol_idx = 0
#         try:
#             from IPython.display import display, clear_output
#         except ImportError:
#             def display(x): pass
#             def clear_output(wait=False): pass


#     def sleep(self, sleep_time):
#         now_point = time.time()

#         while True:
#             if (time.time() - now_point) > sleep_time:
#                 break
#             else:
#                 pass
#         return 0
        
#     '''
#     현재 로봇의 관절각을 읽습니다.
#     '''
#     def status_arm(self):
#         self.joints_status = []
#         for i in range(6):
#             angle = self.arm.Arm_serial_servo_read(i+1)
#             self.sleep(0.05)
#             self.joints_status.append(angle)
#         return self.joints_status
    

#     '''
#     현재 모터값(self.joint_status) 와 목표한 모터값(joints)의 원소를 각각 비교해
#     현재 모터값이 범위내이면 count_true 에 +1
#     '''
#     def check_angle(self, joints_target):
#         check = self.status_arm()
#         # self.get_logger().info("현재 모터관절은", self.joints_status)
#         # self.get_logger().info("목표 관절 각은", joints_target)
#         count_true = 0

#         for i,angle in enumerate(self.joints_status):
#             if not angle is None:
#                 if joints_target[i]-3 <= angle:
#                     if angle <= joints_target[i]+3:
#                         count_true += 1
#                     else:
#                         count_true = 0 
#                 else:
#                     count_true = 0 
#             else:
#                 pass
#         # self.get_logger().info("현재 카운트는", count_true)
#         return count_true
        
#     # 모터 작동중에 실행한 각도값만큼 이동하지않으면 다음 동작 지연
#     def control_arm(self, joints_target, mili_sec):
#         self.arm.Arm_serial_servo_write6_array(joints_target, mili_sec)
#         self.sleep(0.2)

#         count = 0
#         start_time = time.time()
#         while True:
#             count = self.check_angle(joints_target=joints_target)
#             if count >= 6:
#                 self.get_logger().info("목표 위치로 도달하였습니다.")
#                 break
#             else: 
#                 if (time.time()-start_time) < (mili_sec/1000)+5:
#                     self.self.get_logger().info_progress()
#                 else:
#                     self.get_logger().info("DOFBOT이 목표위치까지 도달하지 못하였습니다.\n")
#                     self.get_logger().info(f"현재 관절각도는 {self.joints_status}\n")
#                     self.get_logger().info(f"목표 관절각도는 {joints_target}")
#                     self.get_logger().info("다시 목표위치를 위해 동작합니다.")
#                     self.arm.Arm_serial_servo_write6_array(joints_target, mili_sec)
#                     start_time = time.time()
#                     self.sleep(0.2)
#             self.sleep(0.05)
        
#         return 0
    
#     def control_arm_single(self, id, angle, mili_sec):
#         joints_target = self.status_arm()
#         joints_target[id-1] = angle

#         self.arm.Arm_serial_servo_write(id, angle, mili_sec)
#         self.sleep(0.2)

#         count = 0
#         start_time = time.time()
#         while True:
#             count = self.check_angle(joints_target=joints_target)
#             if count >= 6:
#                 self.get_logger().info("목표 위치로 도달하였습니다.")
#                 break
#             else: 
#                 if (time.time()-start_time) < (mili_sec/1000)+5:
#                     self.self.get_logger().info_progress()
#                 else:
#                     self.get_logger().info("DOFBOT이 목표위치까지 도달하지 못하였습니다.\n")
#                     self.get_logger().info(f"현재 관절각도는 {self.joints_status}\n")
#                     self.get_logger().info(f"목표 관절각도는 {joints_target}")
#                     self.get_logger().info("다시 목표위치를 위해 동작합니다.")
#                     self.arm.Arm_serial_servo_write(id, angle, mili_sec)
#                     start_time = time.time()
#                     self.sleep(0.2)
#             self.sleep(0.05)

#     def self.get_logger().info_progress(self):
#         loading_symbols = [".", "..", "..."]
#         symbol = loading_symbols[self.symbol_idx % len(loading_symbols)]
#         msg = f"아직 모터가 이동중입니다{symbol}"
#         self.get_logger().info(msg.ljust(50), end='\r')
#         sys.stdout.flush()
#         if self.symbol_idx == 3:
#             self.symbol_idx = 0
#         else:
#             self.symbol_idx += 1   

#     def camera_open(self, mili_sec):

#         capture = cv2.VideoCapture('/dev/video0')
#         capture.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
#         capture.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

#         start_time = time.time()
#         while (time.time()- start_time) < mili_sec/1000:
#             ret, frame = capture.read()
#             if not ret:
#                 self.get_logger().info("프레임을 읽을 수 없습니다. 카메라 연결을 확인하세요.")
#                 break

#             # BGR -> RGB 변환
#             frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

#             # 프레임을 PIL 이미지로 변환
#             img = Image.fromarray(frame_rgb)

#             # 출력 초기화 후 표시
#             clear_output(wait=True)
#             display(img)    


class Kinemetics(Node):
    def __init__(self):

        super().__init__('kinemetics')
        # self.dofbot = DOFBOT()
        urdf_file_path = "/home/deeptree/dev_ws/Dofbot/src/control_pkg/control_pkg/dofbot.urdf"

        # URDF 파일로부터 로봇의 Kinematic Chain 생성
        try:
            self.my_chain = Chain.from_urdf_file(urdf_file_path)
            self.get_logger().info(f"'{urdf_file_path}' 파일 로드 성공.")
            self.get_logger().info(f"로봇의 링크 수:, {len(self.my_chain.links)}")

        except FileNotFoundError:
            self.get_logger().info(f"오류: 지정된 경로에 URDF 파일이 없습니다: {urdf_file_path}")
            exit() # 파일이 없으면 스크립트 종료
        except Exception as e:
            self.get_logger().info(f"URDF 파일을 로드하는 중 오류 발생: {e}")
            exit() # 로드 중 오류 발생 시 스크립트 종료

    def forward_kinemetics(self, joints_status=None):

        '''
        (!수정 필요)노트북에서는 dofbot에서는 관절각을 못읽어오므로 추후에 if문 수정 필요
        '''
        if joints_status is None:
            joints_status = self.dofbot.status_arm()
            self.get_logger().info(f"현재 Dofbot의 관절각: {joints_status}")
        else:
            pass
        joints_angles_forward =[
            (int(round(x) - 90)) if index == 0 else (90 - int(round(x)))
            for index, x in enumerate(joints_status)
        ]
        joints_angles_radian = np.radians(joints_angles_forward[:5])
        joints_angles_radian = np.insert(joints_angles_radian,0,0)
        # self.get_logger().info(joints_angles_radian)
        end_effector_frame = self.my_chain.forward_kinematics(joints_angles_radian)
        self.end_effector_frame = np.round(end_effector_frame,4)
        end_effector_coordi = self.end_effector_frame[:3, 3]
        self.get_logger().info(f"현재 Pose 에서의 말단장치 좌표 ={end_effector_coordi}")
        return end_effector_coordi

    def inverse_kinemetics(self, target_position = [], end_close="close"):
        
        if target_position == []:
            target_position = self.forward_kinemetics()
        else:
            pass

        active_joints_count = sum(self.my_chain.active_links_mask)
        initial_joint_angles_for_ik = [0.0] * active_joints_count # 활성 관절 수만큼 0으로 초기화

        ik_solution_active = None # 역기구학 솔루션을 저장할 변수 초기화

        try:
            self.get_logger().info("역기구학 계산 중...")
            # inverse_kinematics의 결과는 활성 관절(active_links_mask=True인 링크)의 각도 리스트입니다.
            ik_solution_active = self.my_chain.inverse_kinematics(
                target_position,
                initial_position=initial_joint_angles_for_ik,
                orientation_mode=None # Dofbot은 일반적으로 위치만 타겟합니다.
                                    # 필요에 따라 "X", "Y", "Z", "all" 등으로 변경하거나 None으로 둡니다.
            )

            self.get_logger().info(f"\n역기구학 계산 결과 (관절 각도, 라디안 단위): {ik_solution_active}\n")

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
            


        except Exception as e:
            # 역기구학 계산 중 오류가 발생했거나 해를 찾지 못한 경우
            self.get_logger().info(f"\n역기구학 계산 중 오류가 발생했거나 해를 찾지 못했습니다.\n")
            self.get_logger().info(f"\n오류 상세: {e}\n")
            self.get_logger().info("\n입력된 목표 위치가 로봇의 작업 공간을 벗어났거나, 다른 문제로 인해 해를 찾을 수 없습니다.\n")
            ik_solution_active = None # 솔루션을 찾지 못했음을 명시

            # IK 솔루션을 찾지 못했으므로 시각화는 생략
            self.get_logger().info("\nIK 솔루션을 찾지 못하여 로봇 자세를 시각화할 수 없습니다.\n")

        ik_solution_degrees_orin = np.degrees(ik_solution_active)
        ik_solution_degrees = [
            (90 + int(round(x))) if index == 1 else (90 - int(round(x)))
            for index, x in enumerate(ik_solution_degrees_orin)
        ]
        
        ik_solution_degrees = ik_solution_degrees[1:]

        '''
        그리퍼의 열고 닫힘을 정하는 단계입니다.
        '''
        if end_close == 'close':
            ik_solution_degrees.append(int(170))
        elif end_close == 'grip':
            ik_solution_degrees.append(int(125))
        elif end_close == 'open':
            ik_solution_degrees.append(int(10))
        elif end_close <= 170 and end_close >= 10 :
            try:
                ik_solution_degrees.append(int(end_close))
            except:
                ik_solution_degrees.append(end_close)
        else:
            self.get_logger().info("잘못된 그리퍼 명령입니다. 그리퍼가 닫힌 채로 작동됩니다.")
            ik_solution_degrees.append(int(170))
        self.get_logger().info(f"\nPlot에 사용된 각도의 Forward Kinematics (end-effector 위치): {target_position}")
        self.get_logger().info(f"\n{target_position} 으로부터 추정된 Dofbot의 관절각: {ik_solution_degrees}")
        
        '''
        역기구학 풀이 검증을 위해 목표로 하였던 지점과 역기구학 풀이 해의 정기구학 풀이 해와 비교하는 계산입니다.
        '''
        forward_solution = self.forward_kinemetics(joints_status=ik_solution_degrees)
        check_solution = math.sqrt((forward_solution[0]-target_position[0])**2 + \
                                   (forward_solution[1]-target_position[1])**2)
        
        if check_solution < 0.05:
            self.get_logger().info(f"목표했던 지점과의 거리가 {check_solution}(m) 입니다. 동작을 수행합니다.")
            pass
        else:
            ik_solution_degrees = "ik_solution ERROR"
            self.get_logger().warn(f"목표했던 지점과의 거리가 {check_solution}(m) 입니다. 동작을 정지합니다.")

        return ik_solution_degrees


if __name__ == '__main__':
    # dofbot = DOFBOT()
    kinemetics = Kinemetics()
    target_angle = [90, 164, 18, 0, 90, 90]
    mili_sec = 5000
    # check = dofbot.status_arm()
    # self.get_logger().info("시작 관절각:",  check)
    # dofbot.control_arm(target_angle, mili_sec)
    kinemetics.inverse_kinemetics()
        