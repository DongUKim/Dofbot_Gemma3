#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
NPZ(aruco_homography.npz)의 H를 이용해:
home OPEN(50) -> pick OPEN(50) 이동 -> pick CLOSE(130) ->
home CLOSE(130) -> place CLOSE(130) -> place OPEN(50) -> home OPEN(50)
- 헤드리스: GUI/저장 없음, print만
"""

import os
import time
import numpy as np
import cv2
from FUNC_dofbot import DOFBOT, Kinemetics

# ===== 사용자 설정 =====
NPZ_PATH      = "/home/deeptree/dev_ws/dofbot_ws/src/aruco_homography.npz"
TARGET_ID     = None
MOVE_MS       = 3000

# 각도 프리셋 (통일)
OPEN_ANGLE    = 50    # open
CLOSE_ANGLE   = 130   # close

# 홈/플레이스 프리셋
HOME_JOINTS_OPEN    = [90, 90, 45, -45, 90, OPEN_ANGLE]
HOME_JOINTS_CLOSED  = [90, 90, 45, -45, 90, CLOSE_ANGLE]

PLACE_JOINTS_BASE   = [180, 75, 56, 9, 88, 130]  # 6번은 아래에서 덮어씀

# 작업 높이(미터)
Z_PICK              = 0.105
# ======================

def open_camera_safely():
    candidates = ['/dev/video0', '/dev/video1', 0, 1, 2, 3] if os.name == 'posix' else [0, 1, 2, 3]
    for src in candidates:
        cap = cv2.VideoCapture(src)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        time.sleep(0.2)
        if cap.isOpened():
            ok, frame = cap.read()
            if ok and frame is not None:
                print(f"[INFO] 카메라 오픈 성공: {src}, shape={frame.shape}")
                return cap
            cap.release()
    raise RuntimeError("카메라 오픈 실패")

def load_homography(p):
    data = np.load(p)
    if "H" not in data:
        raise KeyError("NPZ에 'H' 키가 없습니다.")
    H = data["H"].astype(np.float64)
    print("[INFO] 호모그래피 H 로드 완료:\n", H)
    return H

def uv_to_xy(H, u, v):
    uv1 = np.array([float(u), float(v), 1.0], dtype=np.float64)
    xy1 = H @ uv1
    if abs(xy1[2]) < 1e-12:
        raise ZeroDivisionError("호모그래피 정규화 실패")
    return float(xy1[0]/xy1[2]), float(xy1[1]/xy1[2])

def detect_aruco_center(gray, aruco_dict, aruco_params, target_id=None):
    corners, ids, _ = cv2.aruco.detectMarkers(gray, aruco_dict, parameters=aruco_params)
    if ids is None or len(ids) == 0:
        return None, None
    ids = ids.flatten().tolist()
    idxs = range(len(ids)) if target_id is None else [i for i, mid in enumerate(ids) if mid == target_id]
    if not idxs:
        return None, None
    i = idxs[0]
    pts = corners[i][0]
    cx, cy = int(np.mean(pts[:, 0])), int(np.mean(pts[:, 1]))
    return (cx, cy), int(ids[i])

def main():
    os.environ["QT_QPA_PLATFORM"] = "offscreen"

    # H 로드
    try:
        H = load_homography(NPZ_PATH)
    except Exception as e:
        print(f"[ERROR] 호모그래피 로드 실패: {e}")
        return

    # 로봇 초기화 및 홈(OPEN) 이동
    dofbot = DOFBOT()
    kinemetics = Kinemetics()
    dofbot.control_arm(HOME_JOINTS_OPEN, MOVE_MS)
    print("[INFO] 홈(OPEN=50) 자세 완료")

    # 카메라 오픈
    try:
        cap = open_camera_safely()
    except Exception as e:
        print(f"[ERROR] 카메라 오픈 실패: {e}")
        return

    # 아루코 설정
    if not hasattr(cv2, "aruco"):
        print("[ERROR] cv2.aruco 모듈 없음. `pip install opencv-contrib-python-headless` 필요")
        cap.release()
        return
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_250)
    try:
        aruco_params = cv2.aruco.DetectorParameters()
    except Exception:
        aruco_params = cv2.aruco.DetectorParameters_create()

    print("[INFO] 시퀀스: home open -> pick open -> pick close -> home close -> place close -> place open -> home open")

    try:
        # --- 아루코 첫 검출까지 대기 ---
        while True:
            ok, frame = cap.read()
            if not ok or frame is None:
                print("[WARN] 프레임 수신 실패"); time.sleep(0.05); continue
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            center, mid = detect_aruco_center(gray, aruco_dict, aruco_params, TARGET_ID)
            if center is None:
                time.sleep(0.01); continue

            u, v = center
            print(f"[INFO] Marker ID {mid} 중앙 좌표: ({u}, {v})")

            # (X,Y) 변환
            try:
                X, Y = uv_to_xy(H, u, v)
            except Exception as e:
                print(f"[ERROR] H 변환 실패: {e}")
                continue
            print(f"[INFO] 변환 EE 좌표 (X,Y): ({X:.4f}, {Y:.4f}) [m]")

            # --- pick open(=50) 상태로 픽 지점 이동 ---
            try:
                xyz = [X, Y, Z_PICK]
                q = kinemetics.inverse_kinemetics(xyz)
                if len(q) < 6:
                    raise ValueError("inverse_kinemetics 결과가 6축 미만")
                q_go = list(q)
                q_go[5] = OPEN_ANGLE   # 이동 중/도달 시 오픈 유지(통일: 50)
                print(f"[MOVE] GO @ {xyz} -> {q_go}  (J6=OPEN=50)")
                dofbot.control_arm(q_go, MOVE_MS)
            except Exception as e:
                print(f"[ERROR] IK/이동 중 예외: {e}")
                break

            # --- pick close(=130) 집기 ---
            try:
                q_close = list(q_go)
                q_close[5] = CLOSE_ANGLE
                print(f"[GRIP] CLOSE J6={CLOSE_ANGLE} -> {q_close}")
                dofbot.control_arm(q_close, 1300)
                time.sleep(0.3)
            except Exception as e:
                print(f"[ERROR] 그리퍼 CLOSE 중 예외: {e}")

            # --- home close(=130) 복귀 ---
            try:
                print(f"[MOVE] 홈 복귀(닫힘) -> {HOME_JOINTS_CLOSED}")
                dofbot.control_arm(HOME_JOINTS_CLOSED, MOVE_MS)
            except Exception as e:
                print(f"[ERROR] 홈 복귀 중 예외: {e}")
                break

            # --- place close(=130) 자세로 이동 ---
            try:
                place_close = list(PLACE_JOINTS_BASE)
                place_close[5] = CLOSE_ANGLE
                print(f"[MOVE] PLACE(닫힘) -> {place_close}")
                dofbot.control_arm(place_close, MOVE_MS)
            except Exception as e:
                print(f"[ERROR] PLACE 이동 중 예외: {e}")
                break

            # --- place open(=50) 내려놓기 ---
            try:
                place_open = list(place_close)
                place_open[5] = OPEN_ANGLE
                print(f"[PLACE] RELEASE J6={OPEN_ANGLE} -> {place_open}")
                dofbot.control_arm(place_open, 1300)
                time.sleep(0.2)
            except Exception as e:
                print(f"[ERROR] PLACE 릴리즈 중 예외: {e}")

            # --- home open(=50) 복귀 ---
            try:
                print(f"[MOVE] 홈(OPEN) 복귀 -> {HOME_JOINTS_OPEN}")
                dofbot.control_arm(HOME_JOINTS_OPEN, MOVE_MS)
            except Exception as e:
                print(f"[ERROR] 홈(OPEN) 복귀 중 예외: {e}")

            print("[INFO] 전체 시퀀스 완료. 종료합니다.")
            break

    except KeyboardInterrupt:
        print("\n[INFO] 사용자 종료")
    finally:
        cap.release()

if __name__ == "__main__":
    main()
