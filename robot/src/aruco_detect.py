#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import sys
import time
import cv2
import numpy as np
from FUNC_dofbot import DOFBOT

def open_camera_safely():
    """리눅스/dev 경로와 인덱스를 순차 시도해 열기"""
    candidates = ['/dev/video0', '/dev/video1', 0, 1, 2, 3] if sys.platform.startswith('linux') else [0, 1, 2, 3]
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
    raise RuntimeError("카메라 오픈 실패: 장치/인덱스/권한/점유 상태를 확인하세요.")

def main():
    # GUI 호출 방지
    os.environ["QT_QPA_PLATFORM"] = "offscreen"

    # 1) 로봇팔 초기화
    dofbot = DOFBOT()
    target_joints = [90, 90, 45, -45, 90, 125]
    mili_sec = 5000
    dofbot.control_arm(target_joints, mili_sec)
    print("[INFO] 로봇팔 초기 자세 이동 완료")

    # 2) 카메라 오픈
    cap = open_camera_safely()

    # 3) 아루코 설정
    if not hasattr(cv2, "aruco"):
        print("[ERROR] cv2.aruco 모듈이 없습니다. `pip install opencv-contrib-python-headless` 필요")
        cap.release()
        return

    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_250)
    try:
        aruco_params = cv2.aruco.DetectorParameters()          # OpenCV 4.7+
    except Exception:
        aruco_params = cv2.aruco.DetectorParameters_create()   # 구버전 호환

    print("[INFO] 아루코 마커 탐색 중... (Ctrl+C 종료)")

    try:
        while True:
            ret, frame = cap.read()
            if not ret or frame is None:
                print("[WARN] 프레임 수신 실패")
                time.sleep(0.05)
                continue

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            corners, ids, _ = cv2.aruco.detectMarkers(gray, aruco_dict, parameters=aruco_params)

            if ids is not None and len(ids) > 0:
                for i, corner in enumerate(corners):
                    pts = corner[0]  # (4,2)
                    cx = int(np.mean(pts[:, 0]))
                    cy = int(np.mean(pts[:, 1]))
                    print(f"[INFO] Marker ID {int(ids[i][0])} 중앙 좌표: ({cx}, {cy})")

            # CPU 과점 방지
            time.sleep(0.01)

    except KeyboardInterrupt:
        print("\n[INFO] 사용자 종료")

    finally:
        cap.release()

if __name__ == "__main__":
    main()
