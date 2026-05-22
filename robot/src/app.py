#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
DOFBOT ARM Flask 서버 + Pick&Place
- /               : 미리보기 페이지
- /video_feed     : MJPEG 스트림
- /snapshot       : 한 장 캡처
- /command        : PC가 보낸 centers(픽셀) 수신 → H로 (X,Y) 변환 → IK → pick & place → 로버 /start
- /health         : 상태 체크
"""

import cv2
import time
import io
import os
import signal
import sys
import threading
import requests
import numpy as np
from flask import Flask, request, Response, jsonify, send_file

# ===== 로봇팔 제어 =====
from FUNC_dofbot import DOFBOT, Kinemetics

# ===== 경로/네트워크 설정 =====
PORT = 5001                           # 이 ARM 서버 포트
CAM_PATH = "/dev/video0"              # ARM에 달린 카메라
ROVER_IP, ROVER_PORT = "192.168.4.1", 7000
ROVER_START_URL = f"http://{ROVER_IP}:{ROVER_PORT}/start"

# ===== 초기 자세 & 동작 파라미터 =====
TARGET_JOINTS_BOOT   = [0, 90, 45, -45, 90, 125]   # 부팅 후 1회 이동
INIT_MS              = 3000

# /command 수신 시 고정 이동(필요시 유지)
TARGET_JOINTS_ON_CMD = [90, 90, 45, -45, 90, 125]
MOVE_MS_ON_CMD       = 2000

# ===== Pick & Place 파라미터 =====
NPZ_PATH   = "/home/deeptree/dev_ws/dofbot_ws/src/aruco_homography.npz"  # 호모그래피 H
OPEN_ANGLE = 50
CLOSE_ANGLE = 130
MOVE_MS    = 3000
GRIP_MS    = 1300

HOME_JOINTS_OPEN   = [90, 90, 45, -45, 90, OPEN_ANGLE]
HOME_JOINTS_CLOSED = [90, 90, 45, -45, 90, CLOSE_ANGLE]
PLACE_JOINTS_BASE  = [180, 75, 56, 9, 88, CLOSE_ANGLE]  # 6번(J6)은 아래서 덮어씀

Z_PICK = 0.105   # 작업 높이 (m)

# ===== 카메라 설정 =====
FRAME_W, FRAME_H = 640, 480
FPS_TARGET = 30
JPG_QUALITY = 85
ROTATE_180 = False
DRAW_FPS = True

# ===== Flask =====
app = Flask(__name__)

# ===== 전역 상태 =====
cap = None
cap_lock = threading.Lock()
dofbot: DOFBOT | None = None
kin: Kinemetics | None = None
H: np.ndarray | None = None

last_dets = []
last_move_ok = None
last_error = None
last_cmd_ts = None
last_pick_result = None   # pick&place 수행 결과 문자열
busy_event = threading.Event()  # pick&place 동작 중 플래그

# -----------------------------------------------------------------------------
# 유틸: 카메라
# -----------------------------------------------------------------------------
def open_camera():
    global cap
    with cap_lock:
        if cap is not None:
            return
        c = cv2.VideoCapture(CAM_PATH)
        if not c.isOpened():
            raise RuntimeError(f"카메라를 열 수 없습니다: {CAM_PATH}")
        try:
            c.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            c.set(cv2.CAP_PROP_FPS, FPS_TARGET)
            c.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        except Exception:
            pass
        if FRAME_W: c.set(cv2.CAP_PROP_FRAME_WIDTH,  FRAME_W)
        if FRAME_H: c.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_H)
        cap = c

def read_frame():
    global cap
    with cap_lock:
        if cap is None:
            return False, None
        ok, frame = cap.read()
    return ok, frame

def mjpeg_generator():
    prev_t = time.time()
    fps = 0.0
    while True:
        ok, frame = read_frame()
        if not ok or frame is None:
            time.sleep(0.01); continue
        if ROTATE_180:
            frame = cv2.rotate(frame, cv2.ROTATE_180)
        if DRAW_FPS:
            now = time.time()
            dt = now - prev_t; prev_t = now
            if dt > 0:
                inst = 1.0/dt
                fps = 0.9*fps + 0.1*inst if fps > 0 else inst
            cv2.putText(frame, f"FPS: {fps:.1f}", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255,255,255), 2)
        ok, buf = cv2.imencode('.jpg', frame, [int(cv2.IMWRITE_JPEG_QUALITY), JPG_QUALITY])
        if not ok: continue
        jpg = buf.tobytes()
        yield (b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + jpg + b'\r\n')

# -----------------------------------------------------------------------------
# 유틸: 로봇
# -----------------------------------------------------------------------------
def move_arm_safe(joints, ms):
    global dofbot, last_move_ok, last_error
    try:
        if dofbot is None:
            raise RuntimeError("DOFBOT is None")
        dofbot.control_arm(joints, ms)
        last_move_ok = True
        return True
    except Exception as e:
        last_move_ok = False
        last_error = f"[MOVE][ERR] {e}"
        print(last_error)
        return False

def notify_rover_start(max_retries=5, connect_to=2, read_to=4):
    for i in range(max_retries):
        try:
            r = requests.post(ROVER_START_URL,
                              json={"from": "arm", "ok": True, "ts": time.time()},
                              timeout=(connect_to, read_to))
            print(f"[/start] resp[{i+1}/{max_retries}]:", r.status_code, r.text[:120])
            return True
        except Exception as e:
            print(f"[/start][ERR][{i+1}/{max_retries}]", e)
            time.sleep(0.5)
    return False

# -----------------------------------------------------------------------------
# 유틸: 호모그래피 & 좌표 변환
# -----------------------------------------------------------------------------
def load_homography(path) -> np.ndarray:
    data = np.load(path)
    if "H" not in data:
        raise KeyError("NPZ에 'H' 키가 없습니다.")
    H_ = data["H"].astype(np.float64)
    print("[INIT] Homography H:\n", H_)
    return H_

def uv_to_xy(Hm: np.ndarray, u: float, v: float):
    uv1 = np.array([float(u), float(v), 1.0], dtype=np.float64)
    xy1 = Hm @ uv1
    if abs(xy1[2]) < 1e-12:
        raise ZeroDivisionError("호모그래피 정규화 실패")
    return float(xy1[0]/xy1[2]), float(xy1[1]/xy1[2])

def select_target_center(centers, frame_shape=None):
    # 간단히 첫 번째만 사용. 필요 시 프레임 중앙과 가장 가까운 점 선택 로직으로 바꿔도 OK.
    return centers[0] if centers else None

# -----------------------------------------------------------------------------
# Pick & Place 시퀀스
# -----------------------------------------------------------------------------
def run_pick_and_place_from_center(center_px: list[int|float]):
    """center_px = [u, v] (픽셀). H/IK 사용해 pick&place 실행."""
    global last_pick_result

    if center_px is None:
        last_pick_result = "no-center"
        return False

    if H is None or kin is None:
        last_pick_result = "no-H-or-kinemetics"
        return False

    u, v = center_px
    print(f"[P&P] center(px)=({u},{v})")

    # (1) 픽셀 → 평면 (X,Y)[m]
    try:
        X, Y = uv_to_xy(H, u, v)
        print(f"[P&P] XY(m)=({X:.4f},{Y:.4f}), Z={Z_PICK:.4f}")
    except Exception as e:
        print("[P&P][ERR] H-transform:", e)
        last_pick_result = f"H-transform-error: {e}"
        return False

    # (2) IK 계산
    try:
        xyz = [X, Y, Z_PICK]
        q = kin.inverse_kinemetics(xyz)   # returns list of 6
        if len(q) < 6:
            raise ValueError("IK returned < 6 joints")
    except Exception as e:
        print("[P&P][ERR] IK:", e)
        last_pick_result = f"IK-error: {e}"
        return False

    # (3) pick open 상태로 접근
    q_go = list(q); q_go[5] = OPEN_ANGLE
    print(f"[P&P] MOVE to pick(open={OPEN_ANGLE}) ->", q_go)
    if not move_arm_safe(q_go, MOVE_MS):
        last_pick_result = "move-to-pick-open-failed"
        return False

    # (4) 집기(close)
    q_close = list(q_go); q_close[5] = CLOSE_ANGLE
    print(f"[P&P] GRIP close={CLOSE_ANGLE} ->", q_close)
    move_arm_safe(q_close, GRIP_MS)
    time.sleep(0.3)

    # (5) home close 복귀
    print("[P&P] HOME (closed) ->", HOME_JOINTS_CLOSED)
    if not move_arm_safe(HOME_JOINTS_CLOSED, MOVE_MS):
        last_pick_result = "home-closed-failed"
        return False

    # (6) place close 이동
    place_close = list(PLACE_JOINTS_BASE); place_close[5] = CLOSE_ANGLE
    print("[P&P] PLACE (closed) ->", place_close)
    if not move_arm_safe(place_close, MOVE_MS):
        last_pick_result = "place-closed-failed"
        return False

    # (7) place open (놓기)
    place_open = list(place_close); place_open[5] = OPEN_ANGLE
    print(f"[P&P] RELEASE open={OPEN_ANGLE} ->", place_open)
    move_arm_safe(place_open, GRIP_MS)
    time.sleep(0.2)

    # (8) home open 복귀
    print("[P&P] HOME (open) ->", HOME_JOINTS_OPEN)
    move_arm_safe(HOME_JOINTS_OPEN, MOVE_MS)

    last_pick_result = "OK"
    return True

def _do_command_work(dets):
    """백그라운드에서 /command 작업 수행:
       1) (옵션) 지정자세 이동
       2) centers 중 하나 선택해 pick&place
       3) 완료 후 로버 /start
    """
    busy_event.set()
    try:
        # 1) 요청한 고정자세로 이동 (원하면 유지/삭제)
        move_arm_safe(TARGET_JOINTS_ON_CMD, MOVE_MS_ON_CMD)

        # 2) centers -> pick&place
        center = select_target_center(dets)
        ok = run_pick_and_place_from_center(center)

        # 3) 완료 후 로버 /start
        notify_rover_start()
    finally:
        busy_event.clear()

# -----------------------------------------------------------------------------
# 라우트
# -----------------------------------------------------------------------------
@app.route("/")
def index():
    html = f"""<!doctype html>
<html><body style="background:#111;color:#eee;font-family:system-ui,Segoe UI,Arial">
  <h3>DOFBOT Camera @ {CAM_PATH}</h3>
  <div><img src="/video_feed" style="max-width:100%;border:1px solid #333"/></div>
  <p>/health: 상태, /snapshot: 1장 캡처</p>
</body></html>"""
    return Response(html, mimetype="text/html")

@app.route("/video_feed")
def video_feed():
    return Response(mjpeg_generator(),
                    mimetype="multipart/x-mixed-replace; boundary=frame")

@app.route("/snapshot")
def snapshot():
    ok, frame = read_frame()
    if not ok or frame is None:
        return jsonify({"ok": False, "error": "no frame"}), 503
    if ROTATE_180:
        frame = cv2.rotate(frame, cv2.ROTATE_180)
    ok, buf = cv2.imencode('.jpg', frame, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
    if not ok:
        return jsonify({"ok": False, "error": "encode failed"}), 500
    return send_file(io.BytesIO(buf.tobytes()), mimetype="image/jpeg")

@app.route("/command", methods=["POST"])
def command():
    """PC가 보낸 centers 수신 → 백그라운드로 pick&place 실행 → 즉시 ACK"""
    global last_dets, last_cmd_ts
    try:
        data = request.get_json(force=True, silent=False)
        dets = data.get("detect", [])
        last_dets = dets
        last_cmd_ts = time.time()
        print("[CMD] detections:", dets)

        if busy_event.is_set():
            return jsonify({"ok": False, "busy": True, "msg": "arm is busy"}), 429

        threading.Thread(target=_do_command_work, args=(dets,), daemon=True).start()
        return jsonify({"ok": True, "queued": True, "len": len(dets)}), 202

    except Exception as e:
        msg = f"[CMD][ERR] {e}"
        print(msg)
        return jsonify({"ok": False, "error": str(e)}), 400

@app.route("/health")
def health():
    return jsonify({
        "status": "ok",
        "camera": CAM_PATH,
        "last_dets": last_dets,
        "last_move_ok": last_move_ok,
        "last_error": last_error,
        "last_cmd_ts": last_cmd_ts,
        "last_pick_result": last_pick_result,
        "busy": busy_event.is_set()
    })

# -----------------------------------------------------------------------------
# 종료 처리 & 메인
# -----------------------------------------------------------------------------
def cleanup(*_):
    global cap
    with cap_lock:
        if cap is not None:
            cap.release()
            cap = None
    sys.exit(0)

if __name__ == "__main__":
    # 1) 로봇팔 초기화 + 초기자세
    try:
        print(f"[INIT] DOFBOT 초기화 및 초기각 이동: {TARGET_JOINTS_BOOT} ({INIT_MS} ms)")
        dofbot = DOFBOT()
        kin = Kinemetics()
        move_arm_safe(HOME_JOINTS_OPEN, INIT_MS)  # 홈 오픈으로 시작
        time.sleep(0.5)
    except Exception as e:
        print("[INIT][WARN] DOFBOT 초기 이동/초기화 실패:", e)

    # 2) Homography 로드
    try:
        H = load_homography(NPZ_PATH)
    except Exception as e:
        print("[INIT][WARN] H 로드 실패:", e)
        H = None  # H 없으면 픽스 포즈만 가능

    # 3) 카메라 오픈
    open_camera()

    # 4) 시그널
    signal.signal(signal.SIGINT,  cleanup)
    signal.signal(signal.SIGTERM, cleanup)

    # 5) 서버
    app.run(host="0.0.0.0", port=PORT, debug=False, threaded=True)
