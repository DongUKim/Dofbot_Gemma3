#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from flask import Flask, request, jsonify
import threading
import time
import requests

from FUNC_dofbot import DOFBOT, Kinemetics

# -------- 설정: 주행로봇 수신 주소(주행로봇 Flask) --------
PINKY_URL = "http://192.168.4.1:5002"   # ← 주행로봇 IP로 변경

# -------- 로봇팔 초기화 --------
dofbot = DOFBOT()
kinemetics = Kinemetics()

WAY_POINTS = [
    [171, 52, 37, 20, 89, 105],
    [170, 49, 40, 20, 89, 126],
    [104, 83, 46, 17, 89, 126],
    [36,  44, 70, 17, 89, 126],
    [6,   48, 49,  5, 89, 126],
    [6,   48, 49,  5, 89, 105],
]
MOVE_MS = 3000

app = Flask(__name__)

def run_waypoints_and_notify():
    # 웨이포인트 수행(동기)
    for i, p in enumerate(WAY_POINTS, 1):
        print(f"[ARM] {i}/{len(WAY_POINTS)} move")
        dofbot.control_arm(p, MOVE_MS)
        coord = kinemetics.forward_kinemetics()
        print("[ARM] EE:", coord)
    # 끝나면 주행 재개 알림
    try:
        r = requests.post(f"{PINKY_URL}/drive/start", json={"ok": True}, timeout=3)
        print("[ARM] notify pinky:", r.status_code)
    except Exception as e:
        print("[ARM] notify error:", e)

@app.route("/health")
def health():
    return jsonify({"ok": True})

@app.route("/arm/signal", methods=["POST"])
def arm_signal():
    # 기대: {"event":"aruco_detected"} 만 보내도 작동
    data = request.get_json(silent=True) or {}
    print("[ARM] recv:", data)
    # 간단히: 새 스레드로 실행(요청은 바로 202 응답)
    threading.Thread(target=run_waypoints_and_notify, daemon=True).start()
    return jsonify({"queued": True}), 202

if __name__ == "__main__":
    # 로봇팔 PC/보드에서 실행(5001 포트 방화벽 허용)
    app.run(host="0.0.0.0", port=5001)
