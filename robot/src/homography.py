#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
좌표↔좌표 호모그라피 빌드 스크립트 (URDF/FK 불필요)
- 입력: (u,v) 픽셀 좌표와 그때의 말단장치 좌표 (x,y,z)
- 출력:
  * aruco_homography.npz
      - H (maps [u,v,1]^T -> [x,y,1]^T)
      - H_inv (inverse homography, if invertible)
      - pixel_pts (Nx2), world_xy (Nx2), world_z (N,)
      - z_mean, z_std
      - reprojected_pts (Nx2), rmse (meters)
  * aruco_homography_report.txt
"""

import os
import sys
import numpy as np
import cv2

# ====== 사용자 데이터: 최근 로그에서 복사 ======
SAMPLES = [
    {"uv": (583, 199), "xyz": (-0.0400, -0.0990, 0.1154)},
    {"uv": (573,  65), "xyz": (-0.0405, -0.1246, 0.1134)},
    {"uv": (394,  61), "xyz": (-0.0023, -0.1298, 0.1101)},
    {"uv": (333, 174), "xyz": (-0.0018, -0.1039, 0.1098)},
    {"uv": (129, 244), "xyz": ( 0.0404, -0.1052, 0.1145)},
    {"uv": (152,  70), "xyz": ( 0.0417, -0.1282, 0.1087)},
    {"uv": (428,  77), "xyz": (-0.0169, -0.1200, 0.1077)},
    {"uv": (331, 183), "xyz": ( 0.0078, -0.1109, 0.1140)},
]
# =================================================

def main():
    # 헤드리스 안전장치(창 사용 안 함)
    os.environ["QT_QPA_PLATFORM"] = "offscreen"

    if len(SAMPLES) < 4:
        print("[ERROR] 호모그라피는 최소 4쌍이 필요합니다.")
        sys.exit(1)

    # 배열로 변환
    pixel_pts = np.array([s["uv"][:2] for s in SAMPLES], dtype=np.float64)     # (N,2)
    world_xy  = np.array([(s["xyz"][0], s["xyz"][1]) for s in SAMPLES], dtype=np.float64)  # (N,2)
    world_z   = np.array([s["xyz"][2] for s in SAMPLES], dtype=np.float64)     # (N,)

    # 호모그라피 계산 (u,v) -> (x,y)
    H, mask = cv2.findHomography(pixel_pts, world_xy, method=cv2.RANSAC)
    if H is None:
        print("[ERROR] 호모그라피 계산 실패: 대응점 품질/분포를 확인하세요.")
        sys.exit(1)

    # 재투영 및 RMSE
    ones = np.ones((pixel_pts.shape[0], 1), dtype=np.float64)
    uv_h = np.hstack([pixel_pts, ones])            # (N,3)
    proj = (H @ uv_h.T).T                          # (N,3)
    proj = proj[:, :2] / proj[:, 2:3]              # 정규화 -> (N,2)
    errors = np.linalg.norm(proj - world_xy, axis=1)
    rmse = float(np.sqrt(np.mean(errors**2)))

    # 평균 Z (픽업 높이 설정 참고용)
    z_mean = float(world_z.mean())
    z_std  = float(world_z.std())

    # 역호모그라피(옵션)
    H_inv = None
    try:
        H_inv = np.linalg.inv(H)
    except np.linalg.LinAlgError:
        pass

    # 저장
    np.savez(
        "aruco_homography.npz",
        H=H, H_inv=H_inv if H_inv is not None else np.array([]),
        pixel_pts=pixel_pts, world_xy=world_xy,
        world_z=world_z, z_mean=z_mean, z_std=z_std,
        reprojected_pts=proj, rmse=rmse
    )

    # 리포트
    lines = []
    lines.append("# ArUco Homography Calibration Report (coord->coord)\n")
    lines.append(f"- num_points: {len(SAMPLES)}")
    lines.append(f"- RMSE (meters): {rmse:.6f}")
    lines.append(f"- Z mean/std (meters): {z_mean:.6f} / {z_std:.6f}")
    lines.append(f"- H (maps [u,v,1]^T -> [x,y,1]^T):\n{H}\n")
    if H_inv is not None:
        lines.append(f"- H_inv:\n{H_inv}\n")
    lines.append("- Samples & reprojection errors:\n")
    for i, (uv, XY, XYp, err) in enumerate(zip(pixel_pts, world_xy, proj, errors), 1):
        lines.append(f"  {i:02d}. uv=({uv[0]:.1f},{uv[1]:.1f}) -> XY=({XY[0]:.6f},{XY[1]:.6f}) | "
                     f"reproj=({XYp[0]:.6f},{XYp[1]:.6f}) | err={err:.6f}")

    with open("aruco_homography_report.txt", "w", encoding="utf-8") as f:
        f.write("\n".join(lines))

    print("\n[RESULT]")
    print("- H 저장: aruco_homography.npz  (키: H, H_inv, pixel_pts, world_xy, world_z, z_mean, z_std, reprojected_pts, rmse)")
    print("- 리포트: aruco_homography_report.txt")
    print(f"- 재투영 RMSE: {rmse:.6f} m")
    print(f"- Z 평균/표준편차: {z_mean:.6f} / {z_std:.6f} m  (픽업 높이 설정 참고)")

if __name__ == "__main__":
    main()
