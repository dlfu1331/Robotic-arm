#!/usr/bin/env python3
"""相机内参标定: 用采集到的棋盘角点跑 calibrateCamera。

同时用 MuJoCo 的 fovy 解析算出理论 K 做对拍验证:
  fy = fx = (H/2) / tan(fovy/2),  cx=W/2, cy=H/2  (无畸变)
标定得到的 K 应与之接近, 重投影误差应 < 0.3 px。
结果存 intrinsics/<cam>.npz。
"""
import os, glob
import numpy as np
import cv2
import calib_config as C


def objp_grid():
    """棋盘内角点在板坐标系的 3D 坐标 (Z=0 平面)。"""
    p = np.zeros((C.PATTERN[0] * C.PATTERN[1], 3), np.float32)
    p[:, :2] = np.mgrid[0:C.PATTERN[0], 0:C.PATTERN[1]].T.reshape(-1, 2)
    return p * C.SQUARE_M


def analytic_K():
    f = (C.H / 2.0) / np.tan(np.deg2rad(C.FOVY_DEG) / 2.0)
    return np.array([[f, 0, C.W / 2.0], [0, f, C.H / 2.0], [0, 0, 1.0]])


def main():
    os.makedirs(os.path.join(C.DATA, "intrinsics"), exist_ok=True)
    objp = objp_grid()
    for cam in C.CAMERAS:
        files = sorted(glob.glob(os.path.join(C.DATA, "poses", f"{cam}_*.npz")))
        objpoints, imgpoints = [], []
        for f in files:
            corners = np.load(f)["corners"]
            objpoints.append(objp)
            imgpoints.append(corners)
        # MuJoCo 是完美针孔 -> 固定畸变为零, 否则畸变项会吸收噪声并带偏焦距/主点
        flags = (cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_FIX_K1 |
                 cv2.CALIB_FIX_K2 | cv2.CALIB_FIX_K3)
        rms, K, dist, _, _ = cv2.calibrateCamera(
            objpoints, imgpoints, (C.W, C.H), None, None, flags=flags)
        Ka = analytic_K()
        print(f"\n=== {cam} ({len(files)} views) ===")
        print(f"RMS 重投影误差: {rms:.4f} px")
        print(f"标定 fx,fy = {K[0,0]:.2f}, {K[1,1]:.2f}   "
              f"解析 f = {Ka[0,0]:.2f}")
        print(f"标定 cx,cy = {K[0,2]:.2f}, {K[1,2]:.2f}   "
              f"解析 = {Ka[0,2]:.1f}, {Ka[1,2]:.1f}")
        print(f"畸变系数 = {dist.ravel()}")
        np.savez(os.path.join(C.DATA, "intrinsics", f"{cam}.npz"), K=K, dist=dist)


if __name__ == "__main__":
    main()
