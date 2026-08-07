#!/usr/bin/env python3
"""手眼标定 (Eye-in-Hand): 求 T_cam2gripper, 并与 XML 真值对比。

流程:
  1. 每帧 solvePnP(objp, corners, K, dist) -> T_board2cam
  2. calibrateHandEye(gripper2base, board2cam) -> T_cam2gripper
  3. 从 MjModel 读相机安装真值(cam_pos/cam_quat 相对夹爪 body), 换算到
     OpenCV 相机约定后, 对比平移/旋转误差。

坐标系坑: MuJoCo 相机是 OpenGL 约定(看 -Z, Y 上), OpenCV solvePnP 用
+Z 前、Y 下。两者同原点, 差一个 R_cm_from_cv = diag(1,-1,-1)。
"""
import os, glob
import numpy as np
import cv2
import mujoco
import calib_config as C
from importlib import import_module

m2 = import_module("2_intrinsics")
from handeye_tsai import calibrate_hand_eye_tsai
CV_FROM_GL = np.diag([1.0, -1.0, -1.0])   # OpenCV相机 在 MuJoCo相机 下的姿态


def rot_err_deg(Ra, Rb):
    c = (np.trace(Ra.T @ Rb) - 1) / 2
    return np.degrees(np.arccos(np.clip(c, -1, 1)))


def truth_cam2gripper(m, cam):
    """从模型读相机相对夹爪 body 的真值, 换算到 OpenCV 相机约定。"""
    cid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, cam)
    t = m.cam_pos[cid].copy()                       # 原点相对夹爪, 与约定无关
    R_gl = np.zeros(9)
    mujoco.mju_quat2Mat(R_gl, m.cam_quat[cid])      # MuJoCo(GL)相机 在夹爪下
    R_gl = R_gl.reshape(3, 3)
    R_cv = R_gl @ CV_FROM_GL                         # -> OpenCV 相机在夹爪下
    return R_cv, t


def main():
    m = mujoco.MjModel.from_xml_path(C.XML)
    objp = m2.objp_grid()
    Ka = m2.analytic_K()
    for cam in C.CAMERAS:
        intr = np.load(os.path.join(C.DATA, "intrinsics", f"{cam}.npz"))
        R_true, t_true = truth_cam2gripper(m, cam)
        files = sorted(glob.glob(os.path.join(C.DATA, "poses", f"{cam}_*.npz")))
        z_all = [np.load(f) for f in files]
        print(f"\n=== {cam} ({len(z_all)} views) ===")
        # 分别用 (a)标定K 和 (b)解析真值K 跑, 看内参误差对手眼平移的影响
        for tag, K, dist in (("标定K ", intr["K"], intr["dist"]),
                             ("解析K ", Ka, np.zeros(5))):
            Rg, tg, Rc, tc = [], [], [], []
            for z in z_all:
                ok, rvec, tvec = cv2.solvePnP(objp, z["corners"], K, dist)
                R, _ = cv2.Rodrigues(rvec)
                Rc.append(R); tc.append(tvec)
                Rg.append(z["R_g2b"]); tg.append(z["t_g2b"])
            R_c2g, t_c2g = calibrate_hand_eye_tsai(Rg, tg, Rc, tc)
            te = np.linalg.norm(t_c2g.ravel() - t_true) * 1000
            re = rot_err_deg(R_c2g, R_true)
            print(f"  [{tag}] t={np.round(t_c2g.ravel(),4)}  "
                  f"平移误差={te:5.1f}mm  旋转误差={re:.3f}deg")
        print(f"  真值 t_cam2gripper = {t_true}")


if __name__ == "__main__":
    main()
