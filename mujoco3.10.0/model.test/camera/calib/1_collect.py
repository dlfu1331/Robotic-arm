#!/usr/bin/env python3
"""采集手眼标定数据 (Eye-in-Hand): 板固定, 动机械臂到多姿态。

每个成功检测到棋盘的姿态存一条样本:
  images/<cam>_<i>.png          渲染图
  poses/<cam>_<i>.npz           R_gripper2base, t_gripper2base (FK 真值)
只有 findChessboardCorners 成功的帧才记, 保证后续 solvePnP 有输入。
"""
import os
os.environ.setdefault("MUJOCO_GL", "egl")
import numpy as np
import cv2
import mujoco
import calib_config as C

N_TRY = 140         # 每相机尝试姿态数
JITTER = 0.22       # 均匀扰动幅度(rad), 围绕 ready 姿态


def body_pose(m, d, name):
    """返回 body 在世界系的 (R 3x3, t 3,)."""
    bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, name)
    R = d.xmat[bid].reshape(3, 3).copy()
    t = d.xpos[bid].copy()
    return R, t


def gripper_in_base(m, d, cam):
    """T_gripper2base = inv(T_base2world) @ T_gripper2world."""
    Rg, tg = body_pose(m, d, C.GRIPPER_BODY[cam])
    Rb, tb = body_pose(m, d, C.BASE_BODY[cam])
    R = Rb.T @ Rg
    t = Rb.T @ (tg - tb)
    return R, t


def arm_actuator_ids(m, cam):
    """该臂 6 个关节执行器的 id 列表。"""
    ids = []
    for j in range(1, 7):
        aid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR,
                                f"act_{C.ARM[cam]}/joint_{j}")
        ids.append(aid)
    return ids


def settle(m, d, steps=300):
    """让位控收敛到 ctrl 目标。"""
    for _ in range(steps):
        mujoco.mj_step(m, d)


def main():
    import shutil
    for sub in ("images", "poses", "debug"):   # 清旧数据; debug=画了角点的可视化图
        p = os.path.join(C.DATA, sub)
        if os.path.isdir(p):
            shutil.rmtree(p)
        os.makedirs(p)
    m = mujoco.MjModel.from_xml_path(C.XML)
    d = mujoco.MjData(m)
    rng = np.random.default_rng(0)
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3)

    with mujoco.Renderer(m, C.H, C.W) as r:
        for cam in C.CAMERAS:
            aids = arm_actuator_ids(m, cam)
            mujoco.mj_resetDataKeyframe(m, d, 0)
            mujoco.mj_forward(m, d)
            ready = d.ctrl[aids].copy()
            kept = 0
            for i in range(N_TRY):
                mujoco.mj_resetDataKeyframe(m, d, 0)
                d.ctrl[aids] = ready + rng.uniform(-JITTER, JITTER, size=6)
                settle(m, d)
                r.update_scene(d, camera=cam)
                img = r.render()
                gray = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY)
                ok, corners = cv2.findChessboardCorners(
                    gray, C.PATTERN,
                    cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE)
                if not ok:
                    continue
                corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), crit)
                Rg, tg = gripper_in_base(m, d, cam)
                bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
                cv2.imwrite(os.path.join(C.DATA, "images", f"{cam}_{kept:02d}.png"), bgr)
                np.savez(os.path.join(C.DATA, "poses", f"{cam}_{kept:02d}.npz"),
                         corners=corners, R_g2b=Rg, t_g2b=tg)
                # 可视化: 把检测到的角点画到图上, 存 debug/。彩色连线+编号圆点,
                # 第 0 个角点(原点)会被画成红色, 可看出棋盘定向是否一致。
                vis = bgr.copy()
                cv2.drawChessboardCorners(vis, C.PATTERN, corners, True)
                p0 = corners.reshape(-1, 2)[0].astype(int)
                cv2.circle(vis, (int(p0[0]), int(p0[1])), 8, (0, 0, 255), 2)
                cv2.imwrite(os.path.join(C.DATA, "debug", f"{cam}_{kept:02d}.png"), vis)
                kept += 1
            print(f"{cam}: kept {kept}/{N_TRY} valid poses")


if __name__ == "__main__":
    main()
