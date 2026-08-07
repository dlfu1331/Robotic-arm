"""Tsai-Lenz 手眼标定 (AX = XB), 替代 OpenCV 5.0 缺失的 calibrateHandEye。

Eye-in-Hand 推导 (板固定, 基座固定 => 板在基座系恒定):
  T_g2b_i · X · T_t2c_i = T_g2b_j · X · T_t2c_j
  => A·X = X·B,  A = inv(Hg_j)·Hg_i,  B = Hc_j·inv(Hc_i),  X = T_cam2gripper
先解旋转(修正 Rodrigues + 最小二乘), 再解平移(最小二乘)。
"""
import numpy as np
import cv2


def _H(R, t):
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = np.asarray(t).ravel()
    return M


def _skew(v):
    x, y, z = v
    return np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])


def _rodv(R):
    """旋转矩阵 -> 旋转向量 (angle*axis)。"""
    r, _ = cv2.Rodrigues(R)
    return r.ravel()


def calibrate_hand_eye_tsai(Rg2b, tg2b, Rt2c, tt2c):
    """输入各帧列表, 返回 (R_cam2gripper, t_cam2gripper)。"""
    Hg = [_H(R, t) for R, t in zip(Rg2b, tg2b)]
    Hc = [_H(R, t) for R, t in zip(Rt2c, tt2c)]
    n = len(Hg)
    A_rot, b_rot, A_list, B_list = [], [], [], []
    for i in range(n):
        for j in range(i + 1, n):
            A = np.linalg.inv(Hg[j]) @ Hg[i]     # gripper 相对运动
            B = Hc[j] @ np.linalg.inv(Hc[i])     # camera  相对运动
            A_list.append(A); B_list.append(B)
            pa = _rodv(A[:3, :3]); pb = _rodv(B[:3, :3])
            # 修正 Rodrigues 向量 (Tsai): P = 2 sin(theta/2) * axis
            Pa = 2 * np.sin(np.linalg.norm(pa) / 2) * (pa / (np.linalg.norm(pa) + 1e-12))
            Pb = 2 * np.sin(np.linalg.norm(pb) / 2) * (pb / (np.linalg.norm(pb) + 1e-12))
            A_rot.append(_skew(Pa + Pb))
            b_rot.append(Pb - Pa)
    A_rot = np.vstack(A_rot); b_rot = np.hstack(b_rot)
    Pce = np.linalg.lstsq(A_rot, b_rot, rcond=None)[0]      # 修正向量
    Pce_scaled = 2 * Pce / np.sqrt(1 + np.dot(Pce, Pce))
    ncp = np.dot(Pce_scaled, Pce_scaled)
    R_x = ((1 - ncp / 2) * np.eye(3)
           + 0.5 * (np.outer(Pce_scaled, Pce_scaled)
                    + np.sqrt(max(4 - ncp, 0)) * _skew(Pce_scaled)))
    # 平移: (Ra - I) t_x = R_x t_B - t_A
    A_t, b_t = [], []
    for A, B in zip(A_list, B_list):
        A_t.append(A[:3, :3] - np.eye(3))
        b_t.append(R_x @ B[:3, 3] - A[:3, 3])
    t_x = np.linalg.lstsq(np.vstack(A_t), np.hstack(b_t), rcond=None)[0]
    return R_x, t_x.reshape(3, 1)
