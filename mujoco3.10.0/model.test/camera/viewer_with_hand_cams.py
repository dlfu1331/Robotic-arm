#!/usr/bin/env python3
"""可交互 viewer 主窗口 + 两个手背相机的实时同步画面。

用 mujoco.viewer.launch_passive 开可交互主窗口，
在同一个 MjData 上跑物理仿真，并用离屏 Renderer 渲染两只手背相机，

操作:
  viewer 主窗口: 鼠标交互照旧; 手相机画面在 cv2 窗口 "hand cameras"。
  cv2 窗口按键: 空格=暂停/继续  W=摆臂演示  R=复位ready  ESC/q=退出(并关 viewer)

用法:
  python3 viewer_with_hand_cams.py
"""
import os
import time

import numpy as np
import mujoco
import mujoco.viewer
import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
XML = os.path.join(HERE, "camera_scene.xml")
HAND_CAMS = ("cam_hand_l", "cam_hand_r")
CAM_W, CAM_H = 480, 480
WIN = "hand cameras (synced)"

PATTERN = (8, 6)        # 内角点数, 与 calib/calib_config.py 的 9x7 格棋盘一致
_SUBPIX = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3)


def draw_detection(bgr):
    """在图上实时画棋盘角点彩色连线, 返回是否检测到。就是采集时那套检测。"""
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    ok, corners = cv2.findChessboardCorners(
        gray, PATTERN,
        cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE)
    if ok:
        corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), _SUBPIX)
        cv2.drawChessboardCorners(bgr, PATTERN, corners, True)
        p0 = corners.reshape(-1, 2)[0].astype(int)      # 原点画红圈
        cv2.circle(bgr, (int(p0[0]), int(p0[1])), 8, (0, 0, 255), 2)
    return ok


def main():
    m = mujoco.MjModel.from_xml_path(XML)
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)   # ready 姿态
    mujoco.mj_forward(m, d)

    # 离屏 renderer 渲染手相机(与 viewer 各自持有 GL 上下文)
    cam_r = mujoco.Renderer(m, CAM_H, CAM_W)

    # 找到 arm joint_2 执行器，用于 W 键摆臂演示
    wave_acts = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"act_{s}/joint_2")
                 for s in ("arm_l", "arm_r")]
    wave_acts = [a for a in wave_acts if a >= 0]

    state = {"paused": False, "wave": False, "detect": True}

    cv2.namedWindow(WIN, cv2.WINDOW_AUTOSIZE)
    print("就绪: viewer窗口鼠标交互 | cv2窗口: 空格=暂停 W=摆臂 "
          "D=开关角点检测 R=复位 ESC/q=退出")

    with mujoco.viewer.launch_passive(m, d) as viewer:
        step_per_frame = max(1, int(1 / m.opt.timestep / 60))
        while viewer.is_running():
            if not state["paused"]:
                for _ in range(step_per_frame):
                    if state["wave"]:
                        for a in wave_acts:
                            d.ctrl[a] = 1.2 + 0.25 * np.sin(2 * np.pi * 0.3 * d.time)
                    mujoco.mj_step(m, d)
            else:
                mujoco.mj_forward(m, d)

            viewer.sync()   # 主窗口与 data 同步

            # 渲染两个手相机(同一 data → 同步)
            panes = []
            for cam in HAND_CAMS:
                cam_r.update_scene(d, camera=cam)
                img = cv2.cvtColor(cam_r.render(), cv2.COLOR_RGB2BGR)
                found = draw_detection(img) if state["detect"] else None
                cv2.putText(img, cam, (10, 26), cv2.FONT_HERSHEY_SIMPLEX,
                            0.7, (0, 255, 0), 2)
                if found is not None:       # 显示本帧检测状态
                    txt, col = (("DETECTED", (0, 255, 0)) if found
                                else ("no board", (0, 0, 255)))
                    cv2.putText(img, txt, (10, 52), cv2.FONT_HERSHEY_SIMPLEX,
                                0.6, col, 2)
                panes.append(img)
            frame = np.hstack(panes)
            tag = "PAUSED" if state["paused"] else "t=%.2fs" % d.time
            cv2.putText(frame, tag + ("  WAVE" if state["wave"] else ""),
                        (10, frame.shape[0] - 14), cv2.FONT_HERSHEY_SIMPLEX,
                        0.6, (0, 200, 255), 2)
            cv2.imshow(WIN, frame)

            k = cv2.waitKey(1) & 0xFF
            if k in (27, ord('q')):
                break
            elif k == ord(' '):
                state["paused"] = not state["paused"]
            elif k == ord('w'):
                state["wave"] = not state["wave"]
            elif k == ord('d'):
                state["detect"] = not state["detect"]
            elif k == ord('r'):
                mujoco.mj_resetDataKeyframe(m, d, 0)
                mujoco.mj_forward(m, d)
                state["wave"] = False

    cam_r.close()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
