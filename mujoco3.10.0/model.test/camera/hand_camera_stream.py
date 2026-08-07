#!/usr/bin/env python3
"""从两只手背相机实时取流（eye-in-hand）。

用法:
  python3 hand_camera_stream.py                 # 渲染 ready 姿态两手相机 -> PNG
  python3 hand_camera_stream.py --video 5       # 双相机并排 5 秒仿真 -> MP4
  python3 hand_camera_stream.py --wave          # 让双臂摆动，直观看画面随臂变化
"""
import os
os.environ.setdefault("MUJOCO_GL", "egl")
import argparse

import numpy as np
import mujoco
import imageio.v2 as imageio

HERE = os.path.dirname(os.path.abspath(__file__))
XML = os.path.join(HERE, "camera_scene.xml")
CAMS = ("cam_hand_l", "cam_hand_r")
W, H = 640, 480


def _wave_ctrl(m, d, t):
    """让双臂 joint_2 小幅摆动，用于演示相机画面随臂运动实时变化。"""
    base = d.ctrl.copy()
    for side in ("arm_l", "arm_r"):
        jn = f"{side}/joint_2"
        aid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_" + jn)
        if aid >= 0:
            base[aid] += 0.25 * np.sin(2 * np.pi * 0.3 * t)
    d.ctrl[:] = base


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--video", type=float, default=0, help="秒数; >0 录制双相机并排 MP4")
    ap.add_argument("--wave", action="store_true", help="令双臂摆动演示实时性")
    args = ap.parse_args()

    m = mujoco.MjModel.from_xml_path(XML)
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)   # ready 前伸姿态
    mujoco.mj_forward(m, d)

    # 每个相机一个 Renderer（可共用一个 Renderer 反复 update_scene 切相机）
    with mujoco.Renderer(m, H, W) as r:
        if args.video > 0:
            fps = 30
            path = os.path.join(HERE, "hand_cameras.mp4")
            with imageio.get_writer(path, fps=fps) as vid:
                n = int(args.video * fps)
                for i in range(n):
                    while d.time < i / fps:
                        if args.wave:
                            _wave_ctrl(m, d, d.time)
                        mujoco.mj_step(m, d)
                    frames = []
                    for cam in CAMS:
                        r.update_scene(d, camera=cam)   # 相机绑在手 body 上，随臂运动
                        frames.append(r.render())
                    vid.append_data(np.hstack(frames))
            print("saved", path)
        else:
            for cam in CAMS:
                r.update_scene(d, camera=cam)
                img = r.render()
                out = os.path.join(HERE, f"{cam}.png")
                imageio.imwrite(out, img)
                print("saved", out)


if __name__ == "__main__":
    main()
