# camera — 手眼相机场景（eye-in-hand）

独立、可移植的 MuJoCo 场景：四足机械狗 + 双 RM65 臂 + 双 dexhand 灵巧手，
正前方一张桌子上摆棋盘格标定板，两只手的**手背**各装一个随臂运动的相机。

本项目**自包含**：所有网格与 URDF 都在 `assets/` 下，不依赖 worker_scene
或任何机器本地路径，可整目录拷给别人直接用。

## 目录结构

```
camera/
├── camera_scene.xml        # 编译好的场景（相对路径引用 assets/），直接加载即可
├── build_robot.py          # 机器人装配（狗+双臂+双手），读 assets/urdf + assets/{arm,hand,dog}
├── build_camera_scene.py   # 在机器人基础上加环境/桌子/标定板/手背相机 → 生成 camera_scene.xml
├── hand_camera_stream.py   # 从两手相机取流：出 PNG / 并排 MP4
├── viewer_with_hand_cams.py# 交互 viewer + 两手相机实时同步画面
└── assets/
    ├── arm/                # RM65-6F 臂 STL
    ├── hand/               # dexhand021 手 STL
    ├── dog/                # 减面后的狗视觉网格 dog_visual_*.STL
    └── urdf/               # RM65-6F 与 dexhand021 左右手 URDF 源
```

## 环境

- Python 3.11，`pip install mujoco imageio imageio-ffmpeg numpy opencv-python`
- 交互 viewer（`viewer_with_hand_cams.py`）可直接开窗运行。
- 无显示环境（纯离屏取图/录像）时设 `MUJOCO_GL=egl` 走 EGL 离屏渲染。

## 用法

```bash
# 直接加载已生成场景取相机图（不需要重建；无显示环境时前面加 MUJOCO_GL=egl）
python3 hand_camera_stream.py              # → cam_hand_l.png / cam_hand_r.png
python3 hand_camera_stream.py --video 5    # → hand_cameras.mp4（双相机并排）
python3 hand_camera_stream.py --wave       # 双臂摆动演示相机画面随臂实时变化

# 重新生成场景（改了桌子/相机/姿态后）
python3 build_camera_scene.py              # → camera_scene.xml（相对路径，仍可移植）

# 交互查看：viewer 主窗口 + 两手相机实时同步画面
python3 viewer_with_hand_cams.py
```

## 场景要点

- 相机是手基座 body（`hand_l/right_hand_base`、`hand_r/left_hand_base`）的子相机，
  随机械臂实时运动。
- 手基座局部系：+X=掌心，-X=手背法向，+Z=手指/reach 方向。
  相机装 `pos=[-0.06,0,0.06]`（手背侧、沿手指前伸），光轴沿 +Z 看桌面标定板，
  fovy=58，640×480。
- `camera_scene.xml` 含 3 个相机：`overview`（全局俯视）、`cam_hand_l`、`cam_hand_r`。
- keyframe `ready`：双臂前伸、两手背相机正对标定板。
- 默认关重力（`CALIB_NO_GRAVITY=True`，手眼标定用），臂在任意指令姿态零误差保持。
  改 `build_camera_scene.py` 顶部该常量为 `False` 可开真实重力。
