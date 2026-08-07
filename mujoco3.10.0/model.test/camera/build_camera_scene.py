#!/usr/bin/env python3
"""把 worker_scene 里的「四足狗 + 双臂 + 双灵巧手」机器人单独拉出来，
在其正前方放一张桌子，桌上摆一块棋盘格标定板，并在两只手的【手背】
各装一个随机械臂运动的相机（腕部相机 / eye-in-hand）。

用法:
    python3 build_camera_scene.py    # 写出 camera_scene.xml 并校验
    python3 build_camera_scene.py --out foo.xml
"""
import argparse
import math
import os
import sys

import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import build_robot  # 本项目自带副本，读本地 assets/  # noqa: E402

DOG_HEIGHT = -0.10
DOG_ORIGIN = (0.0, 0.0, DOG_HEIGHT)
TABLE_CENTER = (0.0, 0.95, 0.0)   # 狗正前方
TABLE_TOP_Z = 1.00                # 桌面高度(m)
TABLE_HALF = (0.45, 0.35, 0.02)   # 桌面板 半尺寸(x,y,z)
LEG_HALF = 0.03                   # 桌腿 半边长
BOARD_HALF = (0.15, 0.15, 0.004)  # 标定板 半尺寸
BOARD_SQUARES = 8                 # 棋盘格每边格数

CAM_RES = (640, 480)
CAM_FOVY = 58.0

# 标定模式: True=关重力，臂在任意指令姿态零误差保持(手眼标定用)。
# False=真实重力，位置执行器 kp=40 会让前伸臂下坠、相机偏离标定板。
CALIB_NO_GRAVITY = True


def _cam_local_quat():
    """相机装在手背、光轴沿手指(reach, 局部 +Z)方向的局部四元数[w,x,y,z]。

    MuJoCo 相机看向自身 -Z，+X 右，+Y 上。令：
      光轴(view) = -cam_z = 手 +Z(reach)  → cam_z = -手Z
      cam_y(上)  = 手 +X(掌心朝上成像)
      cam_x      = cam_y × cam_z
    列向量(相机轴在手基座局部系中的坐标)组成旋转矩阵。"""
    hand_x = np.array([1.0, 0, 0])   # 掌心
    hand_z = np.array([0, 0, 1.0])   # 手指/reach
    cam_z = -hand_z
    cam_y = hand_x
    cam_x = np.cross(cam_y, cam_z)
    R = np.column_stack([cam_x, cam_y, cam_z])   # 相机->手 的旋转
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, R.flatten())
    return quat.tolist()


def _add_visual_env(spec):
    """地面、天空盒、光照——独立机器人 spec 里没有这些，渲染需要。"""
    # 加大离屏 framebuffer，允许 1280x720 overview 渲染
    spec.visual.global_.offwidth = 1280
    spec.visual.global_.offheight = 720
    # 天空盒渐变
    sky = spec.add_texture()
    sky.name = "skybox"
    sky.type = mujoco.mjtTexture.mjTEXTURE_SKYBOX
    sky.builtin = mujoco.mjtBuiltin.mjBUILTIN_GRADIENT
    sky.rgb1 = [0.4, 0.55, 0.75]
    sky.rgb2 = [0.1, 0.12, 0.16]
    sky.width = 256
    sky.height = 256

    # 地面棋盘纹理 + 材质
    gtex = spec.add_texture()
    gtex.name = "grid_tex"
    gtex.type = mujoco.mjtTexture.mjTEXTURE_2D
    gtex.builtin = mujoco.mjtBuiltin.mjBUILTIN_CHECKER
    gtex.rgb1 = [0.2, 0.22, 0.25]
    gtex.rgb2 = [0.28, 0.30, 0.34]
    gtex.width = 512
    gtex.height = 512
    gmat = spec.add_material()
    gmat.name = "grid_mat"
    gmat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "grid_tex"
    gmat.texrepeat = [8, 8]
    gmat.texuniform = True
    gmat.reflectance = 0.1

    floor = spec.worldbody.add_geom()
    floor.name = "floor"
    floor.type = mujoco.mjtGeom.mjGEOM_PLANE
    floor.size = [8, 8, 0.1]
    floor.material = "grid_mat"

    light = spec.worldbody.add_light()
    light.pos = [0.0, 0.6, 3.0]
    light.dir = [0.0, 0.2, -1.0]
    light.type = mujoco.mjtLightType.mjLIGHT_SPOT
    light.diffuse = [0.8, 0.8, 0.8]
    light.specular = [0.2, 0.2, 0.2]

    # 全局俯视相机，方便看整场景
    ov = spec.worldbody.add_camera()
    ov.name = "overview"
    ov.pos = [1.6, 1.4, 1.9]
    ov.mode = mujoco.mjtCamLight.mjCAMLIGHT_TARGETBODY


def _add_table_and_board(spec):
    """桌子（桌面 + 4 腿）与棋盘格标定板。"""
    cx, cy, _ = TABLE_CENTER
    thx, thy, thz = TABLE_HALF

    tmat = spec.add_material()
    tmat.name = "table_mat"
    tmat.rgba = [0.55, 0.42, 0.28, 1.0]
    tmat.reflectance = 0.05

    table = spec.worldbody.add_body()
    table.name = "table"
    table.pos = [cx, cy, 0.0]

    top = table.add_geom()
    top.name = "table_top"
    top.type = mujoco.mjtGeom.mjGEOM_BOX
    top.size = [thx, thy, thz]
    top.pos = [0, 0, TABLE_TOP_Z - thz]
    top.material = "table_mat"

    leg_z = (TABLE_TOP_Z - 2 * thz) / 2
    for sx in (-1, 1):
        for sy in (-1, 1):
            leg = table.add_geom()
            leg.name = f"table_leg_{sx}_{sy}"
            leg.type = mujoco.mjtGeom.mjGEOM_BOX
            leg.size = [LEG_HALF, LEG_HALF, leg_z]
            leg.pos = [sx * (thx - LEG_HALF - 0.02),
                       sy * (thy - LEG_HALF - 0.02),
                       leg_z]
            leg.material = "table_mat"

    # --- 棋盘格标定板 ---
    btex = spec.add_texture()
    btex.name = "board_tex"
    btex.type = mujoco.mjtTexture.mjTEXTURE_2D
    btex.builtin = mujoco.mjtBuiltin.mjBUILTIN_CHECKER
    btex.rgb1 = [0.02, 0.02, 0.02]
    btex.rgb2 = [0.97, 0.97, 0.97]
    btex.width = 512
    btex.height = 512
    bmat = spec.add_material()
    bmat.name = "board_mat"
    bmat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "board_tex"
    bmat.texrepeat = [BOARD_SQUARES / 2, BOARD_SQUARES / 2]
    bmat.texuniform = False

    board = table.add_geom()
    board.name = "calib_board"
    board.type = mujoco.mjtGeom.mjGEOM_BOX
    board.size = list(BOARD_HALF)
    board.pos = [0, 0, TABLE_TOP_Z + BOARD_HALF[2]]
    board.material = "board_mat"
    board.contype = 0
    board.conaffinity = 0


def _add_hand_cameras(spec):
    """两只手的手背各装一个相机，随臂运动。"""
    quat = _cam_local_quat()
    cam_pos = [-0.06, 0.0, 0.06]   # 手基座局部: 手背(-X)侧 6cm, 沿手指(+Z) 6cm
    for base, name in (("hand_l/right_hand_base", "cam_hand_l"),
                       ("hand_r/left_hand_base", "cam_hand_r")):
        body = spec.body(base)
        cam = body.add_camera()
        cam.name = name
        cam.pos = cam_pos
        cam.quat = quat
        cam.fovy = CAM_FOVY
        cam.resolution = list(CAM_RES)

# 让手背相机正对标定板的机械臂姿态(在当前 shoulder_sep/DOG_HEIGHT 下数值优化)。
# 左右臂各存独立解(优化落在略不同的局部解，非严格镜像)，实测两相机偏离板心均 <0.2°。
AIM_POSE_L = {"joint_1": 0.1, "joint_2": 1.0594, "joint_3": 0.6,
              "joint_4": 0.15, "joint_5": 0.9188, "joint_6": -0.1719}
AIM_POSE_R = {"joint_1": 0.0, "joint_2": 1.1016, "joint_3": 0.5906,
              "joint_4": -0.3, "joint_5": 0.9094, "joint_6": 0.3719}


def _aim_ready_keyframe(spec):
    """覆盖 build_robot 写入的 ready keyframe，改成「相机正对标定板」的姿态。"""
    model = spec.compile()
    import numpy as np
    qpos = model.qpos0.copy()
    ctrl = np.zeros(model.nu)
    for side, pose in (("arm_l", AIM_POSE_L), ("arm_r", AIM_POSE_R)):
        for jn, val in pose.items():
            full = f"{side}/{jn}"
            jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, full)
            if jid < 0:
                continue
            qpos[model.jnt_qposadr[jid]] = val
            aid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_" + full)
            if aid >= 0:
                ctrl[aid] = val
    key = spec.key("ready")          # 复用 build_robot 建好的 key
    key.qpos = qpos.tolist()
    key.ctrl = ctrl.tolist()


def _stabilize(spec):
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    for j in spec.joints:
        if j.name.startswith(("hand_l/", "hand_r/")):
            j.armature = 0.002
    for a in spec.actuators:
        if a.name.startswith(("act_arm_l/", "act_arm_r/")):
            bp = list(a.biasprm)      # biasprm 是长度10数组，只改 kv(index 2)
            bp[2] = -15.0
            a.biasprm = bp
    if CALIB_NO_GRAVITY:
        spec.option.gravity = [0.0, 0.0, 0.0]


def _flip_dog_mesh(spec):
    qz180 = [math.cos(math.pi / 2), 0.0, 0.0, math.sin(math.pi / 2)]  # quat_z(pi)
    for g in spec.geoms:
        b = g.parent
        if b is not None and b.name == "dog_base":
            # 绕 body 原点 z 转 180°: 位置 (x,y,z)->(-x,-y,z)，几何自身也转 180°
            g.pos = [-g.pos[0], -g.pos[1], g.pos[2]]
            g.quat = qz180


def build():
    spec = build_robot.build()          # 独立机器人(dog+双臂+双手)
    spec.body("dog_base").pos = list(DOG_ORIGIN)   # 重定位到原点
    _flip_dog_mesh(spec)                # 只转狗网格朝向，使狗头朝桌子
    _add_visual_env(spec)
    _add_table_and_board(spec)
    # overview 相机指向桌子
    spec.camera("overview").targetbody = "table"
    _add_hand_cameras(spec)
    _stabilize(spec)
    _aim_ready_keyframe(spec)
    return spec


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(HERE, "camera_scene.xml"))
    args = ap.parse_args()

    spec = build()
    model = spec.compile()
    ncam = model.ncam
    print(f"组装成功: nbody={model.nbody}, njnt={model.njnt}, nu={model.nu}, "
          f"ngeom={model.ngeom}, ncam={ncam}")
    for i in range(ncam):
        print("  camera:", mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_CAMERA, i))

    xml = spec.to_xml()
    # 把绝对路径 mesh 引用改成相对本项目的路径，保证拷给别人后仍能加载。
    # 所有网格都在 HERE/assets/ 下，去掉 HERE 前缀即得 "assets/..." 相对路径。
    xml = xml.replace(HERE + os.sep, "").replace(HERE + "/", "")
    with open(args.out, "w", encoding="utf-8") as f:
        f.write(xml)
    print("已写出", args.out)


if __name__ == "__main__":
    main()
