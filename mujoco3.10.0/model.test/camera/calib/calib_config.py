"""手眼标定共享常量。texture 生成、采集、内参、手眼四个脚本都从这里读。"""
import os

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)                       # .../model/camera
XML = os.path.join(ROOT, "camera_scene.xml")
DATA = os.path.join(HERE, "data")                  # 采集的图像/位姿落盘处
BOARD_TEX = os.path.join(ROOT, "assets", "calib_board.png")

# ---- 棋盘几何 (纹理生成 与 objp 必须一致) ----
# 关键: 行列格数必须不同! 方形棋盘(NxN)有 4 重旋转对称, findChessboardCorners
# 会偶尔把角点顺序旋转 90/180 度, 毒化手眼标定。用 9x7 格 -> 8x6 内角点, 唯一定向。
IMG_PX = 640            # 纹理边长(像素)
BORDER_PX = 48          # 白边宽度(像素) -> 保证 findChessboardCorners 稳定
SQ_COLS = 9             # 横向黑白格数
SQ_ROWS = 7             # 纵向黑白格数
SQ_PX = (IMG_PX - 2 * BORDER_PX) // SQ_COLS        # 每格像素
BOARD_FULL_M = 0.32     # 板真实边长(米), 对应 XML geom size 半长 0.16
SQUARE_M = BOARD_FULL_M * SQ_PX / IMG_PX           # 每格真实边长(米)
PATTERN = (SQ_COLS - 1, SQ_ROWS - 1)               # 内角点 (8, 6)

# ---- 相机 / 机器人 ----
CAMERAS = ("cam_hand_l", "cam_hand_r")
# 相机 -> 所在夹爪 body (gripper frame). 手眼标定求 T_cam2gripper
GRIPPER_BODY = {
    "cam_hand_l": "hand_l/right_hand_base",
    "cam_hand_r": "hand_r/left_hand_base",
}
BASE_BODY = {"cam_hand_l": "arm_l/base_link", "cam_hand_r": "arm_r/base_link"}
ARM = {"cam_hand_l": "arm_l", "cam_hand_r": "arm_r"}
W, H = 640, 480
FOVY_DEG = 58.0         # 与 XML camera fovy 一致, 用于解析内参对拍
