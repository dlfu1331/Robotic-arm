#!/usr/bin/env python3
"""生成带白色 quiet-zone 的棋盘纹理 PNG。

MuJoCo 内建 checker 纹理没有白边, 外圈黑格与背景糊在一起, findChessboardCorners
会时好时坏(右相机就检测失败)。这里画一张真正的标定板: 中心 8x8 棋盘 + 四周白边。
生成后需把 XML 里 calib_board 的 material 换成用此纹理的 material(脚本会提示)。
"""
import numpy as np
import cv2
import calib_config as C


def make_board():
    img = np.full((C.IMG_PX, C.IMG_PX), 255, np.uint8)   # 全白(含白边)
    for r in range(C.SQ_ROWS):
        for c in range(C.SQ_COLS):
            if (r + c) % 2 == 0:                          # 黑格
                y0 = C.BORDER_PX + r * C.SQ_PX
                x0 = C.BORDER_PX + c * C.SQ_PX
                img[y0:y0 + C.SQ_PX, x0:x0 + C.SQ_PX] = 0
    cv2.imwrite(C.BOARD_TEX, img)
    print("saved", C.BOARD_TEX)
    print(f"  内角点 PATTERN = {C.PATTERN}")
    print(f"  每格真实边长 SQUARE_M = {C.SQUARE_M:.4f} m")


if __name__ == "__main__":
    make_board()
