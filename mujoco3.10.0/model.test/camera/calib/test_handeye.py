#!/usr/bin/env python3
"""手眼求解器自测。填完 handeye_tsai.py 的 4 个 TODO 后运行:
    python3 test_handeye.py

原理: 自己造一个真值 X, 一个固定的板, 随机若干夹爪位姿, 反推每帧应有的
T_board2cam, 再喂给你的求解器, 看能不能把 X 还原出来。真值已知 => 能判对错。
"""
import numpy as np
import cv2
from handeye_tsai import calibrate_hand_eye_tsai, _H


def _randR(rng, lo=0.3, hi=1.2):
    r = rng.uniform(-1, 1, 3)
    R, _ = cv2.Rodrigues(r / np.linalg.norm(r) * rng.uniform(lo, hi))
    return R


def _rot_err_deg(Ra, Rb):
    c = (np.trace(Ra.T @ Rb) - 1) / 2
    return np.degrees(np.arccos(np.clip(c, -1, 1)))


def make_case(rng, n=12, single_axis=False):
    """返回 (输入列表..., 真值 Rx, tx)。single_axis=True 造退化数据。"""
    Rx, tx = _randR(rng), rng.uniform(-0.1, 0.1, 3)          # 真值 X
    X = _H(Rx, tx)
    Ttb = _H(_randR(rng), rng.uniform(-0.5, 0.5, 3))         # 固定的板->基座
    Rg2b, tg2b, Rt2c, tt2c = [], [], [], []
    for _ in range(n):
        if single_axis:                                     # 所有旋转都绕同一轴
            ang = rng.uniform(0.2, 0.8)
            Rg, _ = cv2.Rodrigues(np.array([0, 0, 1.0]) * ang)
        else:
            Rg = _randR(rng)
        tg = rng.uniform(-0.3, 0.3, 3)
        Hg = _H(Rg, tg)
        Ht2c = np.linalg.inv(X) @ np.linalg.inv(Hg) @ Ttb   # 反推 板->相机
        Rg2b.append(Rg); tg2b.append(tg)
        Rt2c.append(Ht2c[:3, :3]); tt2c.append(Ht2c[:3, 3])
    return Rg2b, tg2b, Rt2c, tt2c, Rx, tx


def main():
    rng = np.random.default_rng(1)

    # --- 测试1: 正常数据, 转轴多样 -> 应几乎完美 ---
    Rg, tg, Rc, tc, Rx, tx = make_case(rng, n=12, single_axis=False)
    R_est, t_est = calibrate_hand_eye_tsai(Rg, tg, Rc, tc)
    re = _rot_err_deg(R_est, Rx)
    te = np.linalg.norm(t_est.ravel() - tx) * 1000
    ok = re < 1e-3 and te < 1e-3
    print(f"[测试1 正常数据] 旋转误差={re:.2e} deg  平移误差={te:.2e} mm  "
          f"{'PASS ✅' if ok else 'FAIL ❌ (还没填对)'}")

    # --- 测试2: 退化数据, 所有旋转绕同一轴 -> 应该解不准 (教学用) ---
    rng2 = np.random.default_rng(2)
    Rg, tg, Rc, tc, Rx, tx = make_case(rng2, n=12, single_axis=True)
    try:
        R_est, t_est = calibrate_hand_eye_tsai(Rg, tg, Rc, tc)
        re = _rot_err_deg(R_est, Rx)
        print(f"[测试2 单轴退化] 旋转误差={re:.2f} deg  "
              f"-> 误差大是对的: 转轴不多样时 AX=XB 欠约束")
    except Exception as e:
        print(f"[测试2 单轴退化] 求解异常({type(e).__name__}) -> 同样说明退化")

    if ok:
        print("\n🎉 测试1 通过! 你的 Tsai 求解器正确。"
              "现在可以跑 `python3 3_handeye.py` 用真实 MuJoCo 数据了。")
    else:
        print("\n继续填 TODO。卡住可对照 handeye_tsai_solution.py。")


if __name__ == "__main__":
    main()
