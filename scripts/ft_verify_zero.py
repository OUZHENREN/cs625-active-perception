#!/usr/bin/env python3
"""用已标定的零点偏置复核：残差应 <1 N，且竖直姿态 Fz≈工具重量。"""
from __future__ import annotations
import json, subprocess, sys, time
import numpy as np
from scipy.spatial.transform import Rotation as R

G = 9.80665
sys.path.insert(0, "scripts")
from ft_gravity_identify import read_mean, current_pose, move  # noqa: E402


def main() -> int:
    cfg = json.load(open("config/real/ft_sensor_calibration.json", encoding="utf-8"))
    F0 = np.array(cfg["zero_force_n"]); M0 = np.array(cfg["zero_torque_nm"])
    lam = cfg["tool_mass_kg"] * G
    xyz0, q0 = current_pose()
    print(f"起点 TCP={np.round(xyz0,4).tolist()}   λ=m·g={lam:.2f} N")
    print(f"{'姿态':>10} {'实测F(N)':>26} {'零后F':>26} {'预测重力':>12} {'残差':>8}")
    for rx, ry in [(0, 0), (20, 0), (-20, 0)]:
        q = (R.from_euler("xy", [rx, ry], degrees=True) * R.from_quat(q0)).as_quat()
        if (rx, ry) != (0, 0):
            if not move(xyz0, q):
                print(f"  rx={rx} 移动失败，跳过"); continue
            time.sleep(1.5)
        m = read_mean(600)
        Rb = R.from_quat(q).as_matrix()
        u = Rb.T @ np.array([0, 0, -1.0])
        pred = lam * u
        f_after = m[:3] - F0
        res = np.linalg.norm(f_after - pred)
        print(f"rx={rx:+3d},ry={ry:+3d} {np.round(m[:3],2)} {np.round(f_after,2)} {np.round(pred,2)} {res:8.2f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
