#!/usr/bin/env python3
"""用已有的棋盘格样本做内参+畸变标定（Zhang），输出 OpenCV 口径 K、D。

数据源与 handeye_from_capture 相同（meta_*.json 里的 corners + board_size）。
不移动机械臂，只做离线计算。
"""
from __future__ import annotations
import argparse, glob, json, pathlib
import numpy as np, cv2

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", required=True, help="逗号分隔目录")
    ap.add_argument("--pitch-mm", type=float, default=25.0)
    ap.add_argument("--out", default="/tmp/intrinsics.json")
    args = ap.parse_args()
    metas = []
    for one in args.dir.split(","):
        metas += sorted(glob.glob(one + "/meta_*.json"))
    objp, imgp, used = [], [], 0
    for m in metas:
        d = json.load(open(m))
        c, r = d["board_size"]
        if (c, r) not in ((11, 8), (8, 11)):
            continue
        obj = np.zeros((c * r, 3), np.float32)
        obj[:, :2] = np.mgrid[0:c, 0:r].T.reshape(-1, 2) * args.pitch_mm
        pts = np.array(d["corners"], np.float32).reshape(-1, 2)
        if len(pts) != c * r:
            continue
        objp.append(obj); imgp.append(pts); used += 1
    print(f"用于内参标定的视图：{used} 张")
    if used < 5:
        print("视图太少"); return 2
    rms, K, D, rvecs, tvecs = cv2.calibrateCamera(objp, imgp, (1280, 960), None, None)
    print(f"标定重投影 RMS = {rms:.3f} px")
    print(f"K = fx {K[0,0]:.3f} fy {K[1,1]:.3f} cx {K[0,2]:.3f} cy {K[1,2]:.3f}")
    print(f"D = {[round(float(v),6) for v in D.ravel()]}")
    cfg = json.load(open(pathlib.Path(__file__).resolve().parents[1] / "config/real/camera_intrinsics.json"))
    print(f"配置内参  fx {cfg['fx']:.3f} fy {cfg['fy']:.3f} cx {cfg['cx']:.3f} cy {cfg['cy']:.3f}")
    json.dump({"rms_px": float(rms), "K": K.tolist(), "D": D.ravel().tolist(),
               "views": used, "pitch_mm": args.pitch_mm},
              open(args.out, "w"), ensure_ascii=False, indent=2)
    print("已保存:", args.out)
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
