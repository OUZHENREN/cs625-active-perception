#!/usr/bin/env python3
"""把 board_capture 采到的样本转成 handeye_compare 的 CSV（ee=T_base_tcp, ct=T_cam_board）。

数据链：
  关节角 → URDF 正解 → T_base_flange → (config: flange→TCP −30.5,0,99.5 mm) → T_base_tcp  = ee
  图像角点 + 内参 + 25 mm 格距 → solvePnP → T_cam_board                                  = ct
最后 --holdout N 把最后 N 组标为留出，不参与解算、只做重建评价。
"""
from __future__ import annotations
import argparse, csv, json, pathlib
import numpy as np, cv2, xml.etree.ElementTree as ET
from scipy.spatial.transform import Rotation as R

REPO = pathlib.Path(__file__).resolve().parents[1]
K_ORDER = ["shoulder_pan_joint","shoulder_lift_joint","elbow_joint","wrist_1_joint","wrist_2_joint","wrist_3_joint"]
# 驱动发布的 /joint_states 顺序是按字母排的（实测 2026-12-14）：
DEFAULT_NAMES = ["elbow_joint","shoulder_lift_joint","shoulder_pan_joint",
                 "wrist_1_joint","wrist_2_joint","wrist_3_joint"]
URDF = pathlib.Path.home()/"cs625_underlay_jazzy/install/eli_cs_robot_description/share/eli_cs_robot_description/urdf/cs625_generated.urdf"


def fk_flange(q):
    js = {j.get("name"): j for j in ET.parse(URDF).getroot().findall("joint")}
    T = np.eye(4)
    for i, nm in enumerate(K_ORDER):
        j = js[nm]; o, a = j.find("origin"), j.find("axis")
        Tj = np.eye(4); Tj[:3,:3] = R.from_euler("xyz",[float(v) for v in (o.get("rpy") or "0 0 0").split()]).as_matrix()
        Tj[:3,3] = [float(v) for v in (o.get("xyz") or "0 0 0").split()]
        ax = np.array([float(v) for v in a.get("xyz").split()])
        Rq = np.eye(4); Rq[:3,:3] = R.from_rotvec(ax*q[i]).as_matrix()
        T = T @ Tj @ Rq
    return T


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", default=str(REPO/"runtime/handeye_capture"),
                    help="可逗号分隔多个目录")
    ap.add_argument("--out", default="/tmp/handeye_poses.csv")
    ap.add_argument("--pitch-mm", type=float, default=25.0)
    ap.add_argument("--holdout", type=int, default=3)
    ap.add_argument("--min-margin", type=float, default=25.0, help="角点距图像边缘最小像素，过滤过贴边样本")
    ap.add_argument("--intrinsics-json", default=None, help="用 intrinsics_calib.py 的输出覆盖内参/畸变")
    args = ap.parse_args()

    metas = []
    for one in args.dir.split(","):
        metas += sorted(pathlib.Path(one).glob("meta_*.json"))
    metas = sorted(metas)
    kept = [m for m in metas if float(json.load(open(m)).get("margin", 999)) >= args.min_margin]
    print(f"样本文件 {len(metas)} 个，边距≥{args.min_margin}px 保留 {len(kept)} 个")
    metas = kept
    if not metas: print("没有 meta_*.json"); return 2
    K = json.load(open(REPO/"config/real/camera_intrinsics.json"))
    mtx = np.array([[K["fx"],0,K["cx"]],[0,K["fy"],K["cy"]],[0,0,1]],float)
    dist = np.zeros(5)
    if args.intrinsics_json:
        ci = json.load(open(args.intrinsics_json))
        mtx = np.array(ci["K"], float)
        dist = np.array(ci["D"], float)
        print("使用标定内参:", [round(v,3) for v in (mtx[0,0],mtx[1,1],mtx[0,2],mtx[1,2])], " D=", [round(v,5) for v in dist])
    cfg = __import__("yaml").safe_load(open(REPO/"config/tasks/common.yaml",encoding="utf-8"))
    off = np.array(cfg["tool_tcp_in_flange_mm"],float)/1000.0

    rows=[]; rms_all=[]
    for m in metas:
        md = json.load(open(m))
        cols, rws = md["board_size"]
        q = [0.0]*6
        # 元数据里 joints 是全 6 轴顺序（/joint_states 顺序），需按名字对齐
        # board_capture 存的是 raw position 列表，顺序与 joint_states 一致
        # 保险起见：用 tcp/quat 反推不可行，这里要求 joints 覆盖 6 轴
        if not md.get("joints") or len(md["joints"]) < 6:
            print("跳过（无关节角）:", m.name); continue
        # 该目录下 joints 保存的是 position 数组，顺序应与 K_ORDER 一致（joint_states 顺序）
        names = md.get("joint_names") or DEFAULT_NAMES
        pos = md["joints"][:len(names)]
        dmap = dict(zip(names, pos))
        q = [dmap[k] for k in K_ORDER]
        Tbf = fk_flange(q)
        Tbt = Tbf @ np.array([[1,0,0,off[0]],[0,1,0,off[1]],[0,0,1,off[2]],[0,0,0,1]])
        obj = np.zeros((cols*rws,3),np.float32)
        obj[:,:2] = np.mgrid[0:cols,0:rws].T.reshape(-1,2)*args.pitch_mm/1000.0
        pts = np.array(md["corners"],np.float32).reshape(-1,1,2)
        ok, rv, tv = cv2.solvePnP(obj, pts, mtx, dist, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok: print("PnP 失败:", m.name); continue
        Rcb,_ = cv2.Rodrigues(rv)
        Tcb = np.eye(4); Tcb[:3,:3]=Rcb; Tcb[:3,3]=tv.ravel()
        pr,_ = cv2.projectPoints(obj, rv, tv, mtx, dist)
        rms_all.append(float(np.linalg.norm(pr.reshape(-1,2)-pts.reshape(-1,2),axis=1).mean()))
        rows.append((m.stem, Tbt, Tcb))
    if len(rows) < 6:
        print("有效样本不足:", len(rows)); return 2

    with open(args.out,"w",newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["pose_id"]+[f"ee_{i:02d}" for i in range(12)]+[f"ct_{i:02d}" for i in range(12)]+["holdout"])
        n=len(rows)
        for idx,(name,Tbt,Tcb) in enumerate(rows):
            ho = 1 if idx >= n-args.holdout else 0
            w.writerow([name]+[f"{v:.9f}" for v in Tbt[:3,:4].reshape(-1)]
                            +[f"{v:.9f}" for v in Tcb[:3,:4].reshape(-1)]+[ho])
    print(f"样本 {n} 组（留出 {args.holdout}）→ {args.out}")
    print(f"PnP 重投影 RMS: 均值 {np.mean(rms_all):.3f} px, 最大 {np.max(rms_all):.3f} px")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
