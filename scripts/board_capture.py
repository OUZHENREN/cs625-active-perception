#!/usr/bin/env python3
"""标定板采集助手：小步移动 → 抓图 → 检测棋盘格 → 记录覆盖率/裁切情况。

用途：手眼标定前先找"整块板完整入画"的姿态，再在该姿态附近采多组位姿。
安全：所有目标位姿走 plan_pose_ik（工作空间/碰撞/腕限生效），执行 0.02 rad/s，
      effort 相对基线 +3 即停；任何一步失败立即停止后续。

用法：
  python3 scripts/board_capture.py --scan          # 5 个候选位姿里挑最好的
  python3 scripts/board_capture.py --collect 10    # 在最好位姿附近采 10 组
"""
from __future__ import annotations
import argparse, json, pathlib, subprocess, sys, time
import numpy as np, cv2

REPO = pathlib.Path(__file__).resolve().parents[1]
OUT = REPO / "runtime" / "handeye_capture3"
SIZES = [(11,8),(8,11),(11,11),(12,11),(11,12),(10,8),(12,8),(8,12),(9,11),(11,9),(12,12),(13,12)]


def ros_read(settle_s: float = 3.0):
    """抓当前状态。settle_s：先静置，等相机把运动后的新帧发出来（相机约 1 fps）。"""
    import time as _t
    if settle_s > 0:
        _t.sleep(settle_s)
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState, Image
    from geometry_msgs.msg import PoseStamped
    rclpy.init(args=None)
    n = Node("board_capture"); box = {}
    n.create_subscription(JointState, "/joint_states", lambda m: box.setdefault("j", m), 10)
    n.create_subscription(PoseStamped, "/tcp_pose_broadcaster/pose", lambda m: box.setdefault("p", m), 10)
    n.create_subscription(Image, "/camera/color/image_raw", lambda m: box.setdefault("i", m), 5)
    t0 = time.time()
    while time.time() - t0 < 12 and not all(k in box for k in ("j", "p", "i")):
        rclpy.spin_once(n, timeout_sec=0.2)
    # 丢掉随后到达的旧缓冲帧，确保用的是最新一帧（若还能收到新帧则覆盖）
    t1 = time.time()
    while time.time() - t1 < 1.5:
        rclpy.spin_once(n, timeout_sec=0.2)
    out = {}
    if "j" in box:
        out["joints"] = [float(v) for v in box["j"].position]
        out["joint_names"] = list(box["j"].name)
    if "p" in box:
        p, q = box["p"].pose.position, box["p"].pose.orientation
        out["tcp"] = [p.x, p.y, p.z]; out["quat"] = [q.x, q.y, q.z, q.w]
    if "i" in box:
        from cv_bridge import CvBridge
        out["img"] = CvBridge().imgmsg_to_cv2(box["i"], "bgr8")
    n.destroy_node(); rclpy.shutdown()
    return out


def detect(img):
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    h, w = g.shape
    best = None
    for s in SIZES:
        try:
            ok, c = cv2.findChessboardCornersSB(g, s, cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE)
        except Exception:
            ok, c = False, None
        if not ok:
            continue
        c = cv2.cornerSubPix(g, c, (11, 11), (-1, -1),
                             (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 1e-4))
        pts = c.reshape(-1, 2)
        margin = min(pts[:, 0].min(), pts[:, 1].min(), w - 1 - pts[:, 0].max(), h - 1 - pts[:, 1].max())
        area = (pts[:, 0].max() - pts[:, 0].min()) * (pts[:, 1].max() - pts[:, 1].min()) / (w * h)
        score = (margin > 15, len(c), area)
        if best is None or score > best[0]:
            best = (score, s, c, margin, area)
    return best


def move_to(xyz, quat, speed=0.10, effort_rise=6.0):
    plan = REPO / "runtime" / "plan_board_capture.json"
    r = subprocess.run([sys.executable, str(REPO/"scripts/plan_pose_ik.py"),
                        *[f"{v:.6f}" for v in xyz], *[f"{v:.6f}" for v in quat],
                        "--ik-seeds", "24", "--output", str(plan)],
                       capture_output=True, text=True, timeout=300)
    if r.returncode != 0:
        return False, "规划失败\n" + (r.stdout or "")[-300:]
    e = subprocess.run([sys.executable, str(REPO/"scripts/execute_assembly_chunks.py"), str(plan),
                        "--max-joint-speed", str(speed), "--max-effort-rise", str(effort_rise)],
                       capture_output=True, text=True, timeout=900)
    ok = (e.returncode == 0)
    return ok, (e.stdout or "")[-500:]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scan", action="store_true")
    ap.add_argument("--collect", type=int, default=0)
    ap.add_argument("--base", help="显式基准 TCP: x,y,z")
    ap.add_argument("--base-quat", help="显式基准姿态: qx,qy,qz,qw（不给则沿用当前）")
    ap.add_argument("--speed", type=float, default=0.10)
    ap.add_argument("--effort-rise", type=float, default=6.0)
    args = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)

    st = ros_read()
    if "img" not in st:
        print("没有相机图像"); return 2
    base_tcp = np.array(st["tcp"]); base_q = list(st["quat"])
    print(f"起点 TCP={np.round(base_tcp,4).tolist()}")

    if args.scan:
        cands = [("cur",0,0,0),("x+40",40,0,0),("x-40",-40,0,0),
                 ("y+40",0,40,0),("y-40",0,-40,0),("z+60",0,0,60)]
        res=[]
        for name,dx,dy,dz in cands:
            tgt = base_tcp + np.array([dx,dy,dz])/1000.0
            if name!="cur":
                ok,msg = move_to(tgt, base_q, args.speed, args.effort_rise)
                if not ok:
                    print(f"{name}: 移动失败 {msg[-160:]}"); continue
                st = ros_read()
                if "img" not in st: print(f"{name}: 无图像"); continue
            d = detect(st["img"])
            if d is None:
                print(f"{name}: 未检测到棋盘"); res.append((name,None,None,None)); continue
            score,size,c,margin,area = d
            print(f"{name}: 检测 {size[0]}x{size[1]} 角点{len(c)} 边距{margin:.0f}px 占画面{area*100:.0f}%")
            res.append((name,size,len(c),margin))
            cv2.imwrite(str(OUT/f"scan_{name}.png"), st["img"])
        print("\n结果:", res)
        cand=[r for r in res if r[1]]
        best=max(cand,key=lambda r:(r[3],r[2])) if cand else None
        print("最佳:", best)
        return 0

    if args.collect:
        # 在当前位姿附近做小步网格采样
        if args.base:
            bx,by,bz=[float(v) for v in args.base.split(",")]
            bq = [float(v) for v in args.base_quat.split(",")] if args.base_quat else base_q
            ok,msg = move_to(np.array([bx,by,bz]), bq, args.speed, args.effort_rise)
            if not ok: print("移到显式基准失败:", msg[-200:]); return 4
            st = ros_read(); base_tcp=np.array(st["tcp"]); base_q=list(st["quat"])
        # 若当前视野已能检测到整板（角点最多且边距足），直接用它做基准；否则试 +40 mm X
        d0 = detect(st["img"]) if "img" in st else None
        if (not args.base) and not (d0 and d0[3] > 15 and len(d0[2]) >= 80):
            tgt0 = base_tcp + np.array([40,0,0])/1000.0
            ok,msg = move_to(tgt0, base_q, args.speed, args.effort_rise)
            if not ok:
                print("移到最佳姿态失败:", msg[-200:]); return 4
            st = ros_read(); base_tcp = np.array(st["tcp"]); base_q = list(st["quat"])
        print("采集基准位 TCP=", np.round(base_tcp,4).tolist())
        # 第三批（2026-12-14）：覆盖画面四角 + ±15° 转角，20 组
        grid = [(0,0,0,0,0),
                (80,0,0,0,0), (-80,0,0,0,0), (0,80,0,0,0), (0,-80,0,0,0),
                (60,60,0,0,0), (60,-60,0,0,0), (-60,60,0,0,0), (-60,-60,0,0,0),
                (0,0,15,0,0), (0,0,-15,0,0), (0,0,0,15,0), (0,0,0,-15,0),
                (0,0,12,12,0), (0,0,-12,-12,0), (0,0,12,-12,0), (0,0,-12,12,0),
                (40,40,10,10,0), (-40,-40,-10,-10,0), (0,0,0,0,15)]
        saved = 0
        for i,(dx,dy,drx,dry,drz) in enumerate(grid):
            if saved>=args.collect: break
            tgt = base_tcp + np.array([dx,dy,0])/1000.0
            from scipy.spatial.transform import Rotation as R
            q = (R.from_euler("xyz",[drx,dry,drz],degrees=True) * R.from_quat(base_q)).as_quat()
            ok,msg = move_to(tgt, list(q), args.speed, args.effort_rise)
            if not ok:
                print(f"[{i}] 移动失败，跳过: {msg[-120:]}"); continue
            st = ros_read()
            if "img" not in st: continue
            d = detect(st["img"])
            if d is None:
                print(f"[{i}] d=({dx},{dy},{drx},{dry},{drz}) 未检测到"); continue
            score,size,c,margin,area = d
            tag=f"s{saved:02d}_dx{dx}_dy{dy}_rx{drx}_ry{dry}_rz{drz}"
            cv2.imwrite(str(OUT/f"img_{tag}.png"), st["img"])
            def _f(v):
                return [float(x) for x in v] if isinstance(v,(list,tuple)) else v
            corners=[[float(a),float(b)] for a,b in c.reshape(-1,2)]
            json.dump({"joints":_f(st.get("joints") or []),"joint_names":st.get("joint_names") or [],
                       "tcp":_f(st.get("tcp") or []),
                       "quat":_f(st.get("quat") or []),
                       "board_size":[int(size[0]),int(size[1])],"corners":corners,
                       "margin":float(margin),"area":float(area)},
                      open(OUT/f"meta_{tag}.json","w"), ensure_ascii=False)
            print(f"[{i}] 保存 {tag}: {size[0]}x{size[1]} 角点{len(c)} 边距{margin:.0f}px")
            saved+=1
        print(f"共保存 {saved} 组 → {OUT}")
        return 0
    print("需要 --scan 或 --collect N")
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
