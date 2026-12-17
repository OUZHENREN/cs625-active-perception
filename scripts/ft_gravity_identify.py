#!/usr/bin/env python3
"""六维力传感器多姿态重力辨识：解 零点偏置 F0/M0 + 工具质量 m + CoG。

模型（传感器系 s，基座系 b，g=9.80665）：
    F_s(k) = F0 + λ · (R_bs(k)^T · [0,0,-1])          λ = m·g
    M_s(k) = M0 + r × (F_s(k) - F0)                   r = CoG 在传感器系
未知量：F0(3) + λ(1)；再解 M0(3) + r(3)。全部线性最小二乘。

用法：python3 scripts/ft_gravity_identify.py [--execute]
不加 --execute 只打印将要走的姿态，不动机械臂。
"""
from __future__ import annotations
import argparse, json, subprocess, sys, time
import numpy as np
from scipy.spatial.transform import Rotation as R

try:
    from wsl_win import powershell_path as _powershell_path
except Exception:  # noqa: BLE001
    def _powershell_path():  # type: ignore[misc]
        return None
PS_EXE = _powershell_path() or "powershell.exe"   # PATH 缺 /mnt 时也能找到

G = 9.80665
READ_PS = r"C:\Users\Public\ft_read.ps1"
POSES = [(0, 0, 0), (20, 0, 0), (-20, 0, 0), (40, 0, 0), (-40, 0, 0),
         (0, 20, 0), (0, 40, 0), (20, 20, 0), (40, 20, 0), (25, -15, 0)]


def read_mean(ms: int = 600) -> np.ndarray:
    r = subprocess.run([PS_EXE, "-NoProfile", "-ExecutionPolicy", "Bypass",
                        "-File", READ_PS, "-Port", "COM7", "-Baud", "460800", "-Ms", str(ms)],
                       capture_output=True, timeout=120)
    d = json.loads(r.stdout.decode("utf-8", errors="replace").strip().splitlines()[-1])
    if not d.get("ok"):
        raise RuntimeError("读取失败")
    return np.array(d["mean"], float)


def current_pose():
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import PoseStamped
    rclpy.init(args=None)
    n = Node("grav"); box = {}
    n.create_subscription(PoseStamped, "/tcp_pose_broadcaster/pose",
                          lambda m: box.setdefault("p", m), 10)
    t0 = time.time()
    while "p" not in box and time.time() - t0 < 8:
        rclpy.spin_once(n, timeout_sec=0.2)
    p = box["p"].pose
    out = (np.array([p.position.x, p.position.y, p.position.z]),
           np.array([p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]))
    n.destroy_node(); rclpy.shutdown()
    return out


def move(xyz, quat) -> bool:
    plan = "/tmp/ft_grav_plan.json"
    r = subprocess.run([sys.executable, "scripts/plan_pose_ik.py",
                        *[f"{v:.6f}" for v in xyz], *[f"{v:.6f}" for v in quat],
                        "--ik-seeds", "24", "--output", plan],
                       capture_output=True, text=True, timeout=600)
    if r.returncode != 0:
        print("   规划失败:", (r.stdout or "")[-160:]); return False
    e = subprocess.run([sys.executable, "scripts/execute_assembly_chunks.py", plan,
                        "--max-joint-speed", "0.10", "--max-effort-rise", "6.0"],
                       capture_output=True, text=True, timeout=900)
    if e.returncode != 0:
        print("   执行失败:", (e.stdout or "")[-200:]); return False
    return True


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--execute", action="store_true")
    a = ap.parse_args()
    xyz0, q0 = current_pose()
    print(f"起点 TCP={np.round(xyz0,4).tolist()}")
    if not a.execute:
        for rx, ry, rz in POSES:
            print(f"  将倾斜 rx={rx:+.0f}° ry={ry:+.0f}° rz={rz:+.0f}°")
        print("（未加 --execute，不动机械臂）")
        return 0
    data = []
    RAW = []
    QUATS = []
    for rx, ry, rz in POSES:
        q = (R.from_euler("xyz", [rx, ry, rz], degrees=True) * R.from_quat(q0)).as_quat()
        print(f"[姿态] rx={rx:+.0f} ry={ry:+.0f} rz={rz:+.0f}")
        if not move(xyz0, q):
            continue
        time.sleep(1.5)
        m = read_mean(600)
        Rb = R.from_quat(q).as_matrix()          # sensor(=TCP) → base
        data.append((Rb, m))
        RAW.append({"rx": rx, "ry": ry, "rz": rz, "mean": m.tolist(), "quat": q.tolist()})
        print(f"   读数(N/N·m) = {[round(v,2) for v in m]}")
    if len(data) < 4:
        print("有效姿态不足"); return 2
    # 力方程：F_s = F0 + λ·u， u = R^T·[0,0,-1]
    A = []; b = []
    for Rb, m in data:
        u = Rb.T @ np.array([0, 0, -1.0])
        A.append(np.hstack([np.eye(3), u.reshape(3, 1)])); b.append(m[:3])
    A = np.vstack(A); b = np.concatenate(b)
    sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    F0 = sol[:3]; lam = sol[3]
    m_kg = lam / G
    # 力矩方程：M_s = M0 + r × (F_s - F0)
    A2 = []; b2 = []
    for Rb, m in data:
        f = m[:3] - F0
        A2.append(np.hstack([np.eye(3), -np.array([[0, -f[2], f[1]],
                                                     [f[2], 0, -f[0]],
                                                     [-f[1], f[0], 0]])]))
        b2.append(m[3:])
    A2 = np.vstack(A2); b2 = np.concatenate(b2)
    sol2, *_ = np.linalg.lstsq(A2, b2, rcond=None)
    M0 = sol2[:3]; r_c = sol2[3:]
    dof = max(1, A2.shape[0] - 6)
    sig2 = float(np.sum((A2 @ sol2 - b2) ** 2) / dof)
    cov2 = sig2 * np.linalg.inv(A2.T @ A2)
    r_std = np.sqrt(np.diag(cov2))[3:]
    # 力方程协方差
    dof1 = max(1, A.shape[0] - 4)
    sig21 = float(np.sum((A @ sol - b) ** 2) / dof1)
    cov1 = sig21 * np.linalg.inv(A.T @ A)
    f_std = np.sqrt(np.diag(cov1))[:3]; lam_std = float(np.sqrt(cov1[3, 3]))
    print("\n=== 辨识结果 ===")
    print(f"零点偏置 F0 = {[round(v,2) for v in F0]} N")
    print(f"零点偏置 M0 = {[round(v,3) for v in M0]} N·m")
    print(f"工具质量 m  = {m_kg:.3f} kg   （配置 6.409 kg）")
    print(f"CoG r       = {[round(v*1000,1) for v in r_c]} mm")
    print(f"CoG 95% CI  = " + " / ".join(
        f"[{(r_c[i]-1.96*r_std[i])*1000:+.1f}, {(r_c[i]+1.96*r_std[i])*1000:+.1f}]" for i in range(3)) + " mm")
    print(f"F0 95% CI   = " + " / ".join(
        f"[{F0[i]-1.96*f_std[i]:+.2f}, {F0[i]+1.96*f_std[i]:+.2f}]" for i in range(3)) + " N")
    print(f"m 95% CI    = [{(lam-1.96*lam_std)/G:.3f}, {(lam+1.96*lam_std)/G:.3f}] kg")
    # 残差
    res = []
    for Rb, m in data:
        u = Rb.T @ np.array([0, 0, -1.0])
        pred = F0 + lam * u
        res.append(np.linalg.norm(m[:3] - pred))
    mres = []
    for Rb, m in data:
        f = m[:3] - F0
        pred_M = M0 + np.cross(r_c, f)
        mres.append(np.linalg.norm(m[3:] - pred_M))
    print(f"力残差 RMS = {np.sqrt(np.mean(np.square(res))):.2f} N   力矩残差 RMS = {np.sqrt(np.mean(np.square(mres))):.3f} N·m")
    json.dump({"F0": F0.tolist(), "M0": M0.tolist(), "mass_kg": m_kg,
               "cog_m": r_c.tolist(), "poses": POSES, "n": len(data),
               "force_residual_rms_n": float(np.sqrt(np.mean(np.square(res)))),
               "moment_residual_rms_nm": float(np.sqrt(np.mean(np.square(mres)))),
               "cog_std_m": r_std.tolist(), "cog_ci95_m": (1.96*r_std).tolist(),
               "mass_std_kg": lam_std/G,
               "raw": RAW},
              open("runtime/ft_gravity_20261215.json", "w"), ensure_ascii=False, indent=2)
    print("已保存 runtime/ft_gravity_20261215.json")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())