#!/usr/bin/env python3
"""大角度重力/力矩符号验证：绕基座 X 逐步倾到 70°，用已辨识参数预测并比对。

依赖 config/real/ft_sensor_calibration.json 的 F0/M0/r/m。
分段（每次 ≤25°）以符合执行器的单关节行程上限；授权后可加 --allow-flip/--allow-large-move。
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
READ = r"C:\Users\Public\ft_read.ps1"


def read_mean(ms=600):
    r = subprocess.run([PS_EXE, "-NoProfile", "-ExecutionPolicy", "Bypass",
                        "-File", READ, "-Port", "COM7", "-Baud", "460800", "-Ms", str(ms)],
                       capture_output=True, timeout=120)
    d = json.loads(r.stdout.decode("utf-8", errors="replace").strip().splitlines()[-1])
    return np.array(d["mean"], float)


def current_pose():
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import PoseStamped
    rclpy.init(args=None); n = Node("ax"); b = {}
    n.create_subscription(PoseStamped, "/tcp_pose_broadcaster/pose", lambda m: b.setdefault("p", m), 10)
    t0 = time.time()
    while "p" not in b and time.time() - t0 < 8:
        rclpy.spin_once(n, timeout_sec=0.2)
    p = b["p"].pose
    out = (np.array([p.position.x, p.position.y, p.position.z]),
           np.array([p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]))
    n.destroy_node(); rclpy.shutdown(); return out


def move(xyz, quat, allow_flip=False, allow_large=False):
    plan = "/tmp/ft_axis_plan.json"
    cmd = [sys.executable, "scripts/plan_pose_ik.py", *[f"{v:.6f}" for v in xyz],
           *[f"{v:.6f}" for v in quat], "--ik-seeds", "32", "--output", plan]
    if allow_flip:
        cmd.append("--allow-flip")
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=600)
    if r.returncode != 0:
        if not allow_flip and "翻转" in (r.stdout or ""):
            return move(xyz, quat, True, allow_large)
        print("   规划失败:", (r.stdout or "")[-200:]); return False
    ecmd = [sys.executable, "scripts/execute_assembly_chunks.py", plan,
            "--max-joint-speed", "0.10", "--max-effort-rise", "6.0"]
    if allow_large:
        ecmd.append("--allow-large-move")
    e = subprocess.run(ecmd, capture_output=True, text=True, timeout=900)
    if e.returncode != 0:
        if not allow_large and ("25" in (e.stdout or "") or "REFUSED_LARGE_MOVE" in (e.stdout or "")):
            return move(xyz, quat, allow_flip, True)
        print("   执行失败:", (e.stdout or "")[-260:]); return False
    return True


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", default="0,25,50,70")
    a = ap.parse_args()
    cfg = json.load(open("config/real/ft_sensor_calibration.json", encoding="utf-8"))
    F0 = np.array(cfg["zero_force_n"]); M0 = np.array(cfg["zero_torque_nm"])
    r_s = np.array(cfg["cog_sensor_m"]); lam = cfg["tool_mass_kg"] * G
    xyz0, q0 = current_pose()
    print(f"起点 TCP={np.round(xyz0,4).tolist()}  λ={lam:.2f} N  r_s={np.round(r_s*1000,1).tolist()} mm")
    print(f"{'倾斜':>5} {'实测F':>24} {'预测F':>24} {'残差F':>7} {'实测M':>24} {'预测M':>24} {'残差M':>7}")
    for deg in [float(s) for s in a.steps.split(",")]:
        q = (R.from_euler("x", deg, degrees=True) * R.from_quat(q0)).as_quat()
        if deg != 0:
            if not move(xyz0, q):
                print(f"  {deg:.0f}° 跳过"); continue
            time.sleep(1.5)
        m = read_mean(600)
        Rb = R.from_quat(q).as_matrix()
        u = Rb.T @ np.array([0, 0, -1.0])
        pf = F0 + lam * u
        pm = M0 + np.cross(r_s, lam * u)
        print(f"{deg:5.0f} {np.round(m[:3],1).tolist()} {np.round(pf,1).tolist()} {np.linalg.norm(m[:3]-pf):7.2f}"
              f" {np.round(m[3:],2).tolist()} {np.round(pm,2).tolist()} {np.linalg.norm(m[3:]-pm):7.3f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())