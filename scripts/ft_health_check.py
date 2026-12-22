#!/usr/bin/env python3
"""KWR75D post-overload & pre-motion health check (read-only, ZERO arm motion).

Verifies:
  1. /ft_sensor/wrench stream is live (>= 20 Hz) and finite;
  2. Static force baseline matches expected downstream gravity (~62.3 N unloaded / ~159 N carried);
  3. Static moment zero-drift and sensor noise std are within healthy KWR75D bounds;
  4. Optional --interactive-push verifies X/Y/Z response sensitivity and clean zero return.

Usage:
  python3 scripts/ft_health_check.py                      # 3 s stationary check (unloaded)
  python3 scripts/ft_health_check.py --carrying           # 3 s stationary check (carrying 9.85 kg)
  python3 scripts/ft_health_check.py --interactive-push   # stationary + guided light hand push
  python3 scripts/ft_health_check.py --synthetic          # offline unit-test check
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from typing import Any

import numpy as np


def evaluate_static_samples(
    samples: np.ndarray,
    duration_s: float,
    *,
    carrying: bool = False,
    any_load: bool = False,
    min_rate_hz: float = 20.0,
) -> dict[str, Any]:
    """Pure evaluation of Nx6 [Fx, Fy, Fz, Mx, My, Mz] KWR75D stationary samples."""
    arr = np.asarray(samples, dtype=float)
    reasons: list[str] = []
    if arr.ndim != 2 or arr.shape[1] != 6 or len(arr) < 10:
        return {
            "ok": False,
            "count": int(arr.shape[0]) if arr.ndim >= 1 else 0,
            "rate_hz": 0.0,
            "reasons": ["样本不足（<10 帧），请检查 /ft_sensor/wrench 发布是否正常"],
        }
    if not np.all(np.isfinite(arr)):
        return {
            "ok": False,
            "count": int(len(arr)),
            "rate_hz": float(len(arr) / max(duration_s, 1e-3)),
            "reasons": ["检测到 NaN/Inf 异常读数"],
        }

    rate_hz = float(len(arr) / max(duration_s, 1e-3))
    mean = np.mean(arr, axis=0)
    std = np.std(arr, axis=0)
    f_norm = float(np.linalg.norm(mean[:3]))
    m_norm = float(np.linalg.norm(mean[3:]))
    max_f_std = float(np.max(std[:3]))
    max_m_std = float(np.max(std[3:]))

    if rate_hz < min_rate_hz:
        reasons.append(f"采样率偏低 {rate_hz:.1f} Hz (< {min_rate_hz:.0f} Hz)")
    if max_f_std < 1e-6 and max_m_std < 1e-6:
        reasons.append("检测到连续帧数值完全锁死（std=0），KWR75 数据流疑似冻结或串口已断开")
    if max_f_std > 1.2:
        reasons.append(f"力噪声标准差过高 {max_f_std:.3f} N (> 1.2 N)")
    if max_m_std > 0.12:
        reasons.append(f"力矩噪声标准差过高 {max_m_std:.3f} N·m (> 0.12 N·m)")

    if not any_load:
        if carrying:
            # 6.409 kg tool + 9.85 kg workpiece ≈ 159.5 N (downstream ~154.5 N)
            if not (135.0 <= f_norm <= 185.0):
                reasons.append(f"带件静力模 |F|={f_norm:.1f} N 超出预期 [135, 185] N")
            if m_norm > 13.0:
                reasons.append(f"带件静态弯矩 |M|={m_norm:.2f} N·m 偏高 (> 13.0 N·m)")
        else:
            # Unloaded downstream tool (~5.897 kg => 57.8 N; incl. residual tare offset typically 45..85 N)
            if not (35.0 <= f_norm <= 95.0):
                reasons.append(f"空载静力模 |F|={f_norm:.1f} N 超出预期 [35, 95] N（请核对零点漂移或是否挂件）")
            if m_norm > 5.0:
                reasons.append(f"空载静态弯矩 |M|={m_norm:.2f} N·m 偏高 (> 5.0 N·m，疑似过载残余零漂)")

    if m_norm >= 17.5:
        reasons.append(f"静态力矩 |M|={m_norm:.2f} N·m 已逼近 KWR75D 18 N·m 额定上限，禁止动臂")

    return {
        "ok": len(reasons) == 0,
        "count": int(len(arr)),
        "rate_hz": round(rate_hz, 1),
        "mean_force_n": [round(float(v), 2) for v in mean[:3]],
        "mean_moment_nm": [round(float(v), 3) for v in mean[3:]],
        "std_force_n": [round(float(v), 3) for v in std[:3]],
        "std_moment_nm": [round(float(v), 4) for v in std[3:]],
        "force_norm_n": round(f_norm, 2),
        "moment_norm_nm": round(m_norm, 3),
        "reasons": reasons,
    }


def _collect_ros_samples(topic: str, duration_s: float) -> tuple[np.ndarray, float]:
    import rclpy
    from geometry_msgs.msg import WrenchStamped
    from rclpy.node import Node

    rclpy.init()
    node = Node("cs625_ft_health_check")
    rows: list[list[float]] = []

    def _cb(msg: WrenchStamped) -> None:
        f = msg.wrench.force
        t = msg.wrench.torque
        rows.append([float(f.x), float(f.y), float(f.z), float(t.x), float(t.y), float(t.z)])

    node.create_subscription(WrenchStamped, topic, _cb, 100)
    t0 = time.monotonic()
    try:
        while time.monotonic() - t0 < duration_s:
            rclpy.spin_once(node, timeout_sec=0.02)
    finally:
        elapsed = time.monotonic() - t0
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return (np.asarray(rows, dtype=float) if rows else np.empty((0, 6))), elapsed


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="KWR75D read-only health check (no arm motion).")
    ap.add_argument("--topic", default="/ft_sensor/wrench")
    ap.add_argument("--seconds", type=float, default=3.0)
    ap.add_argument("--carrying", action="store_true", help="Expect 9.85 kg workpiece carried")
    ap.add_argument("--any-load", action="store_true", help="Skip absolute gravity force window")
    ap.add_argument("--interactive-push", action="store_true",
                    help="After static check, wait --wait-s seconds then prompt user to gently push tool for 4 s and verify recovery")
    ap.add_argument("--wait-s", type=float, default=10.0,
                    help="Walk-over countdown seconds before --interactive-push sampling starts (default 10 s)")
    ap.add_argument("--synthetic", action="store_true", help="Offline self-test without ROS")
    ap.add_argument("--json", action="store_true", help="Output JSON report")
    args = ap.parse_args(argv)

    if args.synthetic:
        rng = np.random.default_rng(42)
        n = int(round(args.seconds * 100.0))
        base = np.array([-8.0, 20.0, 60.0, 0.7, -0.2, 0.2], dtype=float)
        if args.carrying:
            base = np.array([18.0, 24.0, 155.0, 0.5, 9.5, 0.3], dtype=float)
        samples = base + rng.normal(0.0, [0.12, 0.12, 0.15, 0.008, 0.008, 0.006], size=(n, 6))
        elapsed = float(args.seconds)
    else:
        samples, elapsed = _collect_ros_samples(args.topic, float(args.seconds))

    report = evaluate_static_samples(
        samples, elapsed, carrying=args.carrying, any_load=args.any_load
    )

    if args.interactive_push and report["ok"] and not args.synthetic:
        wait_s = max(0, int(round(float(args.wait_s))))
        if wait_s > 0:
            print(f"\n[交互轻推准备] 请在 {wait_s} 秒内走到机械臂末端夹爪旁准备轻推...", flush=True)
            for rem in range(wait_s, 0, -1):
                if rem == wait_s or rem <= 5 or rem % 5 == 0:
                    print(f"  倒计时 {rem} s...", flush=True)
                time.sleep(1.0)
        print("[交互轻推检查 1/2] 请在 4 秒内轻推末端夹爪（±X / ±Y / 向上各 10–20 N）...", flush=True)
        push_samples, push_dt = _collect_ros_samples(args.topic, 4.0)
        print("[交互轻推检查 2/2] 请立刻松手并保持静止 2 秒，正在测回零残差...", flush=True)
        time.sleep(0.6)
        rest_samples, rest_dt = _collect_ros_samples(args.topic, 2.0)
        if len(push_samples) >= 20 and len(rest_samples) >= 20:
            base_f = np.asarray(report["mean_force_n"], dtype=float)
            base_m = np.asarray(report["mean_moment_nm"], dtype=float)
            df = np.linalg.norm(push_samples[:, :3] - base_f, axis=1)
            dm = np.linalg.norm(push_samples[:, 3:] - base_m, axis=1)
            tail_f = float(np.linalg.norm(np.mean(rest_samples[:, :3], axis=0) - base_f))
            tail_m = float(np.linalg.norm(np.mean(rest_samples[:, 3:], axis=0) - base_m))
            push_ok = (float(np.max(df)) >= 5.0) and (tail_f < 2.0) and (tail_m < 0.25)
            report["interactive_push"] = {
                "ok": push_ok,
                "peak_delta_f_n": round(float(np.max(df)), 2),
                "peak_delta_m_nm": round(float(np.max(dm)), 3),
                "zero_return_f_n": round(tail_f, 2),
                "zero_return_m_nm": round(tail_m, 3),
                "duration_s": round(push_dt + rest_dt, 2),
            }
            if not push_ok:
                report["ok"] = False
                report["reasons"].append(
                    f"轻推回零检查未通过: peakΔF={np.max(df):.1f}N, 回零残差 ΔF={tail_f:.2f}N / ΔM={tail_m:.3f}N·m"
                )
        else:
            report["ok"] = False
            report["reasons"].append("轻推回零检查采样不足（请确认 /ft_sensor/wrench 数据流未中断）")

    if args.json:
        print(json.dumps(report, ensure_ascii=False, indent=2))
    else:
        verdict = "PASS ✅" if report["ok"] else "FAIL ❌"
        print(f"=== KWR75D 传感器只读体检：{verdict} ===")
        print(f"  样本数 / 频率 : {report.get('count', 0)} 帧 / {report.get('rate_hz', 0.0):.1f} Hz")
        if "mean_force_n" in report:
            print(f"  静态力均值    : F={report['mean_force_n']} N  (|F|={report['force_norm_n']:.2f} N)")
            print(f"  静态力矩均值  : M={report['mean_moment_nm']} N·m  (|M|={report['moment_norm_nm']:.3f} N·m)")
            print(f"  噪声标准差    : σF={report['std_force_n']} N  σM={report['std_moment_nm']} N·m")
        if "interactive_push" in report:
            p = report["interactive_push"]
            print(f"  轻推回零检查  : ok={p['ok']} peakΔF={p['peak_delta_f_n']}N "
                  f"回零残差 ΔF={p['zero_return_f_n']}N / ΔM={p['zero_return_m_nm']}N·m")
        for r in report.get("reasons") or []:
            print(f"  [异常] {r}")
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
