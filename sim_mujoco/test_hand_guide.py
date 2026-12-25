#!/usr/bin/env python3
"""MuJoCo 4.1 verification suite for unloaded KWR75 admittance hand-guiding."""

from __future__ import annotations

import json
import pathlib
import sys

import mujoco
import numpy as np

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from sim_mujoco.cell_env import CS625MuJoCoCell
from sim_mujoco.force_control_core import AdmittanceHandGuide, HandGuideParams, KWR75WrenchProcessor
from sim_mujoco.ik_trajectory import solve_site_ik


def run_hand_guide_verification() -> dict[str, object]:
    cell = CS625MuJoCoCell()
    try:
        # Park workpiece out of the way (unloaded empty-tool mode!)
        cell.set_workpiece_pose([0.65, 0.65, -2.0], [1.0, 0.0, 0.0, 0.0])
        cell.step_hold(0.2)

        guide = AdmittanceHandGuide(HandGuideParams())
        p0, R0 = cell.get_tcp_pose()

        # 1. Interlock checks: refuse loaded workpiece, refuse untared
        ok_loaded, msg_loaded = guide.arm(p0, R0, tared=True, carrying_workpiece=True)
        ok_untared, msg_untared = guide.arm(p0, R0, tared=False, carrying_workpiece=False)

        ft = KWR75WrenchProcessor(carrying_workpiece=False, noise_force_std_n=0.20, rng=np.random.default_rng(42))
        ft.tare(cell.read_kwr75_raw(), cell.get_ft_site_rot())
        ok_arm, msg_arm = guide.arm(p0, R0, tared=True, carrying_workpiece=False)

        ctrl_dt = 0.02
        substeps = int(round(ctrl_dt / cell.dt))
        q_cur = cell.get_arm_joints()
        t_now = 0.0

        # 2. Untouched zero-drift test (2.0 s with dead-man held, external push = 0)
        p_start = p0.copy()
        for _ in range(100):
            t_now += ctrl_dt
            guide.heartbeat(t_now)
            R_ft = cell.get_ft_site_rot()
            ext_w = ft.process(cell.read_kwr75_raw(), R_ft)
            out = guide.step(ext_w, R_ft, t_now, ctrl_dt)
            ik = solve_site_ik(cell.model, out.target_tcp_pos, out.target_tcp_rot, q_init=q_cur, mode="real_strict", max_iter=20)
            if ik.success:
                cell.data.ctrl[cell.arm_act_idx] = ik.q
                q_cur = ik.q
            cell.step_physics(substeps)
        p_after_idle, _ = cell.get_tcp_pose()
        idle_drift_mm = float(np.linalg.norm(p_after_idle - p_start) * 1000.0)

        # 3. Gentle human push (+12 N in world +Y for 2.0 s) -> smooth motion, speed <= 0.08 m/s
        max_speed = 0.0
        for _ in range(100):
            t_now += ctrl_dt
            guide.heartbeat(t_now)
            R_ft = cell.get_ft_site_rot()
            ext_w = ft.process(cell.read_kwr75_raw(), R_ft)
            # Inject synthetic +12 N human push in world +Y converted to sensor frame
            ext_w[:3] += R_ft.T @ np.array([0.0, 12.0, 0.0])
            out = guide.step(ext_w, R_ft, t_now, ctrl_dt)
            max_speed = max(max_speed, float(np.linalg.norm(out.linear_vel_m_s)))
            ik = solve_site_ik(cell.model, out.target_tcp_pos, out.target_tcp_rot, q_init=q_cur, mode="real_strict", max_iter=20)
            if ik.success:
                cell.data.ctrl[cell.arm_act_idx] = ik.q
                q_cur = ik.q
            cell.step_physics(substeps)
        p_after_push, _ = cell.get_tcp_pose()
        push_travel_y_mm = float((p_after_push[1] - p_after_idle[1]) * 1000.0)

        # 4. Push hard into lower Z virtual wall (z_min = 0.12 m) -> must clamp cleanly
        wall_hit = False
        for _ in range(420):
            t_now += ctrl_dt
            guide.heartbeat(t_now)
            R_ft = cell.get_ft_site_rot()
            ext_w = np.zeros(6)
            ext_w[:3] = R_ft.T @ np.array([0.0, 0.0, -35.0])
            out = guide.step(ext_w, R_ft, t_now, ctrl_dt)
            max_speed = max(max_speed, float(np.linalg.norm(out.linear_vel_m_s)))
            if out.clamped_by_wall:
                wall_hit = True
                break
        z_clamped = float(out.target_tcp_pos[2])

        # 5. Dead-man release test (stop heartbeat > 1.0 s while pushing 25 N -> must freeze immediately!)
        p_before_release = out.target_tcp_pos.copy()
        t_now += 1.25
        ext_w = np.zeros(6)
        ext_w[:3] = cell.get_ft_site_rot().T @ np.array([25.0, 0.0, 0.0])
        out_dead = guide.step(ext_w, cell.get_ft_site_rot(), t_now, ctrl_dt)
        deadman_stopped = (not out_dead.active) and (out_dead.status == "DEADMAN_RELEASED") and float(np.linalg.norm(out_dead.target_tcp_pos - p_before_release)) < 1e-9

        passed = (
            (not ok_loaded)
            and (not ok_untared)
            and ok_arm
            and idle_drift_mm < 1.5
            and push_travel_y_mm > 60.0
            and max_speed <= 0.0801
            and wall_hit
            and z_clamped >= guide.p.workspace_min_m[2] - 1e-6
            and deadman_stopped
        )
        return {
            "refuse_loaded": not ok_loaded,
            "refuse_untared": not ok_untared,
            "armed_cleanly": ok_arm,
            "idle_drift_mm": round(idle_drift_mm, 3),
            "push_travel_y_mm": round(push_travel_y_mm, 2),
            "max_cartesian_speed_m_s": round(max_speed, 4),
            "virtual_wall_clamped": wall_hit,
            "z_clamped_m": round(z_clamped, 4),
            "deadman_stopped": deadman_stopped,
            "passed": passed,
        }
    finally:
        cell.close()


def main() -> int:
    res = run_hand_guide_verification()
    print("=== Hand-Guide MuJoCo Verification ===")
    print(json.dumps(res, indent=2, ensure_ascii=False))
    out_dir = REPO_ROOT / "runtime" / "sim_mujoco"
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "hand_guide_report.json").write_text(json.dumps(res, indent=2, ensure_ascii=False), encoding="utf-8")
    return 0 if res["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
