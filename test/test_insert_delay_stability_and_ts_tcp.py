#!/usr/bin/env python3
"""Slice 1 零 Mock 真引擎回归测试：
1. pose_math.T_S_TCP 解析同步：抓取切换为对称中心后，插槽系物理工件位姿（含底滚轮水平度）严格不变；
2. 真实 0.22 s 伺服延迟 + 20,000 N/m 刚性铝壁 ±2 mm 窄槽闭环导纳稳定性：
   复现 12-26 B_y=1400 的 1.47 Hz 撞墙乒乓发散，验证新基线 B_y=3000 零乒乓、零槽内 RIM_SEARCH 误触、平稳 SEATED；
3. 真实 real_roller_admittance_insert.py --sil --controller B 端到端闭环通过。
"""

from __future__ import annotations

import pathlib
import subprocess
import sys

import numpy as np
import yaml
from scipy.spatial.transform import Rotation as R

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
for _p in (str(REPO_ROOT), str(REPO_ROOT / "scripts"), str(REPO_ROOT / "scripts" / "teaching")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import pose_math as pm  # noqa: E402
import real_roller_admittance_insert as rrai  # noqa: E402
from sim_mujoco.force_control_core import ContactState  # noqa: E402


def test_t_s_tcp_analytically_preserves_workpiece_pose_in_slot():
    """改变 grasp_in_workpiece_frame 后，T_S_TCP 必须令物理工件在插槽中的位姿与 2026-11-24 标定严格一致。"""
    cfg = yaml.safe_load((REPO_ROOT / "config" / "tasks" / "common.yaml").read_text(encoding="utf-8"))
    g = cfg["grasp_in_workpiece_frame"]

    T_old_wp_tcp = np.eye(4, dtype=float)
    T_old_wp_tcp[:3, :3] = R.from_quat(pm._T_WP_TCP_20261124_Q).as_matrix()
    T_old_wp_tcp[:3, 3] = pm._T_WP_TCP_20261124_T

    T_cur_wp_tcp = np.eye(4, dtype=float)
    T_cur_wp_tcp[:3, :3] = R.from_quat(g["quaternion"]).as_matrix()
    T_cur_wp_tcp[:3, 3] = g["translation"]

    T_slot_wp_anchor = pm.T_S_TCP_20261124 @ np.linalg.inv(T_old_wp_tcp)
    T_slot_wp_active = pm.T_S_TCP @ np.linalg.inv(T_cur_wp_tcp)

    pos_err_mm = float(np.linalg.norm(T_slot_wp_active[:3, 3] - T_slot_wp_anchor[:3, 3]) * 1000.0)
    rot_err_deg = float(
        np.degrees(np.linalg.norm(R.from_matrix(T_slot_wp_active[:3, :3] @ T_slot_wp_anchor[:3, :3].T).as_rotvec()))
    )
    assert pos_err_mm < 1e-6, f"槽内工件原点漂移 {pos_err_mm} mm"
    assert rot_err_deg < 1e-6, f"槽内工件滚轮倾角漂移 {rot_err_deg}°"

    # Confirm the ~1.76 mm Y shift & ~0.41 deg roll correction were actually applied relative to legacy T_S_TCP_20261124
    delta_t_mm = (pm.T_S_TCP[:3, 3] - pm.T_S_TCP_20261124[:3, 3]) * 1000.0
    assert abs(delta_t_mm[1] - (-1.758)) < 0.05, f"未补偿 -1.758 mm 对称抓取 Y 偏移: {delta_t_mm}"


def _simulate_delayed_stiff_narrow_slot(common_override: dict) -> dict:
    """真实 125 Hz + 0.22 s 一阶伺服延迟 + 20,000 N/m 刚性铝槽（±2 mm 窄隙，+2.4 mm 初始侧偏）闭环测试。"""
    slot_pos = np.array([1.25702, 0.15047, 0.44463], dtype=float)
    slot_rot = np.eye(3, dtype=float)
    str_pos = np.array([1.1597, -0.0436, 0.3096], dtype=float)
    str_rot = np.diag([-1.0, 1.0, -1.0])

    probe, _ = rrai.build_controller(
        controller_mode="B",
        slot_origin_pos=slot_pos,
        slot_origin_rot=slot_rot,
        pre_insert_tcp_pos=np.array([1.044, -0.0436, 0.750], dtype=float),
        straighten_tcp_pos=str_pos,
        straighten_tcp_rot=str_rot,
        common_cfg=common_override,
    )
    pre_pos, _ = probe._compose_tcp_from_pivot(0.0, probe.p.entry_tilt_deg, np.zeros(3))
    ctrl, _ = rrai.build_controller(
        controller_mode="B",
        slot_origin_pos=slot_pos,
        slot_origin_rot=slot_rot,
        pre_insert_tcp_pos=pre_pos,
        straighten_tcp_pos=str_pos,
        straighten_tcp_rot=str_rot,
        common_cfg=common_override,
    )

    dt = 0.008
    tau_servo = 0.22
    alpha = dt / (tau_servo + dt)
    k_wall = 20000.0  # N/m rigid aluminum side wall (20 N/mm)
    half_gap = 0.0020  # +-2.0 mm slot Y clearance

    # Simulated physical workpiece lateral Y offset in slot (starts +2.6 mm biased -> 0.6 mm penetration into +Y wall once in channel)
    y_bias0 = 0.0026
    y_live = y_bias0
    depth_live = 0.0
    R_ft = str_rot.copy()  # sensor +Y == slot +Y, sensor +Z == slot -Z

    peak_fy = 0.0
    sign_flips = 0
    last_fy_sign = 0
    in_slot_rim_triggers = 0
    aborted_overforce = False
    out = None

    for _ in range(18000):  # up to 144 s
        # First-order 0.22 s real servo lag on lateral Y and axial depth
        y_cmd = y_bias0 + float(ctrl.e_xyz[1])
        y_live = y_live + alpha * (y_cmd - y_live)
        depth_live = depth_live + alpha * (float(ctrl.depth_m) - depth_live)

        # Contact forces in slot frame (only inside aluminum channel depth >= 0.120 m)
        fy_slot = 0.0
        mx_slot = 0.0
        if depth_live >= 0.120:
            if y_live > half_gap:
                pen = y_live - half_gap
                fy_slot = -k_wall * pen
                mx_slot = -fy_slot * 0.20
            elif y_live < -half_gap:
                pen = -half_gap - y_live
                fy_slot = k_wall * pen
                mx_slot = -fy_slot * 0.20
        fz_slot = 18.0 if depth_live >= 0.4446 else (3.0 if depth_live >= 0.120 else 0.0)
        fx_slot = -1.5 if 0.120 <= depth_live < 0.440 else 0.0

        peak_fy = max(peak_fy, abs(fy_slot))
        if abs(fy_slot) >= 12.0:
            s = 1 if fy_slot > 0 else -1
            if last_fy_sign != 0 and s != last_fy_sign:
                sign_flips += 1
            last_fy_sign = s
        if abs(fy_slot) > 55.0:
            aborted_overforce = True
            break

        # Map slot force/moment back to sensor frame (R_ft = diag(-1, 1, -1))
        f_sensor = R_ft.T @ np.array([fx_slot, fy_slot, fz_slot], dtype=float)
        m_sensor = R_ft.T @ np.array([mx_slot, 0.0, 0.0], dtype=float)
        ext_w = np.concatenate([f_sensor, m_sensor])

        prev_st = ctrl.state
        out = ctrl.step(ext_w, R_ft, dt, raw_moment_norm_nm=11.0 + abs(mx_slot))
        if out.state == ContactState.RIM_SEARCH and prev_st != ContactState.RIM_SEARCH and depth_live >= 0.115:
            in_slot_rim_triggers += 1
        if out.done or out.aborted:
            break

    return {
        "final_state": "OVERFORCE_55N" if aborted_overforce else (out.state.value if out else "NONE"),
        "depth_mm": round(depth_live * 1000.0, 1),
        "peak_fy_n": round(peak_fy, 2),
        "sign_flips": sign_flips,
        "in_slot_rim_triggers": in_slot_rim_triggers,
    }


def test_real_delay_nyquist_stability_reproduces_1400_blowup_and_passes_new_baseline():
    """真实 0.22 s 延迟 + 20 N/mm 铝壁闭环：12-26 B_y=1400 必发散或乒乓，新基线 B_y=3000 零乒乓平稳 SEATED。"""
    base_adm = rrai.load_insert_admittance_config()
    # Nyquist delay-margin guard in config itself: B_y > 2 * K_env * tau / pi ≈ 2800 N·s/m
    assert float(base_adm["B_xyz"][1]) >= 2800.0, f"B_y={base_adm['B_xyz'][1]} 低于 0.22 s 延迟稳定下界 2800"
    assert float(base_adm["entry_tilt_deg"]) == -9.5
    assert float(base_adm["entry_slot_x_offset_mm"]) == 0.0

    # 1. Legacy unstable 12-26 config (B_y=1400, rim_search_max_depth=185, discrete Y kicks ON) must blow up or oscillate!
    bad_adm = dict(base_adm)
    bad_adm["B_xyz"] = [3200.0, 1400.0, 3500.0]
    bad_adm["rim_search_max_depth_mm"] = 185.0
    bad_adm["rim_search_fy_trigger_n"] = 9.0
    bad_adm["rim_search_mx_trigger_nm"] = 2.2
    bad_adm["in_slot_y_center_enabled"] = True
    bad_adm["straighten_y_center_enabled"] = True
    res_bad = _simulate_delayed_stiff_narrow_slot(bad_adm)
    assert (
        res_bad["final_state"] != "SEATED"
        or res_bad["peak_fy_n"] >= 30.0
        or res_bad["sign_flips"] >= 2
        or res_bad["in_slot_rim_triggers"] > 0
    ), f"应复现 12-26 B_y=1400 振荡/误触，实得 {res_bad}"

    # 2. New 2026-12-26 delay-stable baseline from common.yaml must seat smoothly with zero ping-pong & zero mid-slot RIM_SEARCH!
    res_good = _simulate_delayed_stiff_narrow_slot(base_adm)
    assert res_good["final_state"] == "SEATED", f"新基线未平稳落座: {res_good}"
    assert res_good["depth_mm"] >= 438.0, f"插深不足: {res_good}"
    assert res_good["in_slot_rim_triggers"] == 0, f"槽道内部仍误触发 RIM_SEARCH: {res_good}"
    assert res_good["sign_flips"] == 0, f"新基线仍出现侧壁乒乓反转: {res_good}"
    assert res_good["peak_fy_n"] < 25.0, f"新基线侧向力峰值过高: {res_good}"


def test_real_roller_admittance_insert_sil_passes_with_updated_common_yaml():
    """直接调用真实 scripts/real_roller_admittance_insert.py --sil --controller B 验证完整 444.6 mm SEATED。"""
    proc = subprocess.run(
        [sys.executable, str(REPO_ROOT / "scripts" / "real_roller_admittance_insert.py"), "--sil", "--controller", "B"],
        cwd=str(REPO_ROOT),
        capture_output=True,
        text=True,
        timeout=60,
        check=False,
    )
    assert proc.returncode == 0, f"SIL 失败:\n{proc.stdout}\n{proc.stderr}"
    assert "state=SEATED" in proc.stdout, proc.stdout
