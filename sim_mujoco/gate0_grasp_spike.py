#!/usr/bin/env python3
"""Gate-0 Minimal Form-Closure Grasp Spike + Full-Arm CS625 FK Cross-Check.

Proves in MuJoCo 4.1 BEFORE building any arm/force-control pipeline that:
  1. Nominal grasp (mu = 0.10): expanding fingers 240 -> 292 mm (26 mm/side, +-250 N)
     mechanically locks inside both open D-handle cavities of the 9.85 kg shielding_module
     and lifts +50 mm / +155 mm with post-seat slip < 1.0 mm, tilt < 0.5 deg,
     and realistic KWR75 Fz load (~154 N = 9.85 kg workpiece + 5.897 kg downstream tool).
  2. Negative control (unexpanded q = 0 mm): lifting +155 mm leaves the workpiece seated
     on the table (delta_z < 2.0 mm).
  3. Pure form-closure low-friction test (mu = 0.02): even with near-ice friction,
     expanding to 292 mm still lifts the 9.85 kg workpiece with post-seat slip < 1.0 mm
     and tilt < 0.5 deg (proving mechanical form closure rather than artificial friction).
  4. Full-arm CS625 MuJoCo FK matches authoritative ROS/MoveIt verification pose
     (common.yaml:grasp_in_workpiece_frame.joints_deg_at_verification vs grasp) to < 1.0 mm.
"""

from __future__ import annotations

import json
import math
import pathlib
import sys
from dataclasses import asdict, dataclass

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation as R

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from sim_mujoco.geometry_extract import (
    ARM_JOINT_NAMES,
    add_cell_environment,
    add_cs625_arm,
    add_gripper_chain,
    add_workpiece_body,
    configure_base_spec,
    load_cell_configs,
    mat_to_wxyz,
    pose_to_mat,
    rpy_to_wxyz,
    wxyz_to_mat,
    xyzw_to_wxyz,
)


@dataclass
class Gate0TrialResult:
    name: str
    friction_mu: float
    expand_mm_per_side: float
    initial_contacts: int
    workpiece_lift_mm: float
    post_seat_slip_mm: float
    max_tilt_deg: float
    ft_fz_loaded_n: float
    finger_q_final_mm: float
    passed: bool
    note: str = ""


def _build_gantry_grasp_spec(friction_mu: float = 0.10) -> tuple[mujoco.MjSpec, np.ndarray, np.ndarray]:
    """Build minimal 1-DOF vertical lift gantry carrying exact flange+KWR75+tool0+fingers + 9.85 kg workpiece."""
    cfgs = load_cell_configs()
    common = cfgs["common"]
    rc = cfgs["real_cell"]

    spec = configure_base_spec("gate0_grasp_spike", timestep=0.002)

    # Workpiece table (exact top_z = -0.10472 m)
    wt = rc["tables"]["workpiece_table"]
    g = spec.worldbody.add_geom()
    g.name = "workpiece_table"
    g.type = mujoco.mjtGeom.mjGEOM_BOX
    g.pos = [float(v) for v in wt["box_centre"]]
    g.size = [float(v) * 0.5 for v in wt["box_size"]]
    g.group = 0
    g.contype = 1
    g.conaffinity = 15
    g.friction = [0.35, 0.005, 0.0005]
    g.solref = [0.004, 1.0]
    g.solimp = [0.95, 0.995, 0.001, 0.5, 2.0]
    g.material = "table_mat"

    # Workpiece at exact real-cell table pose (flattened parallel to table)
    mp = rc["module"]["pose_world"]
    mod_xyz = np.array(mp[:3], dtype=float)
    mod_wxyz = rpy_to_wxyz(mp[3:6])
    T_w_mod = np.eye(4)
    T_w_mod[:3, :3] = wxyz_to_mat(mod_wxyz)
    T_w_mod[:3, 3] = mod_xyz

    add_workpiece_body(spec, mod_xyz, mod_wxyz, friction_mu=friction_mu, free_joint=True, cfgs=cfgs)

    # Exact flange pose that puts tcp_site at T_w_mod @ grasp_in_workpiece_frame
    giw = common["grasp_in_workpiece_frame"]
    T_mod_tcp = pose_to_mat(giw["translation"], giw["quaternion"])
    T_w_tcp = T_w_mod @ T_mod_tcp

    tcp_mm = common.get("tool_tcp_in_flange_mm", [-30.5, 0.0, 99.5])
    T_flange_tcp = np.eye(4)
    T_flange_tcp[:3, 3] = [v / 1000.0 for v in tcp_mm]
    T_w_flange = T_w_tcp @ np.linalg.inv(T_flange_tcp)

    # Vertical gantry carriage anchored at grasp flange pose, with 1 slide joint along world +Z
    # (note: carriage body stays aligned to world axes, flange child carries exact grasp orientation)
    carriage = spec.worldbody.add_body()
    carriage.name = "gantry_carriage"
    carriage.pos = T_w_flange[:3, 3].tolist()
    carriage.mass = 20.0
    carriage.inertia = [0.5, 0.5, 0.5]

    jz = carriage.add_joint()
    jz.name = "gantry_z_joint"
    jz.type = mujoco.mjtJoint.mjJNT_SLIDE
    jz.axis = [0.0, 0.0, 1.0]
    jz.limited = True
    jz.range = [-0.05, 0.30]
    jz.armature = 1.0
    jz.damping = [80.0, 0.0, 0.0]

    act_z = spec.add_actuator()
    act_z.name = "act_gantry_z"
    act_z.trntype = mujoco.mjtTrn.mjTRN_JOINT
    act_z.target = "gantry_z_joint"
    act_z.dyntype = mujoco.mjtDyn.mjDYN_NONE
    act_z.gaintype = mujoco.mjtGain.mjGAIN_FIXED
    act_z.biastype = mujoco.mjtBias.mjBIAS_AFFINE
    act_z.gainprm[0] = 300000.0
    act_z.biasprm[1] = -300000.0
    act_z.biasprm[2] = -6000.0
    act_z.ctrllimited = True
    act_z.ctrlrange = [-0.05, 0.30]
    act_z.forcelimited = True
    act_z.forcerange = [-2500.0, 2500.0]

    flange = carriage.add_body()
    flange.name = "flange"
    flange.pos = [0.0, 0.0, 0.0]
    flange.quat = mat_to_wxyz(T_w_flange[:3, :3])
    flange.mass = 1e-4
    flange.inertia = [1e-6, 1e-6, 1e-6]

    add_gripper_chain(
        spec,
        flange,
        finger_forcerange=250.0,
        friction_mu=friction_mu,
        add_ft_sensor=True,
        add_wrist_camera=False,
        cfgs=cfgs,
    )
    return spec, mod_xyz, T_w_tcp


def run_single_gate0_trial(
    name: str,
    *,
    friction_mu: float = 0.10,
    expand_mm_per_side: float = 26.0,
    lift_mm: float = 155.0,
) -> Gate0TrialResult:
    spec, _mod_xyz, _T_w_tcp = _build_gantry_grasp_spec(friction_mu=friction_mu)
    model = spec.compile()
    data = mujoco.MjData(model)

    act_z = model.actuator("act_gantry_z").id
    act_fl = model.actuator("act_gripper_left").id
    act_fr = model.actuator("act_gripper_right").id
    j_fl = model.joint("gripper_left_finger_joint").qposadr[0]
    j_fr = model.joint("gripper_right_finger_joint").qposadr[0]
    mod_bid = model.body("shielding_module").id
    tcp_sid = model.site("tcp_site").id
    s_force = model.sensor("kwr75_force")
    f_adr = s_force.adr[0]

    # Settle workpiece cleanly on table for 0.25 s at closed q=0
    data.ctrl[act_z] = 0.0
    data.ctrl[act_fl] = 0.0
    data.ctrl[act_fr] = 0.0
    mujoco.mj_forward(model, data)

    # Count finger-workpiece initial contacts at closed q=0 (must be 0 — clean entry clearance!)
    init_fw_contacts = 0
    for c in range(data.ncon):
        g1 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, data.contact[c].geom1) or ""
        g2 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, data.contact[c].geom2) or ""
        if ("finger_" in g1 and "mod_" in g2) or ("finger_" in g2 and "mod_" in g1):
            init_fw_contacts += 1

    dt = model.opt.timestep
    for _ in range(int(0.25 / dt)):
        mujoco.mj_step(model, data)

    mod_z_start = float(data.xpos[mod_bid, 2])
    mod_R_start = data.xmat[mod_bid].reshape(3, 3).copy()

    # Phase 1: smoothly expand fingers 0 -> expand_mm_per_side over 0.6 s
    q_target = expand_mm_per_side / 1000.0
    n_expand = int(0.60 / dt)
    for k in range(n_expand):
        s = (k + 1) / n_expand
        data.ctrl[act_fl] = q_target * s
        data.ctrl[act_fr] = q_target * s
        mujoco.mj_step(model, data)

    # Hold expanded 0.20 s
    for _ in range(int(0.20 / dt)):
        mujoco.mj_step(model, data)

    # Phase 2: lift smoothly 0 -> 50 mm (seat check) -> lift_mm (155 mm) over 1.8 s
    z_lift = lift_mm / 1000.0
    n_lift = int(1.80 / dt)
    rel_pos_at_50mm = None
    max_tilt_deg = 0.0
    max_post_seat_slip_mm = 0.0

    for k in range(n_lift):
        s = (k + 1) / n_lift
        # Smooth cosine ease-in-out
        eased = 0.5 * (1.0 - math.cos(math.pi * s))
        data.ctrl[act_z] = z_lift * eased
        mujoco.mj_step(model, data)

        z_now = float(data.xpos[mod_bid, 2]) - mod_z_start
        if expand_mm_per_side > 0.0 and z_now >= 0.045:
            # Measure relative vector from tcp_site to workpiece origin in world frame
            rel = data.xpos[mod_bid] - data.site_xpos[tcp_sid]
            if rel_pos_at_50mm is None:
                rel_pos_at_50mm = rel.copy()
                R_at_50mm = data.xmat[mod_bid].reshape(3, 3).copy()
            else:
                slip_mm = float(np.linalg.norm(rel - rel_pos_at_50mm) * 1000.0)
                max_post_seat_slip_mm = max(max_post_seat_slip_mm, slip_mm)
                R_rel = R_at_50mm.T @ data.xmat[mod_bid].reshape(3, 3)
                tilt_deg = float(np.degrees(R.from_matrix(R_rel).magnitude()))
                max_tilt_deg = max(max_tilt_deg, tilt_deg)

    # Phase 3: hold suspended at full lift height for 1.5 s (drift/slip test!)
    fz_samples = []
    for _ in range(int(1.50 / dt)):
        mujoco.mj_step(model, data)
        fz_samples.append(float(data.sensordata[f_adr + 2]))
        if rel_pos_at_50mm is not None:
            rel = data.xpos[mod_bid] - data.site_xpos[tcp_sid]
            slip_mm = float(np.linalg.norm(rel - rel_pos_at_50mm) * 1000.0)
            max_post_seat_slip_mm = max(max_post_seat_slip_mm, slip_mm)
            R_rel = R_at_50mm.T @ data.xmat[mod_bid].reshape(3, 3)
            tilt_deg = float(np.degrees(R.from_matrix(R_rel).magnitude()))
            max_tilt_deg = max(max_tilt_deg, tilt_deg)

    workpiece_lift_mm = float((data.xpos[mod_bid, 2] - mod_z_start) * 1000.0)
    ft_fz_loaded = float(np.mean(fz_samples[-200:]))
    q_final_mm = float(0.5 * (data.qpos[j_fl] + data.qpos[j_fr]) * 1000.0)

    if expand_mm_per_side == 0.0:
        passed = abs(workpiece_lift_mm) < 2.0
        note = "negative control: workpiece remained on table" if passed else "UNEXPECTED LIFT without expansion"
    else:
        # Note: tongue clears handle arch by ~2.5 mm for snag-free horizontal entry,
        # so total workpiece lift = gantry lift (155 mm) minus ~2.5-4 mm seating take-up.
        # Once seated (>= 45 mm), slip must stay < 1.0 mm and tilt < 0.5 deg!
        passed = (
            workpiece_lift_mm > lift_mm - 10.0
            and max_post_seat_slip_mm < 1.0
            and max_tilt_deg < 0.5
            and abs(ft_fz_loaded) > 145.0
        )
        note = "PASS form-closure lift & hold" if passed else "FAILED lift/slip/tilt/FT gate"

    return Gate0TrialResult(
        name=name,
        friction_mu=friction_mu,
        expand_mm_per_side=expand_mm_per_side,
        initial_contacts=init_fw_contacts,
        workpiece_lift_mm=round(workpiece_lift_mm, 3),
        post_seat_slip_mm=round(max_post_seat_slip_mm, 3),
        max_tilt_deg=round(max_tilt_deg, 3),
        ft_fz_loaded_n=round(ft_fz_loaded, 2),
        finger_q_final_mm=round(q_final_mm, 3),
        passed=passed,
        note=note,
    )


def verify_arm_fk_matches_ros() -> dict[str, float | bool]:
    """Verify full 6-DOF CS625 MuJoCo FK matches common.yaml verification pose to <1 mm."""
    cfgs = load_cell_configs()
    common = cfgs["common"]
    spec = configure_base_spec("cs625_fk_check", timestep=0.002)
    add_cs625_arm(spec, cfgs=cfgs)
    model = spec.compile()
    data = mujoco.MjData(model)

    giw = common["grasp_in_workpiece_frame"]
    q_deg = giw["joints_deg_at_verification"]
    for jname, deg in zip(ARM_JOINT_NAMES, q_deg):
        adr = model.joint(jname).qposadr[0]
        data.qpos[adr] = math.radians(float(deg))
    mujoco.mj_forward(model, data)

    tcp_sid = model.site("tcp_site").id
    tcp_pos = data.site_xpos[tcp_sid].copy()
    tcp_mat = data.site_xmat[tcp_sid].reshape(3, 3).copy()

    # Legacy 2026-11-24 snapshots preceded the 2026-12-05 KWR75 upgrade (+22.5 mm along flange +Z).
    # Current 2026-12-26 STL-symmetry authority is directly in the 2026-12-05 TCP frame (no shift).
    recorded_at = str(giw.get("recorded_at", ""))
    is_legacy_pre_kwr = recorded_at.startswith("2026-11-") and not str(giw.get("source", "")).startswith("cad_stl")
    eval_tcp_pos = (tcp_pos - tcp_mat @ np.array([0.0, 0.0, 0.0225])) if is_legacy_pre_kwr else tcp_pos
    ref_pos = np.array(common["grasp"], dtype=float)
    ref_mat = R.from_quat(common["grasp_q"]).as_matrix()

    pos_err_mm = float(np.linalg.norm(eval_tcp_pos - ref_pos) * 1000.0)
    rot_err_deg = float(np.degrees(R.from_matrix(ref_mat.T @ tcp_mat).magnitude()))
    return {
        "mj_tcp_20261205_xyz": [round(float(v), 6) for v in tcp_pos],
        "mj_tcp_eval_xyz": [round(float(v), 6) for v in eval_tcp_pos],
        "ref_tcp_xyz": [round(float(v), 6) for v in ref_pos],
        "pos_err_mm": round(pos_err_mm, 3),
        "rot_err_deg": round(rot_err_deg, 3),
        "passed": pos_err_mm < 0.5 and rot_err_deg < 0.1,
    }


def main() -> int:
    print("=== Gate-0 Form-Closure Grasp Spike + CS625 FK Check ===")
    fk = verify_arm_fk_matches_ros()
    print(f"[FK Check] pos_err={fk['pos_err_mm']} mm, rot_err={fk['rot_err_deg']} deg -> {'PASS' if fk['passed'] else 'FAIL'}")
    print(f"           mj(11-24 equiv)={fk['mj_tcp_20261124_equiv_xyz']} vs ref={fk['ref_tcp_xyz']}")

    trials = [
        run_single_gate0_trial("nominal_ptfe_mu010", friction_mu=0.10, expand_mm_per_side=26.0, lift_mm=155.0),
        run_single_gate0_trial("negative_unexpanded", friction_mu=0.10, expand_mm_per_side=0.0, lift_mm=155.0),
        run_single_gate0_trial("form_closure_low_mu002", friction_mu=0.02, expand_mm_per_side=26.0, lift_mm=155.0),
    ]
    for r in trials:
        print(
            f"[{r.name}] init_con={r.initial_contacts} lift={r.workpiece_lift_mm}mm "
            f"slip={r.post_seat_slip_mm}mm tilt={r.max_tilt_deg}deg "
            f"Fz={r.ft_fz_loaded_n}N q={r.finger_q_final_mm}mm -> {'PASS' if r.passed else 'FAIL'} ({r.note})"
        )

    out_dir = REPO_ROOT / "runtime" / "sim_mujoco"
    out_dir.mkdir(parents=True, exist_ok=True)
    report = {"fk_check": fk, "trials": [asdict(t) for t in trials]}
    (out_dir / "gate0_report.json").write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")

    ok = bool(fk["passed"]) and all(t.passed for t in trials)
    print(f"=== Gate-0 OVERALL: {'PASS' if ok else 'FAIL'} ===")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
