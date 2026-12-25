#!/usr/bin/env python3
"""Unified 1:1 CS625 MuJoCo 4.1 cell environment for grasping, force control, NBV, and digital twin."""

from __future__ import annotations

import math
import os
import pathlib
import sys
import threading
from typing import Any

os.environ.setdefault("MUJOCO_GL", "osmesa")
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
    add_workpiece_body,
    configure_base_spec,
    load_cell_configs,
    mat_to_pose_xyzw,
    mat_to_wxyz,
    pose_to_mat,
    rpy_to_wxyz,
    wxyz_to_mat,
    wxyz_to_xyzw,
    xyzw_to_wxyz,
)
from sim_mujoco.ik_trajectory import (
    cartesian_linear_trajectory,
    derive_live_insertion_chain,
    get_arm_actuator_indices,
    get_arm_dof_indices,
    get_arm_qpos_indices,
    minimum_jerk_trajectory,
    solve_site_ik,
)


class CS625MuJoCoCell:
    """High-fidelity unified MuJoCo 4.1 simulation cell for CS625 active perception & assembly."""

    def __init__(
        self,
        *,
        workpiece_pose_xyz=None,
        workpiece_pose_rpy=None,
        slot_origin_xyz=None,
        slot_origin_xyzw=None,
        friction_mu: float = 0.10,
        slot_friction_mu: float = 0.12,
        slot_solref: tuple[float, float] = (0.0012, 1.0),
        floor_dz_mm: float = 0.0,
        side_clearance_mm: float = 2.0,
        narrow_x_clearance_mm: float = 1.8,
        add_dynamic_obstacle: bool = False,
        timestep: float = 0.002,
    ):
        self.cfgs = load_cell_configs()
        common = self.cfgs["common"]
        rc = self.cfgs["real_cell"]
        self.floor_dz_mm = float(floor_dz_mm)
        self.slot_floor_z_m = -0.45964 + self.floor_dz_mm / 1000.0
        self.slot_friction_mu = float(slot_friction_mu)
        self.slot_solref = (float(slot_solref[0]), float(slot_solref[1]))

        mp = rc["module"]["pose_world"]
        self.workpiece_init_xyz = (
            np.asarray(workpiece_pose_xyz, dtype=float)
            if workpiece_pose_xyz is not None
            else np.asarray(mp[:3], dtype=float)
        )
        self.workpiece_init_wxyz = (
            rpy_to_wxyz(workpiece_pose_rpy)
            if workpiece_pose_rpy is not None
            else rpy_to_wxyz(mp[3:6])
        )
        self.slot_origin_xyz = (
            np.asarray(slot_origin_xyz, dtype=float)
            if slot_origin_xyz is not None
            else np.asarray(common["slot_origin"], dtype=float)
        )
        self.slot_origin_xyzw = (
            np.asarray(slot_origin_xyzw, dtype=float)
            if slot_origin_xyzw is not None
            else np.asarray(common["slot_origin_q"], dtype=float)
        )

        self.spec = configure_base_spec("cs625_unified_cell", timestep=timestep)
        add_cs625_arm(self.spec, friction_mu=friction_mu, cfgs=self.cfgs)
        add_cell_environment(
            self.spec,
            slot_origin_xyz=self.slot_origin_xyz,
            slot_origin_xyzw=self.slot_origin_xyzw,
            side_clearance_mm=side_clearance_mm,
            narrow_x_clearance_mm=narrow_x_clearance_mm,
            slot_friction_mu=slot_friction_mu,
            slot_solref=self.slot_solref,
            floor_dz_mm=self.floor_dz_mm,
            add_overhead_camera=True,
            add_dynamic_obstacle=add_dynamic_obstacle,
            cfgs=self.cfgs,
        )
        add_workpiece_body(
            self.spec,
            self.workpiece_init_xyz,
            self.workpiece_init_wxyz,
            friction_mu=friction_mu,
            free_joint=True,
            cfgs=self.cfgs,
        )

        self.model = self.spec.compile()
        self.data = mujoco.MjData(self.model)

        self.arm_qpos_idx = get_arm_qpos_indices(self.model)
        self.arm_dof_idx = get_arm_dof_indices(self.model)
        self.arm_act_idx = get_arm_actuator_indices(self.model)
        self.act_fl = self.model.actuator("act_gripper_left").id
        self.act_fr = self.model.actuator("act_gripper_right").id
        self.j_fl = self.model.joint("gripper_left_finger_joint").qposadr[0]
        self.j_fr = self.model.joint("gripper_right_finger_joint").qposadr[0]
        self.mod_jnt_qpos = self.model.joint("shielding_module_free").qposadr[0]
        self.mod_bid = self.model.body("shielding_module").id
        self.tool0_bid = self.model.body("tool0").id
        self.tcp_sid = self.model.site("tcp_site").id
        self.piv_sid = self.model.site("pivot_site").id
        self.ft_sid = self.model.site("ft_sensor_site").id
        self.cam_sid = self.model.site("camera_color_optical_site").id
        self.f_adr = self.model.sensor("kwr75_force").adr[0]
        self.t_adr = self.model.sensor("kwr75_torque").adr[0]
        self._tls = threading.local()
        self._all_renderers: list[mujoco.Renderer] = []

        # Carried-workpiece gravity feedforward (mirrors real CS625 `set_payload --profile workpiece`)
        # Computed strictly in tool0 frame -> applied ONLY to the 6 arm joint actuators so KWR75 FT stays 100% physical!
        self._wp_mass_kg = float(self.cfgs["task_scene"]["module"]["mass_kg"])
        giw = common["grasp_in_workpiece_frame"]
        T_mod_tcp = pose_to_mat(giw["translation"], giw["quaternion"])
        T_tcp_mod = np.linalg.inv(T_mod_tcp)
        tcp_mm = common.get("tool_tcp_in_flange_mm", [-30.5, 0.0, 99.5])
        T_tool0_tcp = np.eye(4)
        T_tool0_tcp[:3, 3] = [tcp_mm[0] / 1000.0, tcp_mm[1] / 1000.0, tcp_mm[2] / 1000.0 - 0.045]
        com_mod = np.array(self.cfgs["task_scene"]["module"]["centre_of_mass_m"], dtype=float)
        self._wp_com_in_tool0 = (T_tool0_tcp @ T_tcp_mod @ np.append(com_mod, 1.0))[:3].copy()
        self._payload_comp_enabled = False
        self._jacp_buf = np.zeros((3, self.model.nv), dtype=float)
        self._mg_gid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "tool0_motor_guard_col")
        self._mod_body_gid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "mod_body_main")

        self.reset()

    @property
    def dt(self) -> float:
        return float(self.model.opt.timestep)

    def standby_joints_rad(self) -> np.ndarray:
        """Authoritative daily dual-table standby pose from config/tasks/common.yaml."""
        obs = (self.cfgs.get("common") or {}).get("observe") or {}
        sb = obs.get("standby_dual_table") or {}
        j_deg = sb.get("joints_deg")
        if isinstance(j_deg, (list, tuple)) and len(j_deg) == 6:
            return np.radians([float(v) for v in j_deg])
        return np.radians([35.0, -55.0, -115.0, -70.0, 115.0, 75.0])

    def reset(self, q_arm_rad: np.ndarray | None = None, finger_q_m: float = 0.0) -> None:
        mujoco.mj_resetData(self.model, self.data)
        self._payload_comp_enabled = False
        if q_arm_rad is None:
            # Align simulation default ready pose with real standby_dual_table from common.yaml
            q_arm_rad = self.standby_joints_rad()
        self.data.qpos[self.arm_qpos_idx] = q_arm_rad
        self.data.ctrl[self.arm_act_idx] = q_arm_rad
        self.data.qpos[self.j_fl] = finger_q_m
        self.data.qpos[self.j_fr] = finger_q_m
        self.data.ctrl[self.act_fl] = finger_q_m
        self.data.ctrl[self.act_fr] = finger_q_m
        self.data.qpos[self.mod_jnt_qpos : self.mod_jnt_qpos + 3] = self.workpiece_init_xyz
        self.data.qpos[self.mod_jnt_qpos + 3 : self.mod_jnt_qpos + 7] = self.workpiece_init_wxyz
        mujoco.mj_forward(self.model, self.data)

    def set_workpiece_pose(self, xyz, wxyz) -> None:
        self.data.qpos[self.mod_jnt_qpos : self.mod_jnt_qpos + 3] = xyz
        self.data.qpos[self.mod_jnt_qpos + 3 : self.mod_jnt_qpos + 7] = wxyz
        self.data.qvel[self.model.joint("shielding_module_free").dofadr[0] : self.model.joint("shielding_module_free").dofadr[0] + 6] = 0.0
        mujoco.mj_forward(self.model, self.data)

    def set_arm_joints_immediate(self, q_rad: np.ndarray, finger_q_m: float | None = None) -> None:
        self.data.qpos[self.arm_qpos_idx] = q_rad
        self.data.ctrl[self.arm_act_idx] = q_rad
        self.data.qvel[self.arm_qpos_idx] = 0.0
        if finger_q_m is not None:
            self.data.qpos[self.j_fl] = finger_q_m
            self.data.qpos[self.j_fr] = finger_q_m
            self.data.ctrl[self.act_fl] = finger_q_m
            self.data.ctrl[self.act_fr] = finger_q_m
        mujoco.mj_forward(self.model, self.data)

    def get_arm_joints(self) -> np.ndarray:
        return self.data.qpos[self.arm_qpos_idx].copy()

    def get_finger_span_mm(self) -> float:
        q_avg = 0.5 * (float(self.data.qpos[self.j_fl]) + float(self.data.qpos[self.j_fr]))
        return 240.0 + 2000.0 * q_avg

    def get_tcp_pose(self) -> tuple[np.ndarray, np.ndarray]:
        return self.data.site_xpos[self.tcp_sid].copy(), self.data.site_xmat[self.tcp_sid].reshape(3, 3).copy()

    def get_pivot_pose(self) -> tuple[np.ndarray, np.ndarray]:
        return self.data.site_xpos[self.piv_sid].copy(), self.data.site_xmat[self.piv_sid].reshape(3, 3).copy()

    def get_ft_site_rot(self) -> np.ndarray:
        return self.data.site_xmat[self.ft_sid].reshape(3, 3).copy()

    def get_camera_optical_pose(self) -> tuple[np.ndarray, np.ndarray]:
        """Return (pos, R_world_cam_ros) for calibrated camera_color_optical_frame (+Z forward, +Y down)."""
        return self.data.site_xpos[self.cam_sid].copy(), self.data.site_xmat[self.cam_sid].reshape(3, 3).copy()

    def get_workpiece_pose(self) -> tuple[np.ndarray, np.ndarray]:
        pos = self.data.xpos[self.mod_bid].copy()
        rot = self.data.xmat[self.mod_bid].reshape(3, 3).copy()
        return pos, rot

    def read_kwr75_raw(self) -> np.ndarray:
        f = self.data.sensordata[self.f_adr : self.f_adr + 3]
        t = self.data.sensordata[self.t_adr : self.t_adr + 3]
        return np.concatenate([f, t]).copy()

    def set_payload_compensation(self, carrying: bool) -> None:
        """Toggle CS625 built-in servo payload feedforward (matches real `set_payload --profile workpiece/empty`)."""
        self._payload_comp_enabled = bool(carrying)

    def get_motor_guard_clearance_mm(self) -> float:
        """Signed clearance (mm) between tool0_motor_guard_col and mod_body_main (< 0 means penetration)."""
        if self._mg_gid < 0 or self._mod_body_gid < 0:
            return 999.0
        dist = mujoco.mj_geomDistance(self.model, self.data, self._mg_gid, self._mod_body_gid, 0.5, None)
        return float(dist * 1000.0)

    def check_motor_guard_collision(self) -> bool:
        """Return True if tool0_motor_guard_col or tool0_housing_col has active contact with workpiece/slot."""
        for c in range(self.data.ncon):
            g1 = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, self.data.contact[c].geom1) or ""
            g2 = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, self.data.contact[c].geom2) or ""
            if ("tool0_" in g1 and ("mod_" in g2 or "slot_" in g2)) or ("tool0_" in g2 and ("mod_" in g1 or "slot_" in g1)):
                if float(self.data.contact[c].dist) < -1e-4:
                    return True
        return False

    def step_physics(self, n_steps: int = 1) -> None:
        """Step MuJoCo physics with industrial arm-joint gravity/payload feedforward (KWR75 stays 100% physical)."""
        f_wp_up = np.array([0.0, 0.0, self._wp_mass_kg * 9.81], dtype=float)
        for _ in range(n_steps):
            tau_ff = self.data.qfrc_bias[self.arm_dof_idx].copy()
            if self._payload_comp_enabled:
                p_com_w = (
                    self.data.xpos[self.tool0_bid]
                    + self.data.xmat[self.tool0_bid].reshape(3, 3) @ self._wp_com_in_tool0
                )
                mujoco.mj_jac(self.model, self.data, self._jacp_buf, None, p_com_w, self.tool0_bid)
                tau_ff = tau_ff + self._jacp_buf[:, self.arm_dof_idx].T @ f_wp_up
            self.data.qfrc_applied[self.arm_dof_idx] = tau_ff
            mujoco.mj_step(self.model, self.data)

    def step_hold(self, duration_s: float) -> None:
        self.step_physics(max(1, int(round(duration_s / self.dt))))

    def command_gripper_span_mm(self, target_span_mm: float, duration_s: float = 0.5) -> float:
        q_start = 0.5 * (float(self.data.ctrl[self.act_fl]) + float(self.data.ctrl[self.act_fr]))
        q_end = float(np.clip((target_span_mm - 240.0) / 2000.0, 0.0, 0.030))
        n = max(1, int(round(duration_s / self.dt)))
        for k in range(n):
            q = q_start + ((k + 1) / n) * (q_end - q_start)
            self.data.ctrl[self.act_fl] = q
            self.data.ctrl[self.act_fr] = q
            self.step_physics(1)
        return self.get_finger_span_mm()

    def execute_joint_trajectory(self, traj: np.ndarray, settle_s: float = 0.05) -> None:
        for q in traj:
            self.data.ctrl[self.arm_act_idx] = q
            self.step_physics(1)
        if settle_s > 0.0:
            self.step_hold(settle_s)

    def move_to_pose_joint(
        self,
        pos: np.ndarray,
        rot: np.ndarray,
        *,
        max_joint_speed_rad_s: float = 0.50,
        mode: str = "sim_relaxed",
        settle_s: float = 0.05,
    ) -> tuple[bool, float]:
        q0 = self.get_arm_joints()
        ik = solve_site_ik(self.model, pos, rot, q_init=q0, mode="real_strict") if mode == "sim_relaxed" else solve_site_ik(self.model, pos, rot, q_init=q0, mode=mode)
        if not ik.success and mode == "sim_relaxed":
            ik = solve_site_ik(self.model, pos, rot, q_init=q0, mode="sim_relaxed")
        if not ik.success:
            return False, 0.0
        traj, dur = minimum_jerk_trajectory(q0, ik.q, max_joint_speed_rad_s=max_joint_speed_rad_s, dt=self.dt)
        self.execute_joint_trajectory(traj, settle_s=settle_s)
        return True, dur + settle_s

    def move_to_pose_cartesian(
        self,
        pos: np.ndarray,
        rot: np.ndarray,
        *,
        linear_speed_m_s: float = 0.06,
        mode: str = "sim_relaxed",
        settle_s: float = 0.05,
    ) -> tuple[bool, float]:
        p0, R0 = self.get_tcp_pose()
        q0 = self.get_arm_joints()
        traj, dur, ok = cartesian_linear_trajectory(
            self.model, q0, p0, R0, pos, rot, linear_speed_m_s=linear_speed_m_s, dt=self.dt, mode=mode
        )
        self.execute_joint_trajectory(traj, settle_s=settle_s)
        return ok, dur + settle_s

    def get_slot_contact_truth(self) -> dict[str, Any]:
        """Extract MuJoCo ground-truth contact label between workpiece and slot fixture."""
        walls = []
        floor_hit = False
        max_pen_mm = 0.0
        for c in range(self.data.ncon):
            g1 = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, self.data.contact[c].geom1) or ""
            g2 = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, self.data.contact[c].geom2) or ""
            if ("mod_" in g1 and "slot_" in g2) or ("mod_" in g2 and "slot_" in g1):
                slot_g = g2 if "slot_" in g2 else g1
                if "floor" in slot_g:
                    floor_hit = True
                else:
                    walls.append(slot_g)
                max_pen_mm = max(max_pen_mm, max(0.0, -float(self.data.contact[c].dist) * 1000.0))

        if floor_hit:
            label = "BOTTOM_CONTACT"
        elif walls:
            label = "WALL_CONTACT"
        else:
            label = "FREE"
        return {"label": label, "walls": sorted(set(walls)), "floor": floor_hit, "max_pen_mm": round(max_pen_mm, 3)}

    def setup_grasped_at_pre_insert(
        self,
        slot_pos_est: np.ndarray | None = None,
        slot_rot_est: np.ndarray | None = None,
        *,
        entry_tilt_deg: float = -10.0,
        extra_height_m: float = 0.015,
    ) -> dict[str, Any]:
        """Deterministically spawn arm + expanded form-closure grasped workpiece right at slot entry."""
        s_pos = self.slot_origin_xyz if slot_pos_est is None else np.asarray(slot_pos_est, dtype=float)
        s_xyzw = self.slot_origin_xyzw if slot_rot_est is None else R.from_matrix(slot_rot_est).as_quat()
        chain = derive_live_insertion_chain(s_pos, s_xyzw, entry_tilt_deg=entry_tilt_deg, extra_height_m=extra_height_m)

        # Compute exact start TCP pose at depth = 0 ALONG the true -10 deg inclined baseline axis!
        # At bottom (depth = 444.6 mm), pivot sits at piv_bottom tilted -10 deg;
        # backing up along the -10 deg axis shifts slot_X by -444.6*tan(10 deg) = -78.4 mm and slot_Z by +444.6 mm,
        # matching common.yaml pre_insert -> insert -> straighten 1:1!
        str_pos, str_rot = chain["straighten"]
        T_str = np.eye(4)
        T_str[:3, :3] = str_rot
        T_str[:3, 3] = str_pos
        s_R = R.from_quat(s_xyzw).as_matrix()

        piv_mm = self.cfgs["common"].get("workpiece_pivot_in_tcp_mm", [-15.5, 0.0, 276.0])
        T_tcp_piv = np.eye(4)
        T_tcp_piv[:3, 3] = [v / 1000.0 for v in piv_mm]
        T_piv_tcp = np.linalg.inv(T_tcp_piv)

        dx_inclined = -0.4446 * math.tan(math.radians(abs(entry_tilt_deg)))
        T_start_base = T_str.copy()
        T_start_base[:3, 3] = str_pos + s_R @ np.array([dx_inclined, 0.0, 0.4446])
        R_tilt = np.eye(4)
        R_tilt[:3, :3] = R.from_euler("y", entry_tilt_deg, degrees=True).as_matrix()
        T_w_tcp = T_start_base @ T_tcp_piv @ R_tilt @ T_piv_tcp

        ik = solve_site_ik(self.model, T_w_tcp[:3, 3], T_w_tcp[:3, :3], mode="sim_relaxed")
        assert ik.success, f"Pre-insert IK failed: {ik}"
        self.set_arm_joints_immediate(ik.q, finger_q_m=0.026)

        # Place workpiece at exact grasped relative pose (T_w_tcp @ inv(T_mod_tcp))
        giw = self.cfgs["common"]["grasp_in_workpiece_frame"]
        T_mod_tcp = pose_to_mat(giw["translation"], giw["quaternion"])
        T_w_mod = T_w_tcp @ np.linalg.inv(T_mod_tcp)
        # Shift workpiece down ~2.4 mm along tool +Z matching finger tongue take-up before taring
        T_w_mod[:3, 3] = T_w_mod[:3, 3] + T_w_tcp[:3, :3] @ np.array([0.0, 0.0, 0.0024])
        self.set_workpiece_pose(T_w_mod[:3, 3], mat_to_wxyz(T_w_mod[:3, :3]))
        self.set_payload_compensation(True)
        self.step_hold(0.40)
        return {
            "start_tcp_pos": T_w_tcp[:3, 3].copy(),
            "start_tcp_rot": T_w_tcp[:3, :3].copy(),
            "straighten_tcp_pos": str_pos,
            "straighten_tcp_rot": str_rot,
            "slot_pos_est": s_pos,
            "slot_rot_est": s_R,
            "tcp_to_pivot_m": np.array([v / 1000.0 for v in piv_mm], dtype=float),
        }

    def render_camera(
        self,
        camera_name: str = "wrist_rgbd",
        *,
        width: int = 640,
        height: int = 480,
        return_depth: bool = True,
        return_seg: bool = False,
    ) -> dict[str, np.ndarray]:
        """Offscreen MuJoCo render returning RGB, metric depth (m), and optional body segmentation."""
        renderer = getattr(self._tls, "renderer", None)
        renderer_wh = getattr(self._tls, "renderer_wh", (0, 0))
        if renderer is None or renderer_wh != (width, height):
            if renderer is not None:
                try:
                    renderer.close()
                except Exception:
                    pass
            renderer = mujoco.Renderer(self.model, height=height, width=width)
            self._tls.renderer = renderer
            self._tls.renderer_wh = (width, height)
            self._all_renderers.append(renderer)

        opt = mujoco.MjvOption()
        opt.geomgroup[:] = 0
        opt.geomgroup[0] = 1  # floor/tables/obstacles
        opt.geomgroup[2] = 1  # high-res visual STLs (hide debug collision boxes group 3!)

        out: dict[str, np.ndarray] = {}
        renderer.disable_depth_rendering()
        renderer.disable_segmentation_rendering()
        renderer.update_scene(self.data, camera=camera_name, scene_option=opt)
        out["rgb"] = renderer.render().copy()

        if return_depth:
            renderer.enable_depth_rendering()
            renderer.update_scene(self.data, camera=camera_name, scene_option=opt)
            out["depth"] = renderer.render().copy()
            renderer.disable_depth_rendering()

        if return_seg:
            renderer.enable_segmentation_rendering()
            renderer.update_scene(self.data, camera=camera_name, scene_option=opt)
            out["seg"] = renderer.render().copy()
            renderer.disable_segmentation_rendering()

        return out

    def close(self) -> None:
        renderer = getattr(self._tls, "renderer", None)
        if renderer is not None:
            try:
                renderer.close()
            except Exception:
                pass
            self._tls.renderer = None
            self._renderer = None
