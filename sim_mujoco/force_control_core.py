#!/usr/bin/env python3
"""Shared pure-Python force-control core for MuJoCo 4.1 and real CS625 transfer.

Implements:
  1. KWR75 online gravity compensation + static tare + Butterworth LPF + latency buffer;
  2. Contact state machine (FREE -> ENTRY_GUIDE -> WEDGE_SLIDE -> BOTTOM_CONTACT ->
     Y_RELIEF -> STRAIGHTEN -> SEATED / JAM_ABORT) with ground-truth confusion tracking;
  3. Piecewise position-based pivot admittance controller about the independent workpiece
     rotation pivot (-46.0, 0.0, 375.5) mm (owner craft rules 1-6: decreasing tilt envelope
     theta_max(z), K_z = 0 zero-stiffness axial tracking, moderate centering K_x/K_y with
     optional k_lat_zero ablation switch, bottom 1.5 deg play & +-1-2 mm Y-relief, plus
     optional Phase 6 variable-damping RL scaling hook alpha_t in [0.4, 2.5]);
  4. Unloaded KWR75 admittance hand-guiding controller (gravity comp + deadband + virtual
     walls + hard <=0.08 m/s Cartesian speed cap + >1 Hz dead-man heartbeat).
"""

from __future__ import annotations

import collections
import enum
import math
import pathlib
from dataclasses import dataclass
from typing import Any, Callable

import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.spatial.transform import Rotation as R


class ContactState(str, enum.Enum):
    FREE = "FREE"
    ENTRY_GUIDE = "ENTRY_GUIDE"
    RIM_SEARCH = "RIM_SEARCH"
    WEDGE_SLIDE = "WEDGE_SLIDE"
    BOTTOM_CONTACT = "BOTTOM_CONTACT"
    Y_RELIEF = "Y_RELIEF"
    STRAIGHTEN = "STRAIGHTEN"
    SEATED = "SEATED"
    JAM_ABORT = "JAM_ABORT"


@dataclass
class GravityCompParams:
    empty_mass_kg: float = 5.897          # downstream of KWR75 (tool0 4.7921 + 2 fingers 1.1048)
    empty_com_sensor_m: tuple[float, float, float] = (0.00754, -0.00023, 0.07151)
    workpiece_mass_kg: float = 9.85
    workpiece_com_sensor_m: tuple[float, float, float] = (-0.07941, -0.00007, 0.13638)
    g: float = 9.81
    lpf_alpha: float = 0.25               # exponential LPF (0..1, higher = faster)


class KWR75WrenchProcessor:
    """Real-time gravity compensation, tare, low-pass filtering, and optional sim delay/noise."""

    def __init__(
        self,
        params: GravityCompParams | None = None,
        *,
        carrying_workpiece: bool = False,
        latency_steps: int = 0,
        noise_force_std_n: float = 0.0,
        noise_torque_std_nm: float = 0.0,
        rng: np.random.Generator | None = None,
    ):
        self.p = params or GravityCompParams()
        self.carrying_workpiece = carrying_workpiece
        self.latency_steps = max(0, int(latency_steps))
        self.noise_force_std_n = float(noise_force_std_n)
        self.noise_torque_std_nm = float(noise_torque_std_nm)
        self.rng = rng or np.random.default_rng(0)

        self._tare_wrench = np.zeros(6, dtype=float)
        self._filtered = np.zeros(6, dtype=float)
        self._initialized = False
        self._buf: collections.deque[np.ndarray] = collections.deque(maxlen=max(1, self.latency_steps + 1))

    def predict_gravity_wrench(self, R_world_sensor: np.ndarray) -> np.ndarray:
        """Predict static gravitational wrench in sensor frame (matching MuJoCo site force/torque sign).

        In MuJoCo, mjSENS_FORCE/TORQUE on child body reports force/torque exerted BY child ON parent
        (or parent-to-child depending on convention); we calibrate sign automatically via tare()
        and track incremental orientation change Delta(R^T g_world) with zero sign ambiguity!
        """
        g_world = np.array([0.0, 0.0, -self.p.g], dtype=float)
        g_sensor = R_world_sensor.T @ g_world

        m1 = self.p.empty_mass_kg
        r1 = np.asarray(self.p.empty_com_sensor_m, dtype=float)
        f = m1 * g_sensor
        tau = np.cross(r1, m1 * g_sensor)
        if self.carrying_workpiece:
            m2 = self.p.workpiece_mass_kg
            r2 = np.asarray(self.p.workpiece_com_sensor_m, dtype=float)
            f = f + m2 * g_sensor
            tau = tau + np.cross(r2, m2 * g_sensor)
        return np.concatenate([f, tau])

    def tare(self, raw_wrench_sensor: np.ndarray, R_world_sensor: np.ndarray) -> None:
        """Zero residual bias in free space at the current orientation."""
        g_pred = self.predict_gravity_wrench(R_world_sensor)
        # Auto-detect sensor sign convention against raw vertical load
        raw_f = np.asarray(raw_wrench_sensor[:3], dtype=float)
        g_f = g_pred[:3]
        dot = float(np.dot(raw_f, g_f))
        self._grav_sign = 1.0 if dot >= 0.0 else -1.0
        self._tare_wrench = np.asarray(raw_wrench_sensor, dtype=float) - self._grav_sign * g_pred
        self._filtered = np.zeros(6, dtype=float)
        self._initialized = True
        self._buf.clear()

    def process(self, raw_wrench_sensor: np.ndarray, R_world_sensor: np.ndarray) -> np.ndarray:
        """Return gravity-compensated external contact wrench [Fx,Fy,Fz,Tx,Ty,Tz] in sensor frame."""
        w = np.asarray(raw_wrench_sensor, dtype=float).copy()
        if self.noise_force_std_n > 0.0:
            w[:3] += self.rng.normal(0.0, self.noise_force_std_n, size=3)
        if self.noise_torque_std_nm > 0.0:
            w[3:] += self.rng.normal(0.0, self.noise_torque_std_nm, size=3)

        if not self._initialized:
            self.tare(w, R_world_sensor)

        g_pred = self._grav_sign * self.predict_gravity_wrench(R_world_sensor)
        # Convert internal sensor reaction wrench into TRUE external force/torque acting ON the tool/workpiece!
        # When self._grav_sign == -1 (MuJoCo mjSENS_FORCE = parent-on-child), an external +Y wall push
        # lowers raw Fy, so multiplying by self._grav_sign recovers positive +F_ext_on_tool!
        ext = self._grav_sign * (w - g_pred - self._tare_wrench)

        # Apply latency queue (models 30-80 ms real RS485 + ROS + servo delay)
        self._buf.append(ext)
        delayed = self._buf[0] if len(self._buf) > self.latency_steps else self._buf[0]

        a = self.p.lpf_alpha
        self._filtered = a * delayed + (1.0 - a) * self._filtered
        return self._filtered.copy()


def transport_wrench_to_pivot(
    wrench_sensor: np.ndarray,
    r_sensor_to_pivot_m: tuple[float, float, float] = (-0.0460, 0.0, 0.3305),
) -> np.ndarray:
    """Transport wrench from ft_sensor_site to independent workpiece rotation pivot (same orientation)."""
    f = wrench_sensor[:3]
    m = wrench_sensor[3:]
    r = np.asarray(r_sensor_to_pivot_m, dtype=float)
    m_pivot = m - np.cross(r, f)
    return np.concatenate([f, m_pivot])


@dataclass
class PivotAdmittanceParams:
    # Nominal insertion geometry (full stroke 444.6 mm)
    stroke_m: float = 0.4446
    entry_tilt_deg: float = -10.0
    bottom_play_tilt_deg: float = -1.5
    nominal_feed_m_s: float = 0.030       # smooth 30 mm/s sim feed (15 s for 444.6 mm!)
    air_lead_depth_m: float = 0.100       # free-air lead-in above slot mouth (0..100 mm)
    air_feed_m_s: float = 0.0             # optional faster free-air feed (0.0 = use nominal_feed_m_s)
    slot_cruise_feed_m_s: float = 0.0     # optional zero-resistance in-slot cruise feed (0.0 = disabled)
    contact_slow_force_n: float = 5.0     # throttle cruise -> nominal_feed_m_s when |F| >= this
    contact_slow_moment_nm: float = 1.5   # throttle cruise -> nominal_feed_m_s when |M_ext| >= this
    deep_slow_depth_m: float = 0.370      # force nominal_feed_m_s at depth >= 370 mm
    max_feed_accel_m_s2: float = 0.025    # smooth feed acceleration ramp (prevents speed-step jerk)
    # Optional slot_frame C2 monotone spline knots: ((depth_mm, dx_mm, dy_mm, tilt_deg), ...)
    # Empty tuple () = straight inclined baseline along entry_tilt_deg.
    nominal_spline_knots: tuple[tuple[float, float, float, float], ...] = ()
    straighten_duration_s: float = 2.20   # sim default 2.2 s; real hardware overrides to >= 12.0 s (0.83 deg/s)
    # 6-DOF admittance parameters (24-core real-lag optimized B; K_z = 0 strictly preserved!)
    M_xyz: tuple[float, float, float] = (8.0, 8.0, 10.0)
    B_xyz: tuple[float, float, float] = (820.0, 1250.0, 726.9)
    K_xyz: tuple[float, float, float] = (19.5, 19.5, 0.0)     # K_z = 0!
    k_lat_zero: bool = False              # Ablation switch: set K_x = K_y = 0
    M_rx: float = 3.0
    B_rx: float = 200.0
    K_rx: float = 1.5
    max_corr_rx_deg: float = 3.5          # +-3.5 deg overdamped roll leveling (lag-stable at 220ms + 32Hz, absorbs +-2.5 deg skew!)
    M_ry: float = 0.45
    B_ry: float = 34.9
    K_ry: float = 7.2
    M_rz: float = 2.0
    B_rz: float = 242.9
    K_rz: float = 20.4
    # Safety & compliance bounds
    desired_fz_n: float = 6.0             # gentle downward seating contact bias (N)
    deadband_f_n: float = 1.8
    deadband_m_nm: float = 0.25
    max_corr_x_m: float = 0.0140          # +14.0 mm max +X compliance (absorbs +-5.5 mm + slot pitch bottom shift!)
    max_corr_x_neg_m: float = 0.0180      # -18.0 mm max -X away from vertical back wall during tilted descent
    max_corr_y_m: float = 0.0260          # +-26.0 mm passive Y compliance (absorbs +-8 mm rim offset + 445*sin(2.5 deg)=19.4 mm roll shift!)
    max_corr_ry_deg: float = 5.0          # +-5.0 deg angular compliance around progressive schedule
    max_corr_rz_deg: float = 1.8          # +-1.8 deg critically-damped yaw alignment so dual rollers stay symmetric!
    # Entry top-rim collision avoidance & lateral search (RIM_SEARCH; dual-channel Fz + Fy/Mx early warning!)
    rim_search_enabled: bool = True
    rim_search_max_depth_m: float = 0.185  # covers top-rim Y impacts (25-75 mm) and upper-roller entry (120-185 mm)
    rim_search_fz_trigger_n: float = 8.5   # 2 consecutive cycles > 8.5 N triggers immediate lift-off & lateral shift
    rim_search_fy_trigger_n: float = 9.0   # coupled lateral rim-wedge early trigger (with |Mx| > rim_search_mx_trigger_nm)
    rim_search_mx_trigger_nm: float = 2.2
    rim_search_min_depth_m: float = 0.020  # ignore <20 mm mid-air startup acceleration inertia (2026-12-24 real fix)
    rim_search_lift_m: float = 0.0050      # 5 mm upward unload (roll frozen)
    rim_search_step_m: float = 0.0025      # 2.5 mm lateral search step per attempt
    rim_search_max_x_m: float = 0.0100     # +-10 mm cumulative X rim search cap
    rim_search_max_y_m: float = 0.0100     # +-10 mm cumulative Y rim search cap (absorbs +-8 mm vision Y error!)
    rim_search_max_attempts: int = 5       # max 5 search retries before safe JAM_ABORT
    # Anti-single-corner bottom leveling gate (holds STRAIGHTEN while one roller hits floor early with |Mx| > 2.5 Nm)
    bottom_level_mx_threshold_nm: float = 2.5
    bottom_level_mx_release_nm: float = 2.0
    bottom_level_max_s: float = 2.0
    bottom_search_feed_m_s: float = 0.0055  # gentle tactile floor search speed (>= 425 mm, lag-safe on rigid Al!)
    # Calibrated KWR75D soft relief thresholds (below 18 N·m linear rating / 22 N·m hard guard):
    soft_relief_fx_n: float = 24.0        # pause entry feed when lateral wall/roller |Fx| > 24 N
    soft_relief_dm_nm: float = 6.5        # pause entry feed when |dM_ext| > 6.5 N·m
    soft_relief_m_raw_nm: float = 17.5    # pause entry feed when |M_raw| > 17.5 N·m
    # In-slot Y-eccentricity 1-2 mm micro-centering & unfrozen STRAIGHTEN Y (anchored to real 203431/171638/183142/114948 traces!)
    in_slot_y_center_enabled: bool = True
    in_slot_y_center_step_m: float = 0.0005      # 0.5 mm/step gentle lateral micro-shift
    in_slot_y_center_max_m: float = 0.0020       # +-2.0 mm in-slot cumulative micro-centering cap
    in_slot_y_center_min_depth_m: float = 0.140  # strictly inside slot channel (distinct from top-rim RIM_SEARCH)
    in_slot_y_center_fy_trigger_n: float = 3.5   # unilateral inner-wall pressure threshold
    in_slot_y_center_fz_trigger_n: float = 8.5   # progressive downward binding threshold
    in_slot_y_center_m_trigger_nm: float = 2.2   # My / Mz drag moment threshold
    straighten_y_center_enabled: bool = True     # unfreeze v_y during STRAIGHTEN + 3-level micro-centering
    straighten_y_center_max_m: float = 0.0020    # +-2.0 mm straighten Y micro-centering cap
    straighten_y_center_m_trigger_nm: float = 2.0  # pause rotation & center Y when |My| > 2.0 N*m
    # Force thresholds & safety guards
    bottom_fz_trigger_n: float = 15.5     # upward floor reaction threshold (signed +Fz in slot frame; rejects mid-channel friction)
    bottom_depth_min_m: float = 0.438     # within 6.6 mm of 444.6 mm physical floor (rejects early 432-437 mm roller-pocket hits)
    max_search_depth_m: float = 0.4536    # allows autonomous tactile bottom search down to -5 mm deeper floor!
    fz_seat_target_n: float = 8.0         # gentle Z-axis seating preload maintained during BOTTOM/Y_RELIEF/STRAIGHTEN
    max_corr_z_up_m: float = 0.0080       # max upward Z relief (+8 mm) while rotating on rigid aluminum floor
    max_corr_z_down_m: float = 0.0080     # max downward Z settle (-8 mm) to tolerate +-4.7 mm slot_origin Z shift
    y_relief_trigger_fy_n: float = 6.0
    y_relief_step_m: float = 0.001        # owner rule #6: 1 mm/step, +-2 mm max
    y_relief_max_m: float = 0.002
    abort_force_n: float = 50.0           # <55 N hardware guard; gives margin over 37-44 N rigid-floor 220ms impact
    abort_torque_nm: float = 18.0
    abort_hold_steps: int = 8
    # Vision->force handoff depth (owner spec: 0-80 mm)
    vision_blend_end_m: float = 0.080

    @classmethod
    def from_common_yaml(
        cls,
        common_path: pathlib.Path | None = None,
        *,
        include_bench_y_bias: bool = False,
        use_spline: bool = True,
        adm_override: dict[str, Any] | None = None,
    ) -> "PivotAdmittanceParams":
        """Single-source factory loading the authoritative 2026-12-28 real baseline from common.yaml:insert_admittance.

        Parameters
        ----------
        include_bench_y_bias:
            Keep the real-cell -0.75 mm systemic Y bias compensation in `nominal_spline_knots` when True
            (for real hardware); zero out the constant Y bias in MuJoCo simulation/RL when False while
            preserving the exact 11-point `(depth, dx, tilt)` physical roller-groove geometry so domain
            randomization injects symmetric +-Y errors without baking a single bench bias into policies.
        """
        if adm_override is not None:
            adm = dict(adm_override)
        else:
            import yaml
            cfg_p = common_path or (pathlib.Path(__file__).resolve().parents[1] / "config" / "tasks" / "common.yaml")
            raw = yaml.safe_load(cfg_p.read_text(encoding="utf-8")) or {}
            adm = dict(raw.get("insert_admittance") or {})

        b_xyz_raw = adm.get("B_xyz") or [4000.0, 3000.0, 1600.0]
        k_xyz_raw = adm.get("K_xyz") or [19.5, 19.5, 0.0]
        knots_raw = adm.get("nominal_spline_knots") or []
        spline_knots: tuple[tuple[float, float, float, float], ...] = ()
        if use_spline and isinstance(knots_raw, list) and len(knots_raw) >= 2:
            spline_knots = tuple(
                (
                    float(row[0]),
                    float(row[1]),
                    float(row[2]) if include_bench_y_bias else 0.0,
                    float(row[3]),
                )
                for row in knots_raw
                if isinstance(row, (list, tuple)) and len(row) >= 4
            )

        eff_tilt = float(np.clip(float(adm.get("entry_tilt_deg", -9.5)), -14.0, -6.0))
        eff_slot_feed = float(np.clip(float(adm.get("slot_feed_mm_s", 2.5)) / 1000.0, 0.001, 0.025))
        eff_air_feed_raw = float(adm.get("air_feed_mm_s", 12.0)) / 1000.0
        eff_cruise_feed_raw = float(adm.get("slot_cruise_feed_mm_s", 16.0)) / 1000.0
        eff_str_dur = float(np.clip(float(adm.get("straighten_duration_s", 11.5)), 5.0, 30.0))

        return cls(
            entry_tilt_deg=eff_tilt,
            nominal_feed_m_s=eff_slot_feed,
            air_lead_depth_m=float(adm.get("air_lead_depth_mm", 100.0)) / 1000.0,
            air_feed_m_s=float(np.clip(eff_air_feed_raw, 0.0, 0.035)) if eff_air_feed_raw > 0.0 else 0.0,
            slot_cruise_feed_m_s=float(np.clip(eff_cruise_feed_raw, 0.0, 0.025)) if eff_cruise_feed_raw > 0.0 else 0.0,
            contact_slow_force_n=float(adm.get("contact_slow_force_n", 5.0)),
            contact_slow_moment_nm=float(adm.get("contact_slow_moment_nm", 1.5)),
            deep_slow_depth_m=float(adm.get("deep_slow_depth_mm", 412.0)) / 1000.0,
            nominal_spline_knots=spline_knots,
            straighten_duration_s=eff_str_dur,
            B_xyz=(float(b_xyz_raw[0]), float(b_xyz_raw[1]), float(b_xyz_raw[2])),
            K_xyz=(float(k_xyz_raw[0]), float(k_xyz_raw[1]), 0.0),  # K_z = 0 strictly preserved!
            k_lat_zero=False,
            B_rx=float(adm.get("B_rx", 450.0)),
            K_rx=float(adm.get("K_rx", 3.0)),
            max_corr_rx_deg=float(adm.get("max_corr_rx_deg", 2.5)),
            max_corr_y_m=float(adm.get("max_corr_y_mm", 26.0)) / 1000.0,
            B_ry=float(adm.get("B_ry", 380.0)),
            K_ry=float(adm.get("K_ry", 7.2)),
            B_rz=float(adm.get("B_rz", 500.0)),
            K_rz=float(adm.get("K_rz", 20.4)),
            deadband_f_n=float(adm.get("deadband_f_n", 2.0)),
            deadband_m_nm=float(adm.get("deadband_m_nm", 0.85)),
            soft_relief_fx_n=float(adm.get("soft_relief_fx_n", 12.0)),
            soft_relief_dm_nm=float(adm.get("soft_relief_dm_nm", 3.5)),
            soft_relief_m_raw_nm=float(adm.get("soft_relief_m_raw_nm", 16.0)),
            rim_search_enabled=bool(adm.get("rim_search_enabled", True)),
            rim_search_max_depth_m=float(adm.get("rim_search_max_depth_mm", 110.0)) / 1000.0,
            rim_search_fz_trigger_n=float(adm.get("rim_search_fz_trigger_n", 10.0)),
            rim_search_fy_trigger_n=float(adm.get("rim_search_fy_trigger_n", 14.0)),
            rim_search_mx_trigger_nm=float(adm.get("rim_search_mx_trigger_nm", 3.0)),
            rim_search_lift_m=float(adm.get("rim_search_lift_mm", 4.0)) / 1000.0,
            rim_search_step_m=float(adm.get("rim_search_step_mm", 2.0)) / 1000.0,
            rim_search_max_x_m=float(adm.get("rim_search_max_x_mm", 10.0)) / 1000.0,
            rim_search_max_y_m=float(adm.get("rim_search_max_y_mm", 8.0)) / 1000.0,
            rim_search_max_attempts=int(adm.get("rim_search_max_attempts", 4)),
            bottom_level_mx_threshold_nm=float(adm.get("bottom_level_mx_threshold_nm", 2.0)),
            bottom_level_mx_release_nm=float(adm.get("bottom_level_mx_release_nm", 1.5)),
            in_slot_y_center_enabled=bool(adm.get("in_slot_y_center_enabled", False)),
            in_slot_y_center_step_m=float(adm.get("in_slot_y_center_step_mm", 0.5)) / 1000.0,
            in_slot_y_center_max_m=float(adm.get("in_slot_y_center_max_mm", 2.0)) / 1000.0,
            in_slot_y_center_min_depth_m=float(adm.get("in_slot_y_center_min_depth_mm", 140.0)) / 1000.0,
            in_slot_y_center_fy_trigger_n=float(adm.get("in_slot_y_center_fy_trigger_n", 3.5)),
            in_slot_y_center_fz_trigger_n=float(adm.get("in_slot_y_center_fz_trigger_n", 8.5)),
            in_slot_y_center_m_trigger_nm=float(adm.get("in_slot_y_center_m_trigger_nm", 2.2)),
            straighten_y_center_enabled=bool(adm.get("straighten_y_center_enabled", False)),
            straighten_y_center_max_m=float(adm.get("straighten_y_center_max_mm", 2.0)) / 1000.0,
            straighten_y_center_m_trigger_nm=float(adm.get("straighten_y_center_m_trigger_nm", 2.0)),
            abort_force_n=float(adm.get("abort_force_n", 50.0)),
        )


@dataclass
class AdmittanceStepOutput:
    target_tcp_pos: np.ndarray
    target_tcp_rot: np.ndarray
    state: ContactState
    depth_m: float
    tilt_deg: float
    corr_xyz_mm: tuple[float, float, float]
    corr_ry_deg: float
    damping_scale: float
    damping_scales_xyz_ry: tuple[float, float, float] = (1.0, 1.0, 1.0)
    damping_scales_xy_z_ry_rxz: tuple[float, float, float, float] = (1.0, 1.0, 1.0, 1.0)
    damping_scales_xy_z_ry_rx_rz: tuple[float, float, float, float, float] = (1.0, 1.0, 1.0, 1.0, 1.0)
    damping_scales_x_y_z_ry_rx_rz: tuple[float, float, float, float, float, float] = (1.0, 1.0, 1.0, 1.0, 1.0, 1.0)
    rim_search_attempts: int = 0
    in_slot_y_center_steps: int = 0
    straighten_y_center_steps: int = 0
    feed_scale: float = 1.0
    discovered_bottom_depth_m: float = 0.0
    contact_class: str = "FREE"           # Decoupled real-time physical contact class: FREE | WALL_CONTACT | BOTTOM_CONTACT | JAM_ABORT
    aborted: bool = False
    abort_reason: str = ""
    done: bool = False


class PivotAdmittanceController:
    """Piecewise position-based admittance about (-46, 0, 375.5) mm for 444.6 mm slot insertion."""

    def __init__(
        self,
        slot_origin_pos: np.ndarray,
        slot_origin_rot: np.ndarray,
        pre_insert_tcp_pos: np.ndarray,
        straighten_tcp_pos: np.ndarray,
        straighten_tcp_rot: np.ndarray,
        tcp_to_pivot_m: np.ndarray,
        params: PivotAdmittanceParams | None = None,
        damping_scale_fn: Callable[[np.ndarray], float] | None = None,
        admittance_policy_fn: Callable[[np.ndarray, float], tuple[float, float, float, float]] | None = None,
    ):
        self.p = params or PivotAdmittanceParams()
        self.slot_pos = np.asarray(slot_origin_pos, dtype=float)
        self.slot_rot = np.asarray(slot_origin_rot, dtype=float)
        self.pre_tcp_pos = np.asarray(pre_insert_tcp_pos, dtype=float)
        self.str_tcp_pos = np.asarray(straighten_tcp_pos, dtype=float)
        self.str_tcp_rot = np.asarray(straighten_tcp_rot, dtype=float)
        self.tcp_to_pivot = np.asarray(tcp_to_pivot_m, dtype=float)
        self.damping_scale_fn = damping_scale_fn
        self.admittance_policy_fn = admittance_policy_fn

        # Compute pivot target at bottom (straighten pose) and top (pre_insert height)
        self.T_tcp_piv = np.eye(4)
        self.T_tcp_piv[:3, 3] = self.tcp_to_pivot
        self.T_piv_tcp = np.eye(4)
        self.T_piv_tcp[:3, 3] = -self.tcp_to_pivot

        self.T_straighten = np.eye(4)
        self.T_straighten[:3, :3] = self.str_tcp_rot
        self.T_straighten[:3, 3] = self.str_tcp_pos
        self.piv_bottom_world = (self.T_straighten @ self.T_tcp_piv)[:3, 3]
        # Exact frame map R_tcp_slot = str_tcp_rot^T @ slot_rot so slot-frame (rx, ry, rz) never flip sign!
        self.R_tcp_slot = self.str_tcp_rot.T @ self.slot_rot

        # Insertion axis is world -Z (slot channel vertical axis); compute nominal vertical depth
        self.z_start_piv = float(self.piv_bottom_world[2] + self.p.stroke_m)
        self.z_bottom_piv = float(self.piv_bottom_world[2])

        # Internal state
        self.state = ContactState.FREE
        self.depth_m = 0.0
        self.discovered_bottom_depth_m = 0.0
        self.e_xyz = np.zeros(3, dtype=float)   # compliance offset in slot frame (m)
        self.v_xyz = np.zeros(3, dtype=float)
        self.e_rx = 0.0                         # roll leveling compliance around slot X (rad, keeps roller axle horizontal!)
        self.v_rx = 0.0
        self.e_ry = 0.0                         # angular compliance around pivot Y (rad)
        self.v_ry = 0.0
        self.e_rz = 0.0                         # yaw compliance around vertical slot Z (rad, dual-roller alignment!)
        self.v_rz = 0.0
        self.tilt_deg = self.p.entry_tilt_deg
        self.last_damping_scale = 1.0
        self.last_alpha_vec = np.ones(6, dtype=float)   # (alpha_x, alpha_y, alpha_z, alpha_ry, alpha_rx, alpha_rz)
        self.last_feed_scale = 1.0
        self._smooth_base_feed = float(self.p.air_feed_m_s if self.p.air_feed_m_s > 0.0 else self.p.nominal_feed_m_s)
        self._overforce_count = 0
        self._bottom_hold_steps = 0
        self._bottom_level_elapsed_s = 0.0
        self._was_unlevel_bottom = False
        self._y_relief_dir = 0.0
        self._y_relief_offset = 0.0
        self._y_relief_steps = 0
        self._straighten_progress = 0.0
        self._bottom_settle_steps = 0
        # In-slot & STRAIGHTEN Y-eccentricity 1-2 mm micro-centering state
        self._inslot_y_cum_m = 0.0
        self._inslot_y_hold = 0
        self._inslot_y_cooldown_s = 0.0
        self._inslot_y_shift_rem_m = 0.0
        self._inslot_y_steps_count = 0
        self._inslot_y_probe_active = False
        self._inslot_y_probe_dir = 1.0
        self._inslot_y_probe_base_metric = 0.0
        self._inslot_y_probe_wait = 0
        self._str_y_anchor_m = 0.0
        self._str_y_anchor_set = False
        self._bot_y_anchor_m = 0.0
        self._bot_y_anchor_set = False
        self._str_y_shift_rem_m = 0.0
        self._str_y_cooldown_s = 0.0
        self._str_y_steps_count = 0
        self._str_y_probe_active = False
        self._str_y_probe_dir = 1.0
        self._str_y_probe_base_metric = 0.0
        self._str_y_probe_wait = 0
        # RIM_SEARCH internal state
        self._rim_hit_hold = 0
        self._rim_search_attempts = 0
        self._rim_substate = ""
        self._rim_lift_target_depth = 0.0
        self._rim_lift_settle_s = 0.0
        self._rim_shift_rem_x = 0.0
        self._rim_shift_rem_y = 0.0
        self._rim_cum_x = 0.0
        self._rim_cum_y = 0.0
        self._rim_slow_until_depth = 0.0
        self._pre_rim_e_rx = 0.0

        # Build monotone cubic PCHIP spline interpolators if nominal_spline_knots are provided
        self._spline_d_min = 0.0
        self._spline_d_max = 0.0
        self._spline_dx: PchipInterpolator | None = None
        self._spline_dy: PchipInterpolator | None = None
        self._spline_tilt: PchipInterpolator | None = None
        if self.p.nominal_spline_knots and len(self.p.nominal_spline_knots) >= 2:
            arr = np.asarray(self.p.nominal_spline_knots, dtype=float)
            order = np.argsort(arr[:, 0])
            arr = arr[order]
            d_mm = arr[:, 0]
            if np.all(np.diff(d_mm) > 0.0):
                self._spline_d_min = float(d_mm[0])
                self._spline_d_max = float(d_mm[-1])
                self._spline_dx = PchipInterpolator(d_mm, arr[:, 1])
                self._spline_dy = PchipInterpolator(d_mm, arr[:, 2])
                self._spline_tilt = PchipInterpolator(d_mm, arr[:, 3])
                self.tilt_deg = float(self._spline_tilt(self._spline_d_min))

    def eval_nominal_spline(self, depth_m: float) -> tuple[float, float, float]:
        """Return (nom_dx_m, nom_dy_m, nom_tilt_deg) in slot_frame at insertion depth_m."""
        if self._spline_dx is None or self._spline_dy is None or self._spline_tilt is None:
            return 0.0, 0.0, float(self.p.entry_tilt_deg)
        d_mm = float(np.clip(depth_m * 1000.0, self._spline_d_min, self._spline_d_max))
        return (
            float(self._spline_dx(d_mm)) / 1000.0,
            float(self._spline_dy(d_mm)) / 1000.0,
            float(self._spline_tilt(d_mm)),
        )

    def nominal_tilt_deg(self, depth_m: float) -> float:
        """Nominal insertion tilt along spline (or constant entry_tilt_deg when no spline knots)."""
        _, _, nom_tilt = self.eval_nominal_spline(depth_m)
        return float(nom_tilt)

    def max_rotational_play_deg(self, depth_m: float) -> float:
        """Owner craft rule #2 (Manual §23 ②): compliant angular play narrows with depth down to +-1.5 deg at bottom."""
        u = float(np.clip(depth_m / max(self.p.stroke_m, 1e-4), 0.0, 1.0))
        return float(3.5 - 2.0 * u)

    def _compose_tcp_from_pivot(
        self,
        depth_m: float,
        tilt_deg: float,
        corr_slot_xyz: np.ndarray,
        yaw_deg: float = 0.0,
        roll_deg: float = 0.0,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Compute TCP pose along the TRUE -10 deg inclined baseline axis + pure rotation about workpiece pivot.

        At depth_m = 0 -> pivot sits at (-stroke*tan(10°), 0, +stroke) above straighten pivot (pre_insert).
        At depth_m = stroke_m -> pivot sits AT straighten pivot (insert_tilted), ready for PURE +10 deg pivot rotation
        with ZERO horizontal X/Y translation inside the tight slot!
        """
        rem_z = self.p.stroke_m - depth_m
        # For depth > stroke_m (deeper unknown floor floor_dz < 0), continue straight down along slot -Z
        # without pushing +X further into the back wall!
        rem_x = -max(0.0, rem_z) * math.tan(math.radians(abs(self.p.entry_tilt_deg)))
        nom_dx_m, nom_dy_m, _ = self.eval_nominal_spline(depth_m)
        T_base = self.T_straighten.copy()
        slot_shift = np.array([rem_x + nom_dx_m + corr_slot_xyz[0], nom_dy_m + corr_slot_xyz[1], rem_z + corr_slot_xyz[2]])
        T_base[:3, 3] = self.str_tcp_pos + self.slot_rot @ slot_shift

        # Conjugate rotation around workpiece bottom-roller pivot (-46, 0, 375.5) mm -> roller axle stays stationary!
        # Map slot-frame (rx, ry, rz) into TCP frame via R_tcp_slot so all 3 rotational compliance axes have exact
        # negative-feedback passivity (avoids TCP diag(-1,+1,-1) sign inversion on X and Z!).
        R_slot_rot = (
            R.from_euler("z", yaw_deg, degrees=True).as_matrix()
            @ R.from_euler("x", roll_deg, degrees=True).as_matrix()
            @ R.from_euler("y", tilt_deg, degrees=True).as_matrix()
        )
        R_tilt = np.eye(4)
        R_tilt[:3, :3] = self.R_tcp_slot @ R_slot_rot @ self.R_tcp_slot.T
        T_cmd = T_base @ self.T_tcp_piv @ R_tilt @ self.T_piv_tcp
        return T_cmd[:3, 3].copy(), T_cmd[:3, :3].copy()

    @staticmethod
    def _deadband(val: float, db: float) -> float:
        if abs(val) <= db:
            return 0.0
        return math.copysign(abs(val) - db, val)

    def step(
        self,
        ext_wrench_sensor: np.ndarray,
        R_world_sensor: np.ndarray,
        dt: float,
        *,
        vision_confidence: float = 0.9,
        raw_moment_norm_nm: float | None = None,
        pause_feed: bool = False,
        feed_throttle: float = 1.0,
    ) -> AdmittanceStepOutput:
        """Advance piecewise admittance one control cycle."""
        # 1. Transform external contact force into slot frame & transport torque to pivot!
        w_piv_sensor = transport_wrench_to_pivot(ext_wrench_sensor)
        f_world = R_world_sensor @ w_piv_sensor[:3]
        m_world = R_world_sensor @ w_piv_sensor[3:]
        f_slot = self.slot_rot.T @ f_world
        m_slot = self.slot_rot.T @ m_world

        # Force magnitude safety guard (requires consecutive hold samples — matching Phase 1 fix!)
        f_mag = float(np.linalg.norm(f_slot))
        m_mag = float(np.linalg.norm(m_slot))
        if f_mag > self.p.abort_force_n or m_mag > self.p.abort_torque_nm:
            self._overforce_count += 1
        else:
            self._overforce_count = 0

        if self._overforce_count >= self.p.abort_hold_steps:
            self.state = ContactState.JAM_ABORT
            pos, rot = self._compose_tcp_from_pivot(
            self.depth_m, self.tilt_deg, self.e_xyz,
            yaw_deg=math.degrees(self.e_rz),
            roll_deg=math.degrees(self.e_rx),
        )
            return AdmittanceStepOutput(
                target_tcp_pos=pos,
                target_tcp_rot=rot,
                state=self.state,
                depth_m=self.depth_m,
                tilt_deg=self.tilt_deg,
                corr_xyz_mm=tuple(round(float(v * 1000.0), 3) for v in self.e_xyz),
                corr_ry_deg=round(math.degrees(self.e_ry), 3),
                damping_scale=self.last_damping_scale,
                contact_class="JAM_ABORT",
                aborted=True,
                abort_reason=f"overforce |F|={f_mag:.1f}N |M|={m_mag:.2f}Nm",
                done=True,
            )

        # 2. Optional Ch. 5.5 passive variable-damping RL policy (strictly preserves M > 0, K_z = 0, passivity!)
        beta_feed = 1.0
        if self.admittance_policy_fn is not None:
            obs_22 = np.concatenate([
                f_slot / 40.0,
                m_slot / 15.0,
                [self.depth_m / max(self.p.stroke_m, 1e-4), math.radians(self.tilt_deg), self.last_damping_scale, vision_confidence],
                self.e_xyz * 100.0,
                [self.e_ry],
                self.v_xyz * 10.0,
                [self.v_ry],
                [self.e_rx, self.e_rz, self.v_rx, self.v_rz],
            ])
            raw_act = self.admittance_policy_fn(obs_22, dt)
            if len(raw_act) >= 7:
                a_x = float(np.clip(raw_act[0], 0.85, 2.50))
                a_y = float(np.clip(raw_act[1], 0.85, 2.50))
                a_z = float(np.clip(raw_act[2], 0.85, 2.50))
                a_ry = float(np.clip(raw_act[3], 0.85, 2.50))
                a_rx = float(np.clip(raw_act[4], 0.70, 2.50))
                a_rz = float(np.clip(raw_act[5], 0.85, 2.50))
                beta_feed = float(np.clip(raw_act[6], 0.35, 1.35))
            elif len(raw_act) == 6:
                a_x = a_y = float(np.clip(raw_act[0], 0.85, 2.50))
                a_z = float(np.clip(raw_act[1], 0.85, 2.50))
                a_ry = float(np.clip(raw_act[2], 0.85, 2.50))
                a_rx = float(np.clip(raw_act[3], 0.70, 2.50))
                a_rz = float(np.clip(raw_act[4], 0.85, 2.50))
                beta_feed = float(np.clip(raw_act[5], 0.35, 1.35))
            elif len(raw_act) == 5:
                a_x = a_y = float(np.clip(raw_act[0], 0.85, 2.50))
                a_z = float(np.clip(raw_act[1], 0.85, 2.50))
                a_ry = float(np.clip(raw_act[2], 0.85, 2.50))
                a_rx = a_rz = float(np.clip(raw_act[3], 0.85, 2.50))
                beta_feed = float(np.clip(raw_act[4], 0.35, 1.35))
            else:
                a_x = a_y = float(np.clip(raw_act[0], 0.85, 2.50))
                a_z = float(np.clip(raw_act[1], 0.85, 2.50))
                a_ry = a_rx = a_rz = float(np.clip(raw_act[2], 0.85, 2.50))
                beta_feed = float(np.clip(raw_act[3], 0.35, 1.35))
            # Enforce Kronander & Billard (2016) passivity rate limit |d(alpha)/dt| <= 4.0 / s
            max_da = 4.0 * dt
            a_x = float(np.clip(a_x, self.last_alpha_vec[0] - max_da, self.last_alpha_vec[0] + max_da))
            a_y = float(np.clip(a_y, self.last_alpha_vec[1] - max_da, self.last_alpha_vec[1] + max_da))
            a_z = float(np.clip(a_z, self.last_alpha_vec[2] - max_da, self.last_alpha_vec[2] + max_da))
            a_ry = float(np.clip(a_ry, self.last_alpha_vec[3] - max_da, self.last_alpha_vec[3] + max_da))
            a_rx = float(np.clip(a_rx, self.last_alpha_vec[4] - max_da, self.last_alpha_vec[4] + max_da))
            a_rz = float(np.clip(a_rz, self.last_alpha_vec[5] - max_da, self.last_alpha_vec[5] + max_da))
            self.last_alpha_vec[:] = [a_x, a_y, a_z, a_ry, a_rx, a_rz]
            alpha_b = float((a_x + a_y + a_z + a_ry + a_rx + a_rz) / 6.0)
        elif self.damping_scale_fn is not None:
            obs = np.concatenate([
                f_slot / 40.0,
                m_slot / 15.0,
                [self.depth_m / max(self.p.stroke_m, 1e-4), math.radians(self.tilt_deg), self.last_damping_scale, vision_confidence],
                self.e_xyz * 100.0,
                [self.e_ry],
                self.v_xyz * 10.0,
                [self.v_ry],
                [self.e_rx, self.e_rz, self.v_rx, self.v_rz],
            ])
            alpha_b = float(np.clip(self.damping_scale_fn(obs), 0.35, 3.00))
            a_x = a_y = a_z = a_ry = a_rx = a_rz = alpha_b
            self.last_alpha_vec[:] = [a_x, a_y, a_z, a_ry, a_rx, a_rz]
        else:
            alpha_b = 1.0
            a_x = a_y = a_z = a_ry = a_rx = a_rz = 1.0
            self.last_alpha_vec[:] = 1.0
        a_xy = 0.5 * (a_x + a_y)
        a_rxz = 0.5 * (a_rx + a_rz)
        self.last_damping_scale = alpha_b
        self.last_feed_scale = beta_feed

        # 3. Deadbanded external forces/torques in slot frame
        # Note sign: in MuJoCo, pushing down on floor produces upward reaction force on workpiece,
        # which loads the sensor with upward +Z force in slot frame -> f_slot[2] > 0 resists descent!
        fx = self._deadband(float(f_slot[0]), self.p.deadband_f_n)
        fy = self._deadband(float(f_slot[1]), self.p.deadband_f_n)
        mx = self._deadband(float(m_slot[0]), self.p.deadband_m_nm)
        my = self._deadband(float(m_slot[1]), self.p.deadband_m_nm)
        mz = self._deadband(float(m_slot[2]), self.p.deadband_m_nm)

        # 4. Vision -> force compliance blending in top 0-80 mm (0.75 floor keeps entry chamfer centering responsive!)
        blend = float(np.clip(self.depth_m / max(self.p.vision_blend_end_m, 1e-4), 0.75, 1.0))

        # 5. Lateral (X, Y decoupled!) and rotational (Rx/Ry/Rz around pivot) admittance integration
        M_x, M_y, M_z = self.p.M_xyz
        B_x = self.p.B_xyz[0] * a_x
        B_y = self.p.B_xyz[1] * a_y
        B_z = self.p.B_xyz[2] * a_z
        K_x, K_y, _K_z = (0.0, 0.0, 0.0) if self.p.k_lat_zero else self.p.K_xyz

        # During STRAIGHTEN, keep heavily-damped X micro-compliance AND UNFREEZE heavily-damped Y micro-compliance
        # (+-straighten_y_center_max_m = +-2.0 mm, <= 4 mm/s) so unilateral side-wall pinch relaxes instead of jamming (203431 fix!).
        if self.state == ContactState.RIM_SEARCH:
            self.v_xyz[:] = 0.0
            self.v_rx = 0.0
            self.v_ry = 0.0
            self.v_rz = 0.0
            self.e_rx = self._pre_rim_e_rx
        elif self.state == ContactState.SEATED:
            self.v_xyz[0] = 0.0
            self.v_xyz[1] = 0.0
        elif self.state == ContactState.BOTTOM_CONTACT:
            # Hold c_x steady during floor impact; keep c_y locked on normal flat contact, but allow slow
            # overdamped (2*B_y, <=3 mm/s, +-2.5 mm) unilateral lug-pinch relief when |Fy|>3.5 N & same-sign |Mx|>1.8 Nm
            # so +-0.8 mm slot_fine Y jitter never jams the left/right lug before STRAIGHTEN (2026-12-28 175343 fix).
            self.v_xyz[0] = 0.0
            if not self._bot_y_anchor_set:
                self._bot_y_anchor_m = float(self.e_xyz[1])
                self._bot_y_anchor_set = True
            unilateral_lug_pinch = (
                abs(float(f_slot[1])) > 3.5
                and abs(float(m_slot[0])) > 1.8
                and (float(f_slot[1]) * float(m_slot[0]) > 0.0)
            )
            if unilateral_lug_pinch:
                f_net_y_bot = self._deadband(float(f_slot[1]), 2.0)
                self.v_xyz[1] = (self.v_xyz[1] + (f_net_y_bot / M_y) * dt) / (1.0 + (2.0 * B_y / M_y) * dt)
                self.v_xyz[1] = float(np.clip(self.v_xyz[1], -0.003, 0.003))
                y_lo_bot = max(-self.p.max_corr_y_m, self._bot_y_anchor_m - 0.0025)
                y_hi_bot = min(self.p.max_corr_y_m, self._bot_y_anchor_m + 0.0025)
                self.e_xyz[1] = float(np.clip(self.e_xyz[1] + self.v_xyz[1] * dt, y_lo_bot, y_hi_bot))
            else:
                self.v_xyz[1] = 0.0
        elif self.state == ContactState.STRAIGHTEN:
            if not self._str_y_anchor_set:
                self._str_y_anchor_m = float(self.e_xyz[1])
                self._str_y_anchor_set = True
            f_net_x = self._deadband(float(f_slot[0]), 4.0)
            self.v_xyz[0] = (self.v_xyz[0] + (f_net_x / M_x) * dt) / (1.0 + (3.5 * B_x / M_x) * dt)
            self.v_xyz[0] = float(np.clip(self.v_xyz[0], -0.006, 0.006))
            self.e_xyz[0] = float(np.clip(self.e_xyz[0] + self.v_xyz[0] * dt, -self.p.max_corr_x_neg_m, self.p.max_corr_x_m))
            if self.p.straighten_y_center_enabled:
                f_net_y_str = self._deadband(float(f_slot[1]), 2.5)
                self.v_xyz[1] = (self.v_xyz[1] + (f_net_y_str / M_y) * dt) / (1.0 + (2.0 * B_y / M_y) * dt)
                self.v_xyz[1] = float(np.clip(self.v_xyz[1], -0.004, 0.004))
                y_lo_str = max(-self.p.max_corr_y_m, self._str_y_anchor_m - self.p.straighten_y_center_max_m)
                y_hi_str = min(self.p.max_corr_y_m, self._str_y_anchor_m + self.p.straighten_y_center_max_m)
                self.e_xyz[1] = float(np.clip(self.e_xyz[1] + self.v_xyz[1] * dt, y_lo_str, y_hi_str))
            else:
                self.v_xyz[1] = 0.0
        else:
            f_net_x = blend * fx - K_x * self.e_xyz[0]
            f_net_y = blend * fy - K_y * self.e_xyz[1]
            # Deep roller-seat shelf escape (d in [360, bottom_depth_min_m)): only nudge Y off a flat shelf
            # when lateral wall force |Fy| is low (<12 N), so we never shove a rolled workpiece into the opposite wall!
            if (
                self.p.rim_search_enabled
                and 0.360 <= self.depth_m < self.p.bottom_depth_min_m
                and float(f_slot[2]) > 9.0
                and abs(float(m_slot[0])) > 1.8
                and abs(float(f_slot[1])) < 12.0
            ):
                f_net_y += -math.copysign(min(0.45 * float(f_slot[2]), 10.0), float(m_slot[0]))
            self.v_xyz[0] = (self.v_xyz[0] + (f_net_x / M_x) * dt) / (1.0 + (B_x / M_x) * dt)
            self.v_xyz[1] = (self.v_xyz[1] + (f_net_y / M_y) * dt) / (1.0 + (B_y / M_y) * dt)
            self.v_xyz[0] = float(np.clip(self.v_xyz[0], -0.05, 0.05))
            self.v_xyz[1] = float(np.clip(self.v_xyz[1], -0.05, 0.05))
            self.e_xyz[0] = float(np.clip(self.e_xyz[0] + self.v_xyz[0] * dt, -self.p.max_corr_x_neg_m, self.p.max_corr_x_m))
            self.e_xyz[1] = float(np.clip(self.e_xyz[1] + self.v_xyz[1] * dt, -self.p.max_corr_y_m, self.p.max_corr_y_m))

        # Full 3-axis rotational admittance around bottom dual-roller axle:
        #   - Rx (roll around slot X): independent alpha_rx low-stiffness leveling keeping dual-roller axle horizontal!
        #     Frozen ONLY during RIM_SEARCH & top-rim entry impacts (depth < rim_search_max_depth_m & Fz > 6.5 N)
        #     so flat top-rim Mx never tips the workpiece crookedly into the mouth; once inside the slot
        #     (depth >= rim_search_max_depth_m), Mx is a true restoring torque and MUST actively level roll!
        #   - Ry (pitch around roller axle): aligns workpiece tilt smoothly with side wedge groove slope!
        #   - Rz (yaw around vertical axis): independent alpha_rz heavy damping preventing deep-slot ping-pong!
        if self.state != ContactState.RIM_SEARCH:
            top_rim_tip_guard = (
                self.p.rim_search_enabled
                and self.depth_m < self.p.rim_search_max_depth_m
                and float(f_slot[2]) > 6.5
            )
            if top_rim_tip_guard:
                self.v_rx = 0.0
            elif self.state in (ContactState.STRAIGHTEN, ContactState.SEATED):
                # Freeze roll (rx) during normal STRAIGHTEN/SEATED (|Mx| <= 4.0 N·m) to eliminate
                # rigid-floor roll bounce, while permitting heavily-damped safety relief if a crooked
                # single corner builds excessive torque (|Mx| > 4.0 N·m).
                mx_relief = self._deadband(float(m_slot[0]), 4.0)
                if abs(mx_relief) > 1e-6:
                    B_rx = self.p.B_rx * a_rx * 2.0
                    m_net_rx = blend * mx_relief - self.p.K_rx * self.e_rx
                    self.v_rx = float(np.clip((self.v_rx + (m_net_rx / self.p.M_rx) * dt) / (1.0 + (B_rx / self.p.M_rx) * dt), -0.025, 0.025))
                    max_rx_rad = math.radians(self.p.max_corr_rx_deg)
                    self.e_rx = float(np.clip(self.e_rx + self.v_rx * dt, -max_rx_rad, max_rx_rad))
                else:
                    self.v_rx = 0.0
            else:
                B_rx = self.p.B_rx * a_rx
                # Slightly wider Mx deadband (0.8 N·m) in free-air entry (<150 mm) prevents zero-drift roll creep
                # while keeping low K_rx free to level roll offsets at the bottom!
                mx_eff = self._deadband(float(m_slot[0]), 0.8) if self.depth_m < 0.15 else mx
                m_net_rx = blend * mx_eff - self.p.K_rx * self.e_rx
                self.v_rx = float(np.clip((self.v_rx + (m_net_rx / self.p.M_rx) * dt) / (1.0 + (B_rx / self.p.M_rx) * dt), -0.045, 0.045))
                max_rx_rad = math.radians(self.p.max_corr_rx_deg)
                self.e_rx = float(np.clip(self.e_rx + self.v_rx * dt, -max_rx_rad, max_rx_rad))

            B_ry = self.p.B_ry * a_ry
            m_net_ry = blend * my - self.p.K_ry * self.e_ry
            self.v_ry = float(np.clip((self.v_ry + (m_net_ry / self.p.M_ry) * dt) / (1.0 + (B_ry / self.p.M_ry) * dt), -0.35, 0.35))
            max_ry_rad = math.radians(min(self.p.max_corr_ry_deg, self.max_rotational_play_deg(self.depth_m)))
            self.e_ry = float(np.clip(self.e_ry + self.v_ry * dt, -max_ry_rad, max_ry_rad))

            if self.state in (ContactState.STRAIGHTEN, ContactState.SEATED):
                self.v_rz = 0.0
            else:
                B_rz = self.p.B_rz * a_rz
                m_net_rz = blend * mz - self.p.K_rz * self.e_rz
                self.v_rz = float(np.clip((self.v_rz + (m_net_rz / self.p.M_rz) * dt) / (1.0 + (B_rz / self.p.M_rz) * dt), -0.25, 0.25))
                max_rz_rad = math.radians(self.p.max_corr_rz_deg)
                self.e_rz = float(np.clip(self.e_rz + self.v_rz * dt, -max_rz_rad, max_rz_rad))

        # Helper: K_z = 0 axial force-regulated Z relief on rigid aluminum floor during BOTTOM_CONTACT/Y_RELIEF/STRAIGHTEN!
        # Regulates upward floor reaction f_slot[2] smoothly around fz_seat_target_n (~8 N), so rotating -1.5 -> 0 deg
        # NEVER crushes an unknown-height rigid floor (zero overforce spikes!) AND settles flush onto the true floor!
        def _step_axial_floor_relief() -> None:
            fz_now = float(f_slot[2])
            if self.state in (ContactState.STRAIGHTEN, ContactState.SEATED):
                # Freeze Z height during normal STRAIGHTEN/SEATED (|f_slot[2]| <= 26 N) so bottom rollers
                # stay seated in the pocket without bobbing; allow bidirectional emergency relief if |Fz| > 26 N
                # while capping upward lift <= 0.20 mm unless severe floor crush (> 36 N).
                if fz_now > 26.0:
                    fz_crush = fz_now - 26.0
                    vz_next = (self.v_xyz[2] + (fz_crush / M_z) * dt) / (1.0 + (B_z / M_z) * dt)
                    self.v_xyz[2] = float(np.clip(vz_next, 0.0, 0.002))
                    # Never step-clamp an already-lifted e_xyz[2] downward when fz_now drops across 36 N!
                    soft_cap = max(float(self.e_xyz[2]), min(self.p.max_corr_z_up_m, 0.00020))
                    z_up_cap = self.p.max_corr_z_up_m if fz_now > 36.0 else soft_cap
                    self.e_xyz[2] = float(
                        np.clip(self.e_xyz[2] + self.v_xyz[2] * dt, -self.p.max_corr_z_down_m, z_up_cap)
                    )
                elif fz_now < -26.0:
                    fz_pull = fz_now + 26.0
                    vz_next = (self.v_xyz[2] + (fz_pull / M_z) * dt) / (1.0 + (B_z / M_z) * dt)
                    self.v_xyz[2] = float(np.clip(vz_next, -0.004, 0.0))
                    self.e_xyz[2] = float(
                        np.clip(self.e_xyz[2] + self.v_xyz[2] * dt, -self.p.max_corr_z_down_m, self.p.max_corr_z_up_m)
                    )
                else:
                    self.v_xyz[2] = 0.0
                return
            # During BOTTOM_CONTACT / Y_RELIEF: keep rollers seated flush in the bottom pocket!
            # Normal contact (Fz <= 28 N) does ZERO upward lift; heavy 220ms floor impact (> 28 N) relieves
            # gently up to +0.40 mm (0.00040 m) so rigid aluminum floor never spikes into abort while staying seated.
            if fz_now > 28.0:
                fz_err = fz_now - 28.0
                vz_next = (self.v_xyz[2] + (fz_err / M_z) * dt) / (1.0 + (B_z / M_z) * dt)
                self.v_xyz[2] = float(np.clip(vz_next, 0.0, 0.0020))
            elif fz_now < self.p.fz_seat_target_n - 2.5 and self.e_xyz[2] > 0.0:
                fz_err = fz_now - self.p.fz_seat_target_n
                vz_next = (self.v_xyz[2] + (fz_err / M_z) * dt) / (1.0 + (B_z / M_z) * dt)
                self.v_xyz[2] = float(np.clip(vz_next, -0.003, 0.0))
            else:
                self.v_xyz[2] = 0.0
            z_bot_cap = min(self.p.max_corr_z_up_m, 0.00040)
            self.e_xyz[2] = float(
                np.clip(self.e_xyz[2] + self.v_xyz[2] * dt, -self.p.max_corr_z_down_m, z_bot_cap)
            )

        # 6. Contact state machine & K_z = 0 axial force-regulated advancement + RIM_SEARCH + autonomous bottom discovery
        done = False
        fz_up_signed = float(f_slot[2])
        if self.state == ContactState.RIM_SEARCH:
            # Active top-rim collision recovery: LIFT 4 mm unload -> SHIFT 2 mm along (-sign(Mx), +sign(Fx)) -> slow re-entry
            if self._rim_substate == "LIFT":
                self.depth_m = max(self._rim_lift_target_depth, self.depth_m - 0.015 * dt)
                if self.depth_m <= self._rim_lift_target_depth + 1e-5:
                    self._rim_lift_settle_s += dt
                    if fz_up_signed < 3.5 or self._rim_lift_settle_s >= 0.08:
                        self._rim_substate = "SHIFT"
            elif self._rim_substate == "SHIFT":
                step_d = 0.012 * dt
                dx_move = float(np.clip(self._rim_shift_rem_x, -step_d, step_d))
                dy_move = float(np.clip(self._rim_shift_rem_y, -step_d, step_d))
                self.e_xyz[0] = float(np.clip(self.e_xyz[0] + dx_move, -self.p.max_corr_x_neg_m, self.p.max_corr_x_m))
                self.e_xyz[1] = float(np.clip(self.e_xyz[1] + dy_move, -self.p.max_corr_y_m, self.p.max_corr_y_m))
                self._rim_cum_x += dx_move
                self._rim_cum_y += dy_move
                self._rim_shift_rem_x -= dx_move
                self._rim_shift_rem_y -= dy_move
                if abs(self._rim_shift_rem_x) < 1e-6 and abs(self._rim_shift_rem_y) < 1e-6:
                    self.state = ContactState.ENTRY_GUIDE
                    self._rim_substate = ""
                    self._rim_hit_hold = 0
                    self._rim_slow_until_depth = self.depth_m + 0.014
        elif self.state in (ContactState.FREE, ContactState.ENTRY_GUIDE, ContactState.WEDGE_SLIDE):
            if self.depth_m < self.p.rim_search_max_depth_m and fz_up_signed < 4.5:
                self._pre_rim_e_rx = self.e_rx

            # Dual-channel entry top-rim impact & lateral wedging detection (covers +-8 mm vision Y error!)
            rim_triggered = False
            rim_fz_hit = fz_up_signed > self.p.rim_search_fz_trigger_n
            rim_lat_hit = (
                abs(float(f_slot[1])) > self.p.rim_search_fy_trigger_n
                and abs(float(m_slot[0])) > self.p.rim_search_mx_trigger_nm
            )
            if (
                self.p.rim_search_enabled
                and self.depth_m >= self.p.rim_search_min_depth_m
                and self.depth_m < self.p.rim_search_max_depth_m
                and (rim_fz_hit or rim_lat_hit)
            ):
                self._rim_hit_hold += 2 if rim_fz_hit else 1
                if self._rim_hit_hold >= 3:
                    self._rim_hit_hold = 0
                    if self._rim_search_attempts >= self.p.rim_search_max_attempts:
                        self.state = ContactState.JAM_ABORT
                        pos_ab, rot_ab = self._compose_tcp_from_pivot(
                            self.depth_m, self.tilt_deg, self.e_xyz,
                            yaw_deg=math.degrees(self.e_rz),
                            roll_deg=math.degrees(self._pre_rim_e_rx),
                        )
                        return AdmittanceStepOutput(
                            target_tcp_pos=pos_ab,
                            target_tcp_rot=rot_ab,
                            state=self.state,
                            depth_m=round(self.depth_m, 5),
                            tilt_deg=round(self.tilt_deg, 3),
                            corr_xyz_mm=tuple(round(float(v * 1000.0), 3) for v in self.e_xyz),
                            corr_ry_deg=round(math.degrees(self.e_ry), 3),
                            damping_scale=round(alpha_b, 3),
                            damping_scales_xyz_ry=(round(a_xy, 3), round(a_z, 3), round(a_ry, 3)),
                            damping_scales_xy_z_ry_rxz=(round(a_xy, 3), round(a_z, 3), round(a_ry, 3), round(a_rxz, 3)),
                            damping_scales_xy_z_ry_rx_rz=(round(a_xy, 3), round(a_z, 3), round(a_ry, 3), round(a_rx, 3), round(a_rz, 3)),
                            rim_search_attempts=self._rim_search_attempts,
                            contact_class="JAM_ABORT",
                            aborted=True,
                            abort_reason=f"rim_search_exhausted({self._rim_search_attempts} tries, d={self.depth_m*1000:.1f}mm Fz={fz_up_signed:.1f}N)",
                            done=True,
                        )
                    # Roll back any rim-induced roll tilt before lifting & shifting sideways into the slot mouth!
                    self.e_rx = self._pre_rim_e_rx
                    self.v_rx = 0.0
                    self.v_xyz[:] = 0.0
                    self._rim_search_attempts += 1
                    fx_hit = float(f_slot[0])
                    fy_hit = float(f_slot[1])
                    mx_hit = float(m_slot[0])
                    step_m = float(self.p.rim_search_step_m)
                    dy_step = 0.0
                    if abs(mx_hit) >= 0.8:
                        dy_step = -math.copysign(step_m, mx_hit)
                    elif abs(fy_hit) >= 1.5:
                        dy_step = math.copysign(step_m, fy_hit)
                    dx_step = math.copysign(step_m, fx_hit) if abs(fx_hit) >= 2.5 else 0.0
                    if dx_step == 0.0 and dy_step == 0.0:
                        fallback_dirs = ((0.0, step_m), (0.0, -step_m), (-step_m, 0.0), (step_m, 0.0))
                        dx_step, dy_step = fallback_dirs[(self._rim_search_attempts - 1) % 4]
                    tgt_cum_x = float(np.clip(self._rim_cum_x + dx_step, -self.p.rim_search_max_x_m, self.p.rim_search_max_x_m))
                    tgt_cum_y = float(np.clip(self._rim_cum_y + dy_step, -self.p.rim_search_max_y_m, self.p.rim_search_max_y_m))
                    self._rim_shift_rem_x = tgt_cum_x - self._rim_cum_x
                    self._rim_shift_rem_y = tgt_cum_y - self._rim_cum_y
                    self._rim_lift_target_depth = max(0.0, self.depth_m - float(self.p.rim_search_lift_m))
                    self._rim_lift_settle_s = 0.0
                    self._rim_substate = "LIFT"
                    self.state = ContactState.RIM_SEARCH
                    rim_triggered = True
            else:
                self._rim_hit_hold = 0

            if not rim_triggered:
                if self.depth_m < 0.050 and f_mag < 3.0:
                    self.state = ContactState.FREE
                elif self.depth_m < 0.120:
                    self.state = ContactState.ENTRY_GUIDE
                else:
                    self.state = ContactState.WEDGE_SLIDE

                # Autonomous tactile bottom discovery (sustained floor reaction + depth dual gate — never rotate in mid-air!):
                tactile_floor_hit = self.depth_m >= self.p.bottom_depth_min_m and fz_up_signed >= self.p.bottom_fz_trigger_n
                tactile_pocket_hit = self.depth_m >= (self.p.bottom_depth_min_m + 0.004) and fz_up_signed >= 12.5 and abs(float(f_slot[0])) >= 5.0
                tactile_hit = tactile_floor_hit or tactile_pocket_hit
                if tactile_hit or self.depth_m >= self.p.max_search_depth_m - 0.0005:
                    self._bottom_hold_steps += 1
                    if fz_up_signed > self.p.fz_seat_target_n + 4.0:
                        _step_axial_floor_relief()
                    if self._bottom_hold_steps >= 6 or self.depth_m >= self.p.max_search_depth_m - 0.0005:
                        self.state = ContactState.BOTTOM_CONTACT
                        self.discovered_bottom_depth_m = float(self.depth_m - self.e_xyz[2])
                        self._bottom_hold_steps = 0
                        self._bottom_settle_steps = 0
                        self._bottom_level_elapsed_s = 0.0
                        self._was_unlevel_bottom = False
                else:
                    self._bottom_hold_steps = 0
                    f_res = max(0.0, fz_up_signed - self.p.desired_fz_n)
                    ext_m_mag = float(np.linalg.norm(ext_wrench_sensor[3:]))
                    # Smooth continuous force/moment-speed curve (zero cliff, decays cleanly to
                    # nominal_feed by 5.0 N / 1.5 N*m so extreme roll/rim impacts never build momentum!)
                    f_blend = float(np.clip(1.0 - max(0.0, f_mag - 2.0) / 3.0, 0.0, 1.0))
                    m_blend = float(np.clip(1.0 - max(0.0, ext_m_mag - 0.5) / 1.0, 0.0, 1.0))
                    free_blend = f_blend * m_blend
                    # Never allow RL beta_feed > 1.0 in the bottom soft-landing zone (>= deep_slow_depth_m = 412 mm)
                    # so a raised aluminum floor (+3 mm) can never be struck faster than nominal baseline B!
                    beta_eff_nom = min(beta_feed, 1.0) if self.depth_m >= self.p.deep_slow_depth_m else beta_feed
                    nom_f = self.p.nominal_feed_m_s * beta_eff_nom
                    if self.p.air_feed_m_s > 0.0 and self.depth_m < self.p.air_lead_depth_m:
                        hi_air = self.p.air_feed_m_s * min(beta_feed, 1.0)
                        target_base_feed = nom_f + free_blend * max(0.0, hi_air - nom_f)
                    elif self.p.slot_cruise_feed_m_s > 0.0 and self.depth_m < self.p.deep_slow_depth_m:
                        hi_cruise = self.p.slot_cruise_feed_m_s * min(beta_feed, 1.15)
                        target_base_feed = nom_f + free_blend * max(0.0, hi_cruise - nom_f)
                    else:
                        target_base_feed = nom_f
                    if self.p.air_feed_m_s > 0.0 or self.p.slot_cruise_feed_m_s > 0.0:
                        if target_base_feed < self._smooth_base_feed:
                            max_dec = max(0.06, 3.0 * self.p.max_feed_accel_m_s2) * dt
                            self._smooth_base_feed = max(target_base_feed, self._smooth_base_feed - max_dec)
                        else:
                            max_inc = max(0.01, self.p.max_feed_accel_m_s2) * dt
                            self._smooth_base_feed = min(target_base_feed, self._smooth_base_feed + max_inc)
                        base_feed = self._smooth_base_feed
                    else:
                        base_feed = target_base_feed
                    if self.depth_m < self._rim_slow_until_depth:
                        base_feed = min(base_feed, 0.004)
                    if self.depth_m >= self.p.bottom_depth_min_m - 0.012:
                        base_feed = min(base_feed, float(self.p.bottom_search_feed_m_s) * min(beta_feed, 1.0))
                    elif self.depth_m >= self.p.bottom_depth_min_m - 0.028:
                        base_feed = min(base_feed, max(0.010, 2.0 * float(self.p.bottom_search_feed_m_s)) * min(beta_feed, 1.0))
                    denom = max(12.0, 22.0 / max(a_z, 0.5))
                    eff_throttle = 0.0 if pause_feed else float(np.clip(feed_throttle, 0.0, 1.0))
                    feed = eff_throttle * base_feed * max(0.05, 1.0 - f_res / denom)
                    raw_m_high = raw_moment_norm_nm is not None and float(raw_moment_norm_nm) > self.p.soft_relief_m_raw_nm
                    if self.depth_m < self.p.bottom_depth_min_m:
                        f_lat = max(abs(float(f_slot[0])), abs(float(f_slot[1])))
                        if f_mag > 6.0:
                            feed *= max(0.22, 1.0 - (f_mag - 6.0) / 18.0)
                        if f_lat > 30.0 or ext_m_mag > self.p.soft_relief_dm_nm + 2.0 or (raw_m_high and ext_m_mag > 4.5):
                            feed = -0.0025
                        elif f_lat > self.p.soft_relief_fx_n or ext_m_mag > self.p.soft_relief_dm_nm:
                            feed = 0.0
                        elif self.depth_m >= 0.360 and fz_up_signed > 12.0 and abs(float(m_slot[0])) > 2.5:
                            # Single-corner early roller-seat/floor hit under heavy roll skew: pause feed while
                            # overdamped e_rx smoothly levels the dual-roller axle horizontally!
                            feed = -0.0015 if fz_up_signed > 18.0 else 0.0
                        elif f_lat > 10.0:
                            feed *= max(0.30, 1.0 - (f_lat - 10.0) / 18.0)
                    if fz_up_signed > 20.0 and self.depth_m < self.p.bottom_depth_min_m:
                        feed = -0.006

                    # Mechanism 1 (2026-12-25): In-slot Y-eccentricity 1-2 mm micro-centering (0.5 mm/step, +-2.0 mm cap)
                    # Handles unilateral inner-wall progressive binding (140..bottom_depth_min_m) with 3-level direction selection!
                    self._inslot_y_cooldown_s = max(0.0, self._inslot_y_cooldown_s - dt)
                    if (
                        self.p.in_slot_y_center_enabled
                        and self.p.in_slot_y_center_min_depth_m <= self.depth_m < min(0.360, self.p.bottom_depth_min_m)
                    ):
                        drag_metric = max(0.0, fz_up_signed) + 2.5 * abs(float(m_slot[1])) + 2.0 * abs(float(m_slot[2]))
                        if abs(self._inslot_y_shift_rem_m) > 1e-6:
                            if abs(float(f_slot[1])) > 14.0 or abs(float(m_slot[0])) > 3.5:
                                self._inslot_y_shift_rem_m = 0.0
                                self._inslot_y_probe_active = False
                            else:
                                # Execute gentle 0.5 mm lateral shift while pausing downward feed (micro-unload if Fz > 14 N)
                                step_y = float(np.clip(self._inslot_y_shift_rem_m, -0.006 * dt, 0.006 * dt))
                                self.e_xyz[1] = float(np.clip(self.e_xyz[1] + step_y, -self.p.max_corr_y_m, self.p.max_corr_y_m))
                                self._inslot_y_cum_m += step_y
                                self._inslot_y_shift_rem_m -= step_y
                                feed = -0.0020 if fz_up_signed > 14.0 else 0.0
                                if abs(self._inslot_y_shift_rem_m) <= 1e-6 and self._inslot_y_probe_active:
                                    self._inslot_y_probe_wait = 4
                        elif self._inslot_y_probe_active and self._inslot_y_probe_wait > 0:
                            self._inslot_y_probe_wait -= 1
                            feed = 0.0
                            if self._inslot_y_probe_wait == 0:
                                self._inslot_y_probe_active = False
                                if drag_metric > 0.85 * self._inslot_y_probe_base_metric:
                                    # First probe direction didn't drop binding -> reverse -1.0 mm (net -0.5 mm opposite side)
                                    rev = -2.0 * self._inslot_y_probe_dir * float(self.p.in_slot_y_center_step_m)
                                    tgt = float(np.clip(self._inslot_y_cum_m + rev, -self.p.in_slot_y_center_max_m, self.p.in_slot_y_center_max_m))
                                    self._inslot_y_shift_rem_m = tgt - self._inslot_y_cum_m
                                    self._inslot_y_steps_count += 1
                                self._inslot_y_cooldown_s = 0.25
                        else:
                            drag_high = (
                                fz_up_signed >= self.p.in_slot_y_center_fz_trigger_n
                                or abs(float(m_slot[1])) >= self.p.in_slot_y_center_m_trigger_nm
                                or abs(float(m_slot[2])) >= self.p.in_slot_y_center_m_trigger_nm
                            )
                            lat_asym = (
                                abs(float(f_slot[1])) >= self.p.in_slot_y_center_fy_trigger_n
                                or abs(float(m_slot[0])) >= 1.8
                                or abs(float(m_slot[2])) >= 1.6
                            )
                            # Anti-double-push & anti-roll-skew guard: only fire discrete Y micro-centering in mid-slot
                            # [140, 360) mm when |Fy| <= 9 N (passive Y not already saturating) and |Mx| <= 2.2 N*m (not roll-skew!)
                            not_roll_or_hard_fy = abs(float(f_slot[1])) <= 9.0 and abs(float(m_slot[0])) <= 2.2
                            if (
                                not_roll_or_hard_fy
                                and self._inslot_y_cooldown_s <= 1e-6
                                and abs(self._inslot_y_cum_m) < self.p.in_slot_y_center_max_m - 1e-5
                                and ((drag_high and lat_asym) or (fz_up_signed >= 12.0 and abs(float(m_slot[1])) >= 1.5))
                            ):
                                self._inslot_y_hold += 1
                                if self._inslot_y_hold >= 3:
                                    self._inslot_y_hold = 0
                                    step_m = float(self.p.in_slot_y_center_step_m)
                                    if abs(float(f_slot[1])) >= 2.5:
                                        dy_cmd = math.copysign(step_m, float(f_slot[1]))
                                        self._inslot_y_probe_active = False
                                    elif abs(float(m_slot[2])) >= 0.6:
                                        dy_cmd = -math.copysign(step_m, float(m_slot[2]))
                                        self._inslot_y_probe_active = False
                                    elif abs(float(m_slot[0])) >= 1.2:
                                        dy_cmd = -math.copysign(step_m, float(m_slot[0]))
                                        self._inslot_y_probe_active = False
                                    else:
                                        self._inslot_y_probe_dir = 1.0 if (self._inslot_y_steps_count % 2 == 0) else -1.0
                                        dy_cmd = self._inslot_y_probe_dir * step_m
                                        self._inslot_y_probe_active = True
                                        self._inslot_y_probe_base_metric = drag_metric
                                    tgt = float(np.clip(self._inslot_y_cum_m + dy_cmd, -self.p.in_slot_y_center_max_m, self.p.in_slot_y_center_max_m))
                                    if abs(tgt - self._inslot_y_cum_m) > 1e-5:
                                        self._inslot_y_shift_rem_m = tgt - self._inslot_y_cum_m
                                        self._inslot_y_steps_count += 1
                                        self._inslot_y_cooldown_s = 0.22
                                        feed = 0.0
                            else:
                                self._inslot_y_hold = 0

                    self.depth_m = float(np.clip(self.depth_m + feed * dt, 0.0, self.p.max_search_depth_m))

                max_allowed_tilt = -6.5 if self.depth_m < self.p.bottom_depth_min_m else +1.5
                nom_tilt = self.nominal_tilt_deg(self.depth_m)
                min_allowed_tilt = max(-14.5, min(self.p.entry_tilt_deg, nom_tilt) - 2.5)
                self.tilt_deg = float(
                    np.clip(
                        nom_tilt + math.degrees(self.e_ry),
                        min_allowed_tilt,
                        max_allowed_tilt,
                    )
                )

        elif self.state == ContactState.BOTTOM_CONTACT:
            _step_axial_floor_relief()
            self._bottom_settle_steps += 1
            mx_abs = abs(float(m_slot[0]))
            # Anti-single-corner leveling gate: when one roller hits floor early (|Mx| > 3.5 Nm),
            # pause straightening so low-stiffness Rx levels both rollers evenly before descending/straightening!
            if mx_abs > self.p.bottom_level_mx_threshold_nm and self._bottom_level_elapsed_s < self.p.bottom_level_max_s:
                self._was_unlevel_bottom = True
                self._bottom_level_elapsed_s += dt
            elif (
                self._was_unlevel_bottom
                and mx_abs <= self.p.bottom_level_mx_release_nm
                and self.depth_m < self.p.stroke_m - 0.004
            ):
                # Roller axle is now level while still >4 mm above full floor depth -> resume gentle seating!
                self._was_unlevel_bottom = False
                self._bottom_hold_steps = 0
                self._bottom_settle_steps = 0
                self.state = ContactState.WEDGE_SLIDE
            elif (
                self._bottom_settle_steps >= 4
                and fz_up_signed < 4.0
                and self.depth_m < self.p.stroke_m - 0.0015
            ):
                # False mid-channel/roller bump (no sustained upward floor reaction yet) -> resume gentle floor search!
                self._bottom_hold_steps = 0
                self._bottom_settle_steps = 0
                self.state = ContactState.WEDGE_SLIDE
            elif (
                self._bottom_settle_steps >= 8
                and fz_up_signed < 24.0
                and (fz_up_signed >= 5.0 or self.depth_m >= self.p.max_search_depth_m - 0.001)
            ):
                if abs(f_slot[1]) > self.p.y_relief_trigger_fy_n:
                    self.state = ContactState.Y_RELIEF
                    self._y_relief_dir = math.copysign(1.0, float(f_slot[1]))
                    self._y_relief_steps = 0
                else:
                    self.state = ContactState.STRAIGHTEN
                    self._straighten_progress = 0.0
                    self._tilt_at_straighten_start = self.tilt_deg
            elif self._bottom_settle_steps >= 18 and (mx_abs <= self.p.bottom_level_mx_threshold_nm or self._bottom_level_elapsed_s >= self.p.bottom_level_max_s):
                self.state = ContactState.STRAIGHTEN
                self._straighten_progress = 0.0
                self._tilt_at_straighten_start = self.tilt_deg

        elif self.state == ContactState.Y_RELIEF:
            _step_axial_floor_relief()
            # Gentle 1 mm/step Y relief (max +-2 mm) to balance left/right 2 mm gaps
            step_rate = 0.006  # 6 mm/s -> 1 mm in 0.16 s
            delta = self._y_relief_dir * step_rate * dt
            new_off = float(np.clip(self._y_relief_offset + delta, -self.p.y_relief_max_m, self.p.y_relief_max_m))
            self.e_xyz[1] = float(np.clip(self.e_xyz[1] + (new_off - self._y_relief_offset), -self.p.max_corr_y_m, self.p.max_corr_y_m))
            self._y_relief_offset = new_off
            self._y_relief_steps += 1
            if abs(f_slot[1]) < 3.0 or abs(self._y_relief_offset) >= self.p.y_relief_max_m - 1e-5 or self._y_relief_steps > int(0.45 / dt):
                self.state = ContactState.STRAIGHTEN
                self._straighten_progress = 0.0
                self._tilt_at_straighten_start = self.tilt_deg

        elif self.state == ContactState.STRAIGHTEN:
            # PURE +10.0 deg rotation around locked bottom workpiece pivot (-10.0 -> 0.00 deg)
            # + Mechanism 2 (2026-12-25): Active 3-level +-2.0 mm Y micro-centering when side-wall pinch raises
            #   |My|/|Mx|/|Mz|/|Fy| during straightening (eliminates 203431 jam at -6.07 deg!).
            # Also fix back_wall_flush to require real back-wall normal force |Fx| >= 16 N (or |Fx|>=10 & |My|>=4.5),
            # so pure unilateral side-wall rubbing |My| NEVER prematurely halts straightening!
            _step_axial_floor_relief()
            if not self._str_y_anchor_set:
                self._str_y_anchor_m = float(self.e_xyz[1])
                self._str_y_anchor_set = True
            self._str_y_cooldown_s = max(0.0, self._str_y_cooldown_s - dt)

            pause_rot_for_y = False
            if self.p.straighten_y_center_enabled and self._straighten_progress < 0.98:
                y_lo_str = max(-self.p.max_corr_y_m, self._str_y_anchor_m - self.p.straighten_y_center_max_m)
                y_hi_str = min(self.p.max_corr_y_m, self._str_y_anchor_m + self.p.straighten_y_center_max_m)
                bind_metric = abs(float(m_slot[1])) + 0.6 * abs(float(m_slot[0])) + 0.6 * abs(float(m_slot[2])) + 0.15 * abs(float(f_slot[1]))
                if abs(self._str_y_shift_rem_m) > 1e-6:
                    step_y = float(np.clip(self._str_y_shift_rem_m, -0.005 * dt, 0.005 * dt))
                    prev_y = float(self.e_xyz[1])
                    self.e_xyz[1] = float(np.clip(prev_y + step_y, y_lo_str, y_hi_str))
                    self._str_y_shift_rem_m -= step_y
                    pause_rot_for_y = True
                    if abs(self._str_y_shift_rem_m) <= 1e-6 and self._str_y_probe_active:
                        self._str_y_probe_wait = 4
                elif self._str_y_probe_active and self._str_y_probe_wait > 0:
                    self._str_y_probe_wait -= 1
                    pause_rot_for_y = True
                    if self._str_y_probe_wait == 0:
                        self._str_y_probe_active = False
                        if bind_metric > 0.80 * self._str_y_probe_base_metric:
                            # Test side didn't drop |My| binding >=20% -> reverse -1.0 mm to opposite side
                            rev = -2.0 * self._str_y_probe_dir * float(self.p.in_slot_y_center_step_m)
                            tgt_y = float(np.clip(self.e_xyz[1] + rev, y_lo_str, y_hi_str))
                            self._str_y_shift_rem_m = tgt_y - float(self.e_xyz[1])
                            self._str_y_steps_count += 1
                        self._str_y_cooldown_s = 0.25
                else:
                    # Trigger active Y micro-centering if side-wall pinch rises while NOT flush on back wall
                    not_back_flush = abs(float(f_slot[0])) < 14.0
                    str_bind = not_back_flush and (
                        abs(float(m_slot[1])) >= self.p.straighten_y_center_m_trigger_nm
                        or abs(float(m_slot[0])) >= 2.5
                        or abs(float(m_slot[2])) >= 2.0
                        or abs(float(f_slot[1])) >= 4.0
                    )
                    y_used = abs(float(self.e_xyz[1]) - self._str_y_anchor_m)
                    if str_bind and self._str_y_cooldown_s <= 1e-6 and y_used < self.p.straighten_y_center_max_m - 1e-5:
                        step_m = float(self.p.in_slot_y_center_step_m)
                        if abs(float(f_slot[1])) >= 2.5:
                            dy_cmd = math.copysign(step_m, float(f_slot[1]))
                            self._str_y_probe_active = False
                        elif abs(float(m_slot[2])) >= 0.6:
                            dy_cmd = -math.copysign(step_m, float(m_slot[2]))
                            self._str_y_probe_active = False
                        elif abs(float(m_slot[0])) >= 1.2:
                            dy_cmd = -math.copysign(step_m, float(m_slot[0]))
                            self._str_y_probe_active = False
                        else:
                            self._str_y_probe_dir = 1.0 if (self._str_y_steps_count % 2 == 0) else -1.0
                            dy_cmd = self._str_y_probe_dir * step_m
                            self._str_y_probe_active = True
                            self._str_y_probe_base_metric = bind_metric
                        tgt_y = float(np.clip(self.e_xyz[1] + dy_cmd, y_lo_str, y_hi_str))
                        if abs(tgt_y - float(self.e_xyz[1])) > 1e-5:
                            self._str_y_shift_rem_m = tgt_y - float(self.e_xyz[1])
                            self._str_y_steps_count += 1
                            self._str_y_cooldown_s = 0.25
                            pause_rot_for_y = True

            back_wall_flush = (
                self._straighten_progress >= 0.78
                and (
                    (abs(self.tilt_deg) <= 1.2 and (abs(float(f_slot[0])) >= 16.0 or (abs(float(f_slot[0])) >= 10.0 and abs(float(m_slot[1])) >= 4.5)))
                    or (abs(self.tilt_deg) <= 2.0 and abs(float(f_slot[0])) >= 22.0)
                )
            )
            if back_wall_flush:
                self._back_flush_steps = getattr(self, "_back_flush_steps", 0) + 1
            else:
                self._back_flush_steps = 0

            if self._straighten_progress < 1.0 and self._back_flush_steps < 4:
                str_dur = max(1.0, float(self.p.straighten_duration_s))
                rate = 0.0 if pause_rot_for_y else (1.0 / str_dur) * float(np.clip(beta_feed, 0.65, 1.25))
                if (
                    not pause_rot_for_y
                    and (
                        abs(my) > 4.0
                        or abs(float(m_slot[0])) > 4.5
                        or abs(float(f_slot[0])) > 12.0
                        or abs(float(f_slot[1])) > 12.0
                        or fz_up_signed > 22.0
                    )
                ):
                    rate *= 0.35
                self._straighten_progress = min(1.0, self._straighten_progress + rate * dt)
                s = self._straighten_progress
                eased = s * s * (3.0 - 2.0 * s)
                start_deg = getattr(self, "_tilt_at_straighten_start", self.p.entry_tilt_deg)
                self.tilt_deg = float((1.0 - eased) * start_deg)
                self._flat_settle_steps = 0
            else:
                # Flat-seat touchdown: hold true wall-aligned angle (do NOT over-rotate past wall!)
                if self._back_flush_steps < 4:
                    self.tilt_deg = 0.0
                self._flat_settle_steps = getattr(self, "_flat_settle_steps", 0) + 1
                if fz_up_signed < 5.0 and self._flat_settle_steps < 20 and self._back_flush_steps < 4:
                    self.e_xyz[2] = float(
                        np.clip(self.e_xyz[2] - 0.005 * dt, -self.p.max_corr_z_down_m, self.p.max_corr_z_up_m)
                    )
                if fz_up_signed >= 5.0 or self._flat_settle_steps >= 20 or self._back_flush_steps >= 4:
                    self.v_xyz[:] = 0.0
                    self.v_ry = 0.0
                    self.discovered_bottom_depth_m = float(self.depth_m - self.e_xyz[2])
                    self.state = ContactState.SEATED
                    done = True

        elif self.state == ContactState.SEATED:
            done = True

        pos, rot = self._compose_tcp_from_pivot(
            self.depth_m, self.tilt_deg, self.e_xyz,
            yaw_deg=math.degrees(self.e_rz),
            roll_deg=math.degrees(self.e_rx),
        )

        # Decoupled real-time physical contact classifier (based on measured contact wrench, NOT depth alone!)
        f_lat = math.hypot(float(f_slot[0]), float(f_slot[1]))
        fz_up = float(f_slot[2])
        my_abs = abs(float(m_slot[1]))
        if (
            self.state in (ContactState.BOTTOM_CONTACT, ContactState.Y_RELIEF, ContactState.STRAIGHTEN, ContactState.SEATED)
            or (self.depth_m >= self.p.bottom_depth_min_m and fz_up >= 10.0)
        ):
            contact_class = "BOTTOM_CONTACT"
        elif f_lat >= 2.2 or my_abs >= 0.35 or fz_up >= 4.5:
            contact_class = "WALL_CONTACT"
        else:
            contact_class = "FREE"

        return AdmittanceStepOutput(
            target_tcp_pos=pos,
            target_tcp_rot=rot,
            state=self.state,
            depth_m=round(self.depth_m, 5),
            tilt_deg=round(self.tilt_deg, 3),
            corr_xyz_mm=tuple(round(float(v * 1000.0), 3) for v in self.e_xyz),
            corr_ry_deg=round(math.degrees(self.e_ry), 3),
            damping_scale=round(alpha_b, 3),
            damping_scales_xyz_ry=(round(a_xy, 3), round(a_z, 3), round(a_ry, 3)),
            damping_scales_xy_z_ry_rxz=(round(a_xy, 3), round(a_z, 3), round(a_ry, 3), round(a_rxz, 3)),
            damping_scales_xy_z_ry_rx_rz=(round(a_xy, 3), round(a_z, 3), round(a_ry, 3), round(a_rx, 3), round(a_rz, 3)),
            damping_scales_x_y_z_ry_rx_rz=(round(a_x, 3), round(a_y, 3), round(a_z, 3), round(a_ry, 3), round(a_rx, 3), round(a_rz, 3)),
            rim_search_attempts=self._rim_search_attempts,
            in_slot_y_center_steps=self._inslot_y_steps_count,
            straighten_y_center_steps=self._str_y_steps_count,
            feed_scale=round(beta_feed, 3),
            discovered_bottom_depth_m=round(self.discovered_bottom_depth_m, 5),
            contact_class=contact_class,
            aborted=False,
            done=done,
        )


# ---------------------------------------------------------------------------
# Unloaded KWR75 Admittance Hand-Guiding Controller
# ---------------------------------------------------------------------------

@dataclass
class HandGuideParams:
    deadband_force_n: float = 3.5         # 3-5 N deadband eliminates zero-drift creep
    deadband_torque_nm: float = 0.30
    M_lin: float = 6.0
    B_lin: float = 160.0                  # smooth, damped human push feel
    M_rot: float = 0.35
    B_rot: float = 12.0
    max_linear_speed_m_s: float = 0.08    # HARD safety cap <= 0.08 m/s
    max_angular_speed_rad_s: float = 0.25
    heartbeat_timeout_s: float = 1.0      # >1 Hz dead-man switch required
    # Virtual safety walls in world frame (m)
    workspace_min_m: tuple[float, float, float] = (0.25, -0.55, 0.12)
    workspace_max_m: tuple[float, float, float] = (1.35, 0.90, 1.15)


@dataclass
class HandGuideOutput:
    active: bool
    target_tcp_pos: np.ndarray
    target_tcp_rot: np.ndarray
    linear_vel_m_s: np.ndarray
    angular_vel_rad_s: np.ndarray
    clamped_by_wall: bool
    status: str


class AdmittanceHandGuide:
    """Unloaded KWR75 hand-guiding controller with virtual walls & dead-man switch."""

    def __init__(self, params: HandGuideParams | None = None):
        self.p = params or HandGuideParams()
        self.v_lin = np.zeros(3, dtype=float)
        self.v_rot = np.zeros(3, dtype=float)
        self.tared = False
        self.carrying_workpiece = False
        self._last_heartbeat_s = -1e9
        self._cmd_pos: np.ndarray | None = None
        self._cmd_rot: np.ndarray | None = None

    def arm(self, current_tcp_pos: np.ndarray, current_tcp_rot: np.ndarray, *, tared: bool, carrying_workpiece: bool) -> tuple[bool, str]:
        if carrying_workpiece:
            return False, "REFUSE: hand-guiding forbidden while carrying 9.85 kg workpiece"
        if not tared:
            return False, "REFUSE: KWR75 must be tared in free space before enabling hand-guiding"
        self.tared = True
        self.carrying_workpiece = False
        self.v_lin[:] = 0.0
        self.v_rot[:] = 0.0
        self._cmd_pos = np.asarray(current_tcp_pos, dtype=float).copy()
        self._cmd_rot = np.asarray(current_tcp_rot, dtype=float).copy()
        return True, "ARMED (waiting for dead-man heartbeat)"

    def heartbeat(self, now_s: float) -> None:
        self._last_heartbeat_s = float(now_s)

    def step(
        self,
        ext_wrench_sensor: np.ndarray,
        R_world_sensor: np.ndarray,
        now_s: float,
        dt: float,
    ) -> HandGuideOutput:
        assert self._cmd_pos is not None and self._cmd_rot is not None
        if self.carrying_workpiece or not self.tared:
            self.v_lin[:] = 0.0
            self.v_rot[:] = 0.0
            return HandGuideOutput(False, self._cmd_pos.copy(), self._cmd_rot.copy(), self.v_lin.copy(), self.v_rot.copy(), False, "DISARMED")

        # Dead-man switch check (>1 Hz)
        if (now_s - self._last_heartbeat_s) > self.p.heartbeat_timeout_s:
            self.v_lin[:] = 0.0
            self.v_rot[:] = 0.0
            return HandGuideOutput(False, self._cmd_pos.copy(), self._cmd_rot.copy(), self.v_lin.copy(), self.v_rot.copy(), False, "DEADMAN_RELEASED")

        f_world = R_world_sensor @ ext_wrench_sensor[:3]
        m_world = R_world_sensor @ ext_wrench_sensor[3:]

        # Isotropic deadband
        f_norm = float(np.linalg.norm(f_world))
        f_eff = np.zeros(3) if f_norm <= self.p.deadband_force_n else f_world * ((f_norm - self.p.deadband_force_n) / f_norm)
        m_norm = float(np.linalg.norm(m_world))
        m_eff = np.zeros(3) if m_norm <= self.p.deadband_torque_nm else m_world * ((m_norm - self.p.deadband_torque_nm) / m_norm)

        # Pure inertia + damping admittance (M dv/dt + B v = F_human)
        a_lin = (f_eff - self.p.B_lin * self.v_lin) / self.p.M_lin
        a_rot = (m_eff - self.p.B_rot * self.v_rot) / self.p.M_rot
        self.v_lin += a_lin * dt
        self.v_rot += a_rot * dt

        # Hard speed caps (<= 0.08 m/s linear!)
        v_mag = float(np.linalg.norm(self.v_lin))
        if v_mag > self.p.max_linear_speed_m_s:
            self.v_lin *= self.p.max_linear_speed_m_s / v_mag
        w_mag = float(np.linalg.norm(self.v_rot))
        if w_mag > self.p.max_angular_speed_rad_s:
            self.v_rot *= self.p.max_angular_speed_rad_s / w_mag

        next_pos = self._cmd_pos + self.v_lin * dt
        lo = np.asarray(self.p.workspace_min_m, dtype=float)
        hi = np.asarray(self.p.workspace_max_m, dtype=float)
        clamped_pos = np.clip(next_pos, lo, hi)
        clamped = bool(np.any(np.abs(clamped_pos - next_pos) > 1e-9))
        if clamped:
            # Zero outward velocity along clamped axes
            for ax in range(3):
                if clamped_pos[ax] != next_pos[ax]:
                    self.v_lin[ax] = 0.0
        self._cmd_pos = clamped_pos

        if np.linalg.norm(self.v_rot) > 1e-6:
            dR = R.from_rotvec(self.v_rot * dt).as_matrix()
            self._cmd_rot = dR @ self._cmd_rot

        return HandGuideOutput(
            active=True,
            target_tcp_pos=self._cmd_pos.copy(),
            target_tcp_rot=self._cmd_rot.copy(),
            linear_vel_m_s=self.v_lin.copy(),
            angular_vel_rad_s=self.v_rot.copy(),
            clamped_by_wall=clamped,
            status="WALL_CLAMPED" if clamped else "GUIDING",
        )
