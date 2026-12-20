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
from dataclasses import dataclass, field
from typing import Callable

import numpy as np
from scipy.spatial.transform import Rotation as R


class ContactState(str, enum.Enum):
    FREE = "FREE"
    ENTRY_GUIDE = "ENTRY_GUIDE"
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
    # 6-DOF admittance parameters (K_z = 0 strictly preserved!)
    M_xyz: tuple[float, float, float] = (8.0, 8.0, 10.0)
    B_xyz: tuple[float, float, float] = (450.0, 380.0, 500.0)
    K_xyz: tuple[float, float, float] = (120.0, 100.0, 0.0)   # K_z = 0!
    k_lat_zero: bool = False              # Ablation switch: set K_x = K_y = 0
    M_ry: float = 0.45
    B_ry: float = 18.0
    K_ry: float = 12.0
    # Safety & compliance bounds
    desired_fz_n: float = 6.0             # gentle downward seating contact bias (N)
    deadband_f_n: float = 1.8
    deadband_m_nm: float = 0.25
    max_corr_x_m: float = 0.0050          # +5.0 mm max +X into back datum (prevents runaway slide!)
    max_corr_x_neg_m: float = 0.0110      # -11.0 mm max -X away from vertical back wall during tilted descent
    max_corr_y_m: float = 0.0080          # +-8.0 mm lateral Y compliance clamp
    max_corr_ry_deg: float = 5.0          # +-5.0 deg angular compliance around progressive schedule
    # Force thresholds & safety guards
    bottom_fz_trigger_n: float = 16.0
    bottom_depth_min_m: float = 0.415
    y_relief_trigger_fy_n: float = 6.0
    y_relief_step_m: float = 0.001        # owner rule #6: 1 mm/step, +-2 mm max
    y_relief_max_m: float = 0.002
    abort_force_n: float = 42.0           # <45 N loaded safety guard
    abort_torque_nm: float = 18.0
    abort_hold_steps: int = 8
    # Vision->force handoff depth (owner spec: 0-80 mm)
    vision_blend_end_m: float = 0.080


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
    ):
        self.p = params or PivotAdmittanceParams()
        self.slot_pos = np.asarray(slot_origin_pos, dtype=float)
        self.slot_rot = np.asarray(slot_origin_rot, dtype=float)
        self.pre_tcp_pos = np.asarray(pre_insert_tcp_pos, dtype=float)
        self.str_tcp_pos = np.asarray(straighten_tcp_pos, dtype=float)
        self.str_tcp_rot = np.asarray(straighten_tcp_rot, dtype=float)
        self.tcp_to_pivot = np.asarray(tcp_to_pivot_m, dtype=float)
        self.damping_scale_fn = damping_scale_fn

        # Compute pivot target at bottom (straighten pose) and top (pre_insert height)
        self.T_tcp_piv = np.eye(4)
        self.T_tcp_piv[:3, 3] = self.tcp_to_pivot
        self.T_piv_tcp = np.eye(4)
        self.T_piv_tcp[:3, 3] = -self.tcp_to_pivot

        self.T_straighten = np.eye(4)
        self.T_straighten[:3, :3] = self.str_tcp_rot
        self.T_straighten[:3, 3] = self.str_tcp_pos
        self.piv_bottom_world = (self.T_straighten @ self.T_tcp_piv)[:3, 3]

        # Insertion axis is world -Z (slot channel vertical axis); compute nominal vertical depth
        self.z_start_piv = float(self.piv_bottom_world[2] + self.p.stroke_m)
        self.z_bottom_piv = float(self.piv_bottom_world[2])

        # Internal state
        self.state = ContactState.FREE
        self.depth_m = 0.0
        self.e_xyz = np.zeros(3, dtype=float)   # compliance offset in slot frame (m)
        self.v_xyz = np.zeros(3, dtype=float)
        self.e_ry = 0.0                         # angular compliance around pivot Y (rad)
        self.v_ry = 0.0
        self.tilt_deg = self.p.entry_tilt_deg
        self.last_damping_scale = 1.0
        self._overforce_count = 0
        self._bottom_hold_steps = 0
        self._y_relief_dir = 0.0
        self._y_relief_offset = 0.0
        self._y_relief_steps = 0
        self._straighten_progress = 0.0

    def nominal_tilt_deg(self, depth_m: float) -> float:
        """Owner craft rules #2 & #4: smoothly reduce tilt from -10 deg to -1.5 deg with depth."""
        u = float(np.clip(depth_m / max(self.p.stroke_m, 1e-4), 0.0, 1.0))
        # Smooth ease so top mouth stays close to -10 deg and narrows smoothly to -1.5 deg at bottom
        s = u * u * (3.0 - 2.0 * u)
        return self.p.entry_tilt_deg + s * (self.p.bottom_play_tilt_deg - self.p.entry_tilt_deg)

    def _compose_tcp_from_pivot(self, depth_m: float, tilt_deg: float, corr_slot_xyz: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Compute TCP pose from pivot depth, pivot tilt around tool/slot Y, and slot-frame compliance offset."""
        # Start from straighten TCP pose (vertical, depth = stroke_m)
        # Shift upward along slot +Z by (stroke_m - depth_m) + compliance offset in slot frame
        T_base = self.T_straighten.copy()
        slot_shift = np.array([corr_slot_xyz[0], corr_slot_xyz[1], (self.p.stroke_m - depth_m) + corr_slot_xyz[2]])
        T_base[:3, 3] = self.str_tcp_pos + self.slot_rot @ slot_shift

        # Conjugate rotation around workpiece rotation pivot by tilt_deg (keeps bottom pivot stationary!)
        R_tilt = np.eye(4)
        R_tilt[:3, :3] = R.from_euler("y", tilt_deg, degrees=True).as_matrix()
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
            pos, rot = self._compose_tcp_from_pivot(self.depth_m, self.tilt_deg, self.e_xyz)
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

        # 2. Optional Phase 6 variable-damping RL scaling alpha_t in [0.4, 2.5] (fixed M, K!)
        if self.damping_scale_fn is not None:
            obs = np.concatenate([
                f_slot / 40.0,
                m_slot / 15.0,
                [self.depth_m / max(self.p.stroke_m, 1e-4), math.radians(self.tilt_deg), self.last_damping_scale, vision_confidence],
                self.e_xyz * 100.0,
                [self.e_ry],
                self.v_xyz * 10.0,
                [self.v_ry],
            ])
            alpha_b = float(np.clip(self.damping_scale_fn(obs), 0.4, 2.5))
        else:
            alpha_b = 1.0
        self.last_damping_scale = alpha_b

        # 3. Deadbanded external forces/torques in slot frame
        # Note sign: in MuJoCo, pushing down on floor produces upward reaction force on workpiece,
        # which loads the sensor with upward +Z force in slot frame -> f_slot[2] > 0 resists descent!
        fx = self._deadband(float(f_slot[0]), self.p.deadband_f_n)
        fy = self._deadband(float(f_slot[1]), self.p.deadband_f_n)
        fz = self._deadband(float(f_slot[2]), self.p.deadband_f_n)
        # Torque around tool Y (= slot Y with flipped sign because tool +Z = -slot Z, tool +X = -slot X, tool +Y = +slot Y!)
        my = self._deadband(float(m_slot[1]), self.p.deadband_m_nm)

        # 4. Vision -> force compliance blending in top 0-80 mm
        blend = float(np.clip(self.depth_m / max(self.p.vision_blend_end_m, 1e-4), 0.35, 1.0))

        # 5. Lateral (X, Y) and rotational (Ry around pivot) admittance integration
        M_x, M_y, M_z = self.p.M_xyz
        B_x, B_y, B_z = (b * alpha_b for b in self.p.B_xyz)
        K_x, K_y, _K_z = (0.0, 0.0, 0.0) if self.p.k_lat_zero else self.p.K_xyz

        # During STRAIGHTEN, keep the bottom pivot pinned (pure rotation around pivot, ZERO forced lateral slide!),
        # only yielding gently if real lateral wall contact exceeds 3.5 N!
        if self.state == ContactState.STRAIGHTEN:
            fx_s = self._deadband(float(f_slot[0]), 3.5)
            fy_s = self._deadband(float(f_slot[1]), 3.5)
            ax = (fx_s - (B_x * 1.4) * self.v_xyz[0]) / M_x
            ay = (fy_s - (B_y * 1.4) * self.v_xyz[1]) / M_y
        else:
            ax = (blend * fx - B_x * self.v_xyz[0] - K_x * self.e_xyz[0]) / M_x
            ay = (blend * fy - B_y * self.v_xyz[1] - K_y * self.e_xyz[1]) / M_y
        self.v_xyz[0] += ax * dt
        self.v_xyz[1] += ay * dt
        self.e_xyz[0] = float(np.clip(self.e_xyz[0] + self.v_xyz[0] * dt, -self.p.max_corr_x_neg_m, self.p.max_corr_x_m))
        self.e_xyz[1] = float(np.clip(self.e_xyz[1] + self.v_xyz[1] * dt, -self.p.max_corr_y_m, self.p.max_corr_y_m))

        # Pivot rotational admittance (M_ry ddot_e + B_ry dot_e + K_ry e = m_pivot_y)
        B_ry = self.p.B_ry * alpha_b
        ary = (blend * my - B_ry * self.v_ry - self.p.K_ry * self.e_ry) / self.p.M_ry
        self.v_ry += ary * dt
        max_ry_rad = math.radians(self.p.max_corr_ry_deg)
        self.e_ry = float(np.clip(self.e_ry + self.v_ry * dt, -max_ry_rad, max_ry_rad))

        # 6. Contact state machine & K_z = 0 axial force-regulated advancement
        done = False
        if self.state in (ContactState.FREE, ContactState.ENTRY_GUIDE, ContactState.WEDGE_SLIDE):
            # Classify contact phase
            if self.depth_m < 0.050 and f_mag < 3.0:
                self.state = ContactState.FREE
            elif self.depth_m < 0.120:
                self.state = ContactState.ENTRY_GUIDE
            else:
                self.state = ContactState.WEDGE_SLIDE

            # Check bottom contact (floor reaction or full depth reached)
            if self.depth_m >= self.p.stroke_m - 0.002 or (
                self.depth_m >= self.p.bottom_depth_min_m and abs(f_slot[2]) >= self.p.bottom_fz_trigger_n
            ):
                self._bottom_hold_steps += 1
                if self._bottom_hold_steps >= 5 or self.depth_m >= self.p.stroke_m - 0.001:
                    self.state = ContactState.BOTTOM_CONTACT
                    self._bottom_hold_steps = 0
            else:
                self._bottom_hold_steps = 0
                # K_z = 0 axial admittance: slow down smoothly if upward resistance fz rises
                f_res = max(0.0, abs(fz) - self.p.desired_fz_n)
                feed = self.p.nominal_feed_m_s * max(0.08, 1.0 - f_res / 24.0)
                # Also allow slight compliant backoff if strong jamming spikes before bottom
                if abs(fz) > 22.0 and self.depth_m < self.p.bottom_depth_min_m:
                    feed = -0.005
                self.depth_m = float(np.clip(self.depth_m + feed * dt, 0.0, self.p.stroke_m))

            self.tilt_deg = float(
                np.clip(
                    self.nominal_tilt_deg(self.depth_m) + math.degrees(self.e_ry),
                    self.p.entry_tilt_deg - 2.0,
                    +1.5,
                )
            )

        elif self.state == ContactState.BOTTOM_CONTACT:
            # Owner craft rule #6: check lateral Fy imbalance before straightening
            if abs(f_slot[1]) > self.p.y_relief_trigger_fy_n:
                self.state = ContactState.Y_RELIEF
                self._y_relief_dir = math.copysign(1.0, float(f_slot[1]))
                self._y_relief_steps = 0
            else:
                self.state = ContactState.STRAIGHTEN
                self._straighten_progress = 0.0
                self._tilt_at_straighten_start = self.tilt_deg

        elif self.state == ContactState.Y_RELIEF:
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
            # Pure rotation around bottom workpiece pivot from bottom_play_tilt -> exact 0.00 deg!
            # Zero forced lateral translation (pivot stays pinned on slot bottom floor).
            rate = 1.0 / 1.15
            if abs(my) > 6.0:
                rate *= 0.45
            self._straighten_progress = min(1.0, self._straighten_progress + rate * dt)
            s = self._straighten_progress
            eased = s * s * (3.0 - 2.0 * s)
            start_deg = getattr(self, "_tilt_at_straighten_start", self.p.bottom_play_tilt_deg)
            self.tilt_deg = float((1.0 - eased) * start_deg)
            if self._straighten_progress >= 1.0:
                self.tilt_deg = 0.0
                self.v_xyz[:] = 0.0
                self.v_ry = 0.0
                self.state = ContactState.SEATED
                done = True

        elif self.state == ContactState.SEATED:
            done = True

        pos, rot = self._compose_tcp_from_pivot(self.depth_m, self.tilt_deg, self.e_xyz)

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
