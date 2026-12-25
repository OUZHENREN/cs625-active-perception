#!/usr/bin/env python3
"""Single-source MuJoCo 4.1 MjSpec builders for the CS625 optical-module assembly cell.

Reads all authoritative mechanical/geometric constants from:
  - config/tasks/common.yaml
  - config/cs625_real_cell_scene.yaml
  - config/handeye/tcp_to_camera.json
  - config/real/camera_intrinsics.json
  - src/cs625_bringup/config/cs625_task_scene.yaml
  - ~/cs625_underlay_jazzy/src/eli_cs_robot_description/config/cs625/*.yaml

Collision geometry uses exact STL-verified multi-primitive decomposition so that:
  1. Both D-handle cavities on shielding_module remain open (true mechanical form-closure);
  2. Both gripper fingers preserve the stepped stop-flange + 24 mm protruding tongue;
  3. Slot fixture preserves the 444.6 mm wedge channel with 1-2 mm narrow-end clearance
     and +-2 mm lateral Y clearance aligned to slot_origin.
"""

from __future__ import annotations

import json
import math
import pathlib
from typing import Any

import mujoco
import numpy as np
import yaml
from scipy.spatial.transform import Rotation as R

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
def _resolve_underlay_desc() -> pathlib.Path:
    cand = pathlib.Path.home() / "cs625_underlay_jazzy" / "src" / "eli_cs_robot_description"
    if cand.exists():
        return cand
    try:
        from ament_index_python.packages import get_package_share_directory
        return pathlib.Path(get_package_share_directory("eli_cs_robot_description"))
    except Exception:
        return cand


UNDERLAY_DESC = _resolve_underlay_desc()
AP_MESH_DIR = REPO_ROOT / "src" / "cs625_ap_description" / "meshes" / "tool"
TASK_MESH_DIR = (
    REPO_ROOT
    / "src"
    / "cs625_simulation"
    / "assets"
    / "cs625_task"
    / "shielding_module"
    / "meshes"
)
SLOT_MESH_DIR = (
    REPO_ROOT
    / "src"
    / "cs625_simulation"
    / "assets"
    / "cs625_real_cell"
    / "slot_fixture"
    / "meshes"
)

ARM_JOINT_NAMES = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)


# ---------------------------------------------------------------------------
# Quaternion & transform helpers (ROS xyzw <-> MuJoCo wxyz)
# ---------------------------------------------------------------------------

def xyzw_to_wxyz(q_xyzw) -> list[float]:
    q = np.asarray(q_xyzw, dtype=float)
    q = q / np.linalg.norm(q)
    return [float(q[3]), float(q[0]), float(q[1]), float(q[2])]


def wxyz_to_xyzw(q_wxyz) -> list[float]:
    q = np.asarray(q_wxyz, dtype=float)
    q = q / np.linalg.norm(q)
    return [float(q[1]), float(q[2]), float(q[3]), float(q[0])]


def rpy_to_wxyz(rpy) -> list[float]:
    q_xyzw = R.from_euler("xyz", rpy, degrees=False).as_quat()
    return xyzw_to_wxyz(q_xyzw)


def mat_to_wxyz(mat: np.ndarray) -> list[float]:
    q_xyzw = R.from_matrix(mat).as_quat()
    return xyzw_to_wxyz(q_xyzw)


def wxyz_to_mat(q_wxyz) -> np.ndarray:
    return R.from_quat(wxyz_to_xyzw(q_wxyz)).as_matrix()


def pose_to_mat(xyz, q_xyzw) -> np.ndarray:
    T = np.eye(4, dtype=float)
    T[:3, :3] = R.from_quat(q_xyzw).as_matrix()
    T[:3, 3] = np.asarray(xyz, dtype=float)
    return T


def mat_to_pose_xyzw(T: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    return T[:3, 3].copy(), R.from_matrix(T[:3, :3]).as_quat()


def full_inertia_from_urdf(ixx: float, ixy: float, ixz: float, iyy: float, iyz: float, izz: float) -> list[float]:
    """MuJoCo body.fullinertia ordering is [Ixx, Iyy, Izz, Ixy, Ixz, Iyz]."""
    return [float(ixx), float(iyy), float(izz), float(ixy), float(ixz), float(iyz)]


def load_cell_configs() -> dict[str, Any]:
    common = yaml.safe_load((REPO_ROOT / "config" / "tasks" / "common.yaml").read_text(encoding="utf-8"))
    real_cell = yaml.safe_load(
        (REPO_ROOT / "config" / "cs625_real_cell_scene.yaml").read_text(encoding="utf-8")
    )["cs625_real_cell_scene"]["ros__parameters"]
    task_scene = yaml.safe_load(
        (REPO_ROOT / "src" / "cs625_bringup" / "config" / "cs625_task_scene.yaml").read_text(encoding="utf-8")
    )["cs625_task_scene"]["ros__parameters"]
    handeye = json.loads((REPO_ROOT / "config" / "handeye" / "tcp_to_camera.json").read_text(encoding="utf-8"))
    intrinsics = json.loads((REPO_ROOT / "config" / "real" / "camera_intrinsics.json").read_text(encoding="utf-8"))
    kin = yaml.safe_load((UNDERLAY_DESC / "config" / "cs625" / "default_kinematics.yaml").read_text(encoding="utf-8"))["kinematics"]
    phys = yaml.safe_load((UNDERLAY_DESC / "config" / "cs625" / "physical_parameters.yaml").read_text(encoding="utf-8"))["inertia_parameters"]
    return {
        "common": common,
        "real_cell": real_cell,
        "task_scene": task_scene,
        "handeye": handeye,
        "intrinsics": intrinsics,
        "kinematics": kin,
        "physical": phys,
    }


# ---------------------------------------------------------------------------
# Spec setup & visual assets
# ---------------------------------------------------------------------------

def configure_base_spec(name: str = "cs625_cell", timestep: float = 0.002) -> mujoco.MjSpec:
    spec = mujoco.MjSpec()
    spec.modelname = name
    spec.compiler.degree = False
    spec.compiler.inertiafromgeom = mujoco.mjtInertiaFromGeom.mjINERTIAFROMGEOM_FALSE
    spec.compiler.boundmass = 1e-4
    spec.compiler.boundinertia = 1e-6

    spec.option.timestep = timestep
    spec.option.gravity = [0.0, 0.0, -9.81]
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 20.0
    spec.option.iterations = 100
    spec.option.ls_iterations = 50
    spec.option.noslip_iterations = 6
    spec.option.noslip_tolerance = 1e-6
    spec.option.tolerance = 1e-9

    # Offscreen rendering & Studio visual settings (1920x1200 supports crisp 4K HiDPI HMI + 1280x960 PS800-E1)
    spec.visual.global_.offwidth = 1920
    spec.visual.global_.offheight = 1200
    spec.visual.global_.azimuth = 140.0
    spec.visual.global_.elevation = -24.0
    spec.visual.map.znear = 0.02
    spec.visual.map.zfar = 20.0
    spec.visual.rgba.haze = [0.15, 0.20, 0.26, 1.0]

    # Floor texture + materials
    tex = spec.add_texture()
    tex.name = "grid_tex"
    tex.type = mujoco.mjtTexture.mjTEXTURE_2D
    tex.builtin = mujoco.mjtBuiltin.mjBUILTIN_CHECKER
    tex.rgb1 = [0.22, 0.25, 0.29]
    tex.rgb2 = [0.18, 0.21, 0.25]
    tex.width = 512
    tex.height = 512
    tex.mark = mujoco.mjtMark.mjMARK_EDGE
    tex.markrgb = [0.35, 0.40, 0.46]

    def _mat(mname, rgba, spec_v=0.35, shininess=0.4, refl=0.0, texname=None):
        m = spec.add_material()
        m.name = mname
        m.rgba = rgba
        m.specular = spec_v
        m.shininess = shininess
        m.reflectance = refl
        if texname:
            m.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB.value] = texname
            m.texrepeat = [12, 12]
        return m

    _mat("floor_mat", [1.0, 1.0, 1.0, 1.0], spec_v=0.1, shininess=0.2, texname="grid_tex")
    _mat("arm_body_mat", [0.88, 0.90, 0.93, 1.0], spec_v=0.5, shininess=0.6)
    _mat("arm_accent_mat", [0.16, 0.36, 0.62, 1.0], spec_v=0.5, shininess=0.5)
    _mat("tool_metal_mat", [0.74, 0.78, 0.84, 1.0], spec_v=0.7, shininess=0.7)
    _mat("ft_sensor_mat", [0.22, 0.26, 0.32, 1.0], spec_v=0.6, shininess=0.6)
    _mat("ptfe_mat", [0.92, 0.93, 0.95, 1.0], spec_v=0.2, shininess=0.3)
    _mat("workpiece_mat", [0.76, 0.79, 0.82, 1.0], spec_v=0.85, shininess=0.85, refl=0.15)
    _mat("slot_fixture_mat", [0.28, 0.34, 0.40, 1.0], spec_v=0.5, shininess=0.5)
    _mat("table_mat", [0.38, 0.41, 0.45, 1.0], spec_v=0.15, shininess=0.2)
    _mat("counterweight_mat", [0.78, 0.81, 0.85, 1.0], spec_v=0.65, shininess=0.6)
    _mat("counterweight_tag_mat", [0.16, 0.44, 0.86, 1.0], spec_v=0.25, shininess=0.3)
    _mat("collision_debug_mat", [0.95, 0.45, 0.15, 0.28], spec_v=0.1, shininess=0.1)

    # Studio 3-point lighting
    key_light = spec.worldbody.add_light()
    key_light.name = "key_light"
    key_light.pos = [1.5, 1.2, 2.8]
    key_light.dir = [-0.4, -0.3, -1.0]
    key_light.diffuse = [0.75, 0.75, 0.78]
    key_light.specular = [0.35, 0.35, 0.38]

    fill_light = spec.worldbody.add_light()
    fill_light.name = "fill_light"
    fill_light.pos = [-0.8, -0.8, 2.2]
    fill_light.dir = [0.4, 0.4, -0.8]
    fill_light.diffuse = [0.35, 0.38, 0.42]
    fill_light.specular = [0.1, 0.1, 0.1]

    # Floor plane at z = -0.20 m (real cell floor_top_z)
    floor = spec.worldbody.add_geom()
    floor.name = "cell_floor"
    floor.type = mujoco.mjtGeom.mjGEOM_PLANE
    floor.pos = [0.0, 0.0, -0.20]
    floor.size = [4.0, 4.0, 0.1]
    floor.material = "floor_mat"
    floor.contype = 1
    floor.conaffinity = 1
    floor.friction = [0.5, 0.005, 0.0001]
    return spec


def _add_mesh_asset(spec: mujoco.MjSpec, name: str, path: pathlib.Path, scale=(1.0, 1.0, 1.0)) -> str:
    mesh = spec.add_mesh()
    mesh.name = name
    mesh.file = str(path.resolve())
    mesh.scale = list(scale)
    return name


def _add_box_geom(
    body,
    name: str,
    bmin: tuple[float, float, float],
    bmax: tuple[float, float, float],
    *,
    group: int = 3,
    contype: int = 1,
    conaffinity: int = 1,
    friction: tuple[float, float, float] = (0.10, 0.005, 0.0005),
    solref: tuple[float, float] = (0.004, 1.0),
    solimp: tuple[float, float, float, float, float] = (0.95, 0.995, 0.001, 0.5, 2.0),
    material: str = "collision_debug_mat",
    condim: int = 3,
):
    pos = [(bmin[i] + bmax[i]) * 0.5 for i in range(3)]
    size = [max((bmax[i] - bmin[i]) * 0.5, 1e-4) for i in range(3)]
    g = body.add_geom()
    g.name = name
    g.type = mujoco.mjtGeom.mjGEOM_BOX
    g.pos = pos
    g.size = size
    g.group = group
    g.mass = 0.0
    g.contype = contype
    g.conaffinity = conaffinity
    g.condim = condim
    g.friction = list(friction)
    g.solref = list(solref)
    g.solimp = list(solimp)
    g.material = material
    return g


# ---------------------------------------------------------------------------
# Workpiece: shielding_module (9.85 kg, open D-handles for true form-closure)
# ---------------------------------------------------------------------------

def add_workpiece_body(
    spec: mujoco.MjSpec,
    pose_xyz,
    pose_wxyz,
    *,
    friction_mu: float = 0.10,
    free_joint: bool = True,
    cfgs: dict[str, Any] | None = None,
):
    """Add the 9.85 kg shielding_module with exact open D-handle cavities."""
    cfgs = cfgs or load_cell_configs()
    mod_cfg = cfgs["task_scene"]["module"]

    _add_mesh_asset(spec, "shielding_module_mesh", TASK_MESH_DIR / "shielding_module.stl")

    body = spec.worldbody.add_body()
    body.name = "shielding_module"
    body.pos = [float(v) for v in pose_xyz]
    body.quat = [float(v) for v in pose_wxyz]
    body.mass = float(mod_cfg["mass_kg"])  # 9.85 kg
    body.ipos = [float(v) for v in mod_cfg["centre_of_mass_m"]]
    # SolidWorks positive tensor -> standard inertia tensor (off-diagonals negated)
    sw = mod_cfg["solidworks_positive_tensor"]
    sc = float(sw["scale"])
    body.fullinertia = full_inertia_from_urdf(
        sw["Lxx"] * sc,
        -sw["Lxy"] * sc,
        -sw["Lxz"] * sc,
        sw["Lyy"] * sc,
        -sw["Lyz"] * sc,
        sw["Lzz"] * sc,
    )

    if free_joint:
        j = body.add_joint()
        j.name = "shielding_module_free"
        j.type = mujoco.mjtJoint.mjJNT_FREE

    # Visual mesh (group 2, non-colliding, mass=0)
    vg = body.add_geom()
    vg.name = "shielding_module_visual"
    vg.type = mujoco.mjtGeom.mjGEOM_MESH
    vg.meshname = "shielding_module_mesh"
    vg.group = 2
    vg.mass = 0.0
    vg.contype = 0
    vg.conaffinity = 0
    vg.material = "workpiece_mat"

    # Exact CAD-verified collision decomposition (group 3, contype=2, conaffinity=7: env(1), fingers(4), slot(1)):
    # Raycast of shielding_module.stl reveals the true side architecture enabling the 4 mechanical interlocks:
    #   1) Inner optical core: X [-0.406, -0.011], Y [0.033, 0.109], Z [-0.240, +0.225] (clears slot upper rollers!)
    #   2) Full-width back side rails (Y [0.096, 0.109]) & front side ribs (Y [0.033, 0.048]) leave the exact
    #      Y [0.048, 0.096] open side channel that passes slot_upper_roller during -10 deg descent!
    #   3) Middle locking lugs (Z [-0.059, -0.025], Y [0.012, 0.033]) tuck directly UNDERNEATH slot_upper_roller at 0 deg
    #      (physically locking out vertical 0-deg extraction -> reproduces Real-Machine Manual #72!).
    #   4) Lower side stop plates (Z [+0.089, +0.1795], Y [-0.005, 0.033]) mate slot_outer_ramp simultaneously with
    #      the two bottom Ø26.2 mm cylindrical rollers (Y=29.0, Z=177.1 mm) seating in the left/right wedge pockets!
    fric = (float(friction_mu), 0.003, 0.0005)
    roller_fric = (0.04, 0.002, 0.0005)  # rolling bearing contact on Ø26.2 mm bottom rollers

    # (1) Inner optical core + bottom base strip (conaffinity=15: env(1), workpiece(2), fingers(4), arm(8))
    _add_box_geom(
        body, "mod_body_main",
        (-0.4060, 0.0330, -0.2400), (-0.0110, 0.1090, 0.2250),
        contype=2, conaffinity=15, friction=fric,
    )
    # (2) Left & right full-width back datum rails & front guide ribs (preserving open Y [48, 96] mm side channel!)
    for side, x0, x1 in (("left", -0.4290, -0.4060), ("right", -0.0110, 0.0120)):
        _add_box_geom(
            body, f"mod_side_back_rib_{side}",
            (x0, 0.0960, -0.2400), (x1, 0.1090, 0.2250),
            contype=2, conaffinity=7, friction=fric,
        )
        _add_box_geom(
            body, f"mod_side_front_rib_{side}_upper",
            (x0, 0.0330, -0.2400), (x1, 0.0400, -0.1050),
            contype=2, conaffinity=7, friction=fric,
        )
        _add_box_geom(
            body, f"mod_side_front_rib_{side}_lower",
            (x0, 0.0330, -0.0590), (x1, 0.0400, 0.2250),
            contype=2, conaffinity=7, friction=fric,
        )

    # (3) Middle side locking lugs (protrude +21 mm forward to Y=12 mm; lock underneath slot_upper_roller at 0 deg!)
    for side, x0, x1 in (("left", -0.4290, -0.4200), ("right", 0.0030, 0.0120)):
        _add_box_geom(
            body, f"mod_mid_lug_{side}",
            (x0, 0.0120, -0.0590), (x1, 0.0330, -0.0250),
            contype=2, conaffinity=7, friction=fric,
        )

    # (4) Lower side stop plates (protrude +38 mm forward to Y=-5 mm; mate slot_outer_ramp at bottoming!)
    for side, x0, x1 in (("left", -0.4220, -0.3940), ("right", -0.0230, 0.0050)):
        _add_box_geom(
            body, f"mod_lower_side_{side}",
            (x0, -0.0050, 0.0890), (x1, 0.0330, 0.1795),
            contype=2, conaffinity=7, friction=fric,
        )

    # (5) Bottom dual Ø26.2 mm x 6.0 mm cylindrical rollers (exact axle = workpiece_pivot for pure +10 deg straighten!)
    for side, cx in (("left", -0.4324), ("right", 0.0154)):
        rg = body.add_geom()
        rg.name = f"mod_roller_{side}"
        rg.type = mujoco.mjtGeom.mjGEOM_CYLINDER
        rg.pos = [cx, 0.0290, 0.1771]
        rg.quat = rpy_to_wxyz([0.0, math.pi / 2.0, 0.0])  # cylinder axis along workpiece X (slot Y)!
        rg.size = [0.0131, 0.0030, 0.0]                   # radius 13.1 mm (Ø26.2 mm), half-width 3.0 mm (6.0 mm)
        rg.group = 3
        rg.mass = 0.0
        rg.contype = 2
        rg.conaffinity = 7
        rg.condim = 3
        rg.friction = list(roller_fric)
        rg.solref = [0.003, 1.0]
        rg.solimp = [0.95, 0.995, 0.001, 0.5, 2.0]
        rg.material = "collision_debug_mat"

    # Open D-handles (exact STL cavity: Y eye [-0.005, +0.033], Z eye [-0.1528, -0.0448])
    # Left handle:  X [-0.3565, -0.3305], Right handle: X [-0.0865, -0.0605] -> inner span = 244.0 mm
    for side, (x0, x1) in (("left", (-0.3565, -0.3305)), ("right", (-0.0865, -0.0605))):
        # Top solid arch (world +Z UP -> takes full 9.85 kg lift load!)
        _add_box_geom(
            body, f"mod_handle_{side}_top_arch",
            (x0, -0.0220, -0.1721), (x1, 0.0330, -0.1528),
            contype=2, conaffinity=7, friction=fric,
        )
        # Bottom solid arch (world -Z DOWN)
        _add_box_geom(
            body, f"mod_handle_{side}_bot_arch",
            (x0, -0.0220, -0.0448), (x1, 0.0330, -0.0260),
            contype=2, conaffinity=7, friction=fric,
        )
        # Front vertical bar (keeps finger tongue locked inside handle eye)
        _add_box_geom(
            body, f"mod_handle_{side}_front_bar",
            (x0, -0.0220, -0.1528), (x1, -0.0050, -0.0448),
            contype=2, conaffinity=7, friction=fric,
        )

    # Convenience sites on workpiece
    s_origin = body.add_site()
    s_origin.name = "workpiece_origin_site"
    s_origin.pos = [0.0, 0.0, 0.0]
    s_origin.size = [0.008, 0.008, 0.008]
    s_origin.rgba = [0.1, 0.85, 0.2, 0.9]

    s_com = body.add_site()
    s_com.name = "workpiece_com_site"
    s_com.pos = list(body.ipos)
    s_com.size = [0.010, 0.010, 0.010]
    s_com.rgba = [0.95, 0.75, 0.1, 0.9]
    return body


# ---------------------------------------------------------------------------
# Tool + KWR75 FT sensor + stepped L-profile parallel gripper + wrist camera
# ---------------------------------------------------------------------------

def add_gripper_chain(
    spec: mujoco.MjSpec,
    parent_body,
    *,
    finger_forcerange: float = 250.0,
    finger_kp: float = 40000.0,
    finger_damping: float = 40.0,
    friction_mu: float = 0.10,
    add_ft_sensor: bool = True,
    add_wrist_camera: bool = True,
    cfgs: dict[str, Any] | None = None,
):
    """Attach upper_adapter -> KWR75 ft_sensor -> tool0 -> L/R stepped fingers to flange."""
    cfgs = cfgs or load_cell_configs()
    common = cfgs["common"]
    handeye = cfgs["handeye"]
    intr = cfgs["intrinsics"]

    _add_mesh_asset(spec, "upper_adapter_mesh", AP_MESH_DIR / "upper_adapter_link.stl")
    _add_mesh_asset(spec, "ft_sensor_mesh", AP_MESH_DIR / "ft_sensor.stl")
    _add_mesh_asset(spec, "tool0_visual_mesh", AP_MESH_DIR / "tool0_20261205_visual.stl")
    _add_mesh_asset(spec, "finger_left_mesh", AP_MESH_DIR / "finger_left_20261205.stl")
    _add_mesh_asset(spec, "finger_right_mesh", AP_MESH_DIR / "finger_right_20261205.stl")

    # 1. upper_adapter_link (at flange origin, 0.15218 kg)
    upper = parent_body.add_body()
    upper.name = "upper_adapter_link"
    upper.pos = [0.0, 0.0, 0.0]
    upper.mass = 0.15218
    upper.ipos = [0.0, 0.00004516, 0.0036467]
    upper.fullinertia = full_inertia_from_urdf(
        8.2011e-05, -1.0972e-20, -2.5757e-21, 8.2183e-05, 1.2518e-08, 1.5726e-04
    )
    ug = upper.add_geom()
    ug.name = "upper_adapter_visual"
    ug.type = mujoco.mjtGeom.mjGEOM_MESH
    ug.meshname = "upper_adapter_mesh"
    ug.group = 2
    ug.mass = 0.0
    ug.contype = 0
    ug.conaffinity = 0
    ug.material = "tool_metal_mat"

    # 2. KWR75 ft_sensor body at flange + (0, 0, 0.045)
    # Place ft_sensor_site on the child side of the flange->sensor interface (at tool-side face)
    # MuJoCo force/torque sensors measure force/torque exerted by child body on parent body in site frame!
    ft_body = upper.add_body()
    ft_body.name = "ft_sensor_link"
    ft_body.pos = [0.0, 0.0, 0.045]
    ft_body.mass = 0.360
    ft_body.ipos = [0.00018034, 0.00016494, -0.016931]
    ft_body.fullinertia = full_inertia_from_urdf(
        1.55840023e-04, 5.03259835e-07, -2.03976897e-07,
        1.52688438e-04, -5.34331069e-08, 2.55801518e-04,
    )
    fg = ft_body.add_geom()
    fg.name = "ft_sensor_visual"
    fg.type = mujoco.mjtGeom.mjGEOM_MESH
    fg.meshname = "ft_sensor_mesh"
    fg.group = 2
    fg.mass = 0.0
    fg.contype = 0
    fg.conaffinity = 0
    fg.material = "ft_sensor_mat"

    # 3. tool0 body (downstream fixed body: 4.7921 kg, at ft_sensor origin)
    # Note: KWR75 measures downstream load (tool0 + fingers + carried workpiece = 5.897 + 9.85 kg),
    # so placing ft_sensor_site on tool0 body directly measures the exact force/torque passing
    # through the KWR75 tool-side face (excluding sensor's own 0.36 kg body, matching real calibration!).
    tool0 = ft_body.add_body()
    tool0.name = "tool0"
    tool0.pos = [0.0, 0.0, 0.0]
    tool0.mass = 4.7921
    tool0.ipos = [0.01422, -0.00027943, 0.075345]
    tool0.fullinertia = full_inertia_from_urdf(
        1.43087748e-02, 8.72481694e-07, -9.75379451e-07,
        5.18849786e-03, -2.61331854e-05, 1.37066752e-02,
    )
    t0v = tool0.add_geom()
    t0v.name = "tool0_visual"
    t0v.type = mujoco.mjtGeom.mjGEOM_MESH
    t0v.meshname = "tool0_visual_mesh"
    t0v.group = 2
    t0v.mass = 0.0
    t0v.contype = 0
    t0v.conaffinity = 0
    t0v.material = "tool_metal_mat"

    # Compact collision hull for tool0 main housing + REAL motor guard + PS800-E1 wrist camera bracket.
    # contype=4, conaffinity=11 (1|2|8) collides with static env/slot (1), workpiece (2), AND arm links (8)
    # (wrist_1 / wrist_2 / forearm / upperarm / shoulder) so MuJoCo catches tool-arm self-collision!
    _add_box_geom(
        tool0, "tool0_housing_col",
        (-0.0495, -0.086, 0.000), (0.095, 0.086, 0.085),
        contype=4, conaffinity=11, friction=(0.3, 0.005, 0.0005),
        solref=(0.0015, 1.0), solimp=(0.97, 0.998, 0.0005, 0.5, 2.0),
    )
    # Motor guard lower frame (exact STL envelope: X [-50, +20] mm, Y [-86, +86] mm, Z [85.9, 184.5] mm;
    # lowest edge = flange + 229.5 mm matching common.yaml:833!).
    _add_box_geom(
        tool0, "tool0_motor_guard_col",
        (-0.0500, -0.086, 0.0855), (0.0200, 0.086, 0.1845),
        contype=4, conaffinity=11, friction=(0.3, 0.005, 0.0005),
        solref=(0.0015, 1.0), solimp=(0.97, 0.998, 0.0005, 0.5, 2.0),
    )
    # PS800-E1 wrist camera & mounting bracket protrusion (exact tool0_20261205_collision.stl envelope:
    # X [+20, +127.1] mm, Y [-119.0, +60.0] mm, Z [0.0, +90.0] mm; prevents J5/J6 fold into forearm/wrist_1!).
    _add_box_geom(
        tool0, "tool0_camera_bracket_col",
        (0.0200, -0.1190, 0.000), (0.1271, 0.0600, 0.0900),
        contype=4, conaffinity=11, friction=(0.3, 0.005, 0.0005),
        solref=(0.0015, 1.0), solimp=(0.97, 0.998, 0.0005, 0.5, 2.0),
    )

    # KWR75 sensor site on tool0 origin (= ft_sensor tool-side face, flange +45 mm)
    ft_site = tool0.add_site()
    ft_site.name = "ft_sensor_site"
    ft_site.pos = [0.0, 0.0, 0.0]
    ft_site.size = [0.006, 0.006, 0.006]
    ft_site.rgba = [0.95, 0.25, 0.25, 0.9]

    if add_ft_sensor:
        sf = spec.add_sensor()
        sf.name = "kwr75_force"
        sf.type = mujoco.mjtSensor.mjSENS_FORCE
        sf.objtype = mujoco.mjtObj.mjOBJ_SITE
        sf.objname = "ft_sensor_site"

        st = spec.add_sensor()
        st.name = "kwr75_torque"
        st.type = mujoco.mjtSensor.mjSENS_TORQUE
        st.objtype = mujoco.mjtObj.mjOBJ_SITE
        st.objname = "ft_sensor_site"

    # Authoritative TCP site: my_end_effector_link = flange + (-0.0305, 0, 0.0995) = tool0 + (-0.0305, 0, 0.0545)
    tcp_mm = common.get("tool_tcp_in_flange_mm", [-30.5, 0.0, 99.5])
    tcp_in_tool0 = [tcp_mm[0] / 1000.0, tcp_mm[1] / 1000.0, tcp_mm[2] / 1000.0 - 0.045]
    tcp_site = tool0.add_site()
    tcp_site.name = "tcp_site"
    tcp_site.pos = tcp_in_tool0
    tcp_site.size = [0.008, 0.008, 0.008]
    tcp_site.rgba = [0.1, 0.75, 0.95, 0.95]

    # Independent workpiece rotation pivot: flange + (-46.0, 0.0, 375.5) mm = tool0 + (-0.046, 0, 0.3305)
    piv_in_tcp_mm = common.get("workpiece_pivot_in_tcp_mm", [-15.5, 0.0, 276.0])
    piv_in_tool0 = [tcp_in_tool0[i] + piv_in_tcp_mm[i] / 1000.0 for i in range(3)]
    piv_site = tool0.add_site()
    piv_site.name = "pivot_site"
    piv_site.pos = piv_in_tool0
    piv_site.size = [0.010, 0.010, 0.010]
    piv_site.rgba = [0.95, 0.55, 0.1, 0.95]

    # Calibrated eye-in-hand camera at exact camera_color_optical_frame
    # Note: MuJoCo cameras look along -Z with +Y up, whereas ROS optical frame looks along +Z with +Y down -> Rx(180 deg)!
    if add_wrist_camera:
        T_flange_cam = np.array(handeye["T_flange_cam_color_optical"], dtype=float)
        T_tool0_flange = np.eye(4)
        T_tool0_flange[2, 3] = -0.045
        T_tool0_cam_ros = T_tool0_flange @ T_flange_cam
        # Optical site (ROS convention: +Z forward, +Y down, +X right)
        cam_site = tool0.add_site()
        cam_site.name = "camera_color_optical_site"
        cam_site.pos = T_tool0_cam_ros[:3, 3].tolist()
        cam_site.quat = mat_to_wxyz(T_tool0_cam_ros[:3, :3])
        cam_site.size = [0.006, 0.006, 0.006]
        cam_site.rgba = [0.7, 0.2, 0.95, 0.9]

        # MuJoCo camera orientation = ROS optical * Rx(pi) so -Z_mj = +Z_ros, +Y_mj = -Y_ros
        R_ros_to_mj = np.diag([1.0, -1.0, -1.0])
        R_tool0_cam_mj = T_tool0_cam_ros[:3, :3] @ R_ros_to_mj
        cam = tool0.add_camera()
        cam.name = "wrist_rgbd"
        cam.pos = T_tool0_cam_ros[:3, 3].tolist()
        cam.quat = mat_to_wxyz(R_tool0_cam_mj)
        # Vertical FOV from measured Percipio PS800-E1 fy=931.60, height=960
        fy = float(intr["fy"])
        h = float(intr["height"])
        cam.fovy = float(math.degrees(2.0 * math.atan(h / (2.0 * fy))))

    # 4. Left & right stepped L-profile fingers (prismatic along tool0 +-Y, [0, 0.030] m)
    fric = (float(friction_mu), 0.003, 0.0005)
    for side, sign, mesh_name, ixy_s, ixz_s, iyz_s in (
        ("left", +1.0, "finger_left_mesh", +1.0, -1.0, +1.0),
        ("right", -1.0, "finger_right_mesh", -1.0, +1.0, -1.0),
    ):
        fb = tool0.add_body()
        fb.name = f"gripper_{side}_finger_link"
        fb.pos = [0.0, 0.0, 0.0]
        fb.mass = 0.5524
        fb.ipos = [-0.021454, sign * 0.07153, 0.054873]
        fb.fullinertia = full_inertia_from_urdf(
            6.06308336e-04,
            ixy_s * 1.21122618e-05,
            ixz_s * 2.93618596e-10,
            5.77236340e-04,
            iyz_s * 1.36877971e-06,
            2.30351174e-04,
        )

        j = fb.add_joint()
        j.name = f"gripper_{side}_finger_joint"
        j.type = mujoco.mjtJoint.mjJNT_SLIDE
        j.axis = [0.0, sign, 0.0]
        j.limited = True
        j.range = [0.0, 0.030]
        j.armature = 0.05
        j.damping = [finger_damping, 0.0, 0.0]

        vg = fb.add_geom()
        vg.name = f"gripper_{side}_finger_visual"
        vg.type = mujoco.mjtGeom.mjGEOM_MESH
        vg.meshname = mesh_name
        vg.group = 2
        vg.mass = 0.0
        vg.contype = 0
        vg.conaffinity = 0
        vg.material = "ptfe_mat"

        # 3-box exact stepped L-profile collision (contype=4, conaffinity=3: collides with workpiece(2) & env(1))
        def _ybox(y_lo: float, y_hi: float):
            return (y_lo, y_hi) if sign > 0 else (-y_hi, -y_lo)

        # (a) Slider linkage root: Y [0.000, 0.086], X [-0.039, +0.009], Z [0.0335, 0.0770]
        #     conaffinity=11 (1|2|8) collides with env(1), workpiece(2), AND arm links(8)
        y0, y1 = _ybox(0.000, 0.086)
        _add_box_geom(
            fb, f"finger_{side}_slider",
            (-0.039, y0, 0.0335), (0.009, y1, 0.0770),
            contype=4, conaffinity=11, friction=fric,
        )
        # (b) Stop flange: Y [0.086, 0.096], X [-0.049, +0.009], Z [-0.0185, 0.1275]
        #     Presses squarely against inner face of handle bar at X_mod = -86.5 / -330.5 mm!
        y0, y1 = _ybox(0.086, 0.096)
        _add_box_geom(
            fb, f"finger_{side}_stop_flange",
            (-0.049, y0, -0.0185), (0.009, y1, 0.1275),
            contype=4, conaffinity=11, friction=fric,
        )
        # (c) 24 mm protruding insertion tongue (balanced match to real finger STL & D-handle eye:
        #     clears front handle bar & top/bottom arches cleanly up to +-2.5 mm NBV pose error at +1.5 mm grasp
        #     while keeping vertical take-up ~2.5 mm and carried droop ~1.0 deg!)
        y0, y1 = _ybox(0.096, 0.1190)
        _add_box_geom(
            fb, f"finger_{side}_tongue",
            (-0.049, y0, 0.0010), (-0.0162, y1, 0.1035),
            contype=4, conaffinity=11, friction=fric,
        )

        # Position actuator on prismatic finger (real EFG80 force cap: +-250 N)
        act = spec.add_actuator()
        act.name = f"act_gripper_{side}"
        act.trntype = mujoco.mjtTrn.mjTRN_JOINT
        act.target = j.name
        act.dyntype = mujoco.mjtDyn.mjDYN_NONE
        act.gaintype = mujoco.mjtGain.mjGAIN_FIXED
        act.biastype = mujoco.mjtBias.mjBIAS_AFFINE
        act.gainprm[0] = finger_kp
        act.biasprm[1] = -finger_kp
        act.biasprm[2] = -2.0 * math.sqrt(finger_kp * 0.6)
        act.ctrllimited = True
        act.ctrlrange = [0.0, 0.030]
        act.forcelimited = True
        act.forcerange = [-finger_forcerange, finger_forcerange]

    return tool0


# ---------------------------------------------------------------------------
# Full 6-DOF CS625 robot arm
# ---------------------------------------------------------------------------

def add_cs625_arm(
    spec: mujoco.MjSpec,
    *,
    finger_forcerange: float = 250.0,
    friction_mu: float = 0.10,
    arm_kp: tuple[float, ...] = (30000.0, 35000.0, 25000.0, 10000.0, 10000.0, 7500.0),
    arm_kv: tuple[float, ...] = (1260.0, 1400.0, 1050.0, 420.0, 420.0, 315.0),
    cfgs: dict[str, Any] | None = None,
):
    """Build exact 1:1 CS625 6-DOF serial arm + KWR75 + gripper chain."""
    cfgs = cfgs or load_cell_configs()
    kin = cfgs["kinematics"]
    phys = cfgs["physical"]
    col_dir = UNDERLAY_DESC / "meshes" / "cs625" / "collision"

    # Register arm collision STLs (used cleanly for both visual group 2 and collision group 3)
    mesh_files = {
        "base": col_dir / "base.stl",
        "shoulder": col_dir / "shoulder.stl",
        "upperarm": col_dir / "upperarm.stl",
        "forearm": col_dir / "forearm.stl",
        "wrist_1": col_dir / "wrist1.stl",
        "wrist_2": col_dir / "wrist2.stl",
        "wrist_3": col_dir / "wrist3.stl",
    }
    for k, p in mesh_files.items():
        _add_mesh_asset(spec, f"cs625_{k}_mesh", p)

    # Base link
    base = spec.worldbody.add_body()
    base.name = "base_link"
    base.pos = [0.0, 0.0, 0.0]
    base.mass = float(phys["base_mass"])
    bc = phys["center_of_mass"]["base_cog"]
    bi = phys["inertia"]["base"]
    base.ipos = [bc["x"], bc["y"], bc["z"]]
    base.fullinertia = full_inertia_from_urdf(bi["ixx"], bi["ixy"], bi["ixz"], bi["iyy"], bi["iyz"], bi["izz"])
    bg = base.add_geom()
    bg.name = "base_visual"
    bg.type = mujoco.mjtGeom.mjGEOM_MESH
    bg.meshname = "cs625_base_mesh"
    bg.group = 2
    bg.mass = 0.0
    bg.contype = 0
    bg.conaffinity = 0
    bg.material = "arm_accent_mat"

    joint_specs = [
        ("shoulder_link", "shoulder_pan_joint", "shoulder", (-2 * math.pi, 2 * math.pi), 730.0, 1.0, "arm_body_mat"),
        ("upperarm_link", "shoulder_lift_joint", "upperarm", (-2 * math.pi, 2 * math.pi), 730.0, 1.0, "arm_body_mat"),
        ("forearm_link", "elbow_joint", "forearm", (-math.pi, math.pi), 430.0, 0.8, "arm_body_mat"),
        ("wrist_1_link", "wrist_1_joint", "wrist_1", (-2 * math.pi, 2 * math.pi), 100.0, 0.3, "arm_accent_mat"),
        ("wrist_2_link", "wrist_2_joint", "wrist_2", (-2 * math.pi, 2 * math.pi), 100.0, 0.3, "arm_body_mat"),
        ("wrist_3_link", "wrist_3_joint", "wrist_3", (-2 * math.pi, 2 * math.pi), 100.0, 0.2, "arm_accent_mat"),
    ]

    parent = base
    for idx, (bname, jname, key, jrange, effort, armature, mat) in enumerate(joint_specs):
        k = kin[key]
        cog = phys["center_of_mass"][f"{key}_cog"]
        ine = phys["inertia"][key]

        body = parent.add_body()
        body.name = bname
        body.pos = [float(k["x"]), float(k["y"]), float(k["z"])]
        body.quat = rpy_to_wxyz([float(k["roll"]), float(k["pitch"]), float(k["yaw"])])
        body.mass = float(phys[f"{key}_mass"])
        body.ipos = [float(cog["x"]), float(cog["y"]), float(cog["z"])]
        body.fullinertia = full_inertia_from_urdf(
            ine["ixx"], ine["ixy"], ine["ixz"], ine["iyy"], ine["iyz"], ine["izz"]
        )

        j = body.add_joint()
        j.name = jname
        j.type = mujoco.mjtJoint.mjJNT_HINGE
        j.axis = [0.0, 0.0, 1.0]
        j.limited = True
        j.range = list(jrange)
        j.armature = armature
        j.damping = [4.0, 0.0, 0.0]

        # Visual geom (group 2)
        vg = body.add_geom()
        vg.name = f"{bname}_visual"
        vg.type = mujoco.mjtGeom.mjGEOM_MESH
        vg.meshname = f"cs625_{key}_mesh"
        vg.group = 2
        vg.mass = 0.0
        vg.contype = 0
        vg.conaffinity = 0
        vg.material = mat

        # Collision geom (group 3, contype=8):
        # Non-flange links (shoulder/upperarm/forearm/wrist_1/wrist_2) use conaffinity=7 (env(1) | workpiece(2) | tool0/fingers(4))
        # so MuJoCo detects tool0/camera/motor-guard/workpiece self-collision against the arm!
        # wrist_3_link is physically adjacent to upper_adapter/ft_sensor so it keeps conaffinity=1 (env only).
        cg = body.add_geom()
        cg.name = f"{bname}_col"
        cg.type = mujoco.mjtGeom.mjGEOM_MESH
        cg.meshname = f"cs625_{key}_mesh"
        cg.group = 3
        cg.mass = 0.0
        cg.contype = 8
        cg.conaffinity = 1 if bname == "wrist_3_link" else 7
        cg.material = "collision_debug_mat"

        # High-stiffness industrial position servo (with real CS625 torque limits)
        act = spec.add_actuator()
        act.name = f"act_{jname}"
        act.trntype = mujoco.mjtTrn.mjTRN_JOINT
        act.target = jname
        act.dyntype = mujoco.mjtDyn.mjDYN_NONE
        act.gaintype = mujoco.mjtGain.mjGAIN_FIXED
        act.biastype = mujoco.mjtBias.mjBIAS_AFFINE
        act.gainprm[0] = arm_kp[idx]
        act.biasprm[1] = -arm_kp[idx]
        act.biasprm[2] = -arm_kv[idx]
        act.ctrllimited = True
        act.ctrlrange = list(jrange)
        act.forcelimited = True
        act.forcerange = [-effort, effort]

        parent = body

    # Flange body (coincident with wrist_3_link)
    flange = parent.add_body()
    flange.name = "flange"
    flange.pos = [0.0, 0.0, 0.0]
    flange.mass = 1e-4
    flange.inertia = [1e-6, 1e-6, 1e-6]

    tool0 = add_gripper_chain(
        spec,
        flange,
        finger_forcerange=finger_forcerange,
        friction_mu=friction_mu,
        add_ft_sensor=True,
        add_wrist_camera=True,
        cfgs=cfgs,
    )
    return base, flange, tool0


# ---------------------------------------------------------------------------
# Real cell tables, slot fixture (smooth wedge cavity), & overhead USB camera
# ---------------------------------------------------------------------------

def add_cell_environment(
    spec: mujoco.MjSpec,
    *,
    slot_origin_xyz=None,
    slot_origin_xyzw=None,
    side_clearance_mm: float = 2.0,
    narrow_x_clearance_mm: float = 1.8,
    slot_friction_mu: float = 0.12,
    slot_solref: tuple[float, float] = (0.0012, 1.0),
    floor_dz_mm: float = 0.0,
    add_overhead_camera: bool = True,
    add_dynamic_obstacle: bool = False,
    cfgs: dict[str, Any] | None = None,
):
    """Add real-cell tables, smooth multi-slab wedge slot fixture, and overhead 60 fps USB camera."""
    cfgs = cfgs or load_cell_configs()
    common = cfgs["common"]
    rc = cfgs["real_cell"]

    # 1. Three physical tables (all read from authoritative cs625_real_cell_scene.yaml!)
    # Robot base optical breadboard: top z = 0.0 (real 0.70 x 0.81 m from 16.48 deg overhead cal)
    base_tbl = spec.worldbody.add_geom()
    base_tbl.name = "robot_base_table"
    base_tbl.type = mujoco.mjtGeom.mjGEOM_BOX
    rb_cfg = (rc.get("tables") or {}).get("robot_base_table")
    if rb_cfg and rb_cfg.get("box_centre") and rb_cfg.get("box_size"):
        base_tbl.pos = [float(v) for v in rb_cfg["box_centre"]]
        base_tbl.size = [float(v) * 0.5 for v in rb_cfg["box_size"]]
    else:
        base_tbl.pos = [-0.01, -0.015, -0.10]
        base_tbl.size = [0.35, 0.405, 0.10]
    base_tbl.group = 0
    base_tbl.contype = 1
    base_tbl.conaffinity = 7
    base_tbl.material = "table_mat"

    for tname in ("workpiece_table", "slot_table"):
        t = rc["tables"][tname]
        g = spec.worldbody.add_geom()
        g.name = tname
        g.type = mujoco.mjtGeom.mjGEOM_BOX
        g.pos = [float(v) for v in t["box_centre"]]
        g.size = [float(v) * 0.5 for v in t["box_size"]]
        g.group = 0
        g.contype = 1
        g.conaffinity = 15
        g.friction = [0.35, 0.005, 0.0005]
        g.solref = [0.004, 1.0]
        g.solimp = [0.95, 0.995, 0.001, 0.5, 2.0]
        g.material = "table_mat"

    # 1b. Measured silver rear counterweight block on robot_base_table (~8 cm height, single source from common.yaml)
    cw_aabb = (common.get("safety_limits") or {}).get("counterweight_aabb_m") or [-0.08, 0.14, 0.00, 0.34, 0.41, 0.085]
    if len(cw_aabb) == 6:
        cw_pos = [0.5 * (float(cw_aabb[i]) + float(cw_aabb[i + 3])) for i in range(3)]
        cw_size = [max(0.5 * (float(cw_aabb[i + 3]) - float(cw_aabb[i])), 1e-3) for i in range(3)]
        cw_g = spec.worldbody.add_geom()
        cw_g.name = "robot_base_counterweight"
        cw_g.type = mujoco.mjtGeom.mjGEOM_BOX
        cw_g.pos = cw_pos
        cw_g.size = cw_size
        cw_g.group = 0
        cw_g.contype = 1
        cw_g.conaffinity = 15
        cw_g.friction = [0.35, 0.005, 0.0005]
        cw_g.solref = [0.004, 1.0]
        cw_g.solimp = [0.95, 0.995, 0.001, 0.5, 2.0]
        cw_g.material = "counterweight_mat"

        cw_tag = spec.worldbody.add_geom()
        cw_tag.name = "robot_base_counterweight_tag"
        cw_tag.type = mujoco.mjtGeom.mjGEOM_BOX
        cw_tag.pos = [cw_pos[0], cw_pos[1], float(cw_aabb[5]) + 0.002]
        cw_tag.size = [min(0.075, cw_size[0] * 0.45), min(0.060, cw_size[1] * 0.45), 0.002]
        cw_tag.group = 2
        cw_tag.contype = 0
        cw_tag.conaffinity = 0
        cw_tag.material = "counterweight_tag_mat"

    # 2. Slot fixture aligned to slot_origin (visual STL + smooth multi-slab 444.6 mm wedge cavity)
    s_xyz = slot_origin_xyz if slot_origin_xyz is not None else common["slot_origin"]
    s_xyzw = slot_origin_xyzw if slot_origin_xyzw is not None else common["slot_origin_q"]

    _slot_mesh_name = (
        "slot_body_only.stl"
        if bool(common.get("slot_collision_body_only", False)) and (SLOT_MESH_DIR / "slot_body_only.stl").is_file()
        else "slot_fixture_collision.stl"
    )
    _add_mesh_asset(spec, "slot_fixture_mesh", SLOT_MESH_DIR / _slot_mesh_name)

    slot_body = spec.worldbody.add_body()
    slot_body.name = "slot_fixture"
    slot_body.pos = [float(v) for v in s_xyz]
    slot_body.quat = xyzw_to_wxyz(s_xyzw)
    slot_body.mass = 12.965
    slot_body.inertia = [0.5, 0.5, 0.5]

    sv = slot_body.add_geom()
    sv.name = "slot_fixture_visual"
    sv.type = mujoco.mjtGeom.mjGEOM_MESH
    sv.meshname = "slot_fixture_mesh"
    sv.group = 2
    sv.mass = 0.0
    sv.contype = 0
    sv.conaffinity = 0
    sv.material = "slot_fixture_mat"

    # Exact calibrated cavity geometry in slot_origin frame (verified against straighten & insert poses):
    # At straighten (vertical): module body spans X [-0.0762, +0.0013], Y [-0.4200, +0.0346], Z [-0.4596, +0.0087]
    # At -10 deg tilted entry -> progressive rotation -> bottom 1.5 deg play -> straighten:
    #   - Back wall (+X): vertical guide plane at X = +0.0013 + narrow_x_clearance
    #   - Front wall (-X): wedge wall whose lower guide sits at X = -0.0762 - narrow_x_clearance
    #     and widens smoothly upward at ~10.5 deg so entering straight down jams (straight insertion hits
    #     the narrowing wedge / back wall if misaligned!) while progressive pivot rotation clears smoothly!
    #   - Left/Right Y walls: Y_min = -0.4200 - side_clearance, Y_max = +0.0346 + side_clearance (+-2 mm!)
    #   - Bottom hard aluminum stop floor: Z = -0.45964 + floor_dz_mm/1000 (exact real straighten bottom,
    #     effective stroke 449.64 mm from -10 mm mouth; floor_dz_mm supports +-4 mm unknown-floor force-search tests!)
    cx = narrow_x_clearance_mm / 1000.0
    cy = side_clearance_mm / 1000.0
    fric = (float(slot_friction_mu), 0.003, 0.0005)
    solref = (float(slot_solref[0]), float(slot_solref[1]))
    solimp = (0.97, 0.998, 0.0005, 0.5, 2.0)

    # Outer Y side walls clear the protruding Ø26.2 mm bottom rollers (Y_left=-420.1, Y_right=+34.7 mm) by +-2.8 mm!
    y_lo = -0.4208 - cy  # -422.8 mm (2.7 mm outside left roller -420.1 mm!)
    y_hi = +0.0354 + cy  # +37.4 mm (2.7 mm outside right roller +34.7 mm!)
    x_back = +0.0013 + cx
    x_front_bot = -0.0762 - cx
    z_floor = -0.45964 + float(floor_dz_mm) / 1000.0

    # Back datum wall (+X): strictly VERTICAL (0.0 deg!) main guide face from Z=-412 to Z=-42 mm
    # so the seated workpiece straightens cleanly to 0.00 deg against the vertical datum,
    # PLUS a 48 mm bottom pivot-relief recess (Z=z_bot_w..-412 mm at X=+7.5 mm, matching the open bottom relief
    # in real slot_fixture_collision.stl so the -10 deg tilted bottom-back edge at X=+5.6 mm clears cleanly
    # until rotating +10 deg around the locked bottom pivot!) and a 37 mm top mouth chamfer!
    z_top_w = -0.010
    z_bot_w = min(-0.460, z_floor - 0.004)
    z_pivot_relief = -0.412
    z_chamfer_split = -0.042
    wall_thick = 0.018
    x_back_bot = +0.0013 + cx          # +3.1 mm vertical datum face (1.8 mm clearance at 0.0 deg)
    x_back_relief = +0.0075            # +7.5 mm bottom pivot pocket (clears -10 deg bottom corner +5.6 mm)
    x_back_top = +0.0110               # +11.0 mm at top mouth
    dz_w = z_top_w - (-0.460)          # keep 450 mm reference wall slope invariant to floor_dz_mm!

    # Vertical main back datum wall (0.0 deg, Z=-412..-42 mm)
    _add_box_geom(
        slot_body, "slot_wall_back",
        (x_back_bot, y_lo - 0.020, z_pivot_relief),
        (x_back_bot + wall_thick, y_hi + 0.020, z_chamfer_split),
        contype=1, conaffinity=6, friction=fric, solref=solref, solimp=solimp,
    )
    # Bottom back pivot-relief wall (Z=z_bot_w..-412 mm, X=+7.5 mm)
    _add_box_geom(
        slot_body, "slot_wall_back_lower",
        (x_back_relief, y_lo - 0.020, z_bot_w),
        (x_back_relief + wall_thick, y_hi + 0.020, z_pivot_relief),
        contype=1, conaffinity=6, friction=fric, solref=solref, solimp=solimp,
    )
    # Top mouth chamfer (+3.1 mm at Z=-42 mm widening to +11.0 mm at Z=-5 mm)
    dx_ch = x_back_top - x_back_bot
    dz_ch = (-0.005) - z_chamfer_split
    len_ch = math.hypot(dx_ch, dz_ch)
    ry_ch = math.atan2(dx_ch, dz_ch)
    mid_xch = 0.5 * (x_back_top + x_back_bot) + 0.5 * wall_thick * math.cos(ry_ch)
    mid_zch = 0.5 * ((-0.005) + z_chamfer_split) - 0.5 * wall_thick * math.sin(ry_ch)
    wch = slot_body.add_geom()
    wch.name = "slot_wall_back_chamfer"
    wch.type = mujoco.mjtGeom.mjGEOM_BOX
    wch.pos = [mid_xch, 0.5 * (y_lo + y_hi), mid_zch]
    wch.quat = rpy_to_wxyz([0.0, ry_ch, 0.0])
    wch.size = [0.5 * wall_thick, 0.5 * (y_hi - y_lo) + 0.020, 0.5 * len_ch]
    wch.group = 3
    wch.mass = 0.0
    wch.contype = 1
    wch.conaffinity = 6
    wch.condim = 3
    wch.friction = list(fric)
    wch.solref = list(solref)
    wch.solimp = list(solimp)
    wch.material = "collision_debug_mat"

    # Bottom stop floor (Z = -0.4615)
    _add_box_geom(
        slot_body, "slot_floor_bottom",
        (x_front_bot - 0.120, y_lo - 0.020, z_floor - 0.020), (x_back_top + 0.025, y_hi + 0.020, z_floor),
        contype=1, conaffinity=6, friction=fric, solref=solref, solimp=solimp,
    )

    # Left (-Y) and Right (+Y) precision guide walls (+-2.7 mm tight clearance over 428 mm channel)
    # PLUS realistic 27 mm top mouth lead-in chamfers (flaring +-10 mm from Z=-32 mm to Z=-5 mm, matching
    # slot_wall_back_chamfer so misaligned bottom rollers at entry generate clean lateral Fy instead of sitting
    # dead-flat on an unphysical 90-deg horizontal top shelf!).
    z_y_ch_split = -0.032
    _add_box_geom(
        slot_body, "slot_wall_y_neg",
        (x_front_bot - 0.120, y_lo - 0.020, z_floor), (x_back_top + 0.025, y_lo, z_y_ch_split),
        contype=1, conaffinity=6, friction=fric, solref=solref, solimp=solimp,
    )
    _add_box_geom(
        slot_body, "slot_wall_y_pos",
        (x_front_bot - 0.120, y_hi, z_floor), (x_back_top + 0.025, y_hi + 0.020, z_y_ch_split),
        contype=1, conaffinity=6, friction=fric, solref=solref, solimp=solimp,
    )
    x_ych_c = 0.5 * ((x_front_bot - 0.120) + (x_back_top + 0.025))
    x_ych_h = 0.5 * ((x_back_top + 0.025) - (x_front_bot - 0.120))
    dy_ch = 0.010
    dz_ych = (-0.005) - z_y_ch_split
    len_ych = math.hypot(dy_ch, dz_ych)
    ych_thick = 0.016
    for y_lbl, y_inner, y_sign in (("neg", y_lo, -1.0), ("pos", y_hi, +1.0)):
        # Outward-flaring bevel: at z_y_ch_split inner edge is y_inner; at Z=-5 mm inner edge is y_inner + y_sign*dy_ch.
        # Rotation around X: +rx tilts +Z toward -Y -> for neg wall (y_sign=-1, flares to -Y at top) rx = +atan2(dy_ch, dz_ych)!
        rx_ch = -y_sign * math.atan2(dy_ch, dz_ych)
        y_face_mid = y_inner + 0.5 * y_sign * dy_ch
        z_face_mid = 0.5 * (z_y_ch_split + (-0.005))
        # Shift box center outward along outward normal of the bevel (y_sign*cos, -sin)
        ang_mag = math.atan2(dy_ch, dz_ych)
        cy_pos = y_face_mid + y_sign * 0.5 * ych_thick * math.cos(ang_mag)
        cz_pos = z_face_mid - 0.5 * ych_thick * math.sin(ang_mag)
        ych = slot_body.add_geom()
        ych.name = f"slot_wall_y_{y_lbl}_chamfer"
        ych.type = mujoco.mjtGeom.mjGEOM_BOX
        ych.pos = [x_ych_c, cy_pos, cz_pos]
        ych.quat = rpy_to_wxyz([rx_ch, 0.0, 0.0])
        ych.size = [x_ych_h, 0.5 * ych_thick, 0.5 * len_ych]
        ych.group = 3
        ych.mass = 0.0
        ych.contype = 1
        ych.conaffinity = 6
        ych.condim = 3
        ych.friction = list(fric)
        ych.solref = list(solref)
        ych.solimp = list(solimp)
        ych.material = "collision_debug_mat"

    # -------------------------------------------------------------------------
    # Four CAD-verified mechanical interlock structures inside slot_fixture:
    #   (A) Left & Right Recessed -10.0 deg Wedge Guide Grooves + Bottom Roller V-Pockets:
    #       Captures the two Ø26.2 mm bottom rollers (Y_left=-416.6, Y_right=+31.2 mm) along the -10 deg descent
    #       and seats them cleanly into the bottom pockets (X=-80 mm, Z=-410 mm = exact workpiece_pivot hinge!).
    #   (B) Left & Right Slot Upper Rollers (Ø25 mm cylinders at X=-95.5, Z=-160.5 mm, Y=[-418,-409.5]/[+22.5,+31]):
    #       Pass through the workpiece open Y_mod [48, 96] mm side channel during -10 deg descent, then sit directly
    #       ABOVE mod_mid_lug at 0 deg (physically jamming straight-up 0 deg pull-out -> Real-Machine Manual #72!).
    #   (C) Left & Right Outer Angled Ramp Stops (Y=[-416,-386] & [-19,+28], Z=[-415,-120]):
    #       Mates mod_lower_side simultaneously as the bottom rollers seat in the wedge groove pockets!
    #   (D) Rigid vertical back datum + bottom pivot relief + rigid aluminum bottom floor + +-2 mm Y guide walls.
    # -------------------------------------------------------------------------
    roller_fric = (0.04, 0.002, 0.0005)
    dz_floor_shift = float(floor_dz_mm) / 1000.0
    tan10 = math.tan(math.radians(10.0))
    cos10 = math.cos(math.radians(10.0))
    sin10 = math.sin(math.radians(10.0))
    ry_m10 = -math.radians(10.0)

    # (A) Left & right TRUE CONVERGING WEDGE GUIDE GROOVES (real CAD angles: front 12.62 deg, back 5.004 deg!)
    #     + bottom roller V-pockets (strictly in roller protrusion Y planes: Y_left[-425,-417.2], Y_right[+29.8,+37.5]).
    #     Roller centers at bottom (-10 deg): L=(-78.9, -416.6, -411.3), R=(-81.2, +31.2, -408.5), radius=13.1 mm.
    #     At bottom Z=-410 mm: groove narrows to X_front=-98.0 mm, X_back=-62.0 mm (36 mm pocket around Ø26.2 mm roller -> +-4.9 mm).
    #     Extending upward to Z=-30 mm (dz=380 mm):
    #       - Front wall slopes outward at -12.62 deg -> X_front_top = -98.0 - 380*tan(12.62°) = -183.1 mm
    #       - Back  wall slopes outward at  -5.004 deg -> X_back_top  = -62.0 - 380*tan(5.004°) =  -95.3 mm
    #     -> Wide 88 mm funnel mouth in the straight extension space of the groove (easy roller capture!) converging
    #        smoothly along the ~-9..-10 deg centerline into the tight bottom roller pivot pocket!
    groove_z_top = -0.0300
    groove_z_bot = -0.4150
    groove_dz = groove_z_top - groove_z_bot
    groove_thick = 0.012
    x_gf_bot = -0.0990
    x_gb_bot = -0.0600
    ang_front = math.radians(12.62)
    ang_back = math.radians(5.004)

    for side, gy0, gy1, z_seat_nom in (
        ("left", y_lo - 0.006, -0.4172, -0.4258),
        ("right", 0.0314, y_hi + 0.006, -0.4258),
    ):
        gy_c = 0.5 * (gy0 + gy1)
        gy_h = 0.5 * (gy1 - gy0)
        for face_lbl, x_bot, ang_rad, f_sign in (
            ("front", x_gf_bot, ang_front, -1.0),
            ("back", x_gb_bot, ang_back, +1.0),
        ):
            x_top = x_bot - groove_dz * math.tan(ang_rad)
            dx_g = x_top - x_bot
            glen = math.hypot(dx_g, groove_dz)
            ry_g = math.atan2(dx_g, groove_dz)  # negative (-12.62 deg or -5.004 deg)
            # Outward normal of box thickness away from groove interior
            gx = 0.5 * (x_top + x_bot) + f_sign * 0.5 * groove_thick * math.cos(ry_g)
            gz = 0.5 * (groove_z_top + groove_z_bot) - f_sign * 0.5 * groove_thick * math.sin(ry_g)
            wg = slot_body.add_geom()
            wg.name = f"slot_groove_{side}_{face_lbl}"
            wg.type = mujoco.mjtGeom.mjGEOM_BOX
            wg.pos = [gx, gy_c, gz]
            wg.quat = rpy_to_wxyz([0.0, ry_g, 0.0])
            wg.size = [0.5 * groove_thick, gy_h, 0.5 * glen]
            wg.group = 3
            wg.mass = 0.0
            wg.contype = 1
            wg.conaffinity = 6
            wg.condim = 3
            wg.friction = list(roller_fric)
            wg.solref = list(solref)
            wg.solimp = list(solimp)
            wg.material = "collision_debug_mat"

        # Bottom roller seat pocket (exact CAD left/right heights: -425.8 / -422.6 + floor_dz, synchronized with floor!)
        z_seat_top = z_seat_nom + dz_floor_shift
        _add_box_geom(
            slot_body, f"slot_groove_{side}_seat",
            (-0.104, gy0, z_seat_top - 0.014), (-0.056, gy1, z_seat_top),
            contype=1, conaffinity=6, friction=roller_fric, solref=solref, solimp=solimp,
        )

    # (B) Left & Right Slot Upper Rollers (exact CAD cylinder: X=-93.0, Z=-159.5, R=10.5 mm -> X[-103.5,-82.5], Z_bot=-170.0 mm!)
    # At 0 deg seated: mod_mid_lug sits at Z=[-210, -175.7], X=[-96.9, -75.7] -> 14.4 mm horizontal overlap directly underneath!
    # Vertical 0 deg extraction immediately hits slot_upper_roller (reproduces Real-Machine Manual #72!),
    # while -10 deg descent/extraction passes cleanly with >=5 mm clearance through the workpiece open Y_mod [40, 96] mm side channel!
    for side, uy0, uy1 in (("left", -0.4180, -0.4095), ("right", 0.0225, 0.0310)):
        ur = slot_body.add_geom()
        ur.name = f"slot_upper_roller_{side}"
        ur.type = mujoco.mjtGeom.mjGEOM_CYLINDER
        ur.pos = [-0.0930, 0.5 * (uy0 + uy1), -0.1595]
        ur.quat = rpy_to_wxyz([math.pi / 2.0, 0.0, 0.0])  # cylinder axis along slot Y!
        ur.size = [0.0105, 0.5 * (uy1 - uy0), 0.0]        # radius 10.5 mm (Ø21 mm), width 8.5 mm
        ur.group = 3
        ur.mass = 0.0
        ur.contype = 1
        ur.conaffinity = 6
        ur.condim = 3
        ur.friction = list(roller_fric)
        ur.solref = list(solref)
        ur.solimp = list(solimp)
        ur.material = "collision_debug_mat"

    # (C) Left & Right Outer Angled Ramp Stops (mates mod_lower_side front face X=-128.3 at Z=-415..-324 mm!)
    # Clears mod_lower_side (-128.3 mm) by ~4.5 mm nominally along -10 deg descent and provides synchronized
    # front-lower stop simultaneously with bottom roller pocket seating!
    x_inner_bot = -0.1255  # -125.5 mm at Z=-460 -> -133.4 mm at Z=-415 (clears mod_lower_side -128.3 mm by +5.1 mm!)
    x_inner_top = x_inner_bot - dz_w * tan10
    dx_f = x_inner_top - x_inner_bot
    wall_len = math.hypot(dx_f, dz_w)
    ry_front = math.atan2(dx_f, dz_w)   # -10.00 deg!
    mid_x = 0.5 * (x_inner_top + x_inner_bot) - 0.5 * wall_thick * math.cos(ry_front)
    mid_z = 0.5 * (z_top_w + (-0.460)) + 0.5 * wall_thick * math.sin(ry_front)

    for wname, wy0, wy1 in (
        ("slot_outer_ramp_left", y_lo - 0.020, -0.388),
        ("slot_outer_ramp_right", -0.017, y_hi + 0.020),
    ):
        wf = slot_body.add_geom()
        wf.name = wname
        wf.type = mujoco.mjtGeom.mjGEOM_BOX
        wf.pos = [mid_x, 0.5 * (wy0 + wy1), mid_z]
        wf.quat = rpy_to_wxyz([0.0, ry_front, 0.0])
        wf.size = [0.5 * wall_thick, 0.5 * (wy1 - wy0), 0.5 * wall_len]
        wf.group = 3
        wf.mass = 0.0
        wf.contype = 1
        wf.conaffinity = 6
        wf.condim = 3
        wf.friction = list(fric)
        wf.solref = list(solref)
        wf.solimp = list(solimp)
        wf.material = "collision_debug_mat"

    # Reference site at slot_origin
    ss = slot_body.add_site()
    ss.name = "slot_origin_site"
    ss.pos = [0.0, 0.0, 0.0]
    ss.size = [0.012, 0.012, 0.012]
    ss.rgba = [0.2, 0.9, 0.4, 0.9]

    # 3. Overhead 60 fps USB eye-to-hand camera (synced 1:1 with real calibrated T_base_overhead & K_overhead!)
    if add_overhead_camera:
        oh_pos = [0.97570, 0.11057, 2.17336]
        oh_quat = [0.989479, 0.022087, 0.141614, 0.019701]
        oh_fovy = 59.879
        oh_yaml = REPO_ROOT / "config" / "real" / "overhead_usb_homography.yaml"
        if oh_yaml.is_file():
            try:
                import cv2 as _cv2

                _fs = _cv2.FileStorage(str(oh_yaml), _cv2.FILE_STORAGE_READ)
                _T_bo = _fs.getNode("T_base_overhead").mat()
                _K_oh = _fs.getNode("K_overhead").mat()
                _fs.release()
                if _T_bo is not None and _T_bo.shape == (4, 4):
                    oh_pos = [float(v) for v in _T_bo[:3, 3]]
                    # OpenCV optical (+X right, +Y down, +Z forward) -> MuJoCo camera (+X right, +Y up, -Z forward)
                    _R_mj = _T_bo[:3, :3] @ np.diag([1.0, -1.0, -1.0])
                    oh_quat = mat_to_wxyz(_R_mj)
                if _K_oh is not None and _K_oh.shape == (3, 3) and float(_K_oh[1, 1]) > 50.0:
                    oh_fovy = float(math.degrees(2.0 * math.atan(360.0 / float(_K_oh[1, 1]))))
            except Exception:
                pass
        oh = spec.worldbody.add_camera()
        oh.name = "overhead_usb"
        oh.pos = oh_pos
        oh.quat = oh_quat
        oh.fovy = oh_fovy

        # Also add a side overview camera for crisp Studio/video inspection
        ov = spec.worldbody.add_camera()
        ov.name = "cell_overview"
        ov.pos = [2.35, 1.65, 1.45]
        # Look toward (0.80, 0.25, 0.35)
        fwd = np.array([0.80, 0.25, 0.35]) - np.array([2.35, 1.65, 1.45])
        z_cam = -fwd / np.linalg.norm(fwd)
        x_cam = np.cross(np.array([0.0, 0.0, 1.0]), z_cam)
        x_cam /= np.linalg.norm(x_cam)
        y_cam = np.cross(z_cam, x_cam)
        ov.quat = mat_to_wxyz(np.column_stack([x_cam, y_cam, z_cam]))
        ov.fovy = 48.0

    # Optional dynamic obstacle body (mocap) for Phase 3 overhead USB real-time obstacle avoidance
    if add_dynamic_obstacle:
        obs = spec.worldbody.add_body()
        obs.name = "dynamic_obstacle"
        obs.mocap = True
        obs.pos = [0.80, 0.25, -5.0]  # parked below floor when inactive
        og = obs.add_geom()
        og.name = "dynamic_obstacle_geom"
        og.type = mujoco.mjtGeom.mjGEOM_CYLINDER
        og.size = [0.06, 0.18, 0.0]
        og.group = 0
        og.contype = 1
        og.conaffinity = 15
        og.rgba = [0.92, 0.22, 0.18, 0.90]

    return slot_body
