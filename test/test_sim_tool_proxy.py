"""仿真工具碰撞代理的尺寸必须覆盖真实闭合跨度（2026-12-19）。

旧值 y=0.140 m 比真实支撑臂外跨 0.204 m 少 64 mm → 仿真里工具比真实窄，
会"钻过"真机钻不过的缝。这类错误方向是危险的（把碰撞判成不碰撞）。
"""
from __future__ import annotations
import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import sim_robot_description as srd  # noqa: E402

MESH_DIR = (Path(srd.__file__).resolve().parent.parent
            / "src" / "cs625_ap_description" / "meshes" / "tool")


def _bbox(path: Path):
    with path.open("rb") as fh:
        fh.read(80)
        count = struct.unpack("<I", fh.read(4))[0]
        lo = [1e9] * 3
        hi = [-1e9] * 3
        for _ in range(count):
            fh.read(12)
            for _ in range(3):
                v = struct.unpack("<3f", fh.read(12))
                for i in range(3):
                    lo[i] = min(lo[i], v[i])
                    hi[i] = max(hi[i], v[i])
            fh.read(2)
    return lo, hi


def test_proxy_width_covers_real_finger_span():
    lo_l, hi_l = _bbox(MESH_DIR / "gripper_arm_left.stl")
    lo_r, hi_r = _bbox(MESH_DIR / "gripper_arm_right.stl")
    span_y = max(hi_l[1], hi_r[1]) - min(lo_l[1], lo_r[1])
    size = [float(v) for v in srd.DEFAULT_PROXY_SIZE.split()]
    assert size[1] >= span_y - 0.005, (size[1], span_y)


def test_proxy_depth_covers_arms():
    lo, hi = _bbox(MESH_DIR / "gripper_arm_left.stl")
    size = [float(v) for v in srd.DEFAULT_PROXY_SIZE.split()]
    assert size[2] >= (hi[2] - lo[2]) - 0.005
    assert size[0] >= (hi[0] - lo[0]) - 0.005
