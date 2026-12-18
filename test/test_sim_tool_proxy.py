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


def test_proxy_matches_tool0_body_envelope():
    """代理盒必须等于 tool0 本体实测包络（2026-12-19 重算）。

    分工：手指不在本代理盒里——当前 URDF 由 cs625_parallel_gripper.xacro 给双指各自碰撞
    （单侧 Y 0…120 mm、闭合外跨 240 mm）。旧测试把手指并进工具盒，是旧工具的写法。
    """
    lo, hi = _bbox(MESH_DIR / "tool0_20261205_collision.stl")
    size = [float(v) for v in srd.DEFAULT_PROXY_SIZE.split()]
    for axis in range(3):
        assert abs(size[axis] - (hi[axis] - lo[axis])) < 0.003, (axis, size, hi[axis] - lo[axis])
    origin = [float(v) for v in srd.DEFAULT_PROXY_ORIGIN.split()]
    for axis in range(3):
        centre = (hi[axis] + lo[axis]) / 2
        assert abs(origin[axis] - centre) < 0.003, (axis, origin, centre)


def test_finger_mesh_is_the_new_single_piece():
    """双指必须是 12-05 新版单侧整体件（Y 0…120 mm），不是旧的 gripper_arm_*.stl。"""
    lo, hi = _bbox(MESH_DIR / "finger_left_20261205.stl")
    assert abs((hi[1] - lo[1]) - 0.120) < 0.002
    assert abs((hi[2] - lo[2]) - 0.146) < 0.002
