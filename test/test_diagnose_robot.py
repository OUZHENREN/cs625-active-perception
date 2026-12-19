"""Unit tests for the read-only diagnostics helpers (no ROS needed)."""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

from diagnose_robot import build_parser, quat_to_rpy  # noqa: E402


def test_quat_to_rpy_identity():
    roll, pitch, yaw = quat_to_rpy(0.0, 0.0, 0.0, 1.0)
    assert abs(roll) < 1e-9
    assert abs(pitch) < 1e-9
    assert abs(yaw) < 1e-9


def test_quat_to_rpy_yaw_90_degrees():
    half = math.radians(90.0) / 2.0
    roll, pitch, yaw = quat_to_rpy(0.0, 0.0, math.sin(half), math.cos(half))
    assert abs(math.degrees(yaw) - 90.0) < 1e-6


def test_parser_accepts_subcommands():
    parser = build_parser()
    args = parser.parse_args(["tf", "base_link", "tool0", "--timeout", "1"])
    assert args.command == "tf"
    assert args.parent == "base_link"
    assert args.child == "tool0"
