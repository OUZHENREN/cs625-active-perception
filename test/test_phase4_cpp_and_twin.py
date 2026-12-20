#!/usr/bin/env python3
"""Phase 4 regression tests: compiled C++17 real-time binaries + 100+ Hz MuJoCo digital twin."""

from __future__ import annotations

import pathlib
import subprocess
import sys

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from sim_mujoco.digital_twin_monitor import benchmark_headless_hz


def test_cpp17_realtime_binaries_and_benchmarks():
    binaries = [
        REPO_ROOT / "install" / "cs625_motion_adapter" / "lib" / "cs625_motion_adapter" / "test_admittance_cpp",
        REPO_ROOT / "install" / "cs625_sensor_adapter" / "lib" / "cs625_sensor_adapter" / "test_kwr75_protocol_cpp",
        REPO_ROOT / "install" / "cs625_target_perception" / "lib" / "cs625_target_perception" / "test_fast_cad_icp_cpp",
    ]
    for bin_path in binaries:
        assert bin_path.is_file(), f"Missing compiled C++17 binary: {bin_path}"
        res = subprocess.run([str(bin_path)], capture_output=True, text=True, check=False)
        assert res.returncode == 0, f"{bin_path.name} failed:\n{res.stdout}\n{res.stderr}"
        assert "PASS" in res.stdout

    # Also verify all 5 ROS 2 C++17 production node executables exist
    prod_nodes = [
        REPO_ROOT / "install" / "cs625_motion_adapter" / "lib" / "cs625_motion_adapter" / "cs625_realtime_admittance_node",
        REPO_ROOT / "install" / "cs625_motion_adapter" / "lib" / "cs625_motion_adapter" / "cs625_persistent_planner_executor",
        REPO_ROOT / "install" / "cs625_sensor_adapter" / "lib" / "cs625_sensor_adapter" / "kwr75_rt_driver_node",
        REPO_ROOT / "install" / "cs625_sensor_adapter" / "lib" / "cs625_sensor_adapter" / "overhead_usb_observer_node",
        REPO_ROOT / "install" / "cs625_target_perception" / "lib" / "cs625_target_perception" / "fast_cad_icp_node",
    ]
    for node_bin in prod_nodes:
        assert node_bin.is_file(), f"Missing compiled C++17 ROS2 node: {node_bin}"


def test_mujoco_digital_twin_exceeds_100hz_and_previews():
    res = benchmark_headless_hz(400)
    assert res["meets_100hz_target"] is True
    assert res["sync_hz"] >= 100.0
    assert res["preview"]["screen_passed"] is True
    assert res["last_snapshot"]["safety_ok"] is True


def test_overhead_usb_dual_board_calibration_self_test():
    res = subprocess.run(
        [sys.executable, str(REPO_ROOT / "scripts" / "calibrate_overhead_usb.py"), "--self-test"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert res.returncode == 0, f"calibrate_overhead_usb --self-test failed:\n{res.stdout}\n{res.stderr}"
    assert '"passed": true' in res.stdout
    launch_file = REPO_ROOT / "src" / "cs625_bringup" / "launch" / "cs625_cpp_realtime.launch.py"
    assert launch_file.is_file()
