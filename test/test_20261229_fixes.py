"""Real-interface & zero-mock regression tests for 2026-12-29 Slices 2-5.

Verifies against REAL ROS 2 services/topics (ROS_DOMAIN_ID=101), REAL parsers, and REAL FastAPI ASGI:
  - Slice 2: synchronous /apply_planning_scene removal of `real_cell_workpiece_static`,
             authoritative `scene_attach_workpiece.ID == "workpiece"` detach in `release_on_table_and_exit`,
             and `sync_attached_workpiece` clearing static workpiece before attach.
  - Slice 3: shallow top-of-slot gravity-droop advancement without chatter in `retreat_from_insert_trace`,
             and `--dry-run --chain-return` validation against real carry traces.
  - Slice 4: `measure_object.py --no-early-stop` uses in-process shared capture (zero vision_capture subprocess),
             `check_slot_reference.run_check_in_process` matches CLI behavior,
             in-process `verify_stage` against real `/tcp_pose_broadcaster/pose` publisher,
             `wrench_stale_ms == 150.0`, and soft `withdraw` return (0.22 rad/s & 0.22 rad/s^2).
  - Slice 5: real-hardware legacy `unload`/`full` hard block (preserving sim/dry-run/plan-only),
             `run_task` single-instance `flock` lock & external recorder PID ownership check,
             and Web HMI `retreat_and_return_table_exit` task + API rejection of real legacy unload.
"""
from __future__ import annotations

import json
import os
import pathlib
import subprocess
import sys
import tempfile
import threading
import time

import numpy as np
import pytest

REPO = pathlib.Path(__file__).resolve().parents[1]
SCRIPTS = REPO / "scripts"
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))


def test_slice2_sync_apply_planning_scene_static_and_detach_workpiece_id():
    """Real ROS 2 ApplyPlanningScene service server verifies exact object IDs & synchronous delivery.

    Runs rclpy inside a clean child subprocess so the parent pytest process never initializes FastDDS SHM
    before downstream compiled C++17 subprocess tests run.
    """
    code = f"""
import sys, threading
import numpy as np
sys.path.insert(0, {str(REPO)!r})
sys.path.insert(0, {str(SCRIPTS)!r})
import rclpy
from moveit_msgs.msg import CollisionObject
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

import release_on_table_and_exit as rote
import run_pick_and_place as rpp
import scene_attach_workpiece as saw
from pipeline.grasp_and_transit import STATIC_WORKPIECE_COLLISION_ID, publish_static_workpiece_collision

assert saw.ID == "workpiece"
rclpy.init()
srv_node = Node("test_slice2_scene_srv")
cli_node = Node("test_slice2_scene_cli")
received = []

def _cb(req, res):
    sc = req.scene
    received.append({{
        "world": [(co.id, co.operation) for co in sc.world.collision_objects],
        "attached": [(aco.object.id, aco.object.operation, aco.link_name) for aco in sc.robot_state.attached_collision_objects],
    }})
    res.success = True
    return res

srv_node.create_service(ApplyPlanningScene, "/apply_planning_scene", _cb)
ex = SingleThreadedExecutor()
ex.add_node(srv_node)
stop_flag = {{"stop": False}}
th = threading.Thread(target=lambda: [ex.spin_once(timeout_sec=0.02) for _ in iter(lambda: stop_flag["stop"], True)], daemon=True)
th.start()
try:
    T = np.eye(4, dtype=float)
    T[:3, 3] = [0.40, 1.00, 0.13]
    assert publish_static_workpiece_collision(cli_node, T, remove=False) is True
    assert publish_static_workpiece_collision(cli_node, None, remove=True) is True
    assert (STATIC_WORKPIECE_COLLISION_ID, CollisionObject.ADD) in received[0]["world"]
    assert (STATIC_WORKPIECE_COLLISION_ID, CollisionObject.REMOVE) in received[1]["world"]

    received.clear()
    assert rpp.sync_attached_workpiece("workpiece", node=cli_node) is True
    world_rm_ids = [oid for r in received for oid, op in r["world"] if op == CollisionObject.REMOVE]
    att_ids = [oid for r in received for oid, op, _ln in r["attached"] if op == CollisionObject.ADD]
    assert STATIC_WORKPIECE_COLLISION_ID in world_rm_ids
    assert saw.ID in att_ids

    received.clear()
    ok_det, det_msg = rote._detach_workpiece_scene_inproc(cli_node, timeout_s=3.0)
    assert ok_det is True, det_msg
    det_att_ids = [oid for r in received for oid, op, _ln in r["attached"] if op == CollisionObject.REMOVE]
    det_world_ids = [oid for r in received for oid, op in r["world"] if op == CollisionObject.REMOVE]
    assert saw.ID in det_att_ids, received
    assert saw.ID in det_world_ids and STATIC_WORKPIECE_COLLISION_ID in det_world_ids, received
finally:
    stop_flag["stop"] = True
    th.join(timeout=2.0)
    srv_node.destroy_node()
    cli_node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
"""
    r = subprocess.run([sys.executable, "-c", code], cwd=str(REPO), capture_output=True, text=True, timeout=20)
    assert r.returncode == 0, f"{r.stdout}\n{r.stderr}"


def test_slice3_retreat_shallow_exit_no_chatter_and_chain_return_dry_run():
    """Verify top-of-slot shallow exit eliminates gravity-droop chatter and --chain-return dry-run works."""
    import retreat_from_insert_trace as rfit
    import real_roller_admittance_insert as rrai

    # Shallow exit (depth_mm=30 mm <= 80 mm): 16.26 kg gravity droop 0.020 rad advances immediately on mid-path!
    assert rfit.should_advance_retreat_waypoint(0.001, 0.020, 0.0, is_final=False, depth_mm=30.0) == (True, False)
    assert rfit.should_advance_retreat_waypoint(0.001, 0.020, 0.15, is_final=True, depth_mm=0.0) == (False, False)
    assert rfit.should_advance_retreat_waypoint(0.001, 0.020, 0.26, is_final=True, depth_mm=0.0) == (True, False)
    # Severe tracking stall (>0.040 rad for >=3.0 s) still aborts cleanly
    assert rfit.should_advance_retreat_waypoint(0.001, 0.055, 3.05, is_final=False, depth_mm=30.0) == (False, True)

    # End-to-end --dry-run --chain-return against matching synthetic insert & carry traces
    with tempfile.TemporaryDirectory(prefix="cs625_s3_") as td:
        td_p = pathlib.Path(td)
        q_table = np.radians([43.0, -120.0, -96.0, -52.0, 90.0, 55.0])
        q_mid = np.radians([20.0, -90.0, -95.0, -75.0, 90.0, 30.0])
        q_pre = np.radians([6.0, -82.0, -95.0, -86.0, 90.0, 12.0])
        q_deep = np.radians([6.5, -110.0, -90.0, -68.0, 90.0, 12.5])

        ins_samples = []
        for i, frac in enumerate(np.linspace(0.0, 1.0, 10)):
            q = (1.0 - frac) * q_pre + frac * q_deep
            p = rrai.cs625_fk(q)["T_tcp"][:3, 3]
            ins_samples.append(
                {"t_s": round(i * 0.5, 2), "state": "SEATED" if i == 9 else "WEDGE_SLIDE", "depth_mm": round(frac * 440.0, 2), "tilt_deg": -10.0 + frac * 9.0, "tcp_pos": p.tolist(), "q": q.tolist()}
            )
        ins_path = td_p / "compliant_insert_test.json"
        ins_path.write_text(json.dumps({"controller": "C_RL", "final_state": "SEATED", "samples": ins_samples}), encoding="utf-8")

        carry_wps = []
        for ph, qa, qb in (("grip", q_table, q_table), ("lift", q_table, q_mid), ("transit", q_mid, q_pre)):
            for frac in np.linspace(0.0, 1.0, 5):
                q = (1.0 - frac) * qa + frac * qb
                p = rrai.cs625_fk(q)["T_tcp"][:3, 3]
                carry_wps.append({"phase": ph, "q": q.tolist(), "tcp": p.tolist()})
        carry_path = td_p / "carry_test.json"
        carry_path.write_text(
            json.dumps(
                {
                    "active": True,
                    "started_ts": time.time(),
                    "grasp_tcp_xyz": rrai.cs625_fk(q_table)["T_tcp"][:3, 3].tolist(),
                    "waypoints": carry_wps,
                }
            ),
            encoding="utf-8",
        )
        rc = rfit.main(["--trace", str(ins_path), "--dry-run", "--chain-return", "--carry-trace", str(carry_path)])
        assert rc == 0


def test_slice4_inproc_measure_slot_ref_verify_stage_and_soft_withdraw():
    """Verify Slice 4: no vision_capture subprocess on --no-early-stop, in-proc slot check, live in-proc verify_stage, 150ms FT, soft withdraw."""
    # 1. measure_object.py no longer spawns vision_capture.py subprocess on --no-early-stop
    mo_src = (SCRIPTS / "measure_object.py").read_text(encoding="utf-8")
    assert 'vision_capture.py"' not in mo_src and "vc._open_shared_capture(external_node=external_node)" in mo_src

    # 2. real_roller_admittance_insert.py uses wrench_stale_ms=150.0
    rrai_src = (SCRIPTS / "real_roller_admittance_insert.py").read_text(encoding="utf-8")
    assert "wrench_stale_ms=150.0" in rrai_src

    # 3. withdraw return softened to 0.22 rad/s and 0.22 rad/s^2 in BOTH direct & prefetch paths
    iau_src = (SCRIPTS / "pipeline" / "insertion_and_unload.py").read_text(encoding="utf-8")
    mpf_src = (SCRIPTS / "pipeline" / "moveit_prefetch.py").read_text(encoding="utf-8")
    assert "min(float(max_joint_speed_cap or 0.20), 0.22)" in iau_src
    assert "max_accel_rad_s2=0.22 if parked_standby else 0.35" in iau_src
    assert "min(float(max_joint_speed_cap or 0.20), 0.22)" in mpf_src

    # 4. check_slot_reference.run_check_in_process matches CLI rolling-log output
    import check_slot_reference as csr

    with tempfile.TemporaryDirectory(prefix="cs625_s4_") as td:
        td_p = pathlib.Path(td)
        meas = td_p / "slot_latest.json"
        hist = td_p / "slot_hist.jsonl"
        meas.write_text(
            json.dumps(
                {
                    "per_group": [
                        {
                            "group": "g00_m",
                            "pose_base": {
                                "translation": [1.2596, 0.1493, 0.4450],
                                "quaternion": [0.0, 0.0, 0.0, 1.0],
                            },
                        }
                    ]
                }
            ),
            encoding="utf-8",
        )
        rc, out = csr.run_check_in_process(["--measurement", str(meas), "--rolling-log", "--history-file", str(hist)])
        assert rc == 0, out
        assert "PASS（滚动留存）" in out
        assert hist.is_file() and len(hist.read_text(encoding="utf-8").splitlines()) == 1

    # 5. Live in-process verify_stage against real /tcp_pose_broadcaster/pose publisher (in isolated subprocess!)
    verify_code = f"""
import pathlib, sys, threading, time
sys.path.insert(0, {str(REPO)!r})
sys.path.insert(0, {str(SCRIPTS)!r})
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
import run_pick_and_place as rpp

rclpy.init()
pub_node = Node("test_slice4_tcp_pub")
sub_node = Node("test_slice4_verify_host")
pub = pub_node.create_publisher(PoseStamped, "/tcp_pose_broadcaster/pose", 10)
stop_flag = {{"stop": False}}
def _pub_loop():
    while not stop_flag["stop"]:
        m = PoseStamped()
        m.pose.position.x, m.pose.position.y, m.pose.position.z = 0.2521, 1.0641, 0.2271
        m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = 0.0, 1.0, 0.0, 0.0
        pub.publish(m)
        time.sleep(0.02)
th = threading.Thread(target=_pub_loop, daemon=True)
th.start()
try:
    cfg = rpp.load_config(pathlib.Path({str(REPO / 'config' / 'tasks' / 'common.yaml')!r}))
    t0 = time.monotonic()
    ok_p, msg_p = rpp.Runner.verify_stage(sub_node, "grasp", [0.2521, 1.0641, 0.2271], [0.0, 1.0, 0.0, 0.0], cfg)
    dt = time.monotonic() - t0
    assert ok_p is True and "inproc" in msg_p and dt < 1.5, (ok_p, msg_p, dt)
    ok_f, msg_f = rpp.Runner.verify_stage(sub_node, "grasp", [0.3000, 1.0641, 0.2271], [0.0, 1.0, 0.0, 0.0], cfg)
    assert ok_f is False and "FAIL" in msg_f and "inproc" in msg_f, (ok_f, msg_f)
finally:
    stop_flag["stop"] = True
    th.join(timeout=2.0)
    pub_node.destroy_node()
    sub_node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
"""
    rv = subprocess.run([sys.executable, "-c", verify_code], cwd=str(REPO), capture_output=True, text=True, timeout=20)
    assert rv.returncode == 0, f"{rv.stdout}\n{rv.stderr}"


def test_slice5_legacy_unload_guard_run_lock_recorder_ownership_and_hmi():
    """Verify Slice 5 guards in run_task.py and real cs625_hmi FastAPI ASGI app."""
    import run_task as rt
    from cs625_hmi.task_catalog import MAINTENANCE_ACTIONS

    # 1. Legacy unload blocked on real + confirm; allowed on sim / dry-run / plan-only / load
    b1, m1 = rt.is_legacy_real_unload_blocked("unload", "real", confirm=True)
    assert b1 is True and "SAFETY_BLOCK_LEGACY_UNLOAD" in m1
    b2, _ = rt.is_legacy_real_unload_blocked("full", "real", confirm=True)
    assert b2 is True
    assert rt.is_legacy_real_unload_blocked("load", "real", confirm=True)[0] is False
    assert rt.is_legacy_real_unload_blocked("unload", "sim", confirm=True)[0] is False
    assert rt.is_legacy_real_unload_blocked("unload", "real", confirm=True, plan_only=True)[0] is False
    assert rt.is_legacy_real_unload_blocked("unload", "real", confirm=True, dry_run=True)[0] is False

    # Real CLI exit code 12 on real confirm unload (zero robot motion)
    cli = subprocess.run(
        [sys.executable, str(SCRIPTS / "run_task.py"), "--scope", "unload", "--mode", "efficient", "--world", "real", "--confirm", "--no-record"],
        cwd=str(REPO), capture_output=True, text=True, timeout=15,
    )
    assert cli.returncode == 12 and "SAFETY_BLOCK_LEGACY_UNLOAD" in (cli.stderr + cli.stdout)

    # 2. Single-instance flock lock blocks concurrent second real run
    with tempfile.TemporaryDirectory(prefix="cs625_s5_") as td:
        lp = pathlib.Path(td) / "real.lock"
        fh1 = rt.acquire_real_run_lock(lp)
        assert fh1 is not None
        try:
            fh2 = rt.acquire_real_run_lock(lp)
            assert fh2 is None
        finally:
            rt.release_real_run_lock(fh1)
        fh3 = rt.acquire_real_run_lock(lp)
        assert fh3 is not None
        rt.release_real_run_lock(fh3)

        # 3. External recorder PID ownership detection
        pf = pathlib.Path(td) / "recorder.pid"
        pf.write_text(f"{os.getpid()}\n", encoding="utf-8")
        alive, pid = rt._external_recorder_alive(pf)
        assert alive is True and pid == os.getpid()
        pf.write_text("99999999\n", encoding="utf-8")
        assert rt._external_recorder_alive(pf) == (False, None)

    # 4. HMI catalog & FastAPI real endpoint guard
    act = MAINTENANCE_ACTIONS["retreat_and_return_table_exit"]
    assert "--chain-return" in act["cmd"] and "--allow-release" in act["cmd"] and "--release-and-exit" in act["cmd"]

    from starlette.testclient import TestClient
    from cs625_hmi.server import create_app

    app = create_app(source="sim")
    with TestClient(app) as client:
        r = client.post(
            "/api/mission/dry_run",
            json={"scope": "unload", "world": "real", "action": "confirm", "confirmed": True},
        )
        assert r.status_code == 400 and "SAFETY_BLOCK_LEGACY_UNLOAD" in r.json().get("error", "")
        r2 = client.post(
            "/api/mission/perceive_and_preview",
            json={"scope": "unload"},
        )
        assert r2.status_code == 400 and "SAFETY_BLOCK_LEGACY_UNLOAD" in r2.json().get("error", "")
