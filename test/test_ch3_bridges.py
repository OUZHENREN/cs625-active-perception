"""第 3 章采集桥单元测试：local_view_optimizer 实时 JSON 接口、verify_handeye_board --export-csv、collect_ch3 --log-d2/--log-d3。"""

from __future__ import annotations

import csv
import json
import pathlib
import subprocess
import sys

import numpy as np

REPO = pathlib.Path(__file__).resolve().parents[1]


def _sample_measure_json(tmp_path: pathlib.Path, verdict: str = "OK") -> pathlib.Path:
    payload = {
        "pose_base_centre_mm": [885.5, 687.9, 127.1],
        "workpiece_yaw_deg": -25.8,
        "coverage_median": 0.978,
        "repeatability": {"translation_mm": 0.42, "rotation_deg": 0.078},
        "verdict": verdict,
        "reasons": [] if verdict == "OK" else ["low_coverage"],
        "per_group": [
            {
                "pose_base": {
                    "translation": [0.68042, 0.74514, 0.12124],
                    "quaternion": [0.236625, 0.971582, 0.004726, -0.003723],
                }
            }
        ],
    }
    p = tmp_path / f"meas_{verdict}.json"
    p.write_text(json.dumps(payload), encoding="utf-8")
    return p


def test_collect_ch3_log_d2_and_d3_bridges(tmp_path):
    meas = _sample_measure_json(tmp_path, "OK")
    d2_csv = tmp_path / "d2.csv"
    d3_csv = tmp_path / "d3.csv"

    r1 = subprocess.run(
        [sys.executable, str(REPO / "scripts" / "collect_ch3.py"),
         "--log-d2", "--station", "0@20261120", "--mode", "nominal", "--repeat", "1",
         "--json", str(meas), "--duration-s", "47.5", "--out", str(d2_csv)],
        capture_output=True, text=True,
    )
    assert r1.returncode == 0, r1.stderr
    with d2_csv.open(encoding="utf-8-sig") as fh:
        rows = list(csv.DictReader(fh))
    assert len(rows) == 1
    assert rows[0]["coverage"] == "0.9780"
    assert rows[0]["repeatability_mm"] == "0.420"
    assert rows[0]["rotation_deg"] == "0.0780"
    assert rows[0]["accepted"] == "True"

    r2 = subprocess.run(
        [sys.executable, str(REPO / "scripts" / "collect_ch3.py"),
         "--log-d3", "--part", "P1", "--operator", "S1", "--trial", "1",
         "--json", str(meas), "--axis", "x", "--out", str(d3_csv)],
        capture_output=True, text=True,
    )
    assert r2.returncode == 0, r2.stderr
    with d3_csv.open(encoding="utf-8-sig") as fh:
        rows3 = list(csv.DictReader(fh))
    assert len(rows3) == 1
    assert rows3[0]["value"] == "885.5000"
    assert rows3[0]["y_mm"] == "687.9000"
    assert rows3[0]["yaw_deg"] == "-25.8000"


def test_verify_handeye_board_export_csv_feeds_handeye_compare(tmp_path):
    from scipy.spatial.transform import Rotation as R
    real_he = json.loads((REPO / "config" / "handeye" / "tcp_to_camera.json").read_text(encoding="utf-8"))
    X = np.asarray(real_he["T_tcp_cam"], dtype=float)
    target = np.eye(4)
    target[:3, 3] = [1.0, 0.2, 0.5]
    rng = np.random.default_rng(123)
    fit_files, ho_files = [], []
    for i in range(10):
        ax = rng.normal(size=3)
        ang = rng.uniform(25.0, 70.0)
        ee = np.eye(4)
        ee[:3, :3] = R.from_rotvec(ax / np.linalg.norm(ax) * np.deg2rad(ang)).as_matrix()
        ee[:3, 3] = [0.7 + rng.uniform(-0.1, 0.1), 0.2 + rng.uniform(-0.1, 0.1), 0.5 + rng.uniform(-0.1, 0.1)]
        ct = np.linalg.inv(ee @ X) @ target
        p = tmp_path / f"b_{i:02d}.npz"
        np.savez(p, T_base_tcp=ee, T_base_flange=ee, T_cam_board=ct)
        (ho_files if i >= 7 else fit_files).append(str(p))

    out_csv = tmp_path / "d1.csv"
    r_exp = subprocess.run(
        [sys.executable, str(REPO / "scripts" / "verify_handeye_board.py"),
         "--export-csv", str(out_csv), "--fit", *fit_files, "--holdout", *ho_files, "--frame", "tcp"],
        capture_output=True, text=True,
    )
    assert r_exp.returncode == 0, r_exp.stderr
    r_cmp = subprocess.run(
        [sys.executable, str(REPO / "scripts" / "handeye_compare.py"),
         "--csv", str(out_csv), "--method", "all"],
        capture_output=True, text=True,
    )
    assert r_cmp.returncode == 0, r_cmp.stderr
    assert "经典 Tsai–Lenz" in r_cmp.stdout and "Daniilidis" in r_cmp.stdout


def test_local_view_optimizer_accepts_live_workpiece_pose_json(tmp_path):
    meas = _sample_measure_json(tmp_path, "OK")
    r = subprocess.run(
        [sys.executable, str(REPO / "scripts" / "local_view_optimizer.py"),
         "--station", "0@20261120", "--workpiece-pose-json", str(meas), "--stride", "32"],
        capture_output=True, text=True,
    )
    assert r.returncode == 0, r.stderr
    assert "plan_pose_ik.py" in r.stdout
