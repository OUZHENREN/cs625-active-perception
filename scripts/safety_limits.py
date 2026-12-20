#!/usr/bin/env python3
"""单一权威安全限位加载器（读取 config/tasks/common.yaml:safety_limits）。

避免 execute_assembly_chunks / plan_pose_ik / goto_park_pose / record_insert_poses /
plan_pose_once / force_admittance_stream 各自维护一份过期副本。
"""
from __future__ import annotations

import math
import pathlib
from typing import Any

import yaml

REPO = pathlib.Path(__file__).resolve().parents[1]
COMMON_YAML = REPO / "config" / "tasks" / "common.yaml"

JOINT_ORDER: tuple[str, ...] = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)

# 与 config/tasks/common.yaml:safety_limits 同步的 fail-closed 默认值（2026-12-18 真机定案）
_FALLBACK_JOINT_LIMITS_DEG: dict[str, tuple[float, float]] = {
    "shoulder_pan_joint": (-110.0, 110.0),
    "shoulder_lift_joint": (-135.0, 15.0),
    "elbow_joint": (-160.0, -45.0),
    "wrist_1_joint": (-160.0, 160.0),
    "wrist_2_joint": (-160.0, 160.0),
    "wrist_3_joint": (-160.0, 160.0),
}


def load_safety_limits(path: pathlib.Path = COMMON_YAML) -> dict[str, Any]:
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        sec = data.get("safety_limits")
        if isinstance(sec, dict):
            return sec
    except Exception:  # noqa: BLE001
        pass
    return {}


def load_joint_limits_deg(path: pathlib.Path = COMMON_YAML) -> dict[str, tuple[float, float]]:
    sec = load_safety_limits(path)
    raw = sec.get("joint_limits_deg")
    out = dict(_FALLBACK_JOINT_LIMITS_DEG)
    if isinstance(raw, dict):
        for j in JOINT_ORDER:
            pair = raw.get(j)
            if isinstance(pair, (list, tuple)) and len(pair) == 2:
                out[j] = (float(pair[0]), float(pair[1]))
    return out


def load_joint_limits_rad(path: pathlib.Path = COMMON_YAML) -> tuple[tuple[str, float, float], ...]:
    deg = load_joint_limits_deg(path)
    return tuple((j, math.radians(deg[j][0]), math.radians(deg[j][1])) for j in JOINT_ORDER)
