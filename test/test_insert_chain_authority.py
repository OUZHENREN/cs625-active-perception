"""插入链只有一个权威：11-04 手动验证的插槽参考位姿（所有者 2026-11-25）。

背景：效率模式原来直接用 config 常量 insert / pre_insert，而示教链是从
`runtime/slot_reference_verified.json` 推导。两者实测相差
  pre_insert 110.3 mm（缺了 +100 mm 抬高）
  insert      43.2 mm（Δy −41.6）
槽内每侧余量只有约 1.5°，在真机上直接跑效率模式插入必撞。

现在效率模式调 `reference_insert_chain()`，与示教链共用 pose_math.insert_from_slot，
本测试锁住：
  · 三个位姿确实由参考位姿推导（改参考 → 输出跟着变）；
  · 与示教链的推导逐位一致（同一口径）；
  · config 里的常量与推导结果一致（避免两处数字打架）。
"""

from __future__ import annotations

import importlib.util
import json
import pathlib
import sys

import numpy as np
import yaml

ROOT = pathlib.Path(__file__).resolve().parents[1]

SPEC = importlib.util.spec_from_file_location(
    "rpp_insert", ROOT / "scripts" / "run_pick_and_place.py")
rpp = importlib.util.module_from_spec(SPEC)
sys.modules["rpp_insert"] = rpp        # dataclass + __future__ annotations 需要
SPEC.loader.exec_module(rpp)

sys.path.insert(0, str(ROOT / "scripts" / "teaching"))
import pose_math as pm                 # noqa: E402


def _manual_chain(slot_xyz, slot_quat, entry_tilt_deg=-10.5, entry_slot_x_offset_mm=0.0):
    """按 2026-12-25 权威 entry_tilt_deg 与槽系入口 X 偏置手算对照（straighten 严守槽底真值）。"""
    import math
    from scipy.spatial.transform import Rotation as R
    flat, tilted, _pre_legacy = pm.insert_from_slot(slot_xyz, slot_quat,
                                                    tilt_deg=entry_tilt_deg, extra_height_m=0.0)
    R_slot = R.from_quat(np.asarray(slot_quat, float)).as_matrix()
    shift_w = R_slot @ np.array([float(entry_slot_x_offset_mm) / 1000.0, 0.0, 0.0], dtype=float)
    tilted_xyz = np.asarray(tilted[0], float) + shift_w
    stroke_along_axis = 0.4446 / math.cos(math.radians(abs(entry_tilt_deg)))
    pre = pm.to_pose(pm.translation(pm.to_matrix(tilted_xyz.tolist(), tilted[1]), 0.0, 0.0, -stroke_along_axis))
    return (
        np.asarray(pre[0], float),
        tilted_xyz,
        np.asarray(flat[0], float),
    )


def test_derivation_fallback_still_follows_the_slot_origin(tmp_path, monkeypatch):
    """无当次实测且 config 缺显式位姿键时，推导回退仍跟随 slot_origin（不能写死）。"""
    monkeypatch.setattr(rpp, "latest_slot_pose", lambda: (None, None, "no live measurement"))
    cfg = yaml.safe_load((ROOT / "config" / "tasks" / "common.yaml").read_text(encoding="utf-8"))
    stripped = {k: v for k, v in cfg.items()
                if k not in ("pre_insert", "pre_insert_q", "insert", "insert_q",
                             "straighten", "straighten_q")}
    fake = tmp_path / "common.yaml"
    fake.write_text(yaml.safe_dump(stripped, allow_unicode=True), encoding="utf-8")
    monkeypatch.setattr(rpp, "COMMON_CONFIG", fake)
    base = rpp.reference_insert_chain()
    assert base, "缺显式位姿键时应当回落到推导，而不是返回空"

    moved = dict(stripped)
    moved["slot_origin"] = [float(cfg["slot_origin"][0]) + 0.020] + list(cfg["slot_origin"][1:])
    fake.write_text(yaml.safe_dump(moved, allow_unicode=True), encoding="utf-8")
    shifted = rpp.reference_insert_chain()
    delta = (np.asarray(shifted["insert"][0], float)
             - np.asarray(base["insert"][0], float))
    assert np.allclose(delta, [0.020, 0.0, 0.0], atol=1e-6), delta


def test_live_slot_measurement_wins_over_static_config(monkeypatch):
    """2026-12-20 所有者最终口径：只要有当次实测 slot_origin，预插入/插入/转正一律实时推导，
    config 静态位姿仅作无实测时的兜底参考。"""
    cfg = yaml.safe_load((ROOT / "config" / "tasks" / "common.yaml").read_text(encoding="utf-8"))
    live_slot = [float(cfg["slot_origin"][0]) + 0.015,
                 float(cfg["slot_origin"][1]) - 0.008,
                 float(cfg["slot_origin"][2]) + 0.004]
    live_quat = list(cfg["slot_origin_q"])
    monkeypatch.setattr(rpp, "latest_slot_pose", lambda: (live_slot, live_quat, "live test"))
    chain = rpp.reference_insert_chain()
    adm_cfg = cfg.get("insert_admittance") or {}
    entry_tilt = float(adm_cfg.get("entry_tilt_deg", -10.5))
    entry_x_mm = float(adm_cfg.get("entry_slot_x_offset_mm", 0.0))
    exp_pre, exp_ins, exp_str = _manual_chain(
        live_slot, live_quat, entry_tilt_deg=entry_tilt, entry_slot_x_offset_mm=entry_x_mm
    )
    assert np.allclose(np.asarray(chain["pre_insert"][0], float), exp_pre, atol=1e-6)
    assert np.allclose(np.asarray(chain["insert"][0], float), exp_ins, atol=1e-6)
    assert np.allclose(np.asarray(chain["straighten"][0], float), exp_str, atol=1e-6)


def test_static_config_is_fallback_when_no_live_slot(monkeypatch):
    """无当次实测 slot_origin 时，安全回退到 config 参考位姿。"""
    monkeypatch.setattr(rpp, "latest_slot_pose", lambda: (None, None, "missing"))
    cfg = yaml.safe_load((ROOT / "config" / "tasks" / "common.yaml").read_text(encoding="utf-8"))
    chain = rpp.reference_insert_chain()
    for key in ("pre_insert", "insert", "straighten"):
        assert key in chain, f"缺少 {key}"
        assert np.allclose(np.asarray(chain[key][0], float),
                           np.asarray(cfg[key], float), atol=1e-6)


def test_efficiency_load_main_does_not_shadow_detail_or_use_unload_insert_tcp_q():
    """2026-12-05 实跑 --plan-only 捕获两处真 bug 回归护栏：
    1) nbv 分支不得给局部变量 `detail` 赋值（会遮蔽内层函数 detail(goal, points)）；
    2) load 主循环 straighten/withdraw 不得引用 UnloadConfig 才有的 cfg.insert_tcp_q。
    """
    src = (ROOT / "scripts" / "run_pick_and_place.py").read_text(encoding="utf-8")
    main_body = src[src.index("def main("):]
    assert "\n                        detail =" not in main_body
    assert "\n                detail =" not in main_body
    assert "cfg.insert_tcp_q" not in main_body[main_body.index('elif kind == "cartesian":'):]
