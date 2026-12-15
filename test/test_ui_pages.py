"""离线校验：两个检测页面的骨架与任务入口是否就位（不打开串口、不起服务）。"""
from __future__ import annotations

import importlib.util
import json
import pathlib

ROOT = pathlib.Path(__file__).resolve().parents[1]
SCRIPTS = ROOT / "scripts"


def _load(name: str):
    spec = importlib.util.spec_from_file_location(name, SCRIPTS / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_ft_page_has_both_tare_modes() -> None:
    mod = _load("ft_page")
    for key in ("offset", "baseline", "use_baseline"):
        assert key in mod.STATE
    page = mod.PAGE
    assert "偏移归零" in page and "存自重基线" in page and "扣除基线" in page
    assert "kg·m" in page                         # 原始单位仍以括号形式可见


def test_ft_page_shows_quality_counters() -> None:
    page = _load("ft_page").PAGE
    for token in ("帧率", "坏帧", "重同步"):
        assert token in page


def test_ft_page_reserves_the_stop_command() -> None:
    mod = _load("ft_page")
    assert mod.COMMAND_STREAM == bytes([0x48, 0xAA, 0x0D, 0x0A])
    assert mod.COMMAND_STOP == bytes([0x43, 0xAA, 0x0D, 0x0A])


def test_gripper_rejects_unknown_command_without_touching_hardware() -> None:
    mod = _load("gripper_page")
    out = mod.run_cmd("delete_everything")
    assert out["ok"] is False and "不支持" in out["error"]


def test_gripper_page_lists_the_expected_actions() -> None:
    page = _load("gripper_page").PAGE
    for token in ("初始化", "全开", "全闭", "到位", "夹持", "COM9"):
        assert token in page


def test_tasks_put_the_two_pages_right_after_the_camera() -> None:
    doc = json.loads((ROOT / ".vscode" / "tasks.json").read_text(encoding="utf-8"))
    labels = [t["label"] for t in doc["tasks"]]
    i = next(k for k, s in enumerate(labels) if s.startswith("⑦a 相机"))
    assert labels[i + 1].startswith("⑦b 力传感器")
    assert labels[i + 2].startswith("⑦c 夹爪")
    assert not any(s.startswith("⑦ ") for s in labels), "旧编号 ⑦ 应已改为 ⑦a"


def test_pitfall_document_covers_the_dangerous_points() -> None:
    text = (ROOT / "docs" / "reference" / "ft_sensor_calibration_pitfalls.md").read_text(encoding="utf-8")
    for token in ("460800", "28 字节", "9.80665", "对角", "SenserLinker", "断电重启"):
        assert token in text


def test_zero_calibration_file_is_consumable() -> None:
    """零点标定文件必须能被页面解析成 6 个数。"""
    mod = _load("ft_page")
    z = mod.load_zero("config/real/ft_sensor_calibration.json")
    assert z is not None and len(z) == 6
    assert abs(z[1] + 69.64) < 1.0          # Y 通道的大偏置
    cfg = json.loads((ROOT / "config" / "real" / "ft_sensor_calibration.json").read_text(encoding="utf-8"))
    assert 6.0 < cfg["tool_mass_kg"] < 6.8   # 与 6.409 kg 配置值同量级
    assert cfg["force_residual_rms_n"] < 2.0


def test_rated_ranges_match_the_manual() -> None:
    """额定量程必须与手册 p5/p11 一致（500/500/700 N、18/18/18 N·m）。"""
    cfg = json.loads((ROOT / "config" / "real" / "ft_sensor_calibration.json").read_text(encoding="utf-8"))
    assert cfg["rated_force_n"] == [500.0, 500.0, 700.0]
    assert cfg["rated_torque_nm"] == [18.0, 18.0, 18.0]
    mod = _load("ft_page")
    mod.load_rated(str(ROOT / "config" / "real" / "ft_sensor_calibration.json"))
    assert mod.STATE["rated_f"] == [500.0, 500.0, 700.0]
