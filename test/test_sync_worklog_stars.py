"""Tests for scripts/sync_worklog.sh leading ⭐~⭐⭐⭐ importance prefix and dedup cleanup."""
from __future__ import annotations

import os
import pathlib
import subprocess

REPO = pathlib.Path(__file__).resolve().parents[1]
SYNC_SH = REPO / "scripts" / "sync_worklog.sh"


def _run_sync(src: pathlib.Path, worklog_dir: pathlib.Path, extra_args: list[str] | None = None) -> subprocess.CompletedProcess:
    env = os.environ.copy()
    env["CS625_OBSIDIAN_WORKLOG_DIR"] = str(worklog_dir)
    cmd = ["bash", str(SYNC_SH), str(src)] + (extra_args or [])
    return subprocess.run(cmd, cwd=str(REPO), env=env, capture_output=True, text=True, timeout=30)


def test_sync_worklog_h1_stars_and_dedup_migration(tmp_path: pathlib.Path):
    vault_root = tmp_path / "04-课题与项目"
    wl_dir = vault_root / "02_CS625项目" / "工作日志"
    wl_dir.mkdir(parents=True)

    src = tmp_path / "2026-12-29_WORKLOG_MILESTONE_TEST.md"
    src.write_text("# ⭐⭐⭐ 2026-12-29 全链路提效闭环与里程碑\n\n内容测试。\n", encoding="utf-8")

    # Seed both an old unstarred and an old mid-starred copy to verify auto-dedup!
    old_plain = wl_dir / "2026-12-29_全链路提效闭环与里程碑.md"
    old_mid = wl_dir / "2026-12-29_⭐⭐⭐全链路提效闭环与里程碑.md"
    old_plain.write_text("old plain", encoding="utf-8")
    old_mid.write_text("old mid", encoding="utf-8")

    res = _run_sync(src, wl_dir)
    assert res.returncode == 0, res.stderr
    expected = wl_dir / "⭐⭐⭐2026-12-29_全链路提效闭环与里程碑.md"
    assert expected.is_file()
    assert expected.read_text(encoding="utf-8") == src.read_text(encoding="utf-8")
    assert not old_plain.exists()
    assert not old_mid.exists()


def test_sync_worklog_cli_stars_override_and_zero_stars(tmp_path: pathlib.Path):
    wl_dir = tmp_path / "02_CS625项目" / "工作日志"
    wl_dir.mkdir(parents=True)

    src = tmp_path / "2026-12-28_WORKLOG_REGULAR.md"
    src.write_text("# 2026-12-28 普通调试记录\n\n常规排障。\n", encoding="utf-8")

    # Default (unimportant) -> no leading stars
    res0 = _run_sync(src, wl_dir)
    assert res0.returncode == 0, res0.stderr
    plain = wl_dir / "2026-12-28_普通调试记录.md"
    assert plain.is_file()

    # Promote to ⭐⭐ via --stars 2 -> moves to leading prefix and cleans up plain copy
    res2 = _run_sync(src, wl_dir, ["--stars", "2"])
    assert res2.returncode == 0, res2.stderr
    two = wl_dir / "⭐⭐2026-12-28_普通调试记录.md"
    assert two.is_file()
    assert not plain.exists()

    # Subsequent sync without --stars preserves existing ⭐⭐ prefix automatically
    res_keep = _run_sync(src, wl_dir)
    assert res_keep.returncode == 0, res_keep.stderr
    assert two.is_file()
    assert not plain.exists()

    # Explicit --stars 0 strips stars cleanly back to unstarred
    res_strip = _run_sync(src, wl_dir, ["--stars", "0"])
    assert res_strip.returncode == 0, res_strip.stderr
    assert plain.is_file()
    assert not two.exists()


def test_sync_worklog_sibling_plan_target(tmp_path: pathlib.Path):
    proj_root = tmp_path / "04-课题与项目"
    wl_dir = proj_root / "02_CS625项目" / "工作日志"
    plan_dir = proj_root / "01_研究规划"
    wl_dir.mkdir(parents=True)
    plan_dir.mkdir(parents=True)

    plan = tmp_path / "2026-12-29_PLAN_TEST_BLUEPRINT.md"
    plan.write_text("# 2026-12-29 测试规划蓝图\n\n正文。\n", encoding="utf-8")

    res = _run_sync(plan, wl_dir, ["--to", "01_研究规划", "--stars", "2"])
    assert res.returncode == 0, res.stderr
    out = plan_dir / "⭐⭐2026-12-29_测试规划蓝图.md"
    assert out.is_file()
