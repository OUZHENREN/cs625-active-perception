"""问题台账归档脚本（所有者 2026-12-19 定：口径歧义独立台账，每周滚动）。

只测纯逻辑：解析 / 统计 / 渲染 / 归档不覆盖。真正的文件操作在临时目录里做，
绝不碰 docs/QUESTIONS.md。
"""

from __future__ import annotations

import importlib.util
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location("question", ROOT / "scripts" / "question_week.py")
question = importlib.util.module_from_spec(SPEC)
sys.modules["question"] = question
SPEC.loader.exec_module(question)

SAMPLE = """# 问题台账（待扫清）

> 说明行不计入逻辑。

**本周**：2026-12-14（周一）～ 2026-12-20（周日）

---

## 一、定义冲突

- [ ] 甲口径打架
- [x] 乙已扫清
- [?] 丙待确认（卡在所有者拍值）

## 二、几何

- [ ] 丁待量
"""


def _write(tmp_path) -> pathlib.Path:
    path = tmp_path / "QUESTIONS.md"
    path.write_text(SAMPLE, encoding="utf-8")
    return path


def test_parse_and_stats(tmp_path):
    header, week_line, sections = question.parse(_write(tmp_path))
    assert week_line.startswith("**本周**：2026-12-14")
    cleared, open_, unclear = question.stats(sections)
    assert (cleared, open_, unclear) == (1, 2, 1)
    titles = [t for t, _ in sections]
    assert titles == ["一、定义冲突", "二、几何"]


def test_week_range_and_name(tmp_path):
    _, week_line, _ = question.parse(_write(tmp_path))
    start, end = question.week_range(week_line)
    assert str(start) == "2026-12-14" and str(end) == "2026-12-20"
    name = question.iso_week_name(start, end)
    assert name.endswith("_2026-12-14_2026-12-20.md") and "-W" in name


def test_rollover_drops_cleared_and_keeps_pending(tmp_path):
    path = _write(tmp_path)
    header, week_line, sections = question.parse(path)
    start, end = question.week_range(week_line)
    archive = question.render(header, week_line, sections, drop_done=False, start=start, end=end)
    assert "- [x] 乙已扫清" in archive            # 归档保留全部
    fresh = question.render(header, week_line, sections, drop_done=True,
                            start=end.replace(day=1), end=end)
    assert "- [x] 乙已扫清" not in fresh           # 新周不带已扫清
    assert "- [ ] 甲口径打架" in fresh
    assert "- [?] 丙待确认（卡在所有者拍值）" in fresh  # 待确认必须保留


def test_tidy_moves_cleared_to_section_9(tmp_path, monkeypatch):
    path = tmp_path / "QUESTIONS.md"
    path.write_text(
        "# 问题台账（待扫清）\n\n"
        "**本周**：2026-12-14（周一）～ 2026-12-20（周日）\n\n"
        "## ⚠️ 待扫清\n\n"
        "- [ ] 待办 A\n"
        "- [x] 已扫清 B\n"
        "      子说明 B1\n\n"
        "## 九、本周已扫清\n\n"
        "- [x] 原有 C\n",
        encoding="utf-8",
    )
    monkeypatch.setattr(question, "QUESTIONS", path)
    monkeypatch.setattr(sys, "argv", ["question_week.py", "--tidy"])
    assert question.main() == 0
    out = path.read_text(encoding="utf-8")
    sec9 = out.index("## 九、本周已扫清")
    assert "- [x] " not in out[:sec9]
    assert "- [x] 已扫清 B\n      子说明 B1" in out[sec9:]
    assert "- [x] 原有 C" in out[sec9:]
    assert "- [ ] 待办 A" in out[:sec9]


def test_live_questions_roundtrip_parses():
    live = ROOT / "docs" / "QUESTIONS.md"
    header, week_line, sections = question.parse(live)
    start, end = question.week_range(week_line)
    fresh = question.render(header, week_line, sections, drop_done=False, start=start, end=end)
    assert "## ⚠️ 待扫清" in fresh


def test_rollover_never_overwrites_existing_archive(tmp_path, monkeypatch):
    path = _write(tmp_path)
    archive_dir = tmp_path / "questions"
    monkeypatch.setattr(question, "QUESTIONS", path)
    monkeypatch.setattr(question, "ARCHIVE", archive_dir)
    header, week_line, _ = question.parse(path)
    start, end = question.week_range(week_line)
    archive_dir.mkdir()
    existing = archive_dir / question.iso_week_name(start, end)
    existing.write_text("OLD ARCHIVE\n", encoding="utf-8")
    monkeypatch.setattr(sys, "argv", ["question_week.py", "--rollover"])
    assert question.main() == 2
    assert existing.read_text(encoding="utf-8") == "OLD ARCHIVE\n"
