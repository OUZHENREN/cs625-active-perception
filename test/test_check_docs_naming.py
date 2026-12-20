"""Unit tests for repository-wide docs naming & placement checks in scripts/check_docs.py."""

from __future__ import annotations

import importlib.util
import pathlib


ROOT = pathlib.Path(__file__).resolve().parents[1]


def _load_check_docs():
    spec = importlib.util.spec_from_file_location("check_docs_mod", ROOT / "scripts" / "check_docs.py")
    assert spec and spec.loader
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_repo_docs_naming_has_zero_violations():
    mod = _load_check_docs()
    violations = mod.find_doc_naming_violations(ROOT)
    assert violations == [], f"unexpected docs naming violations: {violations}"


def test_find_doc_naming_violations_catches_common_mistakes(tmp_path: pathlib.Path):
    mod = _load_check_docs()
    docs = tmp_path / "docs"
    # Valid files that must pass
    valid = [
        docs / "README.md",
        docs / "TODO.md",
        docs / "QUESTIONS.md",
        docs / "worklogs" / "README.md",
        docs / "worklogs" / "2026-12" / "2026-12-05_WORKLOG_SAMPLE.md",
        docs / "reference" / "elite_cs625_manual_spec.md",
        docs / "decisions" / "ADR-007-sample.md",
        docs / "plans" / "2026-12.md",
        docs / "plans" / "2026-12_PLAN_SAMPLE.md",
        docs / "todos" / "2026-W49_2026-12-01_2026-12-07.md",
        docs / "questions" / "2026-W50_2026-12-07_2026-12-13.md",
        docs / "literature" / "NOTES_INDEX.md",
        docs / "literature" / "notes" / "ABCD1234_示例笔记.md",
        docs / "literature" / "notes" / "arXiv-2501-18037_示例.md",
        # Read-only archive is ignored even with old/stray filenames
        docs / "archive" / "2026-12-05-docs-cleanup" / "stray.code-workspace",
        docs / "plans" / "archive" / "old" / "anything.md",
    ]
    for p in valid:
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text("# ok\n", encoding="utf-8")

    assert mod.find_doc_naming_violations(tmp_path) == []

    # Invalid files that must each be caught
    invalid = [
        docs / "cs625.code-workspace",
        docs / "random_note.md",
        docs / "worklogs" / "WORKLOG_2026-08-02_BAD.md",
        docs / "worklogs" / "2026-12" / "2026-11-30_WORKLOG_WRONG_MONTH.md",
        docs / "reference" / "2026-11-23_UPPER_SPEC.md",
        docs / "reference" / "PAPER_DATA_中文.md",
        docs / "todos" / "2026-12_FROZEN_条目.md",
    ]
    for p in invalid:
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text("# bad\n", encoding="utf-8")

    violations = mod.find_doc_naming_violations(tmp_path)
    assert len(violations) == len(invalid), f"expected {len(invalid)} violations, got {violations}"


def test_todo_week_tidy_moves_done_items_to_section_9(tmp_path: pathlib.Path, monkeypatch):
    spec = importlib.util.spec_from_file_location("todo_week_mod", ROOT / "scripts" / "todo_week.py")
    assert spec and spec.loader
    todo_mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(todo_mod)

    todo_file = tmp_path / "TODO.md"
    todo_file.write_text(
        "# 待办（当前周）\n\n"
        "**本周**：2026-12-01（周一）～ 2026-12-06（周日）\n\n"
        "## ⚠️ 下一步就做\n\n"
        "- [ ] 待办 A\n"
        "- [x] 已做完 B\n"
        "      子说明 B1\n\n"
        "## 一、主线\n\n"
        "- [x] 已做完 C\n"
        "- [ ] 待办 D\n\n"
        "## 九、本周已完成\n\n"
        "- [x] 原有完成 E\n",
        encoding="utf-8",
    )
    monkeypatch.setattr(todo_mod, "TODO", todo_file)
    monkeypatch.setattr("sys.argv", ["todo_week.py", "--tidy"])
    assert todo_mod.main() == 0

    out = todo_file.read_text(encoding="utf-8")
    sec9_idx = out.index("## 九、本周已完成")
    assert "- [x] " not in out[:sec9_idx]
    assert "- [x] 已做完 B\n      子说明 B1" in out[sec9_idx:]
    assert "- [x] 已做完 C" in out[sec9_idx:]
    assert "- [x] 原有完成 E" in out[sec9_idx:]
    assert "- [ ] 待办 A" in out[:sec9_idx]
    assert "- [ ] 待办 D" in out[:sec9_idx]


def test_check_docs_rejects_done_items_above_section_9(tmp_path: pathlib.Path, monkeypatch):
    mod = _load_check_docs()
    docs_dir = tmp_path / "docs"
    docs_dir.mkdir(parents=True, exist_ok=True)
    (docs_dir / "TODO.md").write_text(
        "# 待办（当前周）\n\n"
        "**本周**：2026-12-01（周一）～ 2026-12-06（周日）\n\n"
        "## ⚠️ 下一步就做\n\n"
        "- [x] 残留已完成项\n\n"
        "## 九、本周已完成\n\n"
        "- [x] 正常已完成项\n",
        encoding="utf-8",
    )
    monkeypatch.setattr(mod, "REPO", tmp_path)
    monkeypatch.setattr(mod, "PROBLEMS", [])
    mod.check_todo_structure()
    assert any("above '九、本周已完成'" in p for p in mod.PROBLEMS)


def test_check_docs_rejects_questions_problems(tmp_path: pathlib.Path, monkeypatch):
    mod = _load_check_docs()
    docs_dir = tmp_path / "docs"
    docs_dir.mkdir(parents=True, exist_ok=True)
    (docs_dir / "QUESTIONS.md").write_text(
        "# 问题台账（待扫清）\n\n"
        "**本周**：2026-12-14（周一）～ 2026-12-20（周日）\n\n"
        "## 一、定义冲突\n\n"
        "- [x] 残留已扫清项\n\n"
        "## 九、本周已扫清\n\n"
        "- [x] 正常已扫清项\n",
        encoding="utf-8",
    )
    monkeypatch.setattr(mod, "REPO", tmp_path)
    monkeypatch.setattr(mod, "PROBLEMS", [])
    mod.check_question_structure()
    joined = "\n".join(mod.PROBLEMS)
    assert "missing the '⚠️ 待扫清' block" in joined
    assert "above '九、本周已扫清'" in joined


def test_check_question_structure_accepts_wellformed(tmp_path: pathlib.Path, monkeypatch):
    mod = _load_check_docs()
    docs_dir = tmp_path / "docs"
    docs_dir.mkdir(parents=True, exist_ok=True)
    (docs_dir / "QUESTIONS.md").write_text(
        "# 问题台账（待扫清）\n\n"
        "**本周**：2026-12-14（周一）～ 2026-12-20（周日）\n\n"
        "## ⚠️ 待扫清\n\n"
        "- [ ] 待解决 A\n"
        "- [?] 待确认 B\n\n"
        "## 一、定义冲突\n\n"
        "- [ ] 待解决 C\n\n"
        "## 九、本周已扫清\n\n"
        "- [x] 已扫清 D\n",
        encoding="utf-8",
    )
    monkeypatch.setattr(mod, "REPO", tmp_path)
    monkeypatch.setattr(mod, "PROBLEMS", [])
    mod.check_question_structure()
    assert mod.PROBLEMS == [], mod.PROBLEMS
