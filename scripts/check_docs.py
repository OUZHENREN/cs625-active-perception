#!/usr/bin/env python3
"""Consistency checks for the documents this project relies on.

Why (owner, 2026-11-07): a whole batch of manual entries was reported as "added" while
nothing changed on disk, because the script anchored on a heading that had since been edited
and str.replace silently matched nothing.  Documentation edits need the same verification as
code edits, so this script checks the properties that a silent failure would break:

  1. every "## N." section in the manual is present in strict ascending order 1..N and code fences are balanced;
  2. the manual index table rows match sections 1..N in ascending order;
  3. every repository path mentioned in the docs actually exists;
  4. every commit hash mentioned in the docs exists in git;
  5. agent_memory.md stays ≤300 lines, has no duplicated rule keys, and matches key code safety constants;
  6. docs/TODO.md structure and recent work-log chronological timestamps (with single midnight wrap) hold;
  7. active docs/ directories follow repository naming & placement rules (no misplaced or inverted-date files).

Usage:
    python3 scripts/check_docs.py [--verbose] [--naming-only]

Exit codes: 0 all checks pass; 1 at least one problem found; 2 could not read a document.
"""

from __future__ import annotations

import argparse
import pathlib
import re
import subprocess
import sys

sys.stdout.reconfigure(line_buffering=True)

REPO = pathlib.Path(__file__).resolve().parents[1]
MANUAL = REPO / "docs" / "manuals" / "2026-11-03_MANUAL_REAL_MACHINE_EXPERIENCE.md"
AGENT_MEMORY = REPO / "docs" / "agent_memory.md"
DOC_GLOBS = ("docs/**/*.md", "README.md", "AGENTS.md")

PROBLEMS: list[str] = []


def problem(text: str) -> None:
    PROBLEMS.append(text)
    print(f"  [FAIL] {text}")


def section_numbers(text: str) -> list[int]:
    return [int(m) for m in re.findall(r"^## (\d+)\.", text, flags=re.MULTILINE)]


def check_manual() -> None:
    if not MANUAL.exists():
        problem(f"manual missing: {MANUAL.relative_to(REPO)}")
        return
    text = MANUAL.read_text()
    numbers = section_numbers(text)
    print(f"manual: {len(numbers)} numbered sections")
    if not numbers:
        problem("manual has no numbered sections")
        return
    expected = list(range(1, max(numbers) + 1))
    if numbers != expected:
        missing = sorted(set(expected) - set(numbers))
        extra = sorted(set(numbers) - set(expected))
        duplicates = sorted({n for n in numbers if numbers.count(n) > 1})
        out_of_order = [(a, b) for a, b in zip(numbers, numbers[1:]) if b <= a]
        problem(f"manual section numbering: missing={missing} unexpected={extra} "
                f"duplicated={duplicates} out_of_order={out_of_order[:5]}")
    else:
        print(f"  [ok] sections 1..{max(numbers)} complete, unique and ascending")

    index_block = text[text.index("## 索引"):text.index("## 1.")]
    index_rows = [int(m) for m in re.findall(r"^\| (\d+) \|", index_block, flags=re.MULTILINE)]
    if index_rows != expected:
        problem(f"manual index rows {len(index_rows)} do not match ascending 1..{len(expected)} "
                f"(missing={sorted(set(expected) - set(index_rows))}, "
                f"extra={sorted(set(index_rows) - set(expected))})")
    else:
        print(f"  [ok] index table lists all {len(index_rows)} entries in order")

    in_fence = False
    fence_line = 0
    for lineno, line in enumerate(text.splitlines(), 1):
        stripped = line.strip()
        if stripped.startswith("```"):
            if not in_fence:
                in_fence = True
                fence_line = lineno
            elif stripped == "```":
                in_fence = False
            else:
                problem(f"manual nested/unclosed code fence at line {lineno} (opened at {fence_line})")
    if in_fence:
        problem(f"manual unclosed code fence starting at line {fence_line}")


def collect_referenced_paths() -> dict[str, set[str]]:
    """Repository-relative paths mentioned in the docs."""
    found: dict[str, set[str]] = {}
    for pattern in DOC_GLOBS:
        for path in REPO.glob(pattern):
            if not path.is_file():
                continue
            # Historical records (work logs, archived docs) cite files as they existed then;
            # re-checking them would only flag history.  Only live docs must resolve.
            rel = str(path.relative_to(REPO))
            # 2026-11-26：文献笔记里会引用"尚未产出的笔记""计划要写的脚本"，
            # 那是研究过程记录，不是失效链接；和历史日志一样不参与路径校验。
            if rel.startswith(("docs/worklogs/", "docs/archive/", "docs/literature/notes/")):
                continue
            for match in re.findall(r"`((?:docs|scripts|config|src|test)/[^`\s]+)`",
                                    path.read_text(errors="ignore")):
                # Glob patterns, placeholders and bare directory mentions are not concrete
                # files; checking them only produces noise (2026-11-07).
                if any(token in match for token in ("*", "{", "<", ">", "?", "...")):
                    continue
                if match.endswith("/"):
                    continue
                found.setdefault(match, set()).add(str(path.relative_to(REPO)))
    return found


def check_agents_md() -> None:
    """确保 AGENTS.md 严格小于 18 KB，防止超出 24 KB 截断线导致安全红线丢失。"""
    path = REPO / "AGENTS.md"
    if not path.is_file():
        problem("AGENTS.md missing")
        return
    size = path.stat().st_size
    print(f"AGENTS.md: {size} bytes ({size / 1024:.1f} KB)")
    if size > 18432:
        problem(f"AGENTS.md exceeds 18 KB limit ({size} bytes > 18432); slim it so safety rules are never truncated")


def resolve_reference(ref: str, allow_archive_fallback: bool = True) -> pathlib.Path | None:
    """Locate a cited path, tolerating the 2026-11-07 reorganisation.

    Historical work logs cite files by their pre-reorg location (docs/worklogs/<file>,
    docs/<file>).  Those citations must keep working without rewriting history, so a
    reference is resolved against:
      1. its literal path;
      2. docs/worklogs/<YYYY-MM>/<basename>   (work logs moved into month folders);
      3. docs/archive/**/<basename>          (outdated docs kept read-only);
      4. docs/reference/<basename>            (updated technical reference).
    """
    # 2026-11-26：文档里常用 `config/tasks/common.yaml:workpiece_views` 这种
    # "文件:键名" 的写法（指向 YAML 的某个键，不是文件）。这里把 :键名 也剥掉，
    # 否则每条这样的引用都会被误判成"路径不存在"（文献笔记里出现很多）。
    ref = re.sub(r":[A-Za-z_][\w.\-]*$", "", ref)
    ref = re.sub(r":\d+(-\d+)?$", "", ref)      # strip a trailing :line or :line-line
    ref = re.sub(r"::[A-Za-z_][\w.]*\(\)?$", "", ref)   # strip a trailing ::symbol reference
    literal = REPO / ref
    if literal.exists():
        return literal
    name = pathlib.PurePosixPath(ref).name
    if not name or "." not in name:
        return None
    parent = pathlib.PurePosixPath(ref).parent.name
    candidates: list[pathlib.Path] = []
    if "worklogs" in ref:
        candidates += sorted(REPO.glob(f"docs/worklogs/*/{name}"))
    # Only historical documents (manual / history / archived plans) may silently resolve moved/archived paths
    if allow_archive_fallback:
        candidates += sorted(REPO.glob(f"docs/archive/**/{name}"))
        candidates += [REPO / "scripts" / "paper_tools" / name]
    candidates += [REPO / "docs" / "reference" / name,
                   REPO / "docs" / "manuals" / name]
    if parent:
        candidates += sorted(REPO.glob(f"**/{parent}/{name}"))
    for candidate in candidates:
        if not allow_archive_fallback and "docs/archive/" in candidate.relative_to(REPO).as_posix():
            continue
        if candidate.exists():
            return candidate
    return None


def check_paths(verbose: bool) -> None:
    referenced = collect_referenced_paths()
    missing: dict[str, set[str]] = {}
    for ref, where in referenced.items():
        # Historical manual / ADRs / archived weekly todos / archived plans may reference archived files by old names
        hist_only = all(
            w.startswith(("docs/manuals/", "docs/plans/archive/", "docs/todos/", "docs/decisions/"))
            or w == "docs/agent_memory_history.md"
            for w in where
        )
        allow_arch = hist_only or ref.startswith("docs/archive/")
        if resolve_reference(ref, allow_archive_fallback=allow_arch) is None:
            missing[ref] = where
    print(f"referenced paths: {len(referenced)} checked, {len(missing)} missing")
    for ref, where in sorted(missing.items()):
        problem(f"referenced path does not exist: {ref}  (cited in {sorted(where)[:3]})")


def check_commits() -> None:
    hashes: dict[str, set[str]] = {}
    for pattern in DOC_GLOBS:
        for path in REPO.glob(pattern):
            if not path.is_file():
                continue
            rel = str(path.relative_to(REPO))
            if rel.startswith(("docs/worklogs/", "docs/archive/")):
                continue          # historical citations, checked only for live docs
            text = path.read_text(errors="ignore")
            for match in re.findall(
                    r"(?:commit|提交|Commit|COMMIT)[^\n]{0,24}?\b([0-9a-f]{7,40})\b", text):
                hashes.setdefault(match[:7], set()).add(str(path.relative_to(REPO)))
    if not hashes:
        return
    result = subprocess.run(["git", "cat-file", "--batch-check=%(objectname)"],
                            input="\n".join(hashes), cwd=REPO,
                            capture_output=True, text=True)
    lines = result.stdout.splitlines()
    unknown = [h for h, line in zip(hashes, lines) if "missing" in line]
    print(f"commit hashes: {len(hashes)} checked, {len(unknown)} unknown")
    for short in unknown:
        problem(f"commit hash not in this repository: {short} "
                f"(cited in {sorted(hashes[short])[:3]})")


def check_agent_memory() -> None:
    if not AGENT_MEMORY.exists():
        problem("docs/agent_memory.md missing")
        return
    text = AGENT_MEMORY.read_text()
    line_count = len(text.splitlines())
    if line_count > 300:
        problem(f"agent_memory exceeds 300-line limit: {line_count} lines")
    keys = re.findall(r"^(?:-\s+)?\*\*(.{2,40}?)\*\*", text, flags=re.MULTILINE)
    duplicates = sorted({k for k in keys if keys.count(k) > 1})
    print(f"agent_memory: {len(keys)} bold rules ({line_count} lines)")
    if duplicates:
        problem(f"agent_memory duplicated rules: {duplicates[:5]}")

    exec_src = (REPO / "scripts" / "execute_assembly_chunks.py").read_text()
    slider_src = (REPO / "scripts" / "set_speed_slider.py").read_text()
    pick_src = (REPO / "scripts" / "run_pick_and_place.py").read_text()
    num_pat = r"([0-9]+(?:\.[0-9]+)?)"
    m_speed = re.search(rf"^MAX_JOINT_SPEED_RAD_S\s*=\s*{num_pat}", exec_src, re.MULTILINE)
    m_hard = re.search(rf"^HARD_MAX_JOINT_SPEED_RAD_S\s*=\s*{num_pat}", exec_src, re.MULTILINE)
    m_delta = re.search(rf"^MAX_JOINT_DELTA_RAD\s*=\s*{num_pat}", exec_src, re.MULTILINE)
    m_slider = re.search(rf"^DEFAULT_FRACTION\s*=\s*{num_pat}", slider_src, re.MULTILINE)
    m_backoff = re.search(rf"^INSERT_TOOL_X_BACKOFF_M\s*=\s*{num_pat}", pick_src, re.MULTILINE)
    checks = [
        ("MAX_JOINT_SPEED_RAD_S", m_speed, rf"\bMAX_JOINT_SPEED_RAD_S\s*=\s*{num_pat}"),
        ("HARD_MAX_JOINT_SPEED_RAD_S", m_hard, rf"\bHARD_MAX_JOINT_SPEED_RAD_S\s*=\s*{num_pat}"),
        ("MAX_JOINT_DELTA_RAD", m_delta, rf"\bMAX_JOINT_DELTA_RAD\s*=\s*{num_pat}"),
        ("DEFAULT_FRACTION", m_slider, rf"\bDEFAULT_FRACTION\s*=\s*{num_pat}"),
        ("INSERT_TOOL_X_BACKOFF_M", m_backoff, rf"\bINSERT_TOOL_X_BACKOFF_M\s*=\s*{num_pat}"),
    ]
    for name, src_match, doc_pat in checks:
        if not src_match:
            problem(f"constant {name} missing in script")
            continue
        code_val = float(src_match.group(1))
        doc_matches = [float(v) for v in re.findall(doc_pat, text)]
        if not doc_matches or any(abs(v - code_val) > 1e-6 for v in doc_matches):
            problem(f"agent_memory {name}={doc_matches} mismatches code={code_val}")


TODO_GROUPS = (
    "⚠️ 下一步就做",
    "一、", "二、", "三、", "四、", "五、", "六、", "七、", "八、", "九、",
)
# 追加式编号的典型形态：六b / 六k / 六l …（所有者 2026-11-26 明确禁止）
APPEND_STYLE_GROUP = re.compile(r"^##\s*[一二三四五六七八九]\s*[a-zA-Z]")


def check_todo_structure() -> None:
    """TODO 必须有固定分组结构，且禁止追加式编号（所有者 2026-11-26 定）。

    背景：TODO 曾膨胀到 230 行，编号顺序变成 一→六→六b→六l→六k→六j→六f…，
    读的人找不到"下一步做什么"。规则只写在 AGENTS 里不够，这里让提交时拦住。
    """
    path = REPO / "docs" / "TODO.md"
    if not path.is_file():
        problem("docs/TODO.md missing")
        return
    text = path.read_text(encoding="utf-8")
    headings = [ln.strip() for ln in text.splitlines() if ln.startswith("## ")]
    if not headings:
        problem("TODO has no section headings")
        return

    append_style = [h for h in headings if APPEND_STYLE_GROUP.match(h)]
    if append_style:
        problem(f"TODO uses append-style numbering (forbidden): {append_style[:3]}")

    # 必须包含"下一步就做"分组（否则又会出现"不知道先做什么"）
    if not any("下一步就做" in h for h in headings):
        problem("TODO is missing the '⚠️ 下一步就做' block at the top")

    # 分组顺序必须符合白名单顺序（允许缺组，但不允许乱序）
    order = {prefix: i for i, prefix in enumerate(TODO_GROUPS)}
    seen = []
    for h in headings:
        for prefix in TODO_GROUPS:
            if prefix in h:
                seen.append(order[prefix])
                break
    if seen != sorted(seen):
        problem(f"TODO groups are out of order: {[h for h in headings]}")

    # 已完成项必须归拢到「九、本周已完成」，禁止堆叠在上方未完成分组里（所有者 2026-12-05 定）
    stray_done: list[str] = []
    cur_section = ""
    in_fence = False
    for ln in text.splitlines():
        s = ln.strip()
        if s.startswith("```"):
            in_fence = not in_fence
            continue
        if in_fence:
            continue
        if ln.startswith("## "):
            cur_section = ln[3:].strip()
            continue
        if ln.startswith("- [x] ") and not cur_section.startswith("九、"):
            stray_done.append(f"[{cur_section}] {ln[:50]}")
    if stray_done:
        problem(
            f"TODO has {len(stray_done)} completed '- [x]' item(s) above '九、本周已完成' "
            f"(run 'python3 scripts/todo_week.py --tidy'): {stray_done[:3]}"
        )


QUESTION_GROUPS = (
    "⚠️ 待扫清", "一、", "二、", "三、", "四、", "五、", "六、", "七、", "八、", "九、",
)


def check_question_structure() -> None:
    """QUESTIONS 台账必须固定分组结构、禁止追加式编号、且上方无残留 - [x]（所有者 2026-12-19 定）。

    背景：同一事实在多个文件各定义一份、改了没改干净，导致命令语义不清。TODO 记"要做什么"，
    QUESTIONS 记"哪里说不清/数据打架"，两者同样需要结构固定、每周滚动。
    """
    path = REPO / "docs" / "QUESTIONS.md"
    if not path.is_file():
        problem("docs/QUESTIONS.md missing")
        return
    text = path.read_text(encoding="utf-8")
    headings = [ln.strip() for ln in text.splitlines() if ln.startswith("## ")]
    if not headings:
        problem("QUESTIONS has no section headings")
        return

    append_style = [h for h in headings if APPEND_STYLE_GROUP.match(h)]
    if append_style:
        problem(f"QUESTIONS uses append-style numbering (forbidden): {append_style[:3]}")

    if not any("待扫清" in h for h in headings):
        problem("QUESTIONS is missing the '⚠️ 待扫清' block at the top")

    order = {prefix: i for i, prefix in enumerate(QUESTION_GROUPS)}
    seen = []
    for h in headings:
        for prefix in QUESTION_GROUPS:
            if prefix in h:
                seen.append(order[prefix])
                break
    if seen != sorted(seen):
        problem(f"QUESTIONS groups are out of order: {[h for h in headings]}")

    stray_done: list[str] = []
    cur_section = ""
    in_fence = False
    for ln in text.splitlines():
        s = ln.strip()
        if s.startswith("```"):
            in_fence = not in_fence
            continue
        if in_fence:
            continue
        if ln.startswith("## "):
            cur_section = ln[3:].strip()
            continue
        if ln.startswith("- [x] ") and not cur_section.startswith("九、"):
            stray_done.append(f"[{cur_section}] {ln[:50]}")
    if stray_done:
        problem(
            f"QUESTIONS has {len(stray_done)} cleared '- [x]' item(s) above '九、本周已扫清' "
            f"(run 'python3 scripts/question_week.py --tidy'): {stray_done[:3]}"
        )


WORKLOG_SECTION = re.compile(r"^#{2,3}\s+\d{1,2}:\d{2}\b")


def validate_worklog_timestamps(times: list[tuple[int, int]]) -> str | None:
    """校验工作日志时间戳递增性（允许单次跨越午夜 18:xx–23:xx -> 00:xx–05:xx）。"""
    wrapped = False
    prev_mins = -1
    for hh, mm in times:
        if not (0 <= hh <= 23 and 0 <= mm <= 59):
            return f"invalid HH:MM timestamp {(hh, mm)}"
        if wrapped and hh >= 6:
            return f"post-midnight timestamp {hh:02d}:{mm:02d} exceeded 05:59"
        mins = hh * 60 + mm
        if mins < prev_mins:
            prev_hh = prev_mins // 60
            if not wrapped and prev_hh >= 18 and hh < 6:
                wrapped = True
            else:
                return f"time-stamped sections are not chronological ({['%02d:%02d' % t for t in times]})"
        prev_mins = mins
    duplicates = {t for t in times if times.count(t) > 1}
    if duplicates:
        return f"duplicate section timestamps {['%02d:%02d' % t for t in sorted(duplicates)]}"
    return None


def check_worklog_format() -> None:
    """工作日志：时间戳节必须按时间单调递增，且每节至少有"做了什么/结果"之一。

    背景（所有者 2026-11-26）：曾出现两个 14:10 重复节、以及一整节用完全不同的
    密排编号列表写，与其它节的统一结构冲突。这里只校验可机器判定的部分。
    """
    logs = sorted((REPO / "docs" / "worklogs").glob("*/*WORKLOG*.md"))
    for path in logs[-3:]:                     # 只查最近三份，避免历史日志误报
        text = path.read_text(encoding="utf-8")
        times: list[tuple[int, int]] = []
        for ln in text.splitlines():
            m = WORKLOG_SECTION.match(ln.strip())
            if m:
                stamp = re.search(r"(\d{1,2}):(\d{2})", ln)
                if stamp:
                    times.append((int(stamp.group(1)), int(stamp.group(2))))
        if len(times) < 2:
            continue
        err = validate_worklog_timestamps(times)
        if err:
            problem(f"{path.name}: {err}")


DOCS_ROOT_WHITELIST = {
    "README.md",
    "TODO.md",
    "QUESTIONS.md",
    "agent_memory.md",
    "agent_memory_history.md",
}
FORBIDDEN_DOC_SUFFIXES = (".code-workspace", ".bak", ".tmp", ".swp", "~")
FORBIDDEN_DOC_NAMES = {".DS_Store", "Thumbs.db"}
INVERTED_DATE_PREFIX = re.compile(
    r"^(?:WORKLOG|HANDOFF|PLAN|SPEC|REVIEW|MANUAL)_\d{4}-\d{2}-\d{2}"
)
WORKLOG_MONTH_DIR = re.compile(r"^\d{4}-\d{2}$")
WORKLOG_FILENAME = re.compile(
    r"^\d{4}-\d{2}-\d{2}_(?:WORKLOG|HANDOFF|PLAN|SPEC|REVIEW)_[A-Z0-9_]+\.md$"
)
DECISION_FILENAME = re.compile(r"^ADR-\d{3}-[a-z0-9-]+\.md$")
PLAN_FILENAME = re.compile(r"^(?:\d{4}-\d{2}\.md|\d{4}-\d{2}(?:-\d{2})?_[A-Z0-9_]+\.md)$")
REFERENCE_FILENAME = re.compile(r"^[a-z0-9_]+\.md$")
MANUAL_FILENAME = re.compile(r"^\d{4}-\d{2}-\d{2}_MANUAL_[A-Z0-9_]+\.md$")
TODO_ARCHIVE_FILENAME = re.compile(
    r"^\d{4}-W\d{2}_\d{4}-\d{2}-\d{2}_\d{4}-\d{2}-\d{2}\.md$"
)
LIT_ROOT_FILENAME = re.compile(
    r"^(?:README\.md|[A-Z0-9_]+\.md|\d{4}-\d{2}-\d{2}_[A-Za-z0-9_]+\.(?:md|ris|bib|csv))$"
)
LIT_NOTE_FILENAME = re.compile(r"^(?:[A-Z0-9]{8}|arXiv-\d{4}-\d{4,5})_.+\.md$")
LIT_TEMPLATE_FILENAME = re.compile(r"^(?:\d{4}-\d{2}-\d{2}_)?[A-Z0-9_]+\.md$")


def find_doc_naming_violations(repo_root: pathlib.Path = REPO) -> list[str]:
    """扫描 docs/ 活跃目录，返回所有不符合命名或归位规范的文件违规描述。"""
    docs_dir = repo_root / "docs"
    if not docs_dir.is_dir():
        return ["docs/ directory missing"]

    violations: list[str] = []
    for path in sorted(docs_dir.rglob("*")):
        if not path.is_file():
            continue
        rel = path.relative_to(docs_dir)
        parts = rel.parts
        rel_str = f"docs/{rel.as_posix()}"
        name = path.name

        # 历史归档与冻结实验矩阵只读不校验
        if parts[0] == "archive":
            continue
        if len(parts) >= 2 and parts[0] == "plans" and parts[1] == "archive":
            continue
        if parts[0] == "evidence" and len(parts) >= 2 and parts[1].startswith("minimum_showcase_matrix_"):
            continue

        # 全局红线：临时/IDE/倒置日期前缀文件
        if name in FORBIDDEN_DOC_NAMES or name.endswith(FORBIDDEN_DOC_SUFFIXES):
            violations.append(f"forbidden stray/temp file in docs/: {rel_str}")
            continue
        if INVERTED_DATE_PREFIX.match(name):
            violations.append(
                f"date must come first (YYYY-MM-DD_<TYPE>_<TOPIC>.md): {rel_str}"
            )
            continue

        # 1. docs/ 根目录白名单
        if len(parts) == 1:
            if name not in DOCS_ROOT_WHITELIST:
                violations.append(
                    f"unexpected file in docs/ root (move to subdir or archive): {rel_str}"
                )
            continue

        top = parts[0]
        # 2. docs/worklogs/YYYY-MM/YYYY-MM-DD_<TYPE>_<TOPIC>.md
        if top == "worklogs":
            if len(parts) == 2 and name == "README.md":
                continue
            if len(parts) != 3 or not WORKLOG_MONTH_DIR.match(parts[1]):
                violations.append(
                    f"worklog must live inside docs/worklogs/YYYY-MM/: {rel_str}"
                )
                continue
            if not WORKLOG_FILENAME.match(name):
                violations.append(
                    f"worklog filename must match YYYY-MM-DD_<TYPE>_<TOPIC>.md: {rel_str}"
                )
            elif not name.startswith(parts[1]):
                violations.append(
                    f"worklog date prefix mismatches folder {parts[1]}: {rel_str}"
                )
        # 3. docs/decisions/ADR-NNN-<slug>.md
        elif top == "decisions":
            if name != "README.md" and (len(parts) != 2 or not DECISION_FILENAME.match(name)):
                violations.append(
                    f"decision filename must match ADR-NNN-slug.md: {rel_str}"
                )
        # 4. docs/plans/
        elif top == "plans":
            if name != "README.md" and (len(parts) != 2 or not PLAN_FILENAME.match(name)):
                violations.append(
                    f"plan filename must match YYYY-MM.md or YYYY-MM[-DD]_UPPER_TOPIC.md: {rel_str}"
                )
        # 5. docs/reference/
        elif top == "reference":
            if name != "README.md" and (len(parts) != 2 or not REFERENCE_FILENAME.match(name)):
                violations.append(
                    f"reference filename must be lowercase snake_case .md: {rel_str}"
                )
        # 6. docs/manuals/
        elif top == "manuals":
            if len(parts) == 2:
                if name != "README.md" and not MANUAL_FILENAME.match(name):
                    violations.append(
                        f"manual filename must match YYYY-MM-DD_MANUAL_TOPIC.md: {rel_str}"
                    )
            elif len(parts) == 3 and parts[1] == "debug":
                if name != "README.md" and not REFERENCE_FILENAME.match(name):
                    violations.append(
                        f"debug manual filename must be lowercase snake_case .md: {rel_str}"
                    )
            else:
                violations.append(f"unexpected nesting under docs/manuals/: {rel_str}")
        # 7. docs/todos/
        elif top == "todos":
            if name != "README.md" and (len(parts) != 2 or not TODO_ARCHIVE_FILENAME.match(name)):
                violations.append(
                    f"todos/ only holds weekly rollovers (YYYY-WNN_YYYY-MM-DD_YYYY-MM-DD.md): {rel_str}"
                )
        # 7b. docs/questions/（与 todos 同规范的周归档）
        elif top == "questions":
            if name != "README.md" and (len(parts) != 2 or not TODO_ARCHIVE_FILENAME.match(name)):
                violations.append(
                    f"questions/ only holds weekly rollovers (YYYY-WNN_YYYY-MM-DD_YYYY-MM-DD.md): {rel_str}"
                )
        # 8. docs/literature/
        elif top == "literature":
            if len(parts) == 2:
                if not LIT_ROOT_FILENAME.match(name):
                    violations.append(
                        f"literature root file must be UPPER.md or YYYY-MM-DD_name.(md|ris|bib|csv): {rel_str}"
                    )
            elif len(parts) == 3 and parts[1] == "notes":
                if not LIT_NOTE_FILENAME.match(name):
                    violations.append(
                        f"literature note must start with 8-char Zotero key or arXiv-YYMM-NNNNN_: {rel_str}"
                    )
            elif len(parts) == 3 and parts[1] == "templates":
                if not LIT_TEMPLATE_FILENAME.match(name):
                    violations.append(
                        f"literature template filename invalid: {rel_str}"
                    )
            else:
                violations.append(f"unexpected nesting under docs/literature/: {rel_str}")

    return violations


def check_doc_naming() -> None:
    """检查 docs/ 全部活跃目录的命名规范与目录归位（防日志日期倒置、中文混拼、错位文件）。"""
    violations = find_doc_naming_violations(REPO)
    if not violations:
        print("doc naming & placement: OK (0 violations)")
    else:
        print(f"doc naming & placement: {len(violations)} violation(s)")
        for v in violations:
            problem(v)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--verbose", action="store_true")
    parser.add_argument(
        "--naming-only",
        action="store_true",
        help="only check docs/ naming & placement conventions",
    )
    args = parser.parse_args()

    if args.naming_only:
        print("== doc naming & placement ==")
        check_doc_naming()
    else:
        print("== manual structure ==")
        check_manual()
        print("\n== referenced paths ==")
        check_paths(args.verbose)
        print("\n== commit hashes ==")
        check_commits()
        print("\n== AGENTS.md size ==")
        check_agents_md()
        print("\n== agent memory ==")
        check_agent_memory()
        print("\n== TODO structure ==")
        check_todo_structure()
        print("\n== QUESTIONS structure ==")
        check_question_structure()
        print("\n== work-log format ==")
        check_worklog_format()
        print("\n== doc naming & placement ==")
        check_doc_naming()

    print()
    if PROBLEMS:
        print(f"{len(PROBLEMS)} PROBLEM(S) FOUND")
        return 1
    print("ALL DOC CHECKS PASSED")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
