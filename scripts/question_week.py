#!/usr/bin/env python3
"""问题台账归档与滚动（所有者 2026-12-19 定）。

问题台账只有一个入口：``docs/QUESTIONS.md``（当前周）。每周把上周归档到
``docs/questions/<年>-W<周>_<起>_<止>.md``，``QUESTIONS.md`` 只保留**未解决/待确认**项。

标记：``- [ ]`` 待解决 ｜ ``- [?]`` 待确认（必须写清卡点） ｜ ``- [x]`` 已扫清。

用法
----
    python3 scripts/question_week.py --show      # 只打印当前周与统计（不写文件）
    python3 scripts/question_week.py --tidy      # 把上方分组里已扫清的 - [x] 自动移入「九、本周已扫清」
    python3 scripts/question_week.py --rollover  # 归档上周 + 重开本周（已扫清项不带到新周）

安全
----
· 只动 ``docs/QUESTIONS.md`` 与 ``docs/questions/``；归档文件**只新增不覆盖**（同名已存在则报错退出）。
· 解析规则很窄：只认 ``## `` 标题与 ``- [ ]`` / ``- [?]`` / ``- [x]`` 行；其余文本原样保留在文件头。
退出码：0 成功；2 归档文件已存在；3 文件结构异常。
"""

from __future__ import annotations

import argparse
import datetime as dt
import pathlib
import re
import sys

sys.stdout.reconfigure(line_buffering=True)

REPO = pathlib.Path(__file__).resolve().parents[1]
QUESTIONS = REPO / "docs" / "QUESTIONS.md"
ARCHIVE = REPO / "docs" / "questions"
HEADER_RE = re.compile(r"^\*\*本周\*\*：(\d{4}-\d{2}-\d{2})（.*?）～ (\d{4}-\d{2}-\d{2})")
ITEM_RE = re.compile(r"^- \[([ x?])\] (.*)$")


def _label(path: pathlib.Path) -> str:
    """仓库内显示相对路径；测试里路径可能在仓库外，退化成绝对路径。"""
    try:
        return str(path.relative_to(REPO))
    except ValueError:
        return str(path)


def parse(path: pathlib.Path) -> tuple[str, str, list[tuple[str, list[tuple[str, str, list[str]]]]]]:
    """返回 (文件头, 周区间行, [(小节标题, [("item"|"raw", mark, lines), ...]), ...])。"""
    text = path.read_text(encoding="utf-8")
    lines = text.splitlines()
    header: list[str] = []
    post_header: list[str] = []
    week_line = ""
    sections: list[tuple[str, list[tuple[str, str, list[str]]]]] = []
    current: list[tuple[str, str, list[str]]] | None = None
    in_fence = False
    for line in lines:
        if current is None:
            if line.startswith("## "):
                current = []
                sections.append((line[3:].strip(), current))
                continue
            if not week_line:
                found = HEADER_RE.match(line)
                if found:
                    week_line = line
                    continue
                header.append(line)
            else:
                post_header.append(line)
            continue

        if line.strip().startswith("```"):
            in_fence = not in_fence
            current.append(("raw", "", [line]))
            continue
        if not in_fence and line.startswith("## "):
            current = []
            sections.append((line[3:].strip(), current))
            continue
        if not in_fence:
            match = ITEM_RE.match(line)
            if match:
                current.append(("item", match.group(1), [line]))
                continue
            if (line.startswith(" ") or line.startswith("\t")) and line.strip() and current and current[-1][0] == "item":
                current[-1][2].append(line)
                continue
        current.append(("raw", "", [line]))
    if not week_line:
        raise SystemExit("QUESTIONS.md 里找不到 '**本周**：YYYY-MM-DD（…）～ YYYY-MM-DD' 行")
    if post_header:
        return "\n".join(header), week_line + "\n" + "\n".join(post_header), sections
    return "\n".join(header), week_line, sections


def stats(sections) -> tuple[int, int, int]:
    cleared = sum(1 for _, entries in sections for kind, mark, _ in entries if kind == "item" and mark == "x")
    open_ = sum(1 for _, entries in sections for kind, mark, _ in entries if kind == "item" and mark == " ")
    unclear = sum(1 for _, entries in sections for kind, mark, _ in entries if kind == "item" and mark == "?")
    return cleared, open_, unclear


def week_range(week_line: str) -> tuple[dt.date, dt.date]:
    found = HEADER_RE.match(week_line)
    assert found
    return (dt.date.fromisoformat(found.group(1)),
            dt.date.fromisoformat(found.group(2)))


def next_monday(date: dt.date) -> dt.date:
    return date + dt.timedelta(days=7 - date.weekday())


def iso_week_name(start: dt.date, end: dt.date) -> str:
    return f"{start.isocalendar().year}-W{start.isocalendar().week:02d}_{start}_{end}.md"


def render(header: str, week_line: str, sections, drop_done: bool,
           start: dt.date, end: dt.date) -> str:
    extra_lines = week_line.splitlines()[1:] if "\n" in week_line else []
    out = [header.rstrip(), "", f"**本周**：{start}（周一）～ {end}（周日）"]
    if extra_lines:
        while extra_lines and not extra_lines[-1].strip():
            extra_lines.pop()
        out.extend(extra_lines)
    out.append("")
    for title, entries in sections:
        kept = [
            (kind, mark, lines)
            for kind, mark, lines in entries
            if not (drop_done and kind == "item" and mark == "x")
        ]
        has_content = any(
            (kind == "item") or (kind == "raw" and any(ln.strip() and ln.strip() != "---" for ln in lines))
            for kind, _m, lines in kept
        )
        if drop_done and not has_content:
            continue
        out.append(f"## {title}")
        body: list[str] = []
        for _kind, _mark, lines in kept:
            body.extend(lines)
        while body and not body[0].strip():
            body.pop(0)
        while body and not body[-1].strip():
            body.pop()
        if body:
            out.append("")
            out.extend(body)
        out.append("")
    return "\n".join(out).rstrip() + "\n"


def tidy_done_items(sections):
    """把「九、本周已扫清」之前各分组中已扫清的 - [x] 自动归拢到该节。

    返回 (整理后的 sections, 移动条数)。
    """
    moved: list[tuple[str, str, list[str]]] = []
    cleaned: list[tuple[str, list[tuple[str, str, list[str]]]]] = []
    done_idx: int | None = None
    for title, entries in sections:
        if title.startswith("九、"):
            done_idx = len(cleaned)
            cleaned.append((title, list(entries)))
            continue
        kept: list[tuple[str, str, list[str]]] = []
        for kind, mark, lines in entries:
            if kind == "item" and mark == "x":
                moved.append((kind, mark, lines))
            else:
                kept.append((kind, mark, lines))
        cleaned.append((title, kept))

    if moved:
        if done_idx is None:
            cleaned.append(("九、本周已扫清", moved))
        else:
            title, entries = cleaned[done_idx]
            cleaned[done_idx] = (title, entries + moved)
    return cleaned, len(moved)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--show", action="store_true")
    parser.add_argument("--tidy", action="store_true",
                        help="把「九、本周已扫清」之前分组里的 - [x] 移到该节")
    parser.add_argument("--rollover", action="store_true")
    args = parser.parse_args()
    if not QUESTIONS.exists():
        print(f"{QUESTIONS} 不存在")
        return 3
    header, week_line, sections = parse(QUESTIONS)
    cleared, open_, unclear = stats(sections)
    start, end = week_range(week_line)
    print(f"当前周：{start} ～ {end}｜已扫清 {cleared}｜待解决 {open_}｜待确认 {unclear}")
    for title, entries in sections:
        pending = [lines[0] for kind, m, lines in entries if kind == "item" and m != "x"]
        if pending:
            print(f"  [{title}] 待处理 {len(pending)} 条")
    if args.tidy:
        cleaned, moved = tidy_done_items(sections)
        if moved:
            QUESTIONS.write_text(
                render(header, week_line, cleaned, drop_done=False, start=start, end=end),
                encoding="utf-8",
            )
            print(f"已自动归拢 {moved} 条已扫清项至「九、本周已扫清」：{_label(QUESTIONS)}")
        else:
            print("无需归拢：上方分组中无残留 - [x] 项")
        return 0
    if args.show or not args.rollover:
        return 0

    ARCHIVE.mkdir(parents=True, exist_ok=True)
    target = ARCHIVE / iso_week_name(start, end)
    if target.exists():
        print(f"归档文件已存在，不覆盖：{_label(target)}")
        return 2
    target.write_text(render(header, week_line, sections, drop_done=False,
                             start=start, end=end), encoding="utf-8")
    new_start = end + dt.timedelta(days=1)
    new_end = next_monday(new_start) - dt.timedelta(days=1)
    QUESTIONS.write_text(render(header, week_line, sections, drop_done=True,
                                start=new_start, end=new_end), encoding="utf-8")
    print(f"已归档：{_label(target)}")
    print(f"新一周：{new_start} ～ {new_end}（已扫清项不带到新周，待解决/待确认保留）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
