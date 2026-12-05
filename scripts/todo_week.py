#!/usr/bin/env python3
"""周待办归档与滚动（所有者 2026-11-26 定）。

待办只有一个入口：``docs/TODO.md``（当前周）。每周把上周归档到
``docs/todos/<年>-W<周>_<起>_<止>.md``，``TODO.md`` 只保留**未完成/阻塞**项。

用法
----
    python3 scripts/todo_week.py --show      # 只打印当前周与统计（不写文件）
    python3 scripts/todo_week.py --tidy      # 把上方分组里已打勾的 - [x] 自动移入「九、本周已完成」
    python3 scripts/todo_week.py --rollover  # 归档上周 + 重开本周（已完成项不带到新周）

安全
----
· 只动 ``docs/TODO.md`` 与 ``docs/todos/``；归档文件**只新增不覆盖**（同名已存在则报错退出）。
· 解析规则很窄：只认 ``## `` 标题与 ``- [ ]`` / ``- [x]`` / ``- [!]`` 行；
  其余文本（说明、表格）原样保留在文件头，不参与逻辑。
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
TODO = REPO / "docs" / "TODO.md"
ARCHIVE = REPO / "docs" / "todos"
HEADER_RE = re.compile(r"^\*\*本周\*\*：(\d{4}-\d{2}-\d{2})（.*?）～ (\d{4}-\d{2}-\d{2})")
ITEM_RE = re.compile(r"^- \[([ x!])\] (.*)$")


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
        raise SystemExit("TODO.md 里找不到 '**本周**：YYYY-MM-DD（…）～ YYYY-MM-DD' 行")
    if post_header:
        return "\n".join(header), week_line + "\n" + "\n".join(post_header), sections
    return "\n".join(header), week_line, sections


def stats(sections) -> tuple[int, int, int]:
    done = sum(1 for _, entries in sections for kind, mark, _ in entries if kind == "item" and mark == "x")
    todo = sum(1 for _, entries in sections for kind, mark, _ in entries if kind == "item" and mark == " ")
    blocked = sum(1 for _, entries in sections for kind, mark, _ in entries if kind == "item" and mark == "!")
    return done, todo, blocked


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
        # Trim leading/trailing blank raw lines so spacing stays clean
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
    """把「九、本周已完成」之前各分组中已勾选的 - [x] 自动归拢到「九、本周已完成」。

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
            cleaned.append(("九、本周已完成", moved))
        else:
            title, entries = cleaned[done_idx]
            cleaned[done_idx] = (title, entries + moved)
    return cleaned, len(moved)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--show", action="store_true")
    parser.add_argument("--tidy", action="store_true",
                        help="move any - [x] items above '九、本周已完成' down into it")
    parser.add_argument("--rollover", action="store_true")
    args = parser.parse_args()
    if not TODO.exists():
        print(f"{TODO} 不存在")
        return 3
    header, week_line, sections = parse(TODO)
    done, todo, blocked = stats(sections)
    start, end = week_range(week_line)
    print(f"当前周：{start} ～ {end}｜已完成 {done}｜未完成 {todo}｜阻塞 {blocked}")
    for title, entries in sections:
        pending = [lines[0] for kind, m, lines in entries if kind == "item" and m != "x"]
        if pending:
            print(f"  [{title}] 待办 {len(pending)} 条")
    if args.tidy:
        cleaned, moved = tidy_done_items(sections)
        if moved:
            TODO.write_text(
                render(header, week_line, cleaned, drop_done=False, start=start, end=end),
                encoding="utf-8",
            )
            print(f"已自动归拢 {moved} 条已完成项至「九、本周已完成」：{_label(TODO)}")
        else:
            print("无需归拢：上方未完成分组中无残留 - [x] 项")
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
    TODO.write_text(render(header, week_line, sections, drop_done=True,
                           start=new_start, end=new_end), encoding="utf-8")
    print(f"已归档：{_label(target)}")
    print(f"新一周：{new_start} ～ {new_end}（已完成项不带到新周，未完成/阻塞保留）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
