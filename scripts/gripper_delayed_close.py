#!/usr/bin/env python3
"""延迟 N 秒后闭合夹爪——一个人取卡住工件时用（2026-12-18 所有者要求）。

使用场景：工件卡在槽里，需要双手先扶正/对位，没人帮你按"闭合"。
做法：先摆好夹爪位置 → 启动本命令 → **倒计时期间你可以离开夹爪** →
到点自动闭合到指定宽度。

安全设计（全部必读）：
  · 默认 20 s 倒计时，每秒打印一次，最后 5 s 加重提醒；
  · **随时可取消**：按 Ctrl-C，或在另一个终端 `touch runtime/gripper_close_cancel`；
  · 闭合用 `pos <width>`（**不是** `init`/`close`：那两个会让夹爪全闭，12-15 事故就是它）；
  · 必须显式 `--unlock`：夹爪页默认"工件在位"锁定，避免误夹；
  · 闭合前先读一次状态，若宽度已经接近闭合（<10 mm）则拒绝，避免重复夹。

用法：
    python3 scripts/gripper_delayed_close.py --delay 20 --width 52 --unlock
    python3 scripts/gripper_delayed_close.py --delay 30 --width 60 --unlock --yes
"""
from __future__ import annotations
import argparse
import pathlib
import sys
import time

REPO = pathlib.Path(__file__).resolve().parents[1]
CANCEL = REPO / "runtime" / "gripper_close_cancel"


def abort_requested() -> bool:
    return CANCEL.exists()


def countdown(seconds: int, out=print) -> bool:
    """返回 True=继续闭合，False=被取消。"""
    for remaining in range(seconds, 0, -1):
        if abort_requested():
            out("已取消（发现 runtime/gripper_close_cancel）")
            return False
        warn = "  ← 最后 5 秒，请远离夹爪" if remaining <= 5 else ""
        out(f"  {remaining:2d} s 后闭合{warn}")
        try:
            time.sleep(1.0)
        except KeyboardInterrupt:
            out("已取消（Ctrl-C）")
            return False
    return True


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--delay", type=int, default=20, help="倒计时秒数（默认 20）")
    ap.add_argument("--width", type=float, default=0.0,
                    help="闭合目标宽度 mm（默认 0=全闭，夹住卡住的工件就用它；"
                         "填 >0 只闭合到该宽度）")
    ap.add_argument("--unlock", action="store_true", help="解除'工件在位'锁定（必须显式给出）")
    ap.add_argument("--yes", action="store_true", help="跳过第二次确认")
    a = ap.parse_args()
    sys.path.insert(0, str(REPO / "scripts"))
    import gripper_page as G
    from pipeline.safety_guards import check_gripper_action_safe

    status = G.run_cmd("status")
    print(f"当前夹爪：{status}")
    if not status.get("ok"):
        print("读不到夹爪状态，先检查常驻桥/COM9"); return 2
    width_now = status.get("position_mm")
    if isinstance(width_now, (int, float)) and width_now < 10.0:
        print(f"夹爪当前 {width_now} mm，已接近闭合，拒绝重复闭合"); return 3
    if not a.unlock:
        print("拒绝：需要显式 --unlock（确认夹爪里没有工件）"); return 4
    verdict = check_gripper_action_safe(
        f"pos:{float(a.width):.1f}",
        carrying=bool(G.STATE.get("loaded", False)),
        gripper_pos_mm=float(width_now) if isinstance(width_now, (int, float)) else None,
        allow_release=bool(a.unlock),
    )
    if not verdict.ok:
        print(f"安全硬锁拒绝：{verdict.reason}"); return 6
    G.STATE["loaded"] = False
    print(f"将在大约 {a.delay} s 后闭合到 {a.width} mm。"
          f"取消：Ctrl-C 或 touch {CANCEL.relative_to(REPO)}")
    if not a.yes:
        try:
            if input("确认？输入 y 继续：").strip().lower() != "y":
                print("已取消"); return 0
        except (EOFError, KeyboardInterrupt):
            print("已取消"); return 0
    CANCEL.unlink(missing_ok=True)
    if not countdown(a.delay):
        return 0
    print("闭合中…")
    result = G.run_cmd("pos", float(a.width))
    print(f"闭合结果：{result}")
    print(f"之后状态：{G.run_cmd('status')}")
    return 0 if result.get("ok") else 5


if __name__ == "__main__":
    raise SystemExit(main())
