#!/usr/bin/env python3
"""端到端延迟估计（力变化 → 位置响应），离线。

为什么单独一个工具：导纳/阻抗的阻尼必须按**实测延迟**定，否则会振荡。
延迟来源有三段：传感器出数、ROS 传输、伺服 lookahead；只能实测，不能猜。

本工具**不动机器人**：它可以
  ① `--selftest`：用合成信号验证估计器本身（已知延迟必须被准确还原）；
  ② `--csv`：读一次 `ft_latency_probe.py --apply`（或任何记录）得到的
     `t,force_z,tcp_z` 三列，算出延迟与相关系数；
  ③ `--from-csv-folder`：从实验归档的 timeseries.csv 里取同名列（如果有）。

判读：相关系数 <0.6 视为"这次数据不足以定延迟"，要重采或加大激励。
"""
from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path


def _resample(times: list[float], values: list[float], grid: list[float]) -> list[float]:
    """线性插值到公共时间网格；超出范围用端点值（不引入额外延迟）。"""
    if not times:
        return [values[0] if values else 0.0] * len(grid)
    out = []
    index = 0
    for g in grid:
        while index + 1 < len(times) and times[index + 1] < g:
            index += 1
        if g <= times[0]:
            out.append(values[0])
        elif g >= times[-1]:
            out.append(values[-1])
        else:
            t0, t1 = times[index], times[index + 1]
            span = t1 - t0
            ratio = 0.0 if span <= 0 else (g - t0) / span
            out.append(values[index] + (values[index + 1] - values[index]) * ratio)
    return out


def _pearson(a: list[float], b: list[float]) -> float:
    n = min(len(a), len(b))
    if n < 3:
        return 0.0
    a, b = a[:n], b[:n]
    mean_a = sum(a) / n
    mean_b = sum(b) / n
    num = sum((x - mean_a) * (y - mean_b) for x, y in zip(a, b))
    den_a = math.sqrt(sum((x - mean_a) ** 2 for x in a))
    den_b = math.sqrt(sum((y - mean_b) ** 2 for y in b))
    if den_a <= 1e-12 or den_b <= 1e-12:
        return 0.0
    return num / (den_a * den_b)


def estimate_delay(t_force: list[float], force_z: list[float],
                   t_pos: list[float], pos_z: list[float],
                   max_lag_ms: float = 200.0, sample_hz: float = 500.0) -> dict:
    """返回 {'lag_ms': 位置滞后于力的时间, 'corr': 峰值相关, 'corr_at_zero': 0 延迟相关}。

    约定：正 lag 表示**位置**比**力**晚。做法是把两路重采样到同一网格后，
    对位置做时间平移，找与力相关最大的平移量。
    """
    start = max(min(t_force), min(t_pos))
    end = min(max(t_force), max(t_pos))
    if end <= start:
        return {"lag_ms": None, "corr": 0.0, "corr_at_zero": 0.0, "samples": 0}
    dt = 1.0 / float(sample_hz)
    count = int((end - start) / dt) + 1
    grid = [start + i * dt for i in range(count)]
    f = _resample(t_force, force_z, grid)
    p = _resample(t_pos, pos_z, grid)
    corr_zero = _pearson(f, p)
    best_lag, best_corr = 0.0, corr_zero
    max_shift = int((max_lag_ms / 1000.0) / dt)
    for shift in range(0, max_shift + 1):
        if shift >= len(f) - 3:
            break
        corr = _pearson(f[:-shift] if shift else f,
                        p[shift:] if shift else p)
        if abs(corr) > abs(best_corr):
            best_lag, best_corr = shift * dt * 1000.0, corr
    return {"lag_ms": round(best_lag, 1), "corr": round(best_corr, 4),
            "corr_at_zero": round(corr_zero, 4), "samples": len(grid)}


def load_csv(path: Path) -> tuple[list, list, list, list]:
    """读 t,force_z,tcp_z 三列（列名大小写不敏感，允许额外列）。"""
    with path.open(newline="", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        fields = {name.lower(): name for name in (reader.fieldnames or [])}
        need = ["t", "force_z", "tcp_z"]
        missing = [n for n in need if n not in fields]
        if missing:
            raise SystemExit(f"CSV 缺少列 {missing}；现有列 {list(fields)}")
        t_force, f_force, t_pos, p_pos = [], [], [], []
        for row in reader:
            try:
                t = float(row[fields["t"]])
                fz = float(row[fields["force_z"]])
                pz = float(row[fields["tcp_z"]])
            except (TypeError, ValueError):
                continue
            t_force.append(t); f_force.append(fz)
            t_pos.append(t); p_pos.append(pz)
    return t_force, f_force, t_pos, p_pos


def selftest() -> int:
    """合成：位置 = 力延迟固定 18 ms + 噪声；估计必须接近 18 ms。

    注意：这里**不加低通滤波**——一阶滤波本身会额外引入相位延迟，
    会让"已知真值"变得不已知（第一版就因为加了 0.15 的滤波，把 18 ms
    估成了 30 ms，属于测试模型错误，不是估计器错误）。
    """
    import random
    random.seed(7)
    dt = 1.0 / 500.0
    n = 3000
    t = [i * dt for i in range(n)]
    force = [math.sin(2 * math.pi * 3.0 * ti) for ti in t]
    delay_steps = int(round(0.018 / dt))
    pos = [0.0] * delay_steps + force[:n - delay_steps]
    pos = [v + random.gauss(0.0, 0.01) for v in pos]
    result = estimate_delay(t, force, t, pos, max_lag_ms=100.0, sample_hz=500.0)
    print(f"[selftest] 真值 18.0 ms → 估计 {result['lag_ms']} ms，"
          f"相关 {result['corr']}（零延迟相关 {result['corr_at_zero']}）")
    ok = result["lag_ms"] is not None and abs(result["lag_ms"] - 18.0) <= 2.0
    print("[selftest]", "PASS" if ok else "FAIL")
    return 0 if ok else 1


def main() -> int:
    parser = argparse.ArgumentParser(description="力→位置端到端延迟估计（离线，不动臂）")
    parser.add_argument("--selftest", action="store_true", help="用合成信号验证估计器")
    parser.add_argument("--csv", metavar="PATH", help="含 t,force_z,tcp_z 三列的 CSV")
    parser.add_argument("--max-lag-ms", type=float, default=200.0)
    parser.add_argument("--sample-hz", type=float, default=500.0)
    args = parser.parse_args()
    if args.selftest or not args.csv:
        return selftest()
    t_f, fz, t_p, pz = load_csv(Path(args.csv))
    result = estimate_delay(t_f, fz, t_p, pz, args.max_lag_ms, args.sample_hz)
    print(f"样本 {result['samples']}，延迟 {result['lag_ms']} ms，相关 {result['corr']}"
          f"（零延迟 {result['corr_at_zero']}）")
    if result["corr"] < 0.6:
        print("判读：相关 <0.6，本次激励不足，不能据此定阻尼；请重采（幅度或频率加大）")
        return 2
    print("判读：可用。导纳阻尼建议按 delay/2 的时间常数补偿，最终值由 SIL 复核。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
