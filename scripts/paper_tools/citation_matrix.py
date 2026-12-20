#!/usr/bin/env python3
"""生成「引用矩阵」：论文设计的每一节 → ≥3 篇可引文献（带该文献的章节/页码证据）。

所有者 2026-11-26 要求：每个部分至少 3 篇能参考的文献 + 对应章节，"这样心里才有底"。

做法
----
1. 章节口径来自 `docs/plans/2026-11-26_THESIS_OUTLINE_V2.md` 的 6 章结构（本脚本内维护）：
   每节给一组关键词（中英）与"需要哪类支撑"（方法来源/参数依据/对比基线/反例与边界）。
2. 对 `docs/literature/notes/*.md`（T1 精读笔记）做关键词打分：
   命中标题权重 3、命中 §4/§7 权重 2、命中其它权重 1；
   并从笔记里摘出**页码证据行**（含 `p.` 或"第 X 章"的行）作为可核查引用点。
3. 输出 `docs/literature/CITATION_MATRIX.md`：
   每节列前 3 名候选；不足 3 篇的写 `⚠ 库内不足`，并给出建议补检索式。
4. 同时建议一批"值得升 T1 的 T2 文献"（当某节候选不足时，从 runtime/lit_triage/all.json 里按关键词找）。

用法：
    python3 scripts/paper_tools/citation_matrix.py            # 生成/更新矩阵
    python3 scripts/paper_tools/citation_matrix.py --min 3    # 每节最少条数（默认 3）
退出码：0 成功；2 笔记目录为空。
"""

from __future__ import annotations

import argparse
import json
import pathlib
import re
import sys

sys.stdout.reconfigure(level=__import__("logging").INFO) if False else None
sys.stdout.reconfigure(line_buffering=True)
REPO = pathlib.Path(__file__).resolve().parents[2]
NOTES = REPO / "docs" / "literature" / "notes"
TRIAGE = REPO / "runtime" / "lit_triage" / "all.json"
OUT = REPO / "docs" / "literature" / "CITATION_MATRIX.md"

# 章节 → (关键词, 需要哪类支撑)
SECTIONS: dict[str, tuple[list[str], str, list[str]]] = {
 "1.1 研究背景与意义": (["光学模块", "装校", "NIF", "洁净", "狭小"], "背景与工程指标",
     [r"光学模块|光机", r"装校|LRU|NIF", r"间隙|洁净"]),
 "1.2 国内外研究现状（四条线）": (["综述", "手眼标定", "位姿", "柔顺"], "国内外现状综述",
     [r"综述|review|现状", r"光机|手眼|柔顺|位姿"]),
 "2.1 任务与技术要求": (["指标", "间隙", "定位", "负载"], "工程指标对标",
     [r"指标|公差", r"间隙|精度"]),
 "2.2 机械与电气拓扑": (["六维力", "RS485", "夹爪", "协作机器人"], "平台硬件对标",
     [r"六维力|KWR75|RS485", r"协作机器人|夹爪"]),
 "2.3 视觉与软件架构": (["RGB-D", "ROS", "MoveIt", "高反光", "镜面"], "感知失效机理与软件栈",
     [r"RGB-D|ROS|MoveIt|深度", r"镜面|高反光|反光"]),
 "2.4 安全约束与执行边界": (["限速", "冲击", "安全", "关节限位"], "安全规范参考",
     [r"限速|安全|保护|阈值|碰撞"]),
 "3.1 手眼标定与残差评价": (["手眼", "AX=XB", "标定", "残差", "重投影"], "方法来源",
     [r"AX\s*=\s*XB", r"手眼标定", r"eye[\s-]?(in|to)[\s-]?hand", r"Tsai", r"对偶四元数"]),
 "3.2 粗-精分层位姿解算": (["三平面", "RANSAC", "ICP", "配准", "粗精"], "方法来源",
     [r"ICP", r"RANSAC", r"三平面", r"点云配准", r"配准"]),
 "3.3 可达性判定": (["可达", "工作空间", "IK", "逆解", "碰撞", "奇异"], "方法来源",
     [r"可达", r"reachab", r"工作空间", r"逆解", r"inverse kinematics", r"碰撞", r"collision", r"奇异"]),
 "3.4 受约束局部视角优化": (["主动视觉", "NBV", "视角", "观测位", "视场"], "方法来源",
     [r"视角", r"视点", r"viewpoint", r"view planning", r"NBV", r"next[- ]?best[- ]?view", r"主动视觉", r"观测位"]),
 "3.5 实验：局部优化对照": (["覆盖率", "重复性", "对照", "成功率"], "对比基线",
     [r"实验", r"实测", r"成功率", r"重复性", r"对照", r"对比"]),
 "3.6 测量系统能力评价（R&R）": (["R&R", "GRR", "再现性", "NDC", "重复性"], "参数依据",
     [r"R\s*&\s*R", r"GRR", r"Gage", r"再现性", r"reproducib", r"NDC"]),
 "4.1 误差源辨识": (["误差源", "误差模型", "MDH", "几何参数", "辨识"], "方法来源",
     [r"误差源", r"error source", r"误差模型", r"MDH", r"D-H", r"几何参数", r"辨识"]),
 "4.2 传播建模与角度误差杠杆放大": (["姿态误差", "角度", "间隙", "深度", "偏差"], "参数依据",
     [r"姿态误差", r"角度误差", r"间隙", r"clearance", r"偏差", r"杠杆"]),
 "4.3 蒙特卡洛与公差分配": (["蒙特卡洛", "公差", "精度分配", "灵敏度"], "参数依据",
     [r"蒙特卡洛", r"Monte Carlo", r"公差", r"tolerance", r"精度分配", r"灵敏度"]),
 "4.4 柔度变形（偏心夹持）": (["柔度", "变形", "刚度", "静力学", "ANSYS", "负载"], "方法来源",
     [r"变形", r"刚度", r"静力学", r"ANSYS", r"柔度", r"deflection", r"stiffness"]),
 "4.5 卡阻与楔紧力学边界": (["卡阻", "楔紧", "jamming", "wedging", "摩擦", "倾角"], "方法来源",
     [r"卡阻", r"楔紧", r"jamming", r"wedging", r"摩擦", r"倾角"]),
 "4.6 验证实验：杠杆臂与卡阻边界": (["杠杆", "深度", "偏差", "实验", "卡阻"], "对比基线",
     [r"杠杆", r"插入深度", r"深度.*偏差", r"偏置.*实验", r"卡阻.*实验"]),
 "5.1 KWR75 通信与驱动": (["六维力", "RS485", "采样", "滤波"], "方法来源",
     [r"六维力", r"six[- ]?axis", r"采样", r"滤波", r"filter"]),
 "5.2 重力补偿与零漂标定": (["重力补偿", "零漂", "质心", "偏心"], "方法来源",
     [r"重力补偿", r"gravity compensation", r"零漂", r"零点", r"质心", r"偏心"]),
 "5.3 接触状态识别": (["接触状态", "状态机", "阈值", "卡阻"], "方法来源",
     [r"接触状态", r"contact state", r"状态机", r"卡阻", r"jamming", r"wedging", r"力阈值"]),
 "5.4 位置型导纳与视觉-力觉切换": (["导纳", "阻抗", "柔顺", "切换"], "方法来源",
     [r"导纳", r"admittance", r"阻抗", r"impedance", r"柔顺", r"compliance", r"切换"]),
 "5.5 导纳参数整定与变阻尼强化学习": (["强化学习", "残差", "奖励", "策略", "阻尼"], "方法来源",
     [r"强化学习", r"reinforcement learning", r"残差", r"residual", r"变阻抗", r"variable impedance", r"变阻尼", r"奖励"]),
 "5.6 实验：三档对照": (["对照", "消融", "成功率", "试次"], "对比基线",
     [r"对照", r"对比", r"消融", r"成功率", r"success rate", r"试次", r"trials"]),
 "6.1–6.3 结论与展望（可靠度/对比证据）": (["可靠度", "置信", "成功率", "对比"], "对比基线",
     [r"可靠度", r"reliability", r"置信", r"confidence", r"成功率", r"对比"]),
}


# 人工复核覆盖（2026-11-29 逐节核对）：剔除 RE3RSLML(4.4)/RGBUCYKU/BJPEZ2IP/B5RU795I/J85Y8BDM/92KPMV94/P7CZ6JWL/CW6SUARC 等错配/弱支撑，
# 并把 2026-11-29 新升 T1 的 10 篇（ELN57VBQ/T5UBQKXC/LMP8ZKRH/38GH7XHZ/XC9T2JMS/UMG97GT5/XSM2KUHX/EPYYZ7Y8/P7YA6Z4D/H6NUD24B）
# 与 7 篇补充核验 T1（RGPQ2B72/UNK2TDF7/UVEEZPPI/BX9DBMSU/RKJM3H62/ELBAAQL9/YGB62J3X）纳入对应小节。
MANUAL_OVERRIDE: dict[str, list[str]] = {
    "1.1 研究背景与意义": ["P7YA6Z4D", "H6NUD24B", "SP4IE6N4", "GRDUJ27W"],
    "1.2 国内外研究现状（四条线）": ["H6NUD24B", "N7KRDULX", "JKP9YS3R", "KZ3CTUGL"],
    "2.1 任务与技术要求": ["SP4IE6N4", "5A9MHS5X", "H6NUD24B", "BPLZ7AEK"],
    "2.2 机械与电气拓扑": ["XSM2KUHX", "RLHBFRBA", "4YNM6N34"],
    "2.3 视觉与软件架构": ["YGB62J3X", "38GH7XHZ", "4USD9WCL", "EPYYZ7Y8"],
    "2.4 安全约束与执行边界": ["IDNHNTKH", "KZ3CTUGL", "4YNM6N34"],
    "3.1 手眼标定与残差评价": ["N7KRDULX", "XC9T2JMS", "8G2H64GR"],
    "3.2 粗-精分层位姿解算": ["UMG97GT5", "HU8YMEZA", "JKP9YS3R", "SKHVI4C5"],
    "3.3 可达性判定": ["SUHKBEF7", "GX9BMX7X", "LMP8ZKRH", "UVEEZPPI"],
    "3.4 受约束局部视角优化": ["UNK2TDF7", "UVEEZPPI", "94THW73P", "T5UBQKXC", "38GH7XHZ"],
    "3.5 实验：局部优化对照": ["94THW73P", "T5UBQKXC", "4USD9WCL"],
    "4.1 误差源辨识": ["BX9DBMSU", "STCIFGDR", "9CABC9I6", "CPQNLDLY"],
    "4.2 传播建模与角度误差杠杆放大": ["BX9DBMSU", "8G2H64GR", "T9FQSZ7I", "H6NUD24B", "SP4IE6N4"],
    "4.3 蒙特卡洛与公差分配": ["RKJM3H62", "RE3RSLML", "KS6R8GVF", "FZVTUZMC"],
    "4.4 柔度变形（偏心夹持）": ["SP4IE6N4", "G9UUCJNL", "T9FQSZ7I", "GRDUJ27W"],
    "4.5 卡阻与楔紧力学边界": ["ELN57VBQ", "SVBIUAB8", "LB859ZEB", "HATPVGDA"],
    "4.6 验证实验：杠杆臂与卡阻边界": ["8G2H64GR", "T9FQSZ7I", "4YNM6N34"],
    "5.1 KWR75 通信与驱动": ["XSM2KUHX", "SVBIUAB8", "RLHBFRBA", "HATPVGDA"],
    "5.2 重力补偿与零漂标定": ["4QFLA6S4", "XSM2KUHX", "RLHBFRBA", "U8EW6HDC"],
    "5.3 接触状态识别": ["ELN57VBQ", "5A9MHS5X", "SVBIUAB8", "HATPVGDA"],
    "5.4 位置型导纳与视觉-力觉切换": ["EPYYZ7Y8", "RGPQ2B72", "U8EW6HDC", "5UFZI35T", "BPLZ7AEK"],
    "5.5 导纳参数整定与变阻尼强化学习": ["KZ3CTUGL", "ELBAAQL9", "XSM2KUHX", "RGPQ2B72", "GEKIMA8P"],
    "5.6 实验：三档对照": ["7ECW7Z52", "EPYYZ7Y8", "KZ3CTUGL", "4YNM6N34", "U8EW6HDC"],
    "6.1–6.3 结论与展望（可靠度/对比证据）": ["7ECW7Z52", "EPYYZ7Y8", "U8EW6HDC", "5A9MHS5X"],
}

EXTERNAL_GAP_NOTES: dict[str, str] = {
    "1.2 国内外研究现状（四条线）": "已生成库外导入 `2026-11-29_missing_refs_to_zotero.ris` 补入主动视觉综述 Zeng et al. 2020 (`10.1007/s41095-020-0179-3`) 等奠基综述。",
    "2.2 机械与电气拓扑": "须在正文补引 Elite CS625 用户手册（见 `docs/reference/elite_cs625_manual_spec.md`）、坤维 KWR75 与图漾 PS800-E1 官方规格书。",
    "2.3 视觉与软件架构": "已完成 ROS 2 权威架构文 `YGB62J3X`（Macenski et al. 2022, `10.1126/scirobotics.abm6074`, arXiv OA 全文 T1）。",
    "2.4 安全约束与执行边界": "库外 `.ris` 已备协作机器人安全标准 ISO/TS 15066:2016。",
    "3.1 手眼标定与残差评价": "库外 `.ris` 已备对偶四元数手眼奠基文 Daniilidis 1999 (`10.1177/02783649922066213`)。",
    "3.2 粗-精分层位姿解算": "库外 `.ris` 已备点到面 ICP 经典算法 Rusinkiewicz & Levoy 2001 (`10.1109/IM.2001.924423`)。",
    "3.3 可达性判定": "已完成退化几何理论文 `UVEEZPPI`（Zhang et al. 2016 ICRA）T1；`.ris` 另备 Vahrenkamp & Asfour 2015 (`10.1007/s10514-014-9394-z`)。",
    "3.4 受约束局部视角优化": "已完成 ICP 稳定性与退化论文 `UNK2TDF7`（Gelfand 2003）及 `UVEEZPPI`（Zhang 2016）开源全文 T1；另备 Censi 2007 与 Zeng 2020 於 `.ris`。",
    "3.6 测量系统能力评价（R&R）": "已下载开源全文 33 页 arXiv:2501.18037（Lashkari & Chenouri 2025）并完成精读 [arXiv-2501-18037_测量系统评估MSA统计推断框架.md](notes/arXiv-2501-18037_测量系统评估MSA统计推断框架.md)（已增补进 `.ris`）；另备 `9ZH947GV`（勘误 DOI `10.3390/s26010093`，MDPI 反爬拦截需浏览器下载）、AIAG MSA 第 4 版及 ISO 9283 原文。",
    "4.1 误差源辨识": "已完成国际计量不确定度指南 `BX9DBMSU`（JCGM 100:2008 GUM, 134p）BIPM 开源全文 T1。",
    "4.2 传播建模与角度误差杠杆放大": "已完成 `BX9DBMSU`（GUM 134p）T1；库外 `.ris` 另备李群 `SE(3)` 位姿不确定度复合传播经典文 Barfoot & Furgale 2014 (`10.1109/TRO.2014.2298059`)。",
    "4.3 蒙特卡洛与公差分配": "已完成蒙特卡洛分布传播国际规范 `RKJM3H62`（JCGM 101:2008 GUM-S1, 90p）BIPM 开源全文 T1。",
    "4.4 柔度变形（偏心夹持）": "已移除不相关的 RE3RSLML；库外 `.ris` 已备串联 6R 关节柔度识别 Dumas et al. 2011 (`10.1016/j.rcim.2011.02.003`)。",
    "4.5 卡阻与楔紧力学边界": "已补入复合孔全文字层学位论文 `ELN57VBQ`；库外 `.ris` 已备卡阻与矩形三维楔紧奠基文 Whitney 1982 (`10.1115/1.3149634`) 与 Sturges & Laowattana 1996。",
    "5.4 位置型导纳与视觉-力觉切换": "已完成 `RGPQ2B72`（Goswami & Peshkin 1991, 6p 视觉直读）与 `EPYYZ7Y8`（2026 RA-L）；`.ris` 已备 Colgate & Schenkel 1997。",
    "5.5 导纳参数整定与变阻尼强化学习": "已完成残差 RL `ELBAAQL9`（Johannink 2019 arXiv T1）与被动柔顺 `RGPQ2B72`（1991 视觉直读 T1）；时变阻尼无源性依 Kronander & Billard 2016 TRO (`10.1109/TRO.2016.2593492`)。",
}


def load_notes() -> list[dict]:
    out = []
    for path in sorted(NOTES.glob("*.md")):
        key = path.name.split("_")[0]
        if not re.fullmatch(r"[A-Z0-9]{8}", key):
            continue
        text = path.read_text(encoding="utf-8", errors="replace")
        title = ""
        head = re.search(r"^#\s+(.+)$", text, re.MULTILINE)
        if head:
            title = head.group(1).strip()
        rel = ""
        rel_match = re.search(r"相关性[^\n：:]*[：:]\s*\**([^\n*]+)", text)
        if rel_match:
            rel = rel_match.group(1).strip()
        # ① 该文献自己的章节结构（笔记 §1 里的"章节/结构"行，或阅读状态里的分章定位）
        chapters = ""
        chapter_match = re.search(
            r"(?:^|\n)[-\s\*]*(?:章节|结构)(?:（[^）\n]*）)?\**\s*[：:]\s*(.+)",
            text,
        )
        if chapter_match:
            chapters = chapter_match.group(1).strip()[:110]
        else:
            status_match = re.search(
                r"阅读状态[：:]\s*[^\n]*(?:——|：\s*)([^\n]+(?:第\s*\d+\s*章|p\.\d+)[^\n]+)",
                text,
            )
            if status_match:
                chapters = status_match.group(1).strip()[:110]
            else:
                quote_match = re.search(
                    r"^>\s*(?:本笔记)?(?:基于[^\n]+)?((?:第\s*\d+\s*章[^。\n]*(?:[、，,]\s*第\s*\d+\s*章[^。\n]*)+))",
                    text,
                    re.MULTILINE,
                )
                if quote_match:
                    chapters = quote_match.group(1).strip()[:110]
        # ② 可核查论断：同一行里既有页码又有数字，且不是元数据/阅读状态行
        skip = ("阅读状态", "PDF：", "类型：", "页码", "章节：", "元数据", "Zotero itemKey",
                "未读", "只读到", "仅目录", "未定位")
        claims = []
        for ln in text.splitlines():
            s = ln.strip().lstrip("-").strip()
            if not s or any(s.startswith(k) or k in s[:12] for k in skip):
                continue
            if re.search(r"p\.\s?\d+", s) and re.search(r"\d", s) and len(s) > 24:
                claims.append(re.sub(r"\s+", " ", s)[:120])
        evidence = claims[:3]
        lines = text.splitlines()
        # §4 与 §7 的正文（用于加权）
        def section_body(name: str) -> str:
            start = next((i for i, ln in enumerate(lines) if ln.strip().startswith(f"## {name}")), None)
            if start is None:
                return ""
            end = next((i for i in range(start + 1, len(lines)) if lines[i].strip().startswith("## ")), len(lines))
            return "\n".join(lines[start:end])
        # 论文自身内容 = 标题 + §1..§7；§8 是我们路线的冲突点（会提到手眼标定/站位表等我们的词，
        # 造成词面碰撞），§9 是待确认清单 —— 两者都不参与匹配（评审指出的根因）。
        own_parts = [title]
        for sec in ("1.", "2.", "3.", "4.", "5.", "6.", "7."):
            own_parts.append(section_body(sec))
        own_text = "\n".join(own_parts)
        out.append({"key": key, "title": title, "rel": rel, "evidence": evidence,
                    "chapters": chapters,
                    "file": path.name, "body4": section_body("4."), "body7": section_body("7."),
                    "text": text, "own_text": own_text})
    return out


NEGATION = re.compile(r"(没有|未|无|不采用|不是|缺失|不存在|回避|跳过|空白|不适用|不涉及)")
SUFFIX_NEGATION = re.compile(
    r"^[^，。；\n]{0,45}[：:]\s*\**(?:本文)?(?:没有|无(?![偏导差线损])|未(?:给|做|见|涉及|报告|建模|定量|开展|计算|优化)|不适用|不涉及|缺失|空白)"
)


def _positive_hits(text: str, pat: str) -> int:
    """命中但所在句是否定句（前置否定如"本文没有手眼标定"，或后缀否定如"公差分配：无"）的不算。"""
    count = 0
    for sentence in re.split(r"[。；\n]|(?<=[a-z])\. ", text):
        for m in re.finditer(pat, sentence, re.IGNORECASE):
            head = sentence[: m.start()]
            tail = sentence[m.end() :]
            if not NEGATION.search(head[-35:]) and not SUFFIX_NEGATION.search(tail):
                count += 1
    return count


def qualifies(note: dict, required: list[str]) -> bool:
    """硬证据过滤：论文自身内容（§1–§7）必须正向命中至少一个证据正则。"""
    text = note["own_text"]
    return any(_positive_hits(text, pat) > 0 for pat in required)


def score(note: dict, keywords: list[str]) -> int:
    total = 0
    own = note["own_text"]
    for kw in keywords:
        if kw in note["title"]:
            total += 3
        if kw in note["body4"] or kw in note["body7"]:
            total += 2
        total += kw.lower() in own.lower()
    return total


def _extract_year(text: str) -> str:
    head = "\n".join(text.splitlines()[:15])
    m = re.search(r"(?:年份|发表|日期|答辩|提交)[：:\s\*]*((?:19|20)\d{2})", head)
    if m:
        return m.group(1)
    top = "\n".join(
        ln for ln in text.splitlines()[1:12]
        if not any(w in ln for w in ("阅读", "2026-11", "无任何年份证据"))
    )
    top_clean = re.sub(r"(?:19|20)\d{2}\s*[—–](?!\d)", "", top)
    m2 = re.search(r"\b((?:19|20)\d{2})\b", top_clean)
    return m2.group(1) if m2 else ""


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--min", type=int, default=3)
    args = parser.parse_args()
    notes = load_notes()
    if not notes:
        print(f"{NOTES} 下没有笔记")
        return 2
    triage = []
    if TRIAGE.exists():
        triage = json.loads(TRIAGE.read_text(encoding="utf-8"))

    out = ["# 引用矩阵：每一节 → 可引文献（含章节/页码证据）", "",
           f"由 `scripts/paper_tools/citation_matrix.py` 从 `docs/literature/notes/` 的 **{len(notes)} 篇精读笔记**自动生成。",
           "每节列前 3 名候选；`⚠` 表示候选不足 3 篇（需补检索或升 T1）。", ""]
    gaps = 0
    for section, (keywords, kind, required) in SECTIONS.items():
        manual = False
        if section in MANUAL_OVERRIDE:
            by_key = {n["key"]: n for n in notes}
            ranked = [(99 - i, by_key[k]) for i, k in enumerate(MANUAL_OVERRIDE[section]) if k in by_key]
            manual = True
        else:
            eligible = [n for n in notes if qualifies(n, required)]
            ranked = sorted(((score(n, keywords), n) for n in eligible), key=lambda x: -x[0])
            ranked = [(s, n) for s, n in ranked if s > 0][: max(args.min, 3)]
        out.append(f"## {section}")
        out.append(f"**需要的支撑类型**：{kind}" + ("（候选为人工复核，见 `scripts/paper_tools/citation_matrix.py` 的 MANUAL_OVERRIDE）" if manual else ""))
        out.append("")
        if len(ranked) < args.min:
            gaps += 1
            out.append(f"⚠ **候选只有 {len(ranked)} 篇（要求 ≥{args.min}）** —— 证据正则：`{required}`；需补检索或补精读")
            # 从 T2 里找候选
            sugg = [t for t in triage
                    if any(k in t["title"] for k in keywords)][:5]
            if sugg:
                out.append("")
                out.append("T2 中可能的候选（需升 T1 精读后才能引用）：")
                for s in sugg:
                    out.append(f"- `{s['itemKey']}` {s['year']} {s['title'][:52]}")
        if section in EXTERNAL_GAP_NOTES:
            out.append(f"> **库外/补充支撑提示**：{EXTERNAL_GAP_NOTES[section]}")
        out.append("")
        out.append("| # | Zotero | 年份 | 标题 | 该文献的章节结构 | 可核查的论断（带页码） | 笔记 |")
        out.append("|---|---|---|---|---|---|---|")
        for i, (sc, n) in enumerate(ranked, 1):
            ev = "<br>".join(e.replace("|", "/") for e in n["evidence"][:2]) or "（见笔记 §4/§5）"
            year = _extract_year(n["text"])
            chap = (n.get("chapters") or "（见笔记 §1）").replace("|", "/")
            out.append(f"| {i} | `{n['key']}` | {year} | {n['title'][:34]} | {chap} | {ev} | "
                       f"[{n['file']}](notes/{n['file']}) |")
        out.append("")
    OUT.write_text("\n".join(out) + "\n", encoding="utf-8")
    print(f"引用矩阵已生成：{OUT.relative_to(REPO)}")
    print(f"  章节 {len(SECTIONS)} 个｜笔记 {len(notes)} 篇｜候选不足的章节 {gaps} 个")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
