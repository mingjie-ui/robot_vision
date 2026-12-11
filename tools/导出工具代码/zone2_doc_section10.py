# -*- coding: utf-8 -*-
"""zone2_doc_section10.py —— 把板端验收日志原文写进 视觉模型V3.0（增加定位系统）\\区域二_离散模式_v1.md 的 §10

为什么用脚本：报告里的每一行日志都必须是板子真的打过的原文，手抄必错。
用法：.venv\\Scripts\\python.exe tools\\zone2_doc_section10.py
"""
from __future__ import annotations

import re
from pathlib import Path

D = Path(r"D:\robot_vision\runs\zone2_discrete_accept")
DOC = Path(r"D:\robot_vision\视觉模型V3.0（增加定位系统）\区域二_离散模式_v1.md")
TX = re.compile(r"^\[tx\] (-?\d+) (\S+) (\w),(\d+)$")

TABLE = [
    ("t1_static", "真摄像头（未开 sim）"),
    ("t2_align", "sim：转一次 → 对准 → 前进 → 进入（S_DONE）"),
    ("t2b_align2", "sim turnerr −60%：第 2 张再修"),
    ("t3_red", "sim hide blue：只见红"),
    ("t4_blind", "sim hide both：全盲"),
    ("t8_button", "BOOT 键启动"),
    ("t12_params_v2", "set reset 后的 stat（新默认）"),
    ("t11_boot_idle", "上电只等按键、不自动开跑"),
]


def lines(name: str) -> list[str]:
    p = D / name
    return [ln.rstrip("\r") for ln in p.read_text(encoding="utf-8", errors="replace").splitlines()]


def first_window(name: str):
    tx, i = [], 0
    for ln in lines(name):
        m = TX.match(ln)
        if m:
            tx.append((int(m.group(1)), m.group(2), m.group(3), int(m.group(4))))
    while i < len(tx):
        j = i
        while j < len(tx) and tx[j][1] == tx[i][1]:
            j += 1
        if tx[i][1] == "S_INFER":
            return tx[i:j], sum(1 for t in tx[i:j] if t[2] != "S")
        i = j
    return [], 0


def plan_lines(name: str) -> list[str]:
    return [ln for ln in lines(name) if ln.startswith("[plan] ")]


out: list[str] = []
out.append("## 10. 板端验收日志摘录（全部原文，脚本摘录）\n")
out.append("> 原始文件在 `runs\\zone2_discrete_accept\\`；自动汇总见 "
           "[_SUMMARY.md](../runs/zone2_discrete_accept/_SUMMARY.md)。"
           "下面每一条都是板子真打出来的串口行（`[tx]` = 10 Hz 指令流回显，"
           "`[plan]` = 状态机，`[stat]` = 运行时状态）。\n")

out.append("### 10.1 总表\n")
out.append("| 场景 | 说明 | 结果 | 拍照 | 累计转角 | S_INFER 期间 10 Hz |")
out.append("|---|---|---|---|---|---|")
for name, desc in TABLE:
    if not (D / f"{name}.txt").exists():
        continue
    ls = lines(f"{name}.txt")
    done = any("S_DONE（已进入" in ln for ln in ls)
    fail = any(ln.startswith("[plan] FAIL") for ln in ls)
    pl = [ln for ln in ls if ln.startswith("[plan] ") and "->" in ln]
    shots = cum = 0
    if pl:
        m = re.search(r"shots=(\d+)$", pl[-1]); shots = int(m.group(1)) if m else 0
        m = re.search(r"cum=([+\-][\d.]+)", pl[-1]); cum = float(m.group(1)) if m else 0.0
    win, bad = first_window(f"{name}.txt")
    infer = (f"{len(win)} 条，全 S ✓" if win and not bad
             else ("⚠ 有动作指令" if bad else "—（本轮没推理）"))
    res = "**S_DONE**" if done else ("S_FAIL（上限保护）" if fail else "不跑状态机")
    out.append(f"| `{name}` | {desc} | {res} | {shots} | {cum:+.1f}° | {infer} |")
out.append("")

out.append("### 10.2 验收①：`S_INFER` 期间 10 Hz 指令流必须全是 S\n")
win, bad = first_window("t1_static.txt")
if win:
    out.append(f"`t1_static`（**真摄像头**，未开 sim）第 1 个 `S_INFER` 窗口，逐条原文"
               f"（{len(win)} 条，跨度 {win[-1][0] - win[0][0]} ms，非 S 条数 = {bad}）：\n")
    out.append("```")
    out.extend(f"[tx] {t[0]} {t[1]} {t[2]},{t[3]}" for t in win)
    out.append("```")
    ctx = [ln for ln in plan_lines("t1_static.txt")][:4]
    out.append("同一段时间前后状态机确实在推理/决策：\n")
    out.append("```")
    out.extend(ctx)
    out.append("```\n")

out.append("### 10.3 验收②：转一次 → 确认对准 → 才前进 → 进入并停稳（完整链路）\n")
out.append("`t2_align`（sim 位姿 (x=0, y=300)，蓝区中心在前方 24.4°，`Δθ = e×gain = 0.71×30 ≈ 21°`；"
           "`ytarget=1050`）。**完整状态机迁移 + 每张照片的测量**：\n")
out.append("```")
out.extend([ln for ln in plan_lines("t2_align.txt")
            if "->" in ln or "shot=" in ln or "已对准" in ln or "未对准" in ln
            or "进入判定" in ln or "再修一次角" in ln])
out.append("```")
j = D / "t2_align.run.jsonl"
if j.exists():
    out.append("\n同一次运行的 `run_001.jsonl`（板子 SD 上取回，前 3 行；注意 `yest_src` / `phase` / "
               "`cum_deg` / `shots` / `aligned` / `dist_mm` / `dur_ms`）：\n")
    out.append("```json")
    out.extend([ln for ln in j.read_text(encoding="utf-8").splitlines() if ln.strip()][:3])
    out.append("```")
out.append("")

out.append("### 10.4 验收③④：见红 → 右转 45°；全盲 → 左转 90°(截 45°) → 超限停车\n")
for name in ("t3_red", "t4_blind"):
    if not (D / f"{name}.txt").exists():
        continue
    out.append(f"`{name}`：\n")
    out.append("```")
    out.extend([ln for ln in plan_lines(f"{name}.txt")
                if "FIX" in ln or "转向请求" in ln or ln.startswith("[plan] ACT")
                or "FAIL" in ln][:12])
    out.append("```\n")

out.append("### 10.5 验收⑤：`stat` / `plan` 输出样例\n")
if (D / "t12_params_v2.txt").exists():
    out.append("`t12_params_v2`（`set reset` 之后，`stat` 里有验收要求的 "
               "`ytarget` / `yestVia` / `shots<=` / `pitch` / `align` / `cum` 六项）：\n")
    out.append("```")
    out.extend([ln for ln in lines("t12_params_v2.txt")
                if ln.startswith("[set]") or ln.startswith("[stat] plan yestVia")
                or ln.startswith("[stat] plan mode") or ln.startswith("[plan] params degps")
                or ln.startswith("[stat] degps")][:8])
    out.append("```\n")

out.append("### 10.6 BOOT 键启动（GPIO0）\n")
if (D / "t8_button.txt").exists():
    out.append("`t8_button`（`btn` = **电平注入**，走和真按键完全同一条路径；"
               "第一行 `⚠ 电平注入` 就是它和真按的区别）：\n")
    out.append("```")
    out.extend([ln for ln in lines("t8_button.txt")
                if ln.startswith("[btn]") or ln.startswith("[start]")
                or ln.startswith("[stat] start")][:14])
    out.append("```\n")

text = DOC.read_text(encoding="utf-8")
i = text.find("## 10. 板端验收日志摘录")
if i < 0:
    raise SystemExit("文档里找不到 §10 标记")
DOC.write_text(text[:i] + "\n".join(out) + "\n", encoding="utf-8")
print("[doc] §10 已重新生成")
