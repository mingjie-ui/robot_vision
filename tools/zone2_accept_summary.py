# -*- coding: utf-8 -*-
"""zone2_accept_summary.py —— 从板端串口日志自动生成验收汇总（Markdown）

为什么用脚本生成：报告里的每一行日志都必须是**板子真的打过**的原文，
手抄容易抄错/抄漏，脚本直接从 .txt 里摘。

用法：
    .venv\\Scripts\\python.exe tools\\zone2_accept_summary.py
产物：runs\\zone2_discrete_accept\\_SUMMARY.md
"""
from __future__ import annotations

import re
from pathlib import Path

D = Path(r"D:\robot_vision\runs\zone2_discrete_accept")
OUT = D / "_SUMMARY.md"

SCEN = [
    ("t1_static", "真摄像头（未开 sim）：证明 S_INFER 期间 10 Hz 全是 S + 上限保护"),
    ("t2_align", "sim 起点(0,300)：转一次 → 确认对准 → 前进 → 进入并停稳（S_DONE）"),
    ("t2b_align2", "再叠 sim turnerr -60：degps 只有 40% 时第 2 张照片再修一次"),
    ("t3_red", "sim hide blue：只见红不见蓝 → 右转 45°"),
    ("t4_blind", "sim hide both：蓝红都没有 → 左转 90°(截 45°)，2 次后 S_FAIL"),
    ("t5_params", "set/stat/plan 参数打印与存盘样例"),
    ("t6_persist", "复位后参数从 /sdcard/zone2/params.txt 读回"),
    ("t7_mode1_legacy", "mode 1（老的连续模式）仍然可用（对照）"),
    ("t8_button", "BOOT 键启动：按下 → 3 s 倒计时 → [start] trigger=button → 跑一轮"),
    ("t9_button_abort_and_serial", "倒计时中再按一次=中止；串口 r → [start] trigger=serial"),
    ("t10_defaults", "set reset 恢复默认值 + stat（收尾，把卡上参数还原）"),
    ("t11_boot_idle", "上电后不会自动开跑：停在 IDLE 等 BOOT 键（strapping 保护）"),
]

TX = re.compile(r"^\[tx\] (-?\d+) (\S+) (\w),(\d+)$")
PLAN = re.compile(r"^\[plan\] (\S+)->(\S+) reason=(\S+) deg=([+\-][\d.]+) cum=([+\-][\d.]+) "
                  r"shots=(\d+)$")


def read_lines(p: Path) -> list[str]:
    return [ln.rstrip("\r") for ln in p.read_text(encoding="utf-8", errors="replace").splitlines()]


def parse(lines):
    tx, plans = [], []
    done = fail = False
    for ln in lines:
        m = TX.match(ln)
        if m:
            tx.append(dict(t=int(m.group(1)), phase=m.group(2), cmd=m.group(3),
                           arg=int(m.group(4))))
        m = PLAN.match(ln)
        if m:
            plans.append(dict(frm=m.group(1), to=m.group(2), reason=m.group(3),
                              deg=float(m.group(4)), cum=float(m.group(5)),
                              shots=int(m.group(6))))
        if "S_DONE（已进入" in ln:
            done = True
        if ln.startswith("[plan] FAIL"):
            fail = True
    return tx, plans, done, fail


def infer_windows(tx):
    wins, i = [], 0
    while i < len(tx):
        j = i
        while j < len(tx) and tx[j]["phase"] == tx[i]["phase"]:
            j += 1
        if tx[i]["phase"] == "S_INFER":
            wins.append(tx[i:j])
        i = j
    return wins


def main() -> int:
    out: list[str] = []
    out.append("# 区域二离散模式（mode 2）· 板端验收日志汇总\n")
    out.append("> 本文件由 `tools\\zone2_accept_summary.py` 从板子串口日志**自动摘录**生成，"
               "没有一行是手抄的。\n")
    out.append("固件：`esp32\\zone2_nav\\zone2_nav.ino`（编译到 `esp32\\build_sd_own`，"
               "FQBN `esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi,PartitionScheme=custom,CDCOnBoot=cdc`），"
               "板子 COM4，模型 `/zone2/model.tflite` crc32=0x2DEBA65F。\n")

    out.append("## 总表\n")
    out.append("| 场景 | 结果 | 拍照 | 累计转角 | 关键证据 |")
    out.append("|---|---|---|---|---|")
    for name, _desc in SCEN:
        p = D / f"{name}.txt"
        if not p.exists():
            continue
        tx, plans, done, fail = parse(read_lines(p))
        wins = infer_windows(tx)
        bad = [t for w in wins for t in w if t["cmd"] != "S"]
        res = "S_DONE ✅" if done else ("S_FAIL（含上限保护）" if fail else "—")
        shots = plans[-1]["shots"] if plans else 0
        cum = plans[-1]["cum"] if plans else 0.0
        key = (f"S_INFER 窗口 {len(wins)} 个，全部 S" if wins and not bad
               else (f"⚠ 有 {len(bad)} 条动作指令落在 S_INFER" if bad else "无推理窗口"))
        out.append(f"| `{name}` | {res} | {shots} | {cum:+.1f}° | {key} |")
    out.append("")

    for name, desc in SCEN:
        p = D / f"{name}.txt"
        if not p.exists():
            continue
        lines = read_lines(p)
        out.append(f"## {name} —— {desc}\n")
        tx, _plans, _done, _fail = parse(lines)
        wins = infer_windows(tx)
        if wins:
            w = wins[0]
            out.append(f"**S_INFER 窗口（第 1 个，{len(w)} 条 10 Hz 指令，跨度 "
                       f"{w[-1]['t'] - w[0]['t']} ms）—— 逐条贴出来：**\n")
            out.append("```")
            for t in w:
                out.append(f"[tx] {t['t']} {t['phase']} {t['cmd']},{t['arg']}")
            out.append("```\n")
        pl = [ln for ln in lines if ln.startswith("[plan] ")]
        if pl:
            out.append("**状态机 / 决策日志（原文）：**\n")
            out.append("```")
            out.extend(pl)
            out.append("```\n")
        sp = [ln for ln in lines if ln.startswith("[stat] start") or ln.startswith("[stat] plan")
              or ln.startswith("[stat] degps") or ln.startswith("[stat] 实际速率")
              or ln.startswith("[stat] cam")]
        if sp:
            out.append("**`stat` 输出（原文）：**\n")
            out.append("```")
            out.extend(sp[:6])
            out.append("```\n")
        b = [ln for ln in lines if ln.startswith("[btn]") or ln.startswith("[start]")]
        if b:
            out.append("**启动闸门（`[btn]` / `[start]`，原文）：**\n")
            out.append("```")
            out.extend(b[:14])
            out.append("```\n")
        j = D / f"{name}.run.jsonl"
        if j.exists():
            jl = [ln for ln in j.read_text(encoding="utf-8", errors="replace").splitlines()
                  if ln.strip()]
            out.append(f"**`run_001.jsonl`（板子 SD 上取回，{len(jl)} 行，前 4 行）：**\n")
            out.append("```json")
            out.extend(jl[:4])
            out.append("```\n")

    OUT.write_text("\n".join(out) + "\n", encoding="utf-8")
    print(f"[summary] → {OUT}  ({len(out)} 行)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
