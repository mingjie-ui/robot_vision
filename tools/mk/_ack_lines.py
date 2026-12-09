# -*- coding: utf-8 -*-
"""_ack_lines.py —— 打印本次改动在 zone2_nav.ino 里的行号（写报告用）"""
import re
import sys
from pathlib import Path

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass

INO = Path(r"D:\robot_vision\esp32\zone2_nav\zone2_nav.ino")
with open(INO, encoding="utf-8", errors="replace", newline="") as _f:
    lines = _f.read().split("\r\n")

PATS = [
    ("① 宏 ACK_MARGIN_DEF/ACK_FRESH_MS", r"#define ACK_MARGIN_DEF"),
    ("① PlanParams 两个新字段", r"^\s+int   ackmargin;"),
    ("① g_pp 初始化表", r"ACK_MARGIN_DEF, 1\};"),
    ("① 默认值 ackmargin/ackauto", r"g_pp\.ackmargin = ACK_MARGIN_DEF"),
    ("① planPrintParams 打一行", r"ack ackmargin=%d ackauto=%d"),
    ("① planParamApply set 解析", r'strcmp\(k, "ackmargin"\)'),
    ("① planParamsSave 存盘", r"ackmargin %d"),
    ("② g_ackFh 声明", r"File   g_logFh, g_cmdFh, g_ackFh;"),
    ("② g_ackFlushReq 声明", r"volatile bool g_ackFlushReq = false;"),
    ("② g_txSeqLast 声明", r"volatile uint16_t g_txSeqLast = 0;"),
    ("② cmdTask 记最后 seq", r"g_txSeqLast = \(uint16_t\)\(seq - 1\)"),
    ("③ cmdTask 发 E 后置 flush", r"g_ackFlushReq = true;"),
    ("④ §5.1.1 标题", r"5\.1\.1 上行 \$ACK"),
    ("④ struct AckShared", r"^struct AckShared"),
    ("④ ackParseLine", r"static int ackParseLine"),
    ("④ ackModeOn / ackModeName", r"static bool ackModeOn"),
    ("④ ackModeLog", r"static void ackModeLog"),
    ("④ ackEvWrite", r"static void ackEvWrite"),
    ("④ drainAckEvidence", r"^void drainAckEvidence"),
    ("⑤ stsTask 分发 $ACK", r'strncmp\(line, "\$ACK,", 5\) == 0\) ackParseLine'),
    ("⑥ evidenceOpen 开 ack_*.jsonl", r'logs/ack_%03d'),
    ("⑦ evidenceClose 关+flush", r"g_ackFh\.flush\(\); g_ackFh\.close\(\)"),
    ("⑧ planStopMotion 关闸", r"g_ack\.armed   = false;"),
    ("⑨ planExecStep", r"static void planExecStep"),
    ("⑨ 开闸前重写 3 段计划（bug 修复）", r"for \(int i = 0; i < 3; \+\+i\) segSet\(i, g_pl\.segCmd\[i\]"),
    ("⑨ armed 打印 + 回执闸门", r"本次动作 armed"),
    ("⑨ done=1 → 立刻进下一阶段", r"✓ 收到 done=1"),
    ("⑨ done=0 → 按动作失败处理", r"✗ 收到 done=0"),
    ("⑨ 超时兜底", r"⏱ 没等到回执"),
    ("⑩ stat ack ok/bad/timeout/last_dist/mode", r"\[stat\] ack ok="),
    ("⑩ stat ackx 补充行", r"\[stat\] ackx"),
    ("⑪ 串口命令 ack / ack inject", r'line == "ack" \|\|'),
    ("⑫ loop 里 drainAckEvidence", r"drainAckEvidence\(\);"),
    ("⑬ setup: ackStateInit", r"ackStateInit\(\);"),
    ("⑬ setup: 启动模式行", r'ackModeLog\(millis\(\), "启动'),
]

print("文件：%s（%d 行）" % (INO, len(lines)))
for name, pat in PATS:
    hit = [i + 1 for i, ln in enumerate(lines) if re.search(pat, ln)]
    print("%-42s %s" % (name, ",".join(str(h) for h in hit[:4]) or "??? 没找到"))
