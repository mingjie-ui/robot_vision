#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""_diff_ino.py —— 干净的 .ino 差异检查（忽略换行差异，只报真正改动的行）

背景：tools\\_patch_letterbox.py 用 Python 的 read_text/write_text 往返过文件，
Windows 下 write_text 会把 '\\n' 转成 '\\r\\n'，PowerShell 的 Compare-Object 按行比会
把"只是行尾变了"也算成改动（实测报了 607/191，虚高）。这里先归一化行尾再比，
并且只关心**函数体之外**有没有被误改。
"""
import difflib
import sys
from pathlib import Path

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8")

A = Path(r"D:\robot_vision\esp32\zone2_nav\zone2_nav.ino.bak_before_lb")
B = Path(r"D:\robot_vision\esp32\zone2_nav\zone2_nav.ino")


def norm(p: Path):
    return p.read_text(encoding="utf-8").replace("\r\n", "\n").replace("\r", "\n").split("\n")


a, b = norm(A), norm(B)
print(f"before {len(a)} 行 / after {len(b)} 行（已归一化行尾）")
sm = difflib.SequenceMatcher(None, a, b, autojunk=False)
added = removed = 0
blocks = []
for tag, i1, i2, j1, j2 in sm.get_opcodes():
    if tag == "equal":
        continue
    added += j2 - j1
    removed += i2 - i1
    blocks.append((tag, i1 + 1, i2, j1 + 1, j2, b[j1:j2] if tag != "delete" else []))
print(f"真正新增 {added} 行 / 删除 {removed} 行，共 {len(blocks)} 个改动块\n")
for tag, i1, i2, j1, j2, newlines in blocks:
    print(f"--- [{tag}] 旧行 {i1}-{i2} → 新行 {j1}-{j2}（新内容 {len(newlines)} 行）")
    for ln in newlines[:3]:
        print("    + " + ln[:100])
    if len(newlines) > 6:
        print(f"    ...（省略 {len(newlines)-6} 行）")
    for ln in newlines[-2:] if len(newlines) > 3 else []:
        print("    + " + ln[:100])

# 关键不变量复核
txt = B.read_text(encoding="utf-8")
checks = {
    "CONF_MIN_BLUE 仍是 0.35": "CONF_MIN_BLUE   0.35f" in txt,
    "CONF_MIN_ENTER 仍是 0.35": "CONF_MIN_ENTER  0.35f" in txt,
    "CONF_MIN 仍是 0.45": "CONF_MIN        0.45f" in txt,
    "arena 仍取 524288": "ZONE2_ARENA_BYTES   524288" in txt,
    "没有出现 hmirror=1 之类改动": "hmirror" not in txt,
    "ZONE2_INPUT 仍是 128": "#define ZONE2_INPUT   128" in txt,
}
print("\n===== 不变量复核 =====")
for k, v in checks.items():
    print(f"  {'✅' if v else '❌'} {k}")
