#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""_tail_log.py —— 打印训练日志最后几行（去掉进度条转义/UTF-16 干扰）"""
import re
import sys
from pathlib import Path

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8")

p = Path(sys.argv[1] if len(sys.argv) > 1 else r"D:\robot_vision\runs\train_lit3.log")
n = int(sys.argv[2]) if len(sys.argv) > 2 else 6
raw = p.read_bytes()
# Tee-Object 在某些 PowerShell 版本下写 UTF-16LE；按 BOM 判断
if raw[:2] in (b"\xff\xfe", b"\xfe\xff"):
    s = raw.decode("utf-16", errors="replace")
else:
    s = raw.decode("utf-8", errors="replace")
s = re.sub(r"\x1b\[[0-9;]*[A-Za-z]", "", s)
s = s.replace("\x1b[K", "")
lines = [l.rstrip() for l in s.splitlines() if l.strip()]
for l in lines[-n:]:
    print(l[:170])
