#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""_patch_zone2_ack4.py —— 修 evidenceOpen 里 cmd/ack 两个文件句柄串了

现象（跑完 a6 才看出来，之前几轮被"cmd_001.jsonl 大小一直不变"掩盖）：
    2102  snprintf(p, ..., "cmd_%03d", ...);
    2103  snprintf(p, ..., "ack_%03d", ...);   ← 上一版插在这里
    2104  g_ackFh = evOpen(p, true);
    2105  g_cmdFh = evOpen(p, true);           ← 于是 cmd 打开的是 **ack** 路径
  ⇒ 10 Hz 指令证据写进了 ack_*.jsonl，ack 证据又和它抢同一文件（a6 的 ack_001
    最后是 3932 B 的 {"t":..,"line":"$CMD,.."}，一眼就是 cmd 的格式）。

修法：把 ack 的 snprintf+open 挪到 **cmd 的 open 之后**，两个句柄各回各家。

用法：python tools\\mk\\_patch_zone2_ack4.py [--check]
"""
from __future__ import annotations

import argparse
import shutil
import sys
from pathlib import Path

INO = Path(r"D:\robot_vision\esp32\zone2_nav\zone2_nav.ino")

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass

OLD = '''  snprintf(p, sizeof(p), "%s/logs/cmd_%03d.jsonl", evRoot(), g_runIndex);
  snprintf(p, sizeof(p), "%s/logs/ack_%03d.jsonl", evRoot(), g_runIndex);
  g_ackFh = evOpen(p, true);
  g_cmdFh = evOpen(p, true);
'''
NEW = '''  snprintf(p, sizeof(p), "%s/logs/cmd_%03d.jsonl", evRoot(), g_runIndex);
  g_cmdFh = evOpen(p, true);
  // ★ ack_*.jsonl 必须**在 cmd 的 open 之后**再改 p（否则 g_cmdFh 打开的是 ack 路径，
  //   10 Hz 指令证据会写进 ack 文件 —— 2026-12 实测踩过，别把这两行顺序倒回来）
  snprintf(p, sizeof(p), "%s/logs/ack_%03d.jsonl", evRoot(), g_runIndex);
  g_ackFh = evOpen(p, true);
'''


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args(argv)

    raw = INO.read_bytes()
    text = raw.decode("utf-8", "strict")
    crlf = text.count("\r\n")
    if crlf == 0 or crlf != text.count("\n"):
        raise SystemExit("[ack4] ✗ 不是纯 CRLF")
    o = OLD.replace("\n", "\r\n")
    n = NEW.replace("\n", "\r\n")
    c = text.count(o)
    if c != 1:
        raise SystemExit(f"[ack4] ✗ 锚点命中 {c} 次（必须 1 次）")
    text = text.replace(o, n, 1)
    print(f"[ack4] ✓ evidenceOpen 的 cmd/ack 句柄顺序已修正（{len(o)} → {len(n)} 字符）")
    out = text.encode("utf-8")
    print(f"[ack4] {len(raw)} → {len(out)} B")
    if args.check:
        print("[ack4] --check 通过，未写文件")
        return 0
    bak = INO.with_suffix(".ino.bak_before_ack4")
    if not bak.exists():
        shutil.copy2(INO, bak)
        print(f"[ack4] 备份 → {bak}")
    INO.write_bytes(out)
    print(f"[ack4] 写入 → {INO}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
