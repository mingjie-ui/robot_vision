#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""_patch_zone2_ack6.py —— 修 params.txt 里没写进 ackmargin / ackauto

现象（板端 p /sdcard/zone2/params.txt 取回来，334 B）：
    vfrac 0.300          ← 到这就没了，ackmargin/ackauto 一个字都没有
    开机 "参数从文件读回（19 项）" 也一直是 19。

根因（上一版补丁插错位置）：
    snprintf(buf, sizeof(buf),
        "…revmax %.1f\nvfrac %.3f\n",      ← 格式串在这里就**结束**了（后面是逗号）
        "ackmargin %d\nackauto %d\n",      ← 变成了第二个**参数**（const char*），不是格式串的一部分
        (double)g_pp.degps, …);
  格式串仍然是老的 19 项 → 两个新参数永远写不出去（顺带还是个 varargs 类型不匹配）。

修法：把第 2364 行末尾的逗号去掉，让两段字面量拼成一个格式串。

用法：python tools\\mk\\_patch_zone2_ack6.py [--check]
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

OLD = '''revmax %.1f\\nvfrac %.3f\\n",
      "ackmargin %d\\nackauto %d\\n",'''
NEW = '''revmax %.1f\\nvfrac %.3f\\n"
      "ackmargin %d\\nackauto %d\\n",'''


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args(argv)

    raw = INO.read_bytes()
    text = raw.decode("utf-8", "strict")
    crlf = text.count("\r\n")
    if crlf == 0 or crlf != text.count("\n"):
        raise SystemExit("[ack6] ✗ 不是纯 CRLF")
    o = OLD.replace("\n", "\r\n")
    n = NEW.replace("\n", "\r\n")
    c = text.count(o)
    if c != 1:
        raise SystemExit(f"[ack6] ✗ 锚点命中 {c} 次（必须 1 次）")
    text = text.replace(o, n, 1)
    print("[ack6] ✓ 两段字面量拼成一个格式串（ackmargin/ackauto 这次真能写进 params.txt）")
    out = text.encode("utf-8")
    print(f"[ack6] {len(raw)} → {len(out)} B")
    if args.check:
        print("[ack6] --check 通过，未写文件")
        return 0
    bak = INO.with_suffix(".ino.bak_before_ack6")
    if not bak.exists():
        shutil.copy2(INO, bak)
        print(f"[ack6] 备份 → {bak}")
    INO.write_bytes(out)
    print(f"[ack6] 写入 → {INO}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
