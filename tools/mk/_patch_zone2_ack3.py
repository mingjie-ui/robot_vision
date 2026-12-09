#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""_patch_zone2_ack3.py —— 修 ackauto=0 的语义：强制定时模式必须**完全不看** $ACK

发现（改完现场推演时看出来的，不是板子上的现象）：
  planExecStep 里那个 `if (g_ack.hit)` 原来放在模式判断**之前**，于是
  `set ackauto 0`（强制定时）时，只要收到过一条合法 ACK，仍然会提前放行 ——
  和"0=强制定时模式（等于改动前的行为）"矛盾。
  修法：把 ackMode 提到前面算一次，hit 分支必须 `ackMode && g_ack.hit`。

改动：
  ① planExecStep：`if (g_ack.hit)` → 先算 ackMode，再 `if (ackMode && g_ack.hit)`
  ② planExecStep：后面那句重复的 `const bool ackMode = ...` 删掉（改用上面那个）

用法：python tools\\mk\\_patch_zone2_ack3.py [--check]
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

OLD1 = '''  // ---- 动作已发出：先看"这次动作"的回执 ----
  if (g_ack.hit) {'''
NEW1 = '''  // ---- 动作已发出：先看"这次动作"的回执 ----
  // ★ 自适应模式在**这里**算一次：set ackauto 0（强制定时）时整段回执逻辑不生效，
  //   行为和改动前完全一致 —— "有回执也当没有"。
  const bool ackMode = ackModeOn(now);
  if (ackMode && g_ack.hit) {'''

OLD2 = '''  const bool     ackMode  = ackModeOn(now);
  const uint32_t margin   = ackMode ? (uint32_t)(g_pp.ackmargin > 0 ? g_pp.ackmargin : 0) : 0;'''
NEW2 = '''  const uint32_t margin   = ackMode ? (uint32_t)(g_pp.ackmargin > 0 ? g_pp.ackmargin : 0) : 0;'''


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args(argv)

    raw = INO.read_bytes()
    text = raw.decode("utf-8", "strict")
    crlf = text.count("\r\n")
    if crlf == 0 or crlf != text.count("\n"):
        raise SystemExit("[ack3] ✗ 不是纯 CRLF")

    for tag, old, new in (("hit 分支加 ackMode 门", OLD1, NEW1), ("去掉重复声明", OLD2, NEW2)):
        o = old.replace("\n", "\r\n")
        n = new.replace("\n", "\r\n")
        c = text.count(o)
        if c != 1:
            raise SystemExit(f"[ack3] ✗ {tag} 锚点命中 {c} 次（必须 1 次）")
        text = text.replace(o, n, 1)
        print(f"[ack3] ✓ {tag}")

    out = text.encode("utf-8")
    print(f"[ack3] {len(raw)} → {len(out)} B")
    if args.check:
        print("[ack3] --check 通过，未写文件")
        return 0
    bak = INO.with_suffix(".ino.bak_before_ack3")
    if not bak.exists():
        shutil.copy2(INO, bak)
        print(f"[ack3] 备份 → {bak}")
    INO.write_bytes(out)
    print(f"[ack3] 写入 → {INO}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
