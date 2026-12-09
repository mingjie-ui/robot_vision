#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""_patch_zone2_ack2.py —— 收尾小事：没有动作段时 expect 打印成 "-"（别打 "-0"）

第一次板端跑（a1_noack）看到的两处：
    [ack] 本次动作 armed：最后一段 -0、预期 0ms ...        ← 没有段时不该打 "-0"
    [stat] ackx ... expect=-0 ...                          ← 同上
只是打印，不影响流程；改成条件拼串，日志好读。

用法：python tools\\mk\\_patch_zone2_ack2.py [--check]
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

# ---- ① planExecStep 的 armed 行 ----
OLD1 = '''    Serial.printf("[ack] 本次动作 armed：最后一段 %s%d、预期 %lums、seq>%u；模式=%s"
                  "（等回执 / 兜底 = 预期+%dms）\\n",
                  (g_ack.expCmd < 0) ? "-" : cmdName((int)g_ack.expCmd), (int)g_ack.expArg,
                  (unsigned long)g_ack.expectMs, (unsigned)g_ack.armSeq,
                  ackModeName(now), (int)g_pp.ackmargin);'''
NEW1 = '''    char ecb[8];
    if (g_ack.expCmd < 0) snprintf(ecb, sizeof(ecb), "-");
    else snprintf(ecb, sizeof(ecb), "%s%d", cmdName((int)g_ack.expCmd), (int)g_ack.expArg);
    Serial.printf("[ack] 本次动作 armed：最后一段 %s、预期 %lums、seq>%u；模式=%s"
                  "（等回执 / 兜底 = 预期+%dms）\\n",
                  ecb, (unsigned long)g_ack.expectMs, (unsigned)g_ack.armSeq,
                  ackModeName(now), (int)g_pp.ackmargin);'''

# ---- ② stat 的 ackx 行 ----
OLD2 = '''    Serial.printf("[stat] ackx rx=%lu nack=%lu armed=%d seq=%u expect=%s%d "
                  "ackmargin=%d ackauto=%d\\n",
                  (unsigned long)g_ack.frames, (unsigned long)g_ack.nack,
                  g_ack.armed ? 1 : 0, (unsigned)g_ack.armSeq,
                  (g_ack.expCmd < 0) ? "-" : cmdName((int)g_ack.expCmd), (int)g_ack.expArg,
                  g_pp.ackmargin, g_pp.ackauto);'''
NEW2 = '''    {
      char ecb[8];
      if (g_ack.expCmd < 0) snprintf(ecb, sizeof(ecb), "-");
      else snprintf(ecb, sizeof(ecb), "%s%d", cmdName((int)g_ack.expCmd), (int)g_ack.expArg);
      Serial.printf("[stat] ackx rx=%lu nack=%lu armed=%d seq=%u expect=%s "
                    "ackmargin=%d ackauto=%d\\n",
                    (unsigned long)g_ack.frames, (unsigned long)g_ack.nack,
                    g_ack.armed ? 1 : 0, (unsigned)g_ack.armSeq, ecb,
                    g_pp.ackmargin, g_pp.ackauto);
    }'''


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args(argv)

    raw = INO.read_bytes()
    text = raw.decode("utf-8", "strict")
    crlf = text.count("\r\n")
    if crlf == 0 or crlf != text.count("\n"):
        raise SystemExit("[ack2] ✗ 不是纯 CRLF")

    for tag, old, new in (("armed 行", OLD1, NEW1), ("stat ackx 行", OLD2, NEW2)):
        o = old.replace("\n", "\r\n")
        n = new.replace("\n", "\r\n")
        c = text.count(o)
        if c != 1:
            raise SystemExit(f"[ack2] ✗ {tag} 锚点命中 {c} 次（必须 1 次）")
        text = text.replace(o, n, 1)
        print(f"[ack2] ✓ {tag}（{len(o)} → {len(n)} 字符）")

    out = text.encode("utf-8")
    print(f"[ack2] {len(raw)} → {len(out)} B")
    if args.check:
        print("[ack2] --check 通过，未写文件")
        return 0
    bak = INO.with_suffix(".ino.bak_before_ack2")
    if not bak.exists():
        shutil.copy2(INO, bak)
        print(f"[ack2] 备份 → {bak}")
    INO.write_bytes(out)
    print(f"[ack2] 写入 → {INO}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
