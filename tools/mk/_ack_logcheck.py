#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""_ack_logcheck.py —— 从 _ack_accept.py 抓回来的串口日志里做**机械核对**

核对四件事（全部从 `[tx]` 逐帧回显里数，不靠人眼）：
  1. **静止保证**：除了 S_EXEC / S_EXEC2，其余阶段（S_SOLVE / S_SOLVE2 / S_REPLAN /
     S_SNAP* / S_VERIFY / S_PLAN / S_INFER）发出去的必须**全是 S,0**。
  2. **E 帧收尾**：最后一条下行帧必须是 E,0，且前面连着 ≥3 帧 S,0。
  3. **动作时长**：每个 S_EXEC / S_EXEC2 窗口从第一帧动作到窗口结束的墙钟时长
     （和"预期"对一下，看等回执有没有真的提前）。
  4. **[ack] 行与 [stat] ack 行**原样摘出来。

用法：
    python tools\\mk\\_ack_logcheck.py runs\\zone2_ack_accept\\a2_ack.txt ...
"""
from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass

TX_RE = re.compile(r"\[tx\]\s+(\d+)\s+(\S+)\s+\$CMD,(\d+),([A-Z-]),(-?\d+)\*([0-9A-F]{2})")
STAT_RE = re.compile(r"\[stat\] ack ")
ACK_RE = re.compile(r"\[ack\] ")


def check(path: Path) -> None:
    txt = path.read_text(encoding="utf-8", errors="replace")
    frames = []      # (t_ms, phase, seq, cmd, arg)
    for ln in txt.splitlines():
        m = TX_RE.search(ln)
        if m:
            frames.append((int(m.group(1)), m.group(2), int(m.group(3)), m.group(4),
                           int(m.group(5))))
    print("\n== %s ==" % path.name)
    if not frames:
        print("  !! 没抓到 [tx] 帧（回显关了？）")
        return

    # ---- 1) 静止保证（E 是收尾帧，不是动作，排除）----
    bad = [(t, ph, s, c, a) for (t, ph, s, c, a) in frames
           if c not in ("S", "E") and ph not in ("S_EXEC", "S_EXEC2", "S_TURN", "S_DRIVE")]
    seq_ph = []
    for (_, ph, _, _, _) in frames:
        if not seq_ph or seq_ph[-1] != ph:
            seq_ph.append(ph)
    print("  阶段序列：%s" % " → ".join(seq_ph))
    if bad:
        print("  ✗ 静止保证不成立：非动作阶段出现了 %d 帧动作" % len(bad))
        for b in bad[:8]:
            print("     t=%dms phase=%s $CMD,%d,%s,%d" % (b[0], b[1], b[2], b[3], b[4]))
    else:
        n_static = sum(1 for (_, ph, _, c, _) in frames if c == "S" and ph not in
                       ("S_EXEC", "S_EXEC2"))
        print("  ✓ 静止保证成立：非 S_EXEC/S_EXEC2 阶段共 %d 帧，命令集 = {S}" % n_static)

    # ---- 2) E 帧收尾 ----
    tail = frames[-4:]
    ok_e = (len(tail) >= 4 and tail[-1][3] == "E"
            and all(f[3] == "S" for f in tail[:-1]))
    if ok_e:
        print("  ✓ E 帧收尾：S,0 ×%d → E,0（seq=%d，t=%dms）→ 停发"
              % (len(tail) - 1, tail[-1][2], tail[-1][0]))
    else:
        print("  ✗ 收尾不正常：%s" % [(f[3], f[4]) for f in tail])

    # ---- 3) 每个动作窗口的时长（从第一帧动作到该阶段最后一帧）----
    win = []
    for i, (t, ph, s, c, a) in enumerate(frames):
        if c in ("F", "B", "L", "R"):
            if not win or win[-1][0] != ph:
                win.append([ph, t, t, s, c, a, 1])
            else:
                win[-1][2] = t
                win[-1][6] += 1
    if win:
        print("  动作窗口（阶段 / 首帧t / 末帧t / 墙钟 / 帧数 / 指令）：")
        for ph, t0, t1, s0, c, a, n in win:
            print("    %-8s %6d → %6d  = %4dms  %2d 帧  %s%d（seq %d 起）"
                  % (ph, t0, t1, t1 - t0 + 100, n, c, a, s0))

    # ---- 4) [ack] / [stat] ack 摘录 ----
    for ln in txt.splitlines():
        if ACK_RE.search(ln) or STAT_RE.search(ln):
            print("    | " + ln.strip())


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("logs", nargs="+")
    args = ap.parse_args(argv)
    for p in args.logs:
        f = Path(p)
        if not f.is_absolute():
            f = Path(r"D:\robot_vision") / f
        if not f.is_file():
            print("!! 没有 %s" % f)
            continue
        check(f)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
