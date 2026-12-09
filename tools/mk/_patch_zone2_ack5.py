#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""_patch_zone2_ack5.py —— 修 mode 3 的 S_EXEC / S_EXEC2：**动作帧从来没发出去过**

证据（板端实测，改前）：
    $ grep '$CMD' /sdcard/logs/cmd_001.jsonl | 统计
        S,0  120       ← 整轮 120 帧，**一条 F 都没有**
    可日志明明写着 `[plan] m3 ACT 1 段： [0]F40 905ms（合计 905ms）armed=1`
    ⇒ 车不会动，STM32 也永远没有"动作完成"可以回执。
  （这一版 $ACK 是"动作完成回执"，动作压根不发出去的话，回执功能等于零。）

根因（planExecStep 的开闸分支，逐句推）：
    planStopMotion();          // ← 这里把 g_seg[0..2] 全写成 S（motionArmed=0）
    if (还没到 PRE_MOVE_STOP_MS) return;
    g_segT0 = now;             // 起跑时刻定了
    ... sim ...
    g_pl.motionLive = true;
    g_motionArmed   = true;    // 闸门开了，但 g_seg[] 还是 S
  ⇒ cmdTask 的 mode 3 分支读到 `seg[0].cmd == 3`，于是整个窗口都在发 S,0。
  mode 2 那条老分支（PH_TURN/PH_DRIVE）在开闸前**重新写过一次** segSet，
  所以 mode 2 一直是对的；mode 3 是搬代码时漏了这一句。

修法：开闸前按 g_pl.segCmd/segArg/segMs 重新写一遍 g_seg[0..2]（3 段都写，含 0 时长）。
     只补一句循环，不动时长/口径/闸门顺序。

用法：python tools\\mk\\_patch_zone2_ack5.py [--check]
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

OLD = '''    g_segT0 = now;
    g_pl.tMotionEnd = now + (uint32_t)g_pl.durMs;
    if (g_sim.on) {                                // 仿真台按同一顺序回放'''
NEW = '''    g_segT0 = now;
    // ★★ 必须**重新写一遍**段计划：上面那句 planStopMotion() 已经把 g_seg[] 全写成 S 了，
    //    漏了这一句，S_EXEC/S_EXEC2 窗口里 10 Hz 发的全是 S,0 —— 车根本不动，STM32 也
    //    永远没有"动作完成"可回执，$ACK 这条链路等于白接（2026-12 板端实测：整轮 120 帧
    //    一条 F 都没有，日志却写着 armed=1）。mode 2 的 PH_TURN/PH_DRIVE 分支里本来就有
    //    这两句 segSet，mode 3 是搬代码时漏的。
    for (int i = 0; i < 3; ++i) segSet(i, g_pl.segCmd[i], g_pl.segArg[i], g_pl.segMs[i]);
    g_pl.tMotionEnd = now + (uint32_t)g_pl.durMs;
    if (g_sim.on) {                                // 仿真台按同一顺序回放'''


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args(argv)

    raw = INO.read_bytes()
    text = raw.decode("utf-8", "strict")
    crlf = text.count("\r\n")
    if crlf == 0 or crlf != text.count("\n"):
        raise SystemExit("[ack5] ✗ 不是纯 CRLF")
    o = OLD.replace("\n", "\r\n")
    n = NEW.replace("\n", "\r\n")
    c = text.count(o)
    if c != 1:
        raise SystemExit(f"[ack5] ✗ 锚点命中 {c} 次（必须 1 次）")
    text = text.replace(o, n, 1)
    print("[ack5] ✓ 开闸前重新写入 3 段计划（mode 3 的动作帧这下真的发得出去）")
    out = text.encode("utf-8")
    print(f"[ack5] {len(raw)} → {len(out)} B")
    if args.check:
        print("[ack5] --check 通过，未写文件")
        return 0
    bak = INO.with_suffix(".ino.bak_before_ack5")
    if not bak.exists():
        shutil.copy2(INO, bak)
        print(f"[ack5] 备份 → {bak}")
    INO.write_bytes(out)
    print(f"[ack5] 写入 → {INO}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
