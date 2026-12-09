#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""_patch_zone2_discrete_fix1.py —— 第一轮编译错误的修法 + 一处逻辑补强

编译错误（已定位到生成文件）：
  D:\\robot_vision\\esp32\\zone2_nav\\build\\sketch\\zone2_nav.ino.cpp:305
      #line 302 "zone2_nav.ino"
      const char * phaseName(int p);      ← **所有**函数原型都被插到了这里
  Arduino 的 ino 预处理把"自动生成的函数原型"插在**本文件第一个函数定义之前**。
  §1.5 里我写了 `inline const char *phaseName(int p) { ... }`，于是插入点从原来的
  estYFromTop（在 struct Det/Decision 之后）前移到了 struct Det 之前 →
      error: 'Decision' does not name a type（第 1568 行 decide()）
      error: 'Det' has not been declared（第 1801 行 simDets()）
  修法：§1.5 只留**声明**，实现挪到 §8.2（那里已经远在 Det/Decision 之后）。

逻辑补强：
  S_VERIFY 里"拍照额度用完"时原来直接判 S_DONE，会把"停稳 2 秒"缩水；
  改成**照样把 2 秒等满**再判，理由写在日志里。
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


OLD_A = r'''inline const char *phaseName(int p) {
  switch (p) {
    case PH_IDLE:   return "S_IDLE";
    case PH_SNAP:   return "S_SNAP";
    case PH_INFER:  return "S_INFER";
    case PH_DECIDE: return "S_DECIDE";
    case PH_TURN:   return "S_TURN";
    case PH_DRIVE:  return "S_DRIVE";
    case PH_VERIFY: return "S_VERIFY";
    case PH_DONE:   return "S_DONE";
    default:        return "S_FAIL";
  }
}
'''

NEW_A = r'''// ⚠ 这里**不能**写函数定义：Arduino 会把自动生成的函数原型插在"本文件第一个
// 函数定义"之前；§1.5 一旦出现定义，原型就被插到 struct Det/Decision 之前，编译
// 直接报 "'Det' has not been declared"（2026-11-25 踩过，生成文件第 305 行能看到）。
// 所以这里只留声明，实现放 §8.2（那里已经远在 Det/Decision 之后）。
const char *phaseName(int p);
'''


OLD_B = r'''// [plan] 迁移行 —— 验收要求"每次状态切换打一行"，字段固定：
'''

NEW_B = r'''// 阶段名（实现放在这里的原因见 §1.5 的注释：不能让 §1.5 出现函数定义）
const char *phaseName(int p) {
  switch (p) {
    case PH_IDLE:   return "S_IDLE";
    case PH_SNAP:   return "S_SNAP";
    case PH_INFER:  return "S_INFER";
    case PH_DECIDE: return "S_DECIDE";
    case PH_TURN:   return "S_TURN";
    case PH_DRIVE:  return "S_DRIVE";
    case PH_VERIFY: return "S_VERIFY";
    case PH_DONE:   return "S_DONE";
    default:        return "S_FAIL";
  }
}

// [plan] 迁移行 —— 验收要求"每次状态切换打一行"，字段固定：
'''


OLD_C = r'''      if (g_pl.shots >= PLAN_MAX_SHOTS) { planGo(PH_DONE, "shots_used", 0); return; }
'''

NEW_C = r'''      if (g_pl.shots >= PLAN_MAX_SHOTS) {
        // 拍照额度用完：不再复核，但"停稳 2 秒"必须真的等满（车一直是停的）
        if ((int32_t)(now - g_pl.verifyT0) >= (int32_t)STOP_CONFIRM_MS) {
          planGo(PH_DONE, "stopped_2s_no_shot_budget", 0);
        }
        return;
      }
'''


REPLACEMENTS = [
    ("§1.5 phaseName 改成声明", OLD_A, NEW_A),
    ("§8.2 放 phaseName 实现", OLD_B, NEW_B),
    ("S_VERIFY 拍照额度", OLD_C, NEW_C),
]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args(argv)

    raw = INO.read_bytes()
    text = raw.decode("utf-8", "strict")
    crlf = text.count("\r\n")
    if crlf and (text.count("\n") - crlf):
        raise SystemExit("[fix1] 混行尾，先统一")
    eol = "\r\n" if crlf else "\n"

    plans = []
    for name, old, new in REPLACEMENTS:
        o = old.replace("\r\n", "\n").replace("\n", eol)
        n = new.replace("\r\n", "\n").replace("\n", eol)
        c = text.count(o)
        if c != 1:
            raise SystemExit(f"[fix1] ✗ {name}：锚点出现 {c} 次（必须恰好 1 次）")
        plans.append((name, o, n))
        print(f"[fix1] ✓ {name}（{len(o)} → {len(n)} 字符）")

    if args.check:
        print("[fix1] --check 通过，未写文件")
        return 0

    out = text
    for _, o, n in plans:
        out = out.replace(o, n, 1)
    bak = INO.with_suffix(".ino.bak_discrete_pre_fix1")
    shutil.copy2(INO, bak)
    print(f"[fix1] 备份 → {bak}")
    INO.write_bytes(out.encode("utf-8"))
    print(f"[fix1] 写入 → {INO}（{len(raw)} → {len(out.encode('utf-8'))} B）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
