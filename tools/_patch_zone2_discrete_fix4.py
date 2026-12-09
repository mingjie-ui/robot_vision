#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""_patch_zone2_discrete_fix4.py —— 给"走到位"加 40 mm 到达容差

为什么必须加：
  `dist <= 0` 判"到位"在**标定完全准确**时没问题，但 mmps 只要偏几个百分点，
  逼近就变成无穷级数：300 → 870 → 898.5 → 899.9 → … **永远差一点点**，
  8 张照片就这么烧光了（每张 5.2 s）。真实底盘不可能标到 ±0.1%。
  改成 `dist <= 40 mm` 就到位；真正决定"进没进蓝区"的是 S_VERIFY
  （yest≥800 守卫 + btm/area/e 三条件），不是这 40 mm。

用法：
    python tools\\_patch_zone2_discrete_fix4.py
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


OLD_1 = r'''// "进区"的物理位置守卫：车心 yest 必须 ≥ 这个值才算进区（sim\report.md 6.3①）。
'''
NEW_1 = r'''// "走到位"的容差(mm)。dist ≤ 这个值就进 S_VERIFY，不再为最后几毫米多拍一张。
// 没有它的话，mmps 只要偏 2% 就会变成"无穷逼近"（870 → 898.5 → 899.9 …），
// 8 张照片先烧光。进没进蓝区由 S_VERIFY 的 yest≥800 守卫 + btm/area/e 决定。
#define PLAN_ARRIVE_TOL_MM   40.0f
// "进区"的物理位置守卫：车心 yest 必须 ≥ 这个值才算进区（sim\report.md 6.3①）。
'''


OLD_2 = r'''    g_pl.distMm = g_pp.ytarget - g_pl.yest;
    if (g_pl.distMm <= 0.0f) {
      planGo(PH_VERIFY, "at_target", 0);
      return;
    }
'''
NEW_2 = r'''    g_pl.distMm = g_pp.ytarget - g_pl.yest;
    if (g_pl.distMm <= PLAN_ARRIVE_TOL_MM) {     // 含 40 mm 容差（见 PLAN_ARRIVE_TOL_MM）
      planGo(PH_VERIFY, "at_target", 0);
      return;
    }
'''


REPLACEMENTS = [
    ("PLAN_ARRIVE_TOL_MM", OLD_1, NEW_1),
    ("用到位容差", OLD_2, NEW_2),
]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args(argv)

    raw = INO.read_bytes()
    text = raw.decode("utf-8", "strict")
    crlf = text.count("\r\n")
    if crlf and (text.count("\n") - crlf):
        raise SystemExit("[fix4] 混行尾，先统一")
    eol = "\r\n" if crlf else "\n"

    plans = []
    for name, old, new in REPLACEMENTS:
        o = old.replace("\r\n", "\n").replace("\n", eol)
        n = new.replace("\r\n", "\n").replace("\n", eol)
        c = text.count(o)
        if c != 1:
            raise SystemExit(f"[fix4] ✗ {name}：锚点出现 {c} 次（必须恰好 1 次）")
        plans.append((name, o, n))
        print(f"[fix4] ✓ {name}（{len(o)} → {len(n)} 字符）")

    if args.check:
        print("[fix4] --check 通过，未写文件")
        return 0

    out = text
    for _, o, n in plans:
        out = out.replace(o, n, 1)
    bak = INO.with_suffix(".ino.bak_discrete_pre_fix4")
    shutil.copy2(INO, bak)
    print(f"[fix4] 备份 → {bak}")
    INO.write_bytes(out.encode("utf-8"))
    print(f"[fix4] 写入 → {INO}（{len(raw)} → {len(out.encode('utf-8'))} B）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
