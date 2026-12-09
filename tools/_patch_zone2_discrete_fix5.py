#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""_patch_zone2_discrete_fix5.py —— 修 [stat] cam 那行的 printf 参数错位（格式化字符串不查类型）

现象（板端实测，2026-11-25 12:3x）：
    [stat] cam h=250mm pitch=25.00°(编译默认 25°) fov=65° padFar=1500 |
    ENTER y=950 btm>=0.95 area>=0.18 |e|<=0.30 yest>=0 hold=0ms NEAR y=24
                                              ^^^^^^^^^^  ^^^^^^^  ^^^^^^^^^
  最后三个数是垃圾：fix2 往格式串里加了 `yest>=%.0f` 却忘了补一个参数，
  于是 `%.0f` 吃掉了后面的 int（STOP_CONFIRM_MS=2000）—— varargs 不做类型检查，
  编译期不报错，运行时把 int 位模式当 double 读，打印出 0。后面两个字段整体错位。

修法：把 PLAN_ENTER_Y_MIN 补进参数表（顺序与格式串一一对应）。

用法：
    python tools\\_patch_zone2_discrete_fix5.py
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


OLD = r'''    Serial.printf("[stat] cam h=%.0fmm pitch=%.2f°(编译默认 %.0f°) fov=%.0f° padFar=%.0f | "
                  "ENTER y=%.0f btm>=%.2f area>=%.2f |e|<=%.2f yest>=%.0f hold=%dms NEAR y=%.0f\n",
                  (double)CAM_HEIGHT_MM, (double)g_pp.pitch, (double)CAM_PITCH_DEG,
                  (double)CAM_FOV_H_DEG,
                  (double)PAD_FAR_Y_MM, (double)ENTER_Y_MM, (double)ENTER_BOTTOM_MIN,
                  (double)ENTER_AREA_MIN, (double)ENTER_E_MAX, STOP_CONFIRM_MS,
                  (double)NEAR_Y_MM);
'''

NEW = r'''    // ⚠ 格式串与参数表必须一一对应（varargs 不做类型检查，少一个参数就会把 int 当
    //   double 读，打印出 0 —— 2026-11-25 实测踩过："yest>=0 hold=0ms NEAR y=24"）。
    Serial.printf("[stat] cam h=%.0fmm pitch=%.2f°(编译默认 %.0f°) fov=%.0f° padFar=%.0f | "
                  "ENTER y=%.0f btm>=%.2f area>=%.2f |e|<=%.2f yest>=%.0f hold=%dms NEAR y=%.0f\n",
                  (double)CAM_HEIGHT_MM, (double)g_pp.pitch, (double)CAM_PITCH_DEG,
                  (double)CAM_FOV_H_DEG,
                  (double)PAD_FAR_Y_MM, (double)ENTER_Y_MM, (double)ENTER_BOTTOM_MIN,
                  (double)ENTER_AREA_MIN, (double)ENTER_E_MAX, (double)PLAN_ENTER_Y_MIN,
                  STOP_CONFIRM_MS, (double)NEAR_Y_MM);
'''


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args(argv)

    raw = INO.read_bytes()
    text = raw.decode("utf-8", "strict")
    crlf = text.count("\r\n")
    if crlf and (text.count("\n") - crlf):
        raise SystemExit("[fix5] 混行尾，先统一")
    eol = "\r\n" if crlf else "\n"

    o = OLD.replace("\r\n", "\n").replace("\n", eol)
    n = NEW.replace("\r\n", "\n").replace("\n", eol)
    c = text.count(o)
    if c != 1:
        raise SystemExit(f"[fix5] ✗ 锚点出现 {c} 次（必须恰好 1 次）")
    print(f"[fix5] ✓ 锚点唯一（{len(o)} → {len(n)} 字符）")
    if args.check:
        print("[fix5] --check 通过，未写文件")
        return 0

    out = text.replace(o, n, 1)
    bak = INO.with_suffix(".ino.bak_discrete_pre_fix5")
    shutil.copy2(INO, bak)
    print(f"[fix5] 备份 → {bak}")
    INO.write_bytes(out.encode("utf-8"))
    print(f"[fix5] 写入 → {INO}（{len(raw)} → {len(out.encode('utf-8'))} B）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
