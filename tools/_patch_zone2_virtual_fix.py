#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""_patch_zone2_virtual_fix.py —— 仿真台在"车已压在蓝垫上"时的可见性判据要放宽

背景：`ytarget` 从 900 改到 1050 之后，仿真台原来那条
      `if (fwd < 120) continue;   // 到身后/脚下了 → 看不见`
就会在车头走到 y≈1050 时把蓝区判成"看不见"（因为垫子中心 (375,1125) 只在车头前 75 mm），
于是状态机走 BLIND_FIX —— 这是**仿真台的判据问题**，不是固件问题：
真实情况是车压在垫子上，垫子仍占画面下半部分（top 行 0.574、btm 被裁到 1.0）。

改法（只动仿真台）：
  * 只按"远边是否还在车前"判可见（1500 − y < 150 → 看不见）；
  * 车头离垫子中心 < 250 mm 时，横向角用远场近似的 atan2 会爆掉 → 把 e 夹到 ±1.2
    （车压在垫子上时 e 的意义本来就退化，夹住就够状态机用了）。

用法：
    python tools\\_patch_zone2_virtual_fix.py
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


OLD = r'''    const float fwd   = dy * cosf(th) + dx * sinf(th); // 沿车头方向
    const float right = dx * cosf(th) - dy * sinf(th); // 横向（右正）
    if (fwd < 120.0f) continue;                        // 到身后/脚下了 → 看不见
    const float e = tanf(atan2f(right, fwd)) / tanHalfW;
    if (fabsf(e) > 1.5f) continue;                     // 出视场
'''

NEW = r'''    const float fwd   = dy * cosf(th) + dx * sinf(th); // 沿车头方向
    const float right = dx * cosf(th) - dy * sinf(th); // 横向（右正）
    // ★ 可见性按**远边**判，不按垫子中心判：车头走到 y≈1050 时（ytarget 现在就是 1050）
    //   垫子中心只在车前 75 mm，但垫子仍然占满画面下半部分（top≈0.574、btm 被裁到 1.0）。
    //   原来那句 `if (fwd < 120) continue;` 会把这种情况误判成"看不见"。
    if (1500.0f - g_sim.yMm < 150.0f) continue;        // 远边都到身后了 → 真看不见
    float e = tanf(atan2f(right, fwd)) / tanHalfW;
    // 车已经压在垫子上时，远场近似 atan2 会退化成噪声 → 夹住（只影响仿真台判据）
    if (fwd < 250.0f) { if (e > 1.2f) e = 1.2f; if (e < -1.2f) e = -1.2f; }
    if (fabsf(e) > 1.5f) continue;                     // 出视场
'''


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args(argv)

    raw = INO.read_bytes()
    text = raw.decode("utf-8", "strict")
    crlf = text.count("\r\n")
    if crlf and (text.count("\n") - crlf):
        raise SystemExit("[vfix] 混行尾，先统一")
    eol = "\r\n" if crlf else "\n"

    o = OLD.replace("\r\n", "\n").replace("\n", eol)
    n = NEW.replace("\r\n", "\n").replace("\n", eol)
    c = text.count(o)
    if c != 1:
        raise SystemExit(f"[vfix] ✗ 锚点出现 {c} 次（必须恰好 1 次）")
    print(f"[vfix] ✓ 锚点唯一（{len(o)} → {len(n)} 字符）")
    if args.check:
        print("[vfix] --check 通过，未写文件")
        return 0

    out = text.replace(o, n, 1)
    bak = INO.with_suffix(".ino.bak_before_vfix")
    shutil.copy2(INO, bak)
    print(f"[vfix] 备份 → {bak}")
    INO.write_bytes(out.encode("utf-8"))
    print(f"[vfix] 写入 → {INO}（{len(raw)} → {len(out.encode('utf-8'))} B）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
