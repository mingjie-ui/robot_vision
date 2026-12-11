#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""_check_boxfilter.py —— 用 Python **逐行复刻** 固件里的面积加权实现，和 cv2.INTER_AREA 对比

为什么值得单独验一次
------------------
第一版把抽头索引放进了 int8_t，源图 320×240 的索引最大到 319/239 → 溢出成负数 →
板端读到缓冲区前面，图被写坏（表现为 PC 0.95 / 板端 0.00）。这个教训说明：
**光看 PC 端的 cv2.INTER_AREA 数字不能代表固件那张图**。所以这里把 C 的算法原样搬到
Python（包括 256 定标的权重取整、tot 归一化、uint8 截断），逐像素和 cv2 对比。

用法
----
    .venv\\Scripts\\python.exe tools\\_check_boxfilter.py
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import cv2
import numpy as np

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass

ROOT = next((p for p in [Path(__file__).resolve()] + list(Path(__file__).resolve().parents)
        if (p / "esp32").is_dir()), Path(__file__).resolve().parents[2])   # 项目根（向上找含 esp32 的那一层）
LB_MAX_TAPS = 6
MODEL_INPUT = 128


def lb_build_taps(src_n: int, dst_n: int):
    """和 zone2_nav.ino 的 lbBuildTaps() 一模一样（含 256 定标 + 取整 + 截断）。"""
    r = src_n / dst_n
    n_taps = int(math.ceil(r)) + 1
    assert n_taps <= LB_MAX_TAPS, (src_n, dst_n, n_taps)
    tap = np.zeros((dst_n, LB_MAX_TAPS), np.int32)
    wgt = np.zeros((dst_n, LB_MAX_TAPS), np.int32)
    cnt = np.zeros(dst_n, np.int32)
    wsum = np.zeros(dst_n, np.int32)
    for d in range(dst_n):
        lo, hi = d * r, (d + 1) * r
        s0 = int(math.floor(lo))
        s1 = int(math.ceil(hi))
        s1 = min(s1, src_n)
        n = 0
        tot = 0
        for s in range(s0, s1):
            if n >= LB_MAX_TAPS:
                break
            ov = min(hi, s + 1) - max(lo, s)
            if ov <= 0:
                continue
            w = int(round(ov * 256.0 / r))
            w = max(1, min(255, w))
            tap[d, n] = s
            wgt[d, n] = w
            tot += w
            n += 1
        assert n > 0
        cnt[d], wsum[d] = n, tot
    return tap, wgt, cnt, wsum


def box_letterbox(rgb: np.ndarray, in_w: int = MODEL_INPUT) -> np.ndarray:
    """复刻 run() 的面积加权分支（含 letterbox 的灰边 114 与居中偏移）。"""
    h, w = rgb.shape[:2]
    s = min(in_w / w, in_w / h)
    nw, nh = int(round(w * s)), int(round(h * s))
    ox, oy = (in_w - nw) // 2, (in_w - nh) // 2
    canvas = np.full((in_w, in_w, 3), 114, np.uint8)
    tx, wx, cx_, sx_ = lb_build_taps(w, nw)
    ty, wy, cy_, sy_ = lb_build_taps(h, nh)
    src = rgb.astype(np.int64)
    for y in range(nh):
        for x in range(nw):
            acc = np.zeros(3, np.int64)
            for t in range(cy_[y]):
                row = src[ty[y, t]]
                for k in range(cx_[x]):
                    ww = wy[y, t] * wx[x, k]
                    acc += row[tx[x, k]] * ww
            tot = sy_[y] * sx_[x]
            canvas[oy + y, ox + x] = ((acc + tot // 2) // tot).astype(np.uint8)
    return canvas


def main() -> int:
    tests = [ROOT / "runs" / n for n in ("field_live.jpg", "live2.jpg", "yolo_now.jpg")]
    tests += sorted((ROOT / "runs" / "lit" / "accept_qvga").glob("*.jpg"))[:2]
    tests = [p for p in tests if p.exists()]
    if not tests:
        raise SystemExit("没有可用的测试图")

    ok_all = True
    for p in tests:
        img = cv2.imdecode(np.fromfile(str(p), dtype=np.uint8), cv2.IMREAD_COLOR)
        img = cv2.resize(img, (320, 240), interpolation=cv2.INTER_AREA)
        rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
        mine = box_letterbox(rgb)
        ref = np.full((128, 128, 3), 114, np.uint8)
        ref[16:112, 0:128] = cv2.resize(rgb, (128, 96), interpolation=cv2.INTER_AREA)
        # 只看图像区域（0..127 列、16..111 行）
        a = mine[16:112].astype(np.int16)
        b = ref[16:112].astype(np.int16)
        d = np.abs(a - b)
        print(f"{p.name:34s} 最大差 {d.max():3d}  平均差 {d.mean():.3f}  "
              f"P99 {np.percentile(d, 99):.1f}  >3 的像素占比 {(d > 3).mean()*100:.2f}%")
        ok_all &= d.max() <= 6
    print("\n结论：" + ("✅ 固件算法与 cv2.INTER_AREA 一致（差 ≤6 只是取整）"
                      if ok_all else "❌ 差异过大，算法有问题"))
    return 0 if ok_all else 1


if __name__ == "__main__":
    raise SystemExit(main())
