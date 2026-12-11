#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""probe_float_vs_int8.py —— 判断"蓝类掉分"是**训练数据**造成的还是 **int8 量化**造成的

做法：同一张图分别用
    (a) 浮点 .pt（ultralytics 自己的 128 letterbox + 浮点推理）
    (b) 全整数 int8 tflite（固件等价链路）
取每类最大分数，两列并排看。若 (a) 高、(b) 低 → 是量化把弱信号压掉了；
若两列都低 → 是训练数据把这条线索学没了（需要改数据）。

用法：
    python pc\\probe_float_vs_int8.py --pairs oldB=runs\\zone2_blB\\weights\\best.pt B2=runs\\zone2_blB2\\weights\\best.pt
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass

ROOT = next((p for p in [Path(__file__).resolve()] + list(Path(__file__).resolve().parents)
        if (p / "esp32").is_dir()), Path(__file__).resolve().parents[2])   # 项目根（向上找含 esp32 的那一层）
sys.path.insert(0, str(ROOT / "pc"))

NAMES = ["camera_proof", "infer_test", "live_now", "live2", "pads_now", "blue_check",
         "mirror_fixed", "yolo_now", "blue_boxed", "blue_blob", "pads_latest"]


def max_scores_float(pt: Path, imgs, imgsz=128):
    from ultralytics import YOLO
    m = YOLO(str(pt))
    out = {}
    for n in imgs:
        r = m.predict(str(ROOT / "runs" / f"{n}.jpg"), imgsz=imgsz, conf=0.001,
                      verbose=False, device="0")[0]
        b = r.boxes
        bb = {}
        if b is not None and len(b):
            for c, f in zip(b.cls.cpu().numpy().astype(int), b.conf.cpu().numpy()):
                k = "blue" if int(c) == 0 else "red"
                bb[k] = max(bb.get(k, 0.0), float(f))
        out[n] = bb
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--pairs", nargs="+", required=True, metavar="NAME=PATH.pt")
    ap.add_argument("--imgsz", type=int, default=128)
    args = ap.parse_args(argv)
    rows = {}
    for spec in args.pairs:
        name, _, p = spec.partition("=")
        rows[name] = max_scores_float(Path(p), NAMES, args.imgsz)
    head = f"{'image':14s} " + " ".join(f"{n:>7s} blue {n:>7s} red" for n in rows)
    print(head)
    for n in NAMES:
        cells = []
        for name in rows:
            bb = rows[name][n]
            cells.append(f"{bb.get('blue', 0.0):12.3f} {bb.get('red', 0.0):8.3f}")
        print(f"{n:14s} " + " ".join(cells))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
