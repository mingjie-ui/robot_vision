#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""lit_montage.py —— 把若干张图拼成一张带文件名的网格图（肉眼看图/BT对比都用它）

用法：
    python tools\\lit_montage.py --out runs\\lit\\m.jpg --cols 4 runs\\field_live.jpg runs\\camera_proof.jpg ...
    python tools\\lit_montage.py --out runs\\lit\\m.jpg --cols 3 --tile 320x240 --dir runs\\shots
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import cv2
import numpy as np

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass


def imread(path: Path) -> np.ndarray | None:
    img = cv2.imdecode(np.fromfile(str(path), dtype=np.uint8), cv2.IMREAD_COLOR)
    return img


def label(img: np.ndarray, text: str) -> np.ndarray:
    vis = img.copy()
    cv2.rectangle(vis, (0, 0), (vis.shape[1], 18), (0, 0, 0), -1)
    cv2.putText(vis, text, (3, 13), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1,
                cv2.LINE_AA)
    return vis


def montage(tiles, cols: int, pad: int = 4) -> np.ndarray:
    if not tiles:
        return np.zeros((32, 32, 3), np.uint8)
    th, tw = tiles[0].shape[:2]
    rows = (len(tiles) + cols - 1) // cols
    out = np.full((rows * (th + pad) + pad, cols * (tw + pad) + pad, 3), 30, np.uint8)
    for i, t in enumerate(tiles):
        r, c = divmod(i, cols)
        out[pad + r * (th + pad):pad + r * (th + pad) + th,
            pad + c * (tw + pad):pad + c * (tw + pad) + tw] = t
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="runs/lit/montage.jpg")
    ap.add_argument("--cols", type=int, default=3)
    ap.add_argument("--tile", default="320x240", help="每格缩放到的尺寸（原图比例不同也强拉）")
    ap.add_argument("--dir", default="", help="也可以给一个目录")
    ap.add_argument("--glob", default="*.jpg")
    ap.add_argument("--no-label", action="store_true")
    ap.add_argument("images", nargs="*")
    args = ap.parse_args(argv)

    tw, th = (int(x) for x in args.tile.lower().split("x"))
    paths: list[Path] = []
    if args.dir:
        paths += sorted(Path(args.dir).glob(args.glob))
    paths += [Path(p) for p in args.images]
    tiles = []
    for p in paths:
        img = imread(p)
        if img is None:
            print(f"[montage] 跳过（读不了）{p}")
            continue
        if (img.shape[1], img.shape[0]) != (tw, th):
            img = cv2.resize(img, (tw, th), interpolation=cv2.INTER_AREA)
        tiles.append(img if args.no_label else label(img, p.name))
    m = montage(tiles, args.cols)
    outp = Path(args.out)
    outp.parent.mkdir(parents=True, exist_ok=True)
    ok, buf = cv2.imencode(".jpg", m, [int(cv2.IMWRITE_JPEG_QUALITY), 90])
    buf.tofile(str(outp))
    print(f"[montage] {len(tiles)} 张 → {outp}  {m.shape[1]}x{m.shape[0]}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
