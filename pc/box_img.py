#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""box_img.py —— 把板端 YOLO 的检测框画到图片上

用法（两种）：
    # 1) 已经有框坐标
    python box_img.py --image in.jpg --out out.jpg --box "0 0.84 120 20 300 200" ...
    # 2) 框坐标来自 `[u] det` 日志文本
    python box_img.py --image in.jpg --out out.jpg --det det.txt

标注格式（--box）："cls conf x0 y0 x1 y1"，cls: 0=blue 1=red，坐标是 320x240 像素
"""

from __future__ import annotations

import argparse
import re
import sys

import cv2
import numpy as np

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass

NAMES = {0: "blue", 1: "red"}
COLORS = {0: (255, 160, 0), 1: (0, 0, 255)}   # BGR：蓝=橙框(醒目) 红=红框


def draw(img, boxes):
    h, w = img.shape[:2]
    out = img.copy()
    for cls, conf, x0, y0, x1, y1 in boxes:
        p1 = (max(0, int(x0)), max(0, int(y0)))
        p2 = (min(w - 1, int(x1)), min(h - 1, int(y1)))
        col = COLORS.get(cls, (0, 255, 0))
        cv2.rectangle(out, p1, p2, col, 2)
        label = f"{NAMES.get(cls, cls)} {conf:.2f}"
        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
        ty = p1[1] - 4 if p1[1] - th - 6 > 0 else p1[1] + th + 6
        cv2.rectangle(out, (p1[0], ty - th - 4), (p1[0] + tw + 4, ty + 2), col, -1)
        cv2.putText(out, label, (p1[0] + 2, ty - 2),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
    return out


def parse_det_text(path):
    """从 [u] det 日志里抓 (cls, conf, x0,y0,x1,y1)。容忍多种写法。"""
    boxes = []
    txt = open(path, "r", encoding="utf-8", errors="replace").read()
    for line in txt.splitlines():
        if "det" not in line:
            continue
        name = re.search(r"\b(blue|red)\b", line)
        conf = re.search(r"(?:conf=)?(0\.\d+|1\.000)", line)
        nums = re.findall(r"-?\d+\.?\d*", line)
        if not name or not conf:
            continue
        cls = 0 if name.group(1) == "blue" else 1
        c = float(conf.group(1))
        # 找 4 个连续数字当坐标（优先括号内的）
        m = re.search(r"\(([-\d.\s,]+)\)\s*-?\s*\(([-\d.\s,]+)\)", line)
        if m:
            a = [float(v) for v in re.split(r"[,\s]+", m.group(1).strip()) if v]
            b = [float(v) for v in re.split(r"[,\s]+", m.group(2).strip()) if v]
            if len(a) >= 2 and len(b) >= 2:
                boxes.append((cls, c, a[0], a[1], b[0], b[1]))
                continue
        m2 = re.search(r"box=\[?\s*([-\d.]+)[,\s]+([-\d.]+)[,\s]+([-\d.]+)[,\s]+([-\d.]+)", line)
        if m2:
            boxes.append((cls, c, *(float(v) for v in m2.groups())))
    return boxes


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--image", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--box", action="append", default=[], help='"cls conf x0 y0 x1 y1"')
    ap.add_argument("--det", default="", help="[u] det 日志文本文件")
    ap.add_argument("--conf-min", type=float, default=0.0)
    args = ap.parse_args(argv)

    img = cv2.imdecode(np.fromfile(args.image, dtype=np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        raise SystemExit(f"读不到图片: {args.image}")

    boxes = []
    for spec in args.box:
        p = spec.split()
        if len(p) != 6:
            raise SystemExit(f'--box 格式错: {spec!r}，应为 "cls conf x0 y0 x1 y1"')
        boxes.append((int(p[0]), float(p[1]), float(p[2]), float(p[3]), float(p[4]), float(p[5])))
    if args.det:
        boxes += parse_det_text(args.det)

    boxes = [b for b in boxes if b[1] >= args.conf_min]
    out = draw(img, boxes) if boxes else img
    cv2.imencode(".jpg", out, [cv2.IMWRITE_JPEG_QUALITY, 92])[1].tofile(args.out)
    print(f"画了 {len(boxes)} 个框 -> {args.out}")
    for b in boxes:
        print(f"  cls={NAMES.get(b[0], b[0])} conf={b[1]:.3f} box=({b[2]:.0f},{b[3]:.0f})-({b[4]:.0f},{b[5]:.0f})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
