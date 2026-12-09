#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""board_table.py —— 把多份 `tools\\board_accept.py --json` 的结果拼成板端对照表（markdown）

用法
----
    python pc\\board_table.py --json "旧B=...\\board_accept_oldB.json" "新A=..." "新B=..." ^
        --out runs\\board_table.md

输出两张表：
1. 置信度（每类取最高分；"—" = 该类没有框）
2. 框坐标 `[x0,y0,x1,y1]`（320×240 像素）—— 用来判断"假阳性压掉后真目标的框有没有退化"
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass


def load(spec: str):
    name, _, path = spec.partition("=")
    rows = json.loads(Path(path).read_text(encoding="utf-8"))
    return name, path, {r["image"]: r for r in rows}


def fmt_conf(rec):
    best = rec.get("best") or {}
    out = {}
    for k in ("blue", "red"):
        out[k] = f"**{best[k]:.3f}**" if k in best else "—"
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--json", nargs="+", required=True, metavar="NAME=PATH")
    ap.add_argument("--out", default="runs/board_table.md")
    args = ap.parse_args(argv)

    models = [load(s) for s in args.json]
    imgs = list(models[0][2].keys())
    for _n, _p, m in models[1:]:
        for i in m:
            if i not in imgs:
                imgs.append(i)

    lines = ["## 板端逐图验收（固件 `u` 上传路径 · int8 全整数 · 板端自己解码+推理）", ""]
    head = "| 图 | " + " | ".join(f"{n} blue | {n} red" for n, _, _ in models) + " |"
    lines += [head, "|" + "---|" * (1 + 2 * len(models))]
    for im in imgs:
        cells = [im]
        for _n, _p, m in models:
            rec = m.get(im)
            if not rec:
                cells += ["?", "?"]
                continue
            c = fmt_conf(rec)
            cells += [c["blue"], c["red"]]
        lines.append("| " + " | ".join(cells) + " |")

    lines += ["", "## 框坐标（320×240，每类只列最高分那个框）", ""]
    head = "| 图 | " + " | ".join(f"{n} blue box | {n} red box" for n, _, _ in models) + " |"
    lines += [head, "|" + "---|" * (1 + 2 * len(models))]
    for im in imgs:
        cells = [im]
        for _n, _p, m in models:
            rec = m.get(im) or {}
            bb = rec.get("best_box") or {}
            for k in ("blue", "red"):
                cells.append("[" + ", ".join(f"{v:.1f}" for v in bb[k]) + "]" if k in bb else "—")
        lines.append("| " + " | ".join(cells) + " |")

    txt = "\n".join(lines)
    Path(args.out).write_text(txt + "\n", encoding="utf-8")
    print(txt)
    print(f"\n[out] {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
