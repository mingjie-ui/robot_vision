#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""make_pool_variant.py —— 从负样本池里筛出一个"变体子集"（给修正轮 B3 用）

为什么需要"筛"
--------------
B2（25% 硬负样本）把假阳性压干净了，但真实照片里的**低饱和蓝垫**（`yolo_now` 左半
B−R=+8、饱和 0.085；`blue_blob` B−R=+35）跟着掉到阈值以下。诊断结论：

  **一块"填满画面"的低饱和灰白色平面，在 128×128 输入下与"一块填满画面的低饱和蓝垫"
   在统计上不可分** —— 所以把"纯白/灰纸面大平面"当负样本，等于直接教模型
  "灰白平面 = 背景"，再想让它认出灰蓝垫就是自相矛盾。

本轮（B3）的筛法：
1. **丢掉 `paper` 族**（纯白/米白/浅灰纸面大平面，33 张渲染）—— 与灰蓝垫最不可分的正是它们；
2. **丢掉"低纹理"渲染**（拉普拉斯方差 < `--min-lap`）—— 这些是"整幅纯色墙/纯色面"，
   同一类别的不可分样本（对红假阳性没帮助，但会压掉灰蓝垫）；
3. 真实照片变体**全部保留**（90 张）—— 假阳性是被这 5 张真实背景压下去的，
   数据上它们才是关键，不能动；
4. 渲染图从剩下的族里按族**均匀**抽 `--render-count` 张。

用法
----
    python pc\\make_pool_variant.py --src runs\\zone2_neg_pool --raw runs\\zone2_neg_raw ^
        --out runs\\zone2_neg_pool_b3 --exclude-fam paper --min-lap 12 --render-count 110
"""

from __future__ import annotations

import argparse
import json
import random
import shutil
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


def imread(path: Path) -> np.ndarray:
    return cv2.imdecode(np.fromfile(str(path), dtype=np.uint8), cv2.IMREAD_COLOR)


def laplacian_var(img: np.ndarray) -> float:
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    return float(cv2.Laplacian(g, cv2.CV_64F).var())


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", default=str(ROOT / "runs" / "zone2_neg_pool"))
    ap.add_argument("--raw", default=str(ROOT / "runs" / "zone2_neg_raw"))
    ap.add_argument("--out", default=str(ROOT / "runs" / "zone2_neg_pool_b3"))
    ap.add_argument("--exclude-fam", nargs="*", default=["paper"])
    ap.add_argument("--min-lap", type=float, default=12.0)
    ap.add_argument("--render-count", type=int, default=110)
    ap.add_argument("--seed", type=int, default=33)
    args = ap.parse_args(argv)

    src, raw, out = Path(args.src), Path(args.raw), Path(args.out)
    fam_of = {}
    poses = raw / "poses.jsonl"
    if poses.exists():
        for line in poses.read_text(encoding="utf-8").splitlines():
            if not line.strip():
                continue
            r = json.loads(line)
            fam_of["neg_" + r["name"]] = r["family"]

    img_dir, lbl_dir = out / "images", out / "labels"
    img_dir.mkdir(parents=True, exist_ok=True)
    lbl_dir.mkdir(parents=True, exist_ok=True)
    for p in list(img_dir.glob("*.jpg")) + list(lbl_dir.glob("*.txt")):
        p.unlink()

    reals = sorted((src / "images").glob("real_*.jpg"))
    renders = sorted((src / "images").glob("neg_*.jpg"))

    # ---- 渲染侧：族过滤 + 纹理过滤 ----
    cand, dropped = [], {"family": 0, "lowtexture": 0}
    for p in renders:
        fam = fam_of.get(p.stem, "?")
        if fam in args.exclude_fam:
            dropped["family"] += 1
            continue
        lv = laplacian_var(imread(p))
        if lv < args.min_lap:
            dropped["lowtexture"] += 1
            continue
        cand.append((p, fam, lv))
    by_fam = {}
    for p, fam, lv in cand:
        by_fam.setdefault(fam, []).append((p, lv))
    rng = random.Random(args.seed)
    for fam in by_fam:
        by_fam[fam].sort(key=lambda t: -t[1])          # 先取纹理最丰富的
        rng.shuffle(by_fam[fam][: max(4, len(by_fam[fam]))])
    # 按族轮流取，保证各族均衡
    picked, fams = [], sorted(by_fam)
    idx = {f: 0 for f in fams}
    while len(picked) < args.render_count and any(idx[f] < len(by_fam[f]) for f in fams):
        for f in fams:
            if len(picked) >= args.render_count:
                break
            if idx[f] < len(by_fam[f]):
                picked.append(by_fam[f][idx[f]][0])
                idx[f] += 1

    # ---- 落盘：硬链接 + 空标签 ----
    n = 0
    for p in reals + picked:
        dst = img_dir / p.name
        try:
            import os
            os.link(p, dst)
        except OSError:
            shutil.copy2(p, dst)
        (lbl_dir / f"{p.stem}.txt").write_text("", encoding="utf-8")
        n += 1

    summary = dict(out=str(out), reals=len(reals), renders_picked=len(picked),
                   renders_total=len(renders), dropped=dropped,
                   exclude_fam=args.exclude_fam, min_lap=args.min_lap,
                   picked_by_fam={f: idx[f] for f in fams}, images=n,
                   note="真实照片变体全保留；渲染图去掉 --exclude-fam 指定的族和拉普拉斯方差"
                        "低于 --min-lap 的'整幅纯色'图；labels 全是空文件")
    (out / "pool_summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2),
                                          encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=2), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
