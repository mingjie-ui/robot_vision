#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""lit_real_aug.py —— ② 的第二步：把 20 张真实照片**光度扩样**成几百张（不改几何真值）

为什么需要扩样
--------------
`决策训练素材` 现在只有 20 张（20 个蓝框 / 9 个红框）。直接拿去训练，20 张里 3 张当验证，
剩下 17 张撑不起一个"抗光照"的模型 —— 而它又是**唯一**真实域的数据。
所以只做**光度/水平翻转**（不旋转、不缩放、不裁剪）：几何真值一点没动，标签不用改，
唯一变的是曝光/色温/饱和/噪声/压缩 —— 正好就是我们要它学会不变的那些量。

这条链路是**闭环**的：每张变体都用和 lit_post.py 同一套判据复检
（蓝：区域 mean B−R ≥ +10 且 ≥85% 像素 B−R > +8；红：mean R−B ≥ +25 且 ≥85% > +20），
过不了就退回更保守的参数重试，两次都不过就丢掉这张变体 —— 宁可少，也不往训练集里塞
"蓝不像蓝"的样本。

用法
----
    .venv\\Scripts\\python.exe tools\\lit_real_aug.py            # 默认每张 10 个变体
    .venv\\Scripts\\python.exe tools\\lit_real_aug.py --copies 14 --out dataset\\zone2_lit_real_aug
"""

from __future__ import annotations

import argparse
import json
import random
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
sys.path.insert(0, str(ROOT / "pc"))
sys.path.insert(0, str(ROOT / "tools"))
import blender_post as BP          # noqa: E402
import lit_post as LP              # noqa: E402  同一套 guard / 掩膜
from lit_blue_stats import BLUE_MASK, RED_MASK  # noqa: E402


def imread(path: Path) -> np.ndarray:
    img = cv2.imdecode(np.fromfile(str(path), dtype=np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        raise IOError(f"读不了图：{path}")
    return img


def region_mask(img: np.ndarray, cls: int, min_px: int) -> np.ndarray | None:
    """用**和伪标签完全相同**的掩膜重新取这块颜色的最大连通块（变体图重新算）。"""
    b = img[:, :, 0].astype(np.int16)
    r = img[:, :, 2].astype(np.int16)
    v = img.max(axis=2).astype(np.int16)
    if cls == 0:
        m = (b > r + BLUE_MASK["dbr"]) & (v > BLUE_MASK["vmin"]) & (b > BLUE_MASK["cmin"])
    else:
        m = (r > b + RED_MASK["drb"]) & (v > RED_MASK["vmin"]) & (r > RED_MASK["cmin"])
    n, lab, stats, _ = cv2.connectedComponentsWithStats((m.astype(np.uint8) * 255), connectivity=8)
    if n <= 1:
        return None
    areas = stats[1:, cv2.CC_STAT_AREA]
    k = int(np.argmax(areas)) + 1
    if int(stats[k, cv2.CC_STAT_AREA]) < min_px:
        return None
    return lab == k


def flip_label(line: str) -> str:
    f = line.split()
    if len(f) < 5:
        return line
    cx = 1.0 - float(f[1])
    return f"{f[0]} {cx:.6f} {float(f[2]):.6f} {float(f[3]):.6f} {float(f[4]):.6f}"


def transform(img: np.ndarray, rng: random.Random, strength: float, k: int) -> np.ndarray:
    """和 lit_post 同一套光度链，但**强度可调**（k 越大越保守）。"""
    dk = rng.triangular(-2000.0 * strength, 2000.0 * strength, 0.0) * (1.0 - 0.25 * k)
    p = dict(
        awb=rng.uniform(0.10, 0.45) * (1.0 - 0.2 * k),
        gains=BP.kelvin_gains(dk),
        sat=rng.uniform(0.60, 1.25),
        blue_desat=1.0,
        gain=rng.uniform(0.72, 1.38) * (1.0 - 0.03 * k),
        contrast=rng.uniform(0.80, 1.22),
        bright=rng.uniform(-18, 18) * (1.0 - 0.3 * k),
        gamma=rng.uniform(0.78, 1.32),
        hue=rng.uniform(-3, 3),
        p_glare=0.35, p_screen=0.18, p_motion=0.30, p_blur=0.25,
    )
    return BP._apply_pipeline(img.astype(np.float32), None, rng, p, polys=None)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="真实照片光度扩样")
    ap.add_argument("--src", default=str(ROOT / "视觉模型V2.0（增强蓝色识别）" / "dataset" / "zone2_lit_real"))
    ap.add_argument("--out", default=str(ROOT / "视觉模型V2.0（增强蓝色识别）" / "dataset" / "zone2_lit_real_aug"))
    ap.add_argument("--copies", type=int, default=10)
    ap.add_argument("--min-px", type=int, default=600)
    ap.add_argument("--seed", type=int, default=23)
    args = ap.parse_args(argv)

    src, out = Path(args.src), Path(args.out)
    if not (src / "images" / "train").is_dir():
        raise SystemExit(f"先跑 tools\\lit_pseudo_labels.py（缺少 {src}）")
    for part in ("train", "val"):
        (out / "images" / part).mkdir(parents=True, exist_ok=True)
        (out / "labels" / part).mkdir(parents=True, exist_ok=True)
        # ★ 先清空（幂等）：不清的话上一轮留下的 val 副本会跟着进合并集，
        #   把已经放进训练集的真实照片又变成"验证集"。
        for f in list((out / "images" / part).glob("*.jpg")) + \
                list((out / "labels" / part).glob("*.txt")):
            f.unlink()

    rng = random.Random(args.seed)
    n_ok = n_skip = n_kept = 0
    bstats = {"blue_br": [], "red_rb": [], "blue_h": [], "red_h": [], "blue_s": [], "red_s": []}

    # ---- val：只放**原图**（不加变体），验证才有意义 ----
    for img_p in sorted((src / "images" / "val").glob("*.jpg")):
        lab_p = src / "labels" / "val" / f"{img_p.stem}.txt"
        if not lab_p.exists():
            continue
        img = imread(img_p)
        ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 92])
        buf.tofile(str(out / "images" / "val" / f"{img_p.stem}.jpg"))
        (out / "labels" / "val" / f"{img_p.stem}.txt").write_text(
            lab_p.read_text(encoding="utf-8"), encoding="utf-8")
        n_kept += 1

    for img_p in sorted((src / "images" / "train").glob("*.jpg")):
        lab_p = src / "labels" / "train" / f"{img_p.stem}.txt"
        if not lab_p.exists():
            continue
        base = imread(img_p)
        lines = [ln for ln in lab_p.read_text(encoding="utf-8").splitlines() if ln.strip()]
        classes = [int(ln.split()[0]) for ln in lines]

        # 原图也进训练集（真实数据一张都不能丢）
        ok, buf = cv2.imencode(".jpg", base, [int(cv2.IMWRITE_JPEG_QUALITY), 92])
        buf.tofile(str(out / "images" / "train" / f"{img_p.stem}.jpg"))
        (out / "labels" / "train" / f"{img_p.stem}.txt").write_text(
            lab_p.read_text(encoding="utf-8"), encoding="utf-8")
        n_kept += 1

        for c in range(args.copies):
            made = None
            for attempt in range(3):
                v = transform(base, rng, strength=1.0 - 0.25 * attempt, k=attempt)
                flip = rng.random() < 0.5
                if flip:
                    v = cv2.flip(v, 1)
                # ---- 闭环复检 ----
                good = True
                why = ""
                for cls in set(classes):
                    m = region_mask(v, cls, args.min_px)
                    if m is None:
                        good, why = False, f"cls{cls} 找不到连通块"
                        break
                    st = LP.region_stats(v, {cls: m})
                    ok2, why2 = LP.guard_lit(st)
                    if not ok2:
                        good, why = False, why2
                        break
                if good:
                    made = (v, flip)
                    break
            if made is None:
                n_skip += 1
                continue
            v, flip = made
            name = f"{img_p.stem}_a{c}"
            q = rng.randint(55, 92)
            ok, buf = cv2.imencode(".jpg", v, [int(cv2.IMWRITE_JPEG_QUALITY), q])
            buf.tofile(str(out / "images" / "train" / f"{name}.jpg"))
            (out / "labels" / "train" / f"{name}.txt").write_text(
                "\n".join(flip_label(ln) if flip else ln for ln in lines) + "\n",
                encoding="utf-8")
            n_kept += 1
            n_ok += 1
            for cls in set(classes):
                m = region_mask(v, cls, args.min_px)
                st = LP.region_stats(v, {cls: m})[cls]
                if cls == 0:
                    bstats["blue_br"].append(st["br"]); bstats["blue_h"].append(st["H"])
                    bstats["blue_s"].append(st["S"])
                else:
                    bstats["red_rb"].append(st["rb"]); bstats["red_h"].append(st["H"])
                    bstats["red_s"].append(st["S"])

    (out / "data.yaml").write_text(
        f"path: {out.resolve().as_posix()}\ntrain: images/train\nval: images/val\n"
        "names:\n  0: blue_zone\n  1: red_zone\n", encoding="utf-8")

    def rng_of(v):
        return None if not v else [round(float(min(v)), 3), round(float(max(v)), 3),
                                   round(float(np.mean(v)), 3)]

    summ = dict(src=str(src), copies=args.copies, images_total=n_kept,
                variants_ok=n_ok, variants_skipped_by_guard=n_skip,
                blue_B_minus_R=rng_of(bstats["blue_br"]),
                red_R_minus_B=rng_of(bstats["red_rb"]),
                blue_hue_deg=rng_of(bstats["blue_h"]), red_hue_deg=rng_of(bstats["red_h"]),
                blue_sat=rng_of(bstats["blue_s"]), red_sat=rng_of(bstats["red_s"]),
                note="原图 + 光度变体（含 50% 水平翻转）。变体逐张过 lit_post.guard_lit；"
                     "val 只放原图，避免同一张照片的变体同时进 train/val（泄漏）。")
    (out / "aug_summary.json").write_text(json.dumps(summ, ensure_ascii=False, indent=2),
                                          encoding="utf-8")
    print("[real_aug] " + json.dumps(summ, ensure_ascii=False), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
