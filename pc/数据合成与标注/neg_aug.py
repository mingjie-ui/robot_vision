#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""neg_aug.py —— 把「无场地」渲染图 + 真实干扰照片做成 320×240 的 YOLO **空标签**负样本

两个来源
--------
1. **Blender「无场地」渲染**（`tools\\blender_neg.py`，640×480 PNG，6 类干扰场景）
   → 每张降采样到 320×240（板端 OV3660 就是 QVGA）再走一次光度增强。
2. **真实照片**（`runs\\camera_proof.jpg` / `infer_test.jpg` / `pads_now.jpg` / `blue_check.jpg`
   / `mirror_fixed.jpg` —— 逐张确认过**没有红/蓝色垫**）
   → 每张做 `--per-real` 个变体：随机缩放裁切 + 可选水平翻转 + 光度增强。

为什么复用 `pc\\blender_post.py` 的光度链
----------------------------------------
负样本和正样本必须来自**同一套光度/噪声/压缩分布**，否则模型会学"清晰的是背景、
糊的是目标"这种捷径。这里直接 import `blender_post._apply_pipeline(...)`（同一个函数、
同一组参数区间），只是把预设固定成 `mixed`（中间档）：负样本本身没有颜色语义，
A/B 两套的差别只在**正样本的色垫饱和度**上，所以两份数据集共用同一批负样本。

颜色家族闭环守护（第二道保险，第一道在渲染器里）
------------------------------------------------
每张成图都**实测**两类"色垫样区域"的像素占比（按色相+饱和+亮度判据，和
`blender_post.py`/上一轮报告同一个家族定义）：

    blue 家族：色相 ∈ [185°, 245°]，饱和 > 0.15，亮度 > 40
    red  家族：色相 ∈ [338°, 18°]（跨 0°），饱和 > 0.30，亮度 > 55

超过 `--max-padlike`（默认 1%）就**拒绝**这张负样本（先试 3 次降饱和重做，仍不合格就丢）。
渲染器里已经把家族内颜色的饱和度压到 ≤0.10，所以正常情况下拒绝率应该很低；
真实照片则用它来**度量**"这张真实照片里到底有没有像色垫的东西" —— 结果写进 aug_stats.json。

顺带记录"硬负样本到底有多硬"：暖色统计（R−B、R−G 的 p50/p95/max），
用来证明"我们喂的是'暖但不红'的区域"，而不是"把红垫当背景"。

用法
----
    python pc\\neg_aug.py --raw runs\\zone2_neg_raw ^
        --reals runs\\camera_proof.jpg runs\\infer_test.jpg runs\\pads_now.jpg ^
                runs\\blue_check.jpg runs\\mirror_fixed.jpg ^
        --out runs\\zone2_neg_pool --per-real 18 --seed 11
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
import blender_post as BP  # noqa: E402

# 家族判据（和 blender_post.py / 上一轮报告一致）
RED_HUE = (338.0, 18.0)
BLUE_HUE = (185.0, 245.0)
BLUE_MIN_SAT, BLUE_MIN_V = 0.15, 40.0
RED_MIN_SAT, RED_MIN_V = 0.30, 55.0


def imread(path: Path) -> np.ndarray:
    img = cv2.imdecode(np.fromfile(str(path), dtype=np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        raise IOError(f"读不了图：{path}")
    return img


def imwrite_jpg(path: Path, img: np.ndarray, quality: int) -> None:
    ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    if not ok:
        raise IOError(f"JPEG 编码失败：{path}")
    buf.tofile(str(path))                       # 硬约束：不用 cv2.imwrite


def padlike_masks(bgr: np.ndarray):
    """返回 (red_frac, blue_frac)：按色相+饱和+亮度判据算"色垫样"像素占比。"""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    h = hsv[..., 0].astype(np.float32) * 2.0            # OpenCV H:0~179 → 度
    s = hsv[..., 1].astype(np.float32) / 255.0
    v = hsv[..., 2].astype(np.float32)
    red_h = (h >= RED_HUE[0]) | (h <= RED_HUE[1])
    red = red_h & (s > RED_MIN_SAT) & (v > RED_MIN_V)
    blue = (h >= BLUE_HUE[0]) & (h <= BLUE_HUE[1]) & (s > BLUE_MIN_SAT) & (v > BLUE_MIN_V)
    n = float(bgr.shape[0] * bgr.shape[1])
    return float(red.sum()) / n, float(blue.sum()) / n


def warm_stats(bgr: np.ndarray):
    """"硬"度统计：R−B / R−G 的分位数（越大越接近红垫的暖色空间）。"""
    b, g, r = (bgr[..., i].astype(np.float32) for i in range(3))
    rb, rg = (r - b).ravel(), (r - g).ravel()
    return dict(rb_p50=float(np.percentile(rb, 50)), rb_p95=float(np.percentile(rb, 95)),
                rb_max=float(rb.max()),
                rg_p50=float(np.percentile(rg, 50)), rg_p95=float(np.percentile(rg, 95)),
                rg_max=float(rg.max()),
                # 真红垫实测 R−B=+83、R−G=+70（runs\\yolo_now.jpg 的右半）
                frac_rb55_rg48=float(((r - b > 55) & (r - g > 48)).mean()))


def photometric(img320: np.ndarray, rng: random.Random, aggressive: float, strength: float = 1.0):
    """按 blender_post 的 mixed 预设取一组随机光度参数，跑完整条链。

    `strength` 把每个参数区间向"恒等"收缩（0=几乎不动，1=完整区间）：
    真实照片必须用中低强度 —— 强度拉满时实测会把那张房间照片染成青绿色
    （`real_blue_check_14.jpg` 蓝家族像素占到 **38.7%**），等于在教模型
    "大面积偏蓝的东西是背景"，这会直接侵蚀蓝区召回（真实蓝垫 B−R 只有 +8）。
    """
    s = max(0.0, min(1.0, float(strength)))
    k = 1500.0 * s
    p = dict(awb=rng.uniform(0.55 + 0.30 * (1 - s), 0.90),
             dk=rng.triangular(-k, k, 0.0),
             sat=rng.uniform(1.0 - 0.70 * s, 1.0 + 0.10 * s),
             blue_desat=1.0,
             gain=rng.uniform(1.0 - 0.40 * s, 1.0 + 0.22 * s),
             contrast=rng.uniform(1.0 - 0.28 * s, 1.0 + 0.35 * s),
             bright=rng.uniform(-26 * s, 26 * s),
             gamma=rng.uniform(1.0 - 0.35 * s, 1.0 + 0.75 * s),
             hue=rng.uniform(-18 * s, 18 * s),
             p_glare=0.55 * aggressive * s, p_screen=0.35 * aggressive * s,
             p_motion=0.45 * aggressive * s, p_blur=0.30 * aggressive * s)
    p["gains"] = BP.kelvin_gains(p["dk"])
    return BP._apply_pipeline(img320, [], rng, p, polys=None)


def variant_from(img_bgr: np.ndarray, rng: random.Random, out_size=(320, 240),
                 zoom=0.0, flip_prob=0.0) -> np.ndarray:
    """随机缩放裁切（可选水平翻转）→ 320×240 → 光度增强。"""
    h, w = img_bgr.shape[:2]
    if zoom > 0:
        z = rng.uniform(1.0, 1.0 + zoom)
        cw, ch = int(w / z), int(h / z)
        x0 = rng.randint(0, max(0, w - cw))
        y0 = rng.randint(0, max(0, h - ch))
        img_bgr = img_bgr[y0:y0 + ch, x0:x0 + cw]
    if flip_prob > 0 and rng.random() < flip_prob:
        img_bgr = cv2.flip(img_bgr, 1)
    small = cv2.resize(img_bgr, out_size, interpolation=cv2.INTER_AREA).astype(np.float32)
    return small


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--raw", default=str(ROOT / "runs" / "zone2_neg_raw"))
    ap.add_argument("--reals", nargs="*", default=[])
    ap.add_argument("--out", default=str(ROOT / "runs" / "zone2_neg_pool"))
    ap.add_argument("--per-real", type=int, default=18)
    ap.add_argument("--max-padlike", type=float, default=0.01)
    ap.add_argument("--quality", type=int, default=80)
    ap.add_argument("--seed", type=int, default=11)
    args = ap.parse_args(argv)

    raw = Path(args.raw)
    out = Path(args.out)
    img_dir, lbl_dir = out / "images", out / "labels"
    img_dir.mkdir(parents=True, exist_ok=True)
    lbl_dir.mkdir(parents=True, exist_ok=True)
    for p in img_dir.glob("*.jpg"):                 # 重跑时先清干净，避免新旧混在一起
        p.unlink()
    for p in lbl_dir.glob("*.txt"):
        p.unlink()

    rng = random.Random(args.seed)
    stats = {k: [] for k in ("red_frac", "blue_frac", "rb_p95", "rg_p95",
                             "rb_max", "rg_max", "frac_rb55_rg48")}
    n_reject = 0
    n_write = 0
    per_src = {"render": 0, "real": 0}
    real_detail = []

    # ---------------- 1) Blender 无场地渲染 ----------------
    stem_list = sorted(p.stem for p in (raw / "rgb").glob("*.png")) if (raw / "rgb").is_dir() else []
    print(f"[negaug] 渲染图 {len(stem_list)} 张（{raw / 'rgb'}）", flush=True)
    for stem in stem_list:
        img640 = imread(raw / "rgb" / f"{stem}.png")
        keep = False
        for attempt in range(3):
            v = variant_from(img640, rng, zoom=0.35, flip_prob=0.5)
            out_img = photometric(v, rng, aggressive=1.0 - 0.25 * attempt)
            rf, bf = padlike_masks(out_img)
            if rf <= args.max_padlike and bf <= args.max_padlike:
                keep = True
                break
        if not keep:
            n_reject += 1
            continue
        name = f"neg_{stem}" if stem.startswith("neg_") else f"neg_{stem}"
        imwrite_jpg(img_dir / f"{name}.jpg", out_img, rng.randint(int(args.quality) - 25, 95))
        (lbl_dir / f"{name}.txt").write_text("", encoding="utf-8")   # 空标签
        ws = warm_stats(out_img)
        stats["red_frac"].append(rf)
        stats["blue_frac"].append(bf)
        for k in ("rb_p95", "rg_p95", "rb_max", "rg_max", "frac_rb55_rg48"):
            stats[k].append(ws[k])
        per_src["render"] += 1
        n_write += 1
        if per_src["render"] % 50 == 0:
            print(f"[negaug] 渲染侧 {per_src['render']} 张（拒绝 {n_reject}）", flush=True)

    # ---------------- 2) 真实干扰照片 ----------------
    for spec in args.reals:
        p = Path(spec)
        if not p.is_absolute():
            p = (ROOT / spec) if (ROOT / spec).exists() else p
        if not p.exists():
            raise SystemExit(f"真实照片不存在：{p}")
        bgr = imread(p)
        stem = p.stem
        rf0, bf0 = padlike_masks(bgr)
        kept_here = 0
        for i in range(args.per_real):
            # 变体 0 几乎保留原图（只轻微动一下），其余 17 个用"中等强度"：
            # 够多样，又不会把真实背景染成青色/过曝（见 photometric() 的说明）
            strength = 0.15 if i == 0 else 0.55
            for attempt in range(3):
                if i == 0:
                    v = cv2.resize(bgr, (320, 240), interpolation=cv2.INTER_AREA).astype(np.float32)
                else:
                    v = variant_from(bgr, rng, zoom=0.45 if i > 2 else 0.0, flip_prob=0.5)
                out_img = photometric(v, rng, aggressive=1.0,
                                      strength=strength if attempt == 0 else strength * 0.6)
                rf, bf = padlike_masks(out_img)
                if rf <= args.max_padlike and bf <= args.max_padlike:
                    break
            else:
                # 三次都不合格：整体去饱和再入库（负样本仍然有效，但不再"像色垫"）
                out_img = BP.apply_linear(out_img.astype(np.float32),
                                          np.ones(3, np.float32), 0.45, 1.0)
                out_img = np.clip(out_img, 0, 255).astype(np.uint8)
                rf, bf = padlike_masks(out_img)
            name = f"real_{stem}_{i:02d}"
            imwrite_jpg(img_dir / f"{name}.jpg", out_img, rng.randint(int(args.quality) - 25, 95))
            (lbl_dir / f"{name}.txt").write_text("", encoding="utf-8")
            ws = warm_stats(out_img)
            stats["red_frac"].append(rf)
            stats["blue_frac"].append(bf)
            for k in ("rb_p95", "rg_p95", "rb_max", "rg_max", "frac_rb55_rg48"):
                stats[k].append(ws[k])
            kept_here += 1
            n_write += 1
        per_src["real"] += kept_here
        real_detail.append(dict(image=p.name, variants=kept_here,
                                padlike_red_frac=round(rf0, 4),
                                padlike_blue_frac=round(bf0, 4)))
        print(f"[negaug] {p.name}: {kept_here} 个变体（原图 red 样 {rf0:.3%} / blue 样 {bf0:.3%}）",
              flush=True)

    def rng_of(k):
        v = stats[k]
        return None if not v else [round(min(v), 4), round(max(v), 4), round(float(np.mean(v)), 4)]

    summary = {
        "images_total": n_write,
        "from_renders": per_src["render"],
        "from_real_photos": per_src["real"],
        "real_photo_variants": args.per_real,
        "renders_rejected_by_guard": n_reject,
        "guard": {
            "blue_family": f"hue {BLUE_HUE[0]}~{BLUE_HUE[1]} deg, sat>{BLUE_MIN_SAT}, v>{BLUE_MIN_V}",
            "red_family": f"hue {RED_HUE[0]}~360 or 0~{RED_HUE[1]} deg, sat>{RED_MIN_SAT}, v>{RED_MIN_V}",
            "reject_if_frac_gt": args.max_padlike,
        },
        "measured_padlike_red_frac": rng_of("red_frac"),
        "measured_padlike_blue_frac": rng_of("blue_frac"),
        "warm_R_minus_B_p95": rng_of("rb_p95"),
        "warm_R_minus_G_p95": rng_of("rg_p95"),
        "warm_R_minus_B_max": rng_of("rb_max"),
        "warm_R_minus_G_max": rng_of("rg_max"),
        "frac_pixels_RmB_gt55_and_RmG_gt48": rng_of("frac_rb55_rg48"),
        "real_photos": real_detail,
        "note": "空标签（labels/*.txt 全是 0 字节）。真实红垫参考值 R−B=+83、R−G=+70；"
                "这里记录的是负样本里「最暖」的那些像素的分位数（rb/rg 越大越接近红垫的暖色空间）。",
    }
    (out / "aug_stats.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2),
                                        encoding="utf-8")
    print("[negaug] " + json.dumps({k: summary[k] for k in
                                    ("images_total", "from_renders", "from_real_photos",
                                     "renders_rejected_by_guard")}, ensure_ascii=False))
    print(f"[negaug] {n_write} 张 → {img_dir}（+ 空标签 {len(list(lbl_dir.glob('*.txt')))} 个）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
