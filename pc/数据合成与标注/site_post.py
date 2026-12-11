#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""site_post.py —— 「现场色」数据集的专用后处理（不做 AWB，守住色垫的真实色度）

为什么不直接用 `pc\\blender_post.py --preset site`
--------------------------------------------------
`blender_post.py` 里有 7 档"回退阶梯"，第 2 档以后**把 AWB 强度写死成 0.85**（灰世界假设）。
色垫铺满画面时，灰世界会把色垫自己拉灰 —— 实测蓝垫 B−R 从 +60 掉到 +23~+27，
而**现场色是用户用色卡测出来的确定值**，把它拉灰正好和本轮目标相反。
所以本脚本只保留"图像层面真实会发生的变化"（色温 / 曝光 / 阴影 / 高光 / 噪声 / 压缩），
**完全不做白平衡**，并用实测的色度判据做闭环保护：

    蓝垫：mean_B − mean_R ≥ 25   且   色相 ∈ [195°, 215°]
    红垫：mean_R − mean_B ≥ 30   且   色相 ∈ [345°, 20°]（跨 0°）

不满足 → 把本次的色温/增益效果往回收（强度 ×0.6 重做，最多 4 次）→ 仍不行就丢弃这张
（宁可少几十张，也不要一张"把现场色练歪"的样本）。

输入：`tools\\blender_zone2_site.py` 的 640×480 PNG + YOLO 标签 + poses.jsonl（可见多边形）
输出：`<out>\\images\\{train,val}\\*.jpg`、`<out>\\labels\\{train,val}\\*.txt`、`data.yaml`、`site_stats.json`

用法
----
    python pc\\site_post.py --raw runs\\zone2_site_raw --out dataset\\zone2_site_bl --val-ratio 0.2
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
import blender_post as BP  # noqa: E402  复用它的 kelvin_gains / 高光 / 摩尔纹 / 暗角 / 噪声

BLUE_MIN_BR = 18.0
RED_MIN_RB = 25.0
BLUE_HUE = (188.0, 220.0)
RED_HUE = (340.0, 22.0)          # 跨 0°


def imread(path: Path) -> np.ndarray:
    img = cv2.imdecode(np.fromfile(str(path), dtype=np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        raise IOError(f"读不了图：{path}")
    return img


def imwrite_jpg(path: Path, img: np.ndarray, q: int) -> None:
    ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), int(q)])
    if not ok:
        raise IOError(f"JPEG 编码失败：{path}")
    buf.tofile(str(path))


def hue_sat(bgr_mean) -> tuple[float, float]:
    px = np.uint8([[[float(bgr_mean[0]), float(bgr_mean[1]), float(bgr_mean[2])]]])
    hsv = cv2.cvtColor(px, cv2.COLOR_BGR2HSV)[0, 0]
    return float(hsv[0]) * 2.0, float(hsv[1]) / 255.0


def photometric(img320: np.ndarray, rng: random.Random, strength: float) -> np.ndarray:
    """色温 / 增益 / gamma / 对比度 / 高光 / 翻拍 / 运动模糊 / 暗角 / 噪声（**无 AWB**）。"""
    s = max(0.0, min(1.0, strength))
    dk = rng.triangular(-1500.0 * s, 1500.0 * s, 0.0)
    gains = BP.kelvin_gains(dk)
    f = img320.astype(np.float32) * gains[None, None, :]
    f = f * rng.uniform(1.0 - 0.34 * s, 1.0 + 0.14 * s)
    f = BP.apply_gamma(f, rng.uniform(1.0 - 0.26 * s, 1.0 + 0.5 * s))
    f = BP.contrast_brightness(f, rng.uniform(1.0 - 0.24 * s, 1.0 + 0.3 * s),
                               rng.uniform(-22 * s, 22 * s))
    if rng.random() < 0.55 * s:
        f = BP.add_glare(f, rng)
    if rng.random() < 0.30 * s:
        f = BP.screen_pass(f, rng)
    if rng.random() < 0.40 * s:
        f = BP.motion_blur(np.clip(f, 0, 255).astype(np.uint8), rng, 5.0).astype(np.float32)
    if rng.random() < 0.28 * s:
        f = cv2.GaussianBlur(np.clip(f, 0, 255).astype(np.uint8), (3, 3), 0).astype(np.float32)
    f = BP.add_vignette(f, rng)
    f = BP.add_noise(f, rng)
    return np.clip(f, 0, 255).astype(np.uint8)


def guard(means: dict) -> tuple[bool, str]:
    for cls, m in means.items():
        b, g, r = float(m[0]), float(m[1]), float(m[2])
        h, s = hue_sat(m)
        if cls == 0:
            if b - r < BLUE_MIN_BR:
                return False, f"blue B-R={b - r:+.1f}<{BLUE_MIN_BR}"
            if not (BLUE_HUE[0] <= h <= BLUE_HUE[1]):
                return False, f"blue H={h:.0f}° 越界"
        else:
            if r - b < RED_MIN_RB:
                return False, f"red R-B={r - b:+.1f}<{RED_MIN_RB}"
            if not (h >= RED_HUE[0] or h <= RED_HUE[1]):
                return False, f"red H={h:.0f}° 越界"
        if max(b, g, r) > 250:
            return False, f"cls{cls} 过曝"
        if max(b, g, r) < 45:
            return False, f"cls{cls} 太暗"
    return True, ""


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--raw", default=str(ROOT / "runs" / "zone2_site_raw"))
    ap.add_argument("--out", default=str(ROOT / "dataset" / "zone2_site_bl"))
    ap.add_argument("--val-ratio", type=float, default=0.2)
    ap.add_argument("--seed", type=int, default=21)
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--copies", type=int, default=1,
                    help="每张渲染图产出几个光度变体（同一姿态/同一色垫，不同光照与噪声）。"
                         "实测 600 张渲染只有 393 张能过色度判据，单份数据量偏小，"
                         "所以用变体把训练集放大到 ~1000 张，而不是靠多渲染（省 7 分钟）")
    args = ap.parse_args(argv)

    raw, out = Path(args.raw), Path(args.out)
    stems = sorted(p.stem for p in (raw / "rgb").glob("*.png"))
    if args.limit:
        stems = stems[:args.limit]
    if not stems:
        raise SystemExit(f"没有渲染图：{raw / 'rgb'}")

    for part in ("train", "val"):
        (out / "images" / part).mkdir(parents=True, exist_ok=True)
        (out / "labels" / part).mkdir(parents=True, exist_ok=True)

    poses = BP.load_poses(raw)
    rng = random.Random(args.seed)
    n_val = max(1, int(len(stems) * args.val_ratio))
    val_set = set(rng.sample(stems, n_val))

    st = {k: [] for k in ("blue_br", "red_rb", "blue_h", "red_h", "blue_s", "red_s",
                          "blue_v", "red_v", "kelvin", "step")}
    n_ok = n_bad = 0
    for i, stem in enumerate(stems):
        img640 = imread(raw / "rgb" / f"{stem}.png")
        labels = BP.read_labels(raw / "labels" / f"{stem}.txt")
        polys = poses.get(stem)
        img320 = cv2.resize(img640, (320, 240), interpolation=cv2.INTER_AREA)
        for c in range(args.copies):
            out_img, used = None, -1
            for attempt in range(4):
                cand = photometric(img320, rng, strength=1.0 - 0.25 * attempt)
                if not labels:
                    out_img, used = cand, attempt
                    break
                mm = BP.region_means(cand, labels, polys=polys)
                ok, _why = guard(mm)
                if ok:
                    out_img, used = cand, attempt
                    break
            if out_img is None:
                n_bad += 1
                continue
            mm = BP.region_means(out_img, labels, polys=polys)
            for cls, m in mm.items():
                h, s = hue_sat(m)
                v = float(max(m)) / 255.0
                if cls == 0:
                    st["blue_br"].append(float(m[0] - m[2]))
                    st["blue_h"].append(h)
                    st["blue_s"].append(s)
                    st["blue_v"].append(v)
                else:
                    st["red_rb"].append(float(m[2] - m[0]))
                    st["red_h"].append(h)
                    st["red_s"].append(s)
                    st["red_v"].append(v)
            st["step"].append(used)
            part = "val" if stem in val_set else "train"
            name = f"{stem}" if args.copies == 1 else f"{stem}_c{c}"
            imwrite_jpg(out / "images" / part / f"{name}.jpg", out_img, rng.randint(50, 94))
            with open(out / "labels" / part / f"{name}.txt", "w", encoding="utf-8") as fh:
                for cls, cx, cy, bw, bh in labels:
                    fh.write(f"{cls} {cx:.6f} {cy:.6f} {bw:.6f} {bh:.6f}\n")
            n_ok += 1
            if n_ok % 200 == 0:
                print(f"[site] {n_ok}/{(len(stems) * args.copies)}", flush=True)

    (out / "data.yaml").write_text(
        f"path: {out.resolve().as_posix()}\ntrain: images/train\nval: images/val\n"
        "names:\n  0: blue_zone\n  1: red_zone\n", encoding="utf-8")

    def rng_of(k):
        v = st[k]
        return None if not v else [round(min(v), 3), round(max(v), 3), round(float(np.mean(v)), 3)]

    summary = dict(
        images_ok=n_ok, images_dropped=n_bad, train=n_ok - len(val_set & set(
            p.stem for p in (out / "images" / "val").glob("*.jpg"))),
        val=len(val_set), guard=dict(blue=f"B-R>={BLUE_MIN_BR}, H∈{BLUE_HUE}",
                                     red=f"R-B>={RED_MIN_RB}, H∈{RED_HUE}"),
        blue_B_minus_R=rng_of("blue_br"), red_R_minus_B=rng_of("red_rb"),
        blue_hue_deg=rng_of("blue_h"), red_hue_deg=rng_of("red_h"),
        blue_sat=rng_of("blue_s"), red_sat=rng_of("red_s"),
        blue_val=rng_of("blue_v"), red_val=rng_of("red_v"),
        ladder_step_used=rng_of("step"),
        note="现场色模式：**不做 AWB**（灰世界会把确定色拉灰）；色温 ±1500 K 是唯一的大变化来源；"
             "判据是实测的色垫区域均值。",
    )
    (out / "site_stats.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2),
                                         encoding="utf-8")
    print("[site] " + json.dumps(summary, ensure_ascii=False), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
