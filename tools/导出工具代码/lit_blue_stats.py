#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""lit_blue_stats.py —— ① 从**真实照片**里量出「真实蓝」的色度分布（本轮任务的唯一依据）

为什么必须重新量
----------------
用户给的场地目标色是数字色卡：蓝 RGB(169,203,229) = #A9CBE5，H=206°、S=54%、B−R=+60。
但真实彩纸在真实灯光下**完全不同**（此前实测）：
    shot_20261125_022024.jpg  RGB(196,220,221)  B−R=+24  H=181°  S=26%
    shot_20261125_014958.jpg  RGB(204,231,233)  B−R=+29  H=184°  S=39%
也就是说现场蓝在光线下会掉到 **H≈180°、S≈26%**，按 206° 硬训必然漏检。
所以这里用颜色掩膜把真实照片里的蓝纸像素抠出来，统计 H/S/V/B−R 的**实测分布**，
后面 ③ 的合成器和 ② 的采样都以这张表为准。

掩膜（用户给的判据）
------------------
    蓝：B > R + 8  且  V > 40  且  B > 60
    红：R > B + 20 且  V > 40  且  R > 60
取**最大连通块**（8 邻域），要求至少 --min-px 个像素才算"这张图有蓝区"。

单位约定
--------
* H 用**度**（OpenCV 的 H 是 0..179，这里 ×2；红跨 0°，用圆周均值）
* S/V 用 0..1（OpenCV 的 0..255 除以 255）
* B−R 是**原始通道均值之差**（int8 量级的判别式，和板端/固件的量化前数据一致）

用法
----
    .venv\\Scripts\\python.exe tools\\lit_blue_stats.py
    .venv\\Scripts\\python.exe tools\\lit_blue_stats.py --dir runs\\shots\\决策训练素材 runs
    .venv\\Scripts\\python.exe tools\\lit_blue_stats.py --json runs\\lit\\blue_stats.json \\
                                                     --md   runs\\lit\\blue_stats.md
"""

from __future__ import annotations

import argparse
import json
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

# ---- 用户给的掩膜判据（不要随手改，改了就和任务书不一致了）----
BLUE_MASK = dict(dbr=8, vmin=40, cmin=60)     # B > R+dbr, V>vmin, B>cmin
RED_MASK = dict(drb=20, vmin=40, cmin=60)     # R > B+drb, V>vmin, R>cmin


def imread(path: Path) -> np.ndarray:
    img = cv2.imdecode(np.fromfile(str(path), dtype=np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        raise IOError(f"读不了图：{path}")
    return img


def biggest_blob(mask: np.ndarray, min_px: int):
    """8 邻域最大连通块 → (npx, (x0,y0,x1,y1), 布尔掩膜)。比 min_px 小就返回 None。"""
    m8 = (mask.astype(np.uint8) * 255)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(m8, connectivity=8)
    if n <= 1:
        return None
    # label 0 是背景，跳过
    areas = stats[1:, cv2.CC_STAT_AREA]
    k = int(np.argmax(areas)) + 1
    if int(stats[k, cv2.CC_STAT_AREA]) < min_px:
        return None
    x, y, w, h = (int(stats[k, cv2.CC_STAT_LEFT]), int(stats[k, cv2.CC_STAT_TOP]),
                  int(stats[k, cv2.CC_STAT_WIDTH]), int(stats[k, cv2.CC_STAT_HEIGHT]))
    return int(stats[k, cv2.CC_STAT_AREA]), (x, y, x + w - 1, y + h - 1), (lab == k)


def hue_mean_circ(h_deg: np.ndarray) -> float:
    """色相是角度，必须用圆周均值（红跨 0° 时算术均值会算成 180°）。"""
    if h_deg.size == 0:
        return float("nan")
    a = np.deg2rad(h_deg.astype(np.float64))
    return float(np.rad2deg(np.arctan2(np.sin(a).mean(), np.cos(a).mean())) % 360.0)


def color_stats(img_bgr: np.ndarray, sel: np.ndarray) -> dict:
    """对一个像素集合（布尔掩膜）算 RGB 均值 / HSV 均值 / B−R 等。"""
    px = img_bgr[sel]
    b = px[:, 0].astype(np.float64)
    g = px[:, 1].astype(np.float64)
    r = px[:, 2].astype(np.float64)
    hsv = cv2.cvtColor(px.reshape(-1, 1, 3).astype(np.uint8), cv2.COLOR_BGR2HSV).reshape(-1, 3)
    h_deg = hsv[:, 0].astype(np.float64) * 2.0
    s = hsv[:, 1].astype(np.float64) / 255.0
    v = hsv[:, 2].astype(np.float64) / 255.0
    med_h = float(np.median(h_deg))
    return dict(
        npx=int(px.shape[0]),
        R=round(float(r.mean()), 1), G=round(float(g.mean()), 1), B=round(float(b.mean()), 1),
        H=round(hue_mean_circ(h_deg), 1), H_med=round(med_h, 1),
        H_p10=round(float(np.percentile(h_deg, 10)), 1) if h_deg.size > 10 else None,
        H_p90=round(float(np.percentile(h_deg, 90)), 1) if h_deg.size > 10 else None,
        S=round(float(s.mean()), 3), S_med=round(float(np.median(s)), 3),
        V=round(float(v.mean()), 3), V_med=round(float(np.median(v)), 3),
        BR=round(float(b.mean() - r.mean()), 1),
        RB=round(float(r.mean() - b.mean()), 1),
        BR_p10=round(float(np.percentile(b - r, 10)), 1) if b.size > 10 else None,
        # 硬约束的实测上限：框内有多少比例的像素满足 B−R>+8
        frac_BR8=round(float(((b - r) > 8).mean()), 3),
        frac_RB20=round(float(((r - b) > 20).mean()), 3),
        hex="#%02X%02X%02X" % (int(round(r.mean())), int(round(g.mean())), int(round(b.mean()))),
    )


def analyze(path: Path, min_px: int) -> dict:
    img = imread(path)
    h, w = img.shape[:2]
    b = img[:, :, 0].astype(np.int16)
    g = img[:, :, 1].astype(np.int16)
    r = img[:, :, 2].astype(np.int16)
    v = img.max(axis=2).astype(np.int16)

    blue = (b > r + BLUE_MASK["dbr"]) & (v > BLUE_MASK["vmin"]) & (b > BLUE_MASK["cmin"])
    red = (r > b + RED_MASK["drb"]) & (v > RED_MASK["vmin"]) & (r > RED_MASK["cmin"])

    rec = dict(image=path.name, dir=str(path.parent), w=w, h=h,
               path=str(path), size_kb=round(path.stat().st_size / 1024, 1))
    bb = biggest_blob(blue, min_px)
    if bb:
        npx, box, sel = bb
        rec["blue"] = dict(color_stats(img, sel), px=npx, area=round(npx / (w * h), 4),
                           box=list(box),
                           box_frac=[round(box[0] / w, 4), round(box[1] / h, 4),
                                     round(box[2] / w, 4), round(box[3] / h, 4)])
        rec["blue"]["frac_of_frame"] = round(npx / (w * h), 4)
    rb = biggest_blob(red, min_px)
    if rb:
        npx, box, sel = rb
        rec["red"] = dict(color_stats(img, sel), px=npx, area=round(npx / (w * h), 4),
                          box=list(box),
                          box_frac=[round(box[0] / w, 4), round(box[1] / h, 4),
                                    round(box[2] / w, 4), round(box[3] / h, 4)])
    return rec


def rng_of(vals):
    vals = [v for v in vals if v is not None and not (isinstance(v, float) and np.isnan(v))]
    if not vals:
        return None
    return [round(float(min(vals)), 1), round(float(max(vals)), 1),
            round(float(np.mean(vals)), 1), round(float(np.median(vals)), 1)]


def summarize(recs: list[dict]) -> dict:
    out = dict(n_images=len(recs),
               n_with_blue=sum(1 for r in recs if "blue" in r),
               n_with_red=sum(1 for r in recs if "red" in r))
    for key, sub in (("blue", "blue"), ("red", "red")):
        rows = [r[sub] for r in recs if sub in r]
        if not rows:
            continue
        out[key] = dict(
            H=rng_of([x["H"] for x in rows]), S=rng_of([x["S"] for x in rows]),
            V=rng_of([x["V"] for x in rows]),
            BR=rng_of([x["BR"] for x in rows]) if sub == "blue" else None,
            RB=rng_of([x["RB"] for x in rows]) if sub == "red" else None,
            area=rng_of([x["area"] for x in rows]),
            frac_BR8=rng_of([x["frac_BR8"] for x in rows]),
            frac_RB20=rng_of([x["frac_RB20"] for x in rows]),
        )
    return out


def md_table(recs: list[dict]) -> str:
    """给报告用的 Markdown 表：图名 / 蓝占比 / H / S / V / B−R。"""
    lines = ["| 图 | 尺寸 | 蓝区占比 | 蓝 H° | 蓝 S | 蓝 V | 蓝 B−R | 蓝 RGB | 红区占比 | 红 H° | 红 R−B |",
             "|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in recs:
        bl, rd = r.get("blue"), r.get("red")
        lines.append("| `{}` | {}×{} | {} | {} | {} | {} | {} | {} | {} | {} | {} |".format(
            r["image"], r["w"], r["h"],
            f"{bl['area']*100:.1f}%" if bl else "—",
            f"{bl['H']:.0f}" if bl else "—",
            f"{bl['S']:.2f}" if bl else "—",
            f"{bl['V']:.2f}" if bl else "—",
            f"{bl['BR']:+.0f}" if bl else "—",
            bl["hex"] if bl else "—",
            f"{rd['area']*100:.1f}%" if rd else "—",
            f"{rd['H']:.0f}" if rd else "—",
            f"{rd['RB']:+.0f}" if rd else "—",
        ))
    return "\n".join(lines)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="量真实照片里的蓝/红色度分布")
    ap.add_argument("--dir", nargs="+",
                    default=[str(ROOT / "runs" / "shots" / "决策训练素材")],
                    help="图片目录（可多个；非递归）")
    ap.add_argument("--glob", default="*.jpg")
    ap.add_argument("--min-px", type=int, default=600,
                    help="最大连通块至少这么多像素才算'这张图有这块颜色'（640×480 的 0.2%%）")
    ap.add_argument("--json", default=str(ROOT / "runs" / "lit" / "blue_stats.json"))
    ap.add_argument("--md", default=str(ROOT / "runs" / "lit" / "blue_stats.md"))
    args = ap.parse_args(argv)

    recs: list[dict] = []
    for d in args.dir:
        dp = Path(d)
        if not dp.is_absolute():
            dp = ROOT / dp
        files = sorted(dp.glob(args.glob))
        print(f"[stats] {dp}  {len(files)} 张")
        for p in files:
            try:
                recs.append(analyze(p, args.min_px))
            except Exception as e:                       # noqa: BLE001
                print(f"[stats] 跳过 {p.name}：{e}", flush=True)

    summ = summarize(recs)
    out = dict(generated=__import__("time").strftime("%Y-%m-%d %H:%M:%S"),
               mask=dict(blue=BLUE_MASK, red=RED_MASK), min_px=args.min_px,
               dirs=[str(Path(d)) for d in args.dir], summary=summ, images=recs)

    js = Path(args.json)
    js.parent.mkdir(parents=True, exist_ok=True)
    js.write_text(json.dumps(out, ensure_ascii=False, indent=2), encoding="utf-8")

    tbl = md_table(recs)
    md = [f"# 真实蓝实测分布（{summ['n_images']} 张图，"
          f"其中 {summ['n_with_blue']} 张有蓝区、{summ['n_with_red']} 张有红区）", "",
          f"掩膜：蓝 `B>R+{BLUE_MASK['dbr']} 且 V>{BLUE_MASK['vmin']} 且 B>{BLUE_MASK['cmin']}`；"
          f"红 `R>B+{RED_MASK['drb']} 且 V>{RED_MASK['vmin']} 且 R>{RED_MASK['cmin']}`；取最大连通块。",
          "", tbl, ""]
    if "blue" in summ:
        b = summ["blue"]
        md += ["## 汇总（最小 / 最大 / 均值 / 中位）", "",
               "| 量 | min | max | mean | median |", "|---|---|---|---|---|",
               f"| 蓝 H° | {b['H'][0]} | {b['H'][1]} | {b['H'][2]} | {b['H'][3]} |",
               f"| 蓝 S | {b['S'][0]} | {b['S'][1]} | {b['S'][2]} | {b['S'][3]} |",
               f"| 蓝 V | {b['V'][0]} | {b['V'][1]} | {b['V'][2]} | {b['V'][3]} |",
               f"| 蓝 B−R | {b['BR'][0]} | {b['BR'][1]} | {b['BR'][2]} | {b['BR'][3]} |",
               f"| 蓝区占比 | {b['area'][0]} | {b['area'][1]} | {b['area'][2]} | {b['area'][3]} |",
               f"| 蓝框内 B−R>8 的比例 | {b['frac_BR8'][0]} | {b['frac_BR8'][1]} | "
               f"{b['frac_BR8'][2]} | {b['frac_BR8'][3]} |", ""]
    md_p = Path(args.md)
    md_p.parent.mkdir(parents=True, exist_ok=True)
    md_p.write_text("\n".join(md) + "\n", encoding="utf-8")

    print(f"\n[tbl]\n{tbl}\n")
    print("[sum] " + json.dumps(summ, ensure_ascii=False))
    print(f"[out] {js}\n[out] {md_p}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
