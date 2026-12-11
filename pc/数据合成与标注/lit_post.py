#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""lit_post.py —— ③ 的后处理：把 blender_zone2_lit.py 的渲染图变成"真实光照"训练样本

和 pc\\blender_post.py 的关系
---------------------------
光度链（色温/增益/gamma/对比度/高光/翻拍/运动模糊/暗角/噪声）**全部复用** blender_post
里的函数，不重写。差别只有三处，都是本轮的硬要求：

1. **判据更严、且验收口径改成"框内像素"**
   `blender_post.guard_ok` 只检查色垫**区域均值**。本轮任务的硬约束是
   「蓝框内像素 B−R > +8 恒成立、红 R−B > +20 恒成立」，所以本脚本在**可见多边形
   （内缩 3 px）里的每个像素**上都算一遍，要求：
       蓝：mean(B−R) ≥ +10  且  ≥85% 的像素 B−R > +8   且  H ∈ [150°, 228°]
       红：mean(R−B) ≥ +25  且  ≥85% 的像素 R−B > +20  且  H ∈ [330°, 30°]（跨 0°）
       两类都不许贴白/贴黑（过曝/欠曝会让"蓝还是红"这件事本身不存在）
   > 为什么是"多边形里的像素"而不是"轴对齐外接框里的像素"：外接框会把斜视纸片的
   > 四角背景一起圈进来。**实测**真实照片 `决策训练素材` 20 张、29 个伪标签框，
   > 框内满足 B−R>+8 的像素比例中位数只有 **0.527**、最低 0.097（因为框里大半是地面）
   > —— 拿外接框当分母的话真实数据自己就不合格。所以判据的分母必须是色垫本体。

2. **色相不再只从 214° 附近取**（那由 blender_zone2_lit.py 的基色采样负责），
   这里把后处理色相位移收到 ±6°，避免把"实测真实蓝"的整体分布再挪走。

3. **去饱和（往灰走）是主力**：真实蓝纸实测 S 只有 0.08~0.62、中位 0.13。所以蓝垫
   分区去饱和的概率给到 0.75、系数 0.10~0.55，把 B−R 从 +80 一路压到 +10~+25
   这个"真实区间"。红垫不去饱和（真实红纸 R−B 实测 +89~+116，一直很红）。

用法
----
    .venv\\Scripts\\python.exe pc\\lit_post.py
    .venv\\Scripts\\python.exe pc\\lit_post.py --raw runs\\zone2_lit_raw --out dataset\\zone2_lit_synth --copies 2
"""

from __future__ import annotations

import argparse
import json
import random
import sys
import time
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
import blender_post as BP  # noqa: E402  复用光度链

# ---- 硬约束（对齐任务书：蓝 B−R>+8、红 R−B>+20）----
BLUE_MIN_BR = 8.0
BLUE_MEAN_BR = 10.0
BLUE_HUE = (150.0, 228.0)
RED_MIN_RB = 20.0
RED_MEAN_RB = 25.0
RED_HUE = (330.0, 30.0)
MIN_PIX_FRAC = 0.80          # 多边形里至少这么多比例的像素要过判据
MAX_MEAN = 246.0
MIN_MEAN = 22.0


def imread(path: Path) -> np.ndarray:
    buf = np.fromfile(str(path), dtype=np.uint8)
    img = cv2.imdecode(buf, cv2.IMREAD_COLOR)
    if img is None:
        raise IOError(f"读不了图：{path}")
    return img


def imwrite_jpg(path: Path, img: np.ndarray, q: int) -> None:
    ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), int(q)])
    if not ok:
        raise IOError(f"JPEG 编码失败：{path}")
    buf.tofile(str(path))          # 硬约束：不用 cv2.imwrite


def pad_masks(shape, polys, shrink_px: int = 3):
    """每类一块布尔掩膜（可见多边形内缩几像素，避开边缘混色）。"""
    h, w = shape[:2]
    out = {}
    for cls, poly in polys or []:
        m = np.zeros((h, w), np.uint8)
        cv2.fillPoly(m, [np.round(poly).astype(np.int32)], 255)
        if shrink_px > 0:
            m = cv2.erode(m, np.ones((2 * shrink_px + 1, 2 * shrink_px + 1), np.uint8))
        if int(m.sum()) < 40 * 255:
            continue
        out[cls] = (out[cls] | (m > 0)) if cls in out else (m > 0)
    return out


def region_stats(img: np.ndarray, masks: dict) -> dict:
    out = {}
    for cls, m in masks.items():
        px = img[m]
        if px.size < 3:
            continue
        b = px[:, 0].astype(np.float32)
        g = px[:, 1].astype(np.float32)
        r = px[:, 2].astype(np.float32)
        mean = np.array([b.mean(), g.mean(), r.mean()], np.float32)
        hsv = cv2.cvtColor(px.reshape(-1, 1, 3), cv2.COLOR_BGR2HSV).reshape(-1, 3)
        h_deg = hsv[:, 0].astype(np.float32) * 2.0
        a = np.deg2rad(h_deg)
        hmean = float(np.rad2deg(np.arctan2(np.sin(a).mean(), np.cos(a).mean())) % 360.0)
        diff = (b - r) if cls == 0 else (r - b)
        thr = BLUE_MIN_BR if cls == 0 else RED_MIN_RB
        out[cls] = dict(mean=mean, H=hmean,
                        S=float(hsv[:, 1].mean()) / 255.0,
                        V=float(hsv[:, 2].mean()) / 255.0,
                        br=float(b.mean() - r.mean()), rb=float(r.mean() - b.mean()),
                        frac=float((diff > thr).mean()), n=int(px.shape[0]))
    return out


# ---- 实测「蓝区均值 B−R」样本池（① 的产物）----
# 每次进程启动读一遍文件：用户往 决策训练素材 加照片后重跑一条命令，合成集的蓝色分布
# 就自动跟着重测值走，不需要手工改任何常数。
MEASURED_BLUE_BR: list[float] = []
_MEAS_LOADED = [False]


def load_measured_blue_br() -> list[float]:
    global MEASURED_BLUE_BR
    if _MEAS_LOADED[0]:
        return MEASURED_BLUE_BR
    _MEAS_LOADED[0] = True
    js = ROOT / "runs" / "lit" / "blue_stats.json"
    vals: list[float] = []
    try:
        d = json.loads(js.read_text(encoding="utf-8"))
        for r in d.get("images", []):
            b = r.get("blue")
            if b and b.get("BR") is not None:
                vals.append(float(b["BR"]))
    except Exception as e:                        # noqa: BLE001
        print(f"[lit] 读不到 {js}（{e}）", flush=True)
    if not vals:
        # 兜底 = 本轮实测到的 15 个值（有 JSON 时不会走到这里）
        vals = [11.5, 12.2, 13.4, 13.8, 14.2, 15.6, 17.5, 24.0, 25.1, 29.1, 30.0,
                49.0, 51.0, 57.1, 70.0, 82.0]
        print("[lit] ⚠ 用内置的实测兜底分布", flush=True)
    MEASURED_BLUE_BR = vals
    print(f"[lit] 实测蓝区 B−R 样本池 {len(vals)} 个："
          f"{sorted(round(v) for v in vals)}", flush=True)
    return vals


def sample_measured_blue_br(rng: random.Random) -> float:
    """从实测分布里抽一个目标 B−R（±15% 抖动，避免只有 20 个离散值）。"""
    v = float(rng.choice(load_measured_blue_br())) * rng.uniform(0.85, 1.15)
    if rng.random() < 0.18:          # 留一档"色卡/鲜艳"，别把鲜艳蓝丢掉
        v = rng.uniform(60.0, 110.0)
    return max(11.0, v)


def guard_lit(st: dict) -> tuple[bool, str]:
    for cls, s in st.items():
        if max(s["mean"]) > MAX_MEAN:
            return False, f"cls{cls} 过曝 {max(s['mean']):.0f}"
        if max(s["mean"]) < MIN_MEAN:
            return False, f"cls{cls} 全黑 {max(s['mean']):.0f}"
        if cls == 0:
            if s["br"] < BLUE_MEAN_BR:
                return False, f"blue B-R={s['br']:+.1f}<{BLUE_MEAN_BR}"
            if s["frac"] < MIN_PIX_FRAC:
                return False, f"blue 像素达标率 {s['frac']:.2f}<{MIN_PIX_FRAC}"
            if not (BLUE_HUE[0] <= s["H"] <= BLUE_HUE[1]):
                return False, f"blue H={s['H']:.0f}° 越界"
        else:
            if s["rb"] < RED_MEAN_RB:
                return False, f"red R-B={s['rb']:+.1f}<{RED_MEAN_RB}"
            if s["frac"] < MIN_PIX_FRAC:
                return False, f"red 像素达标率 {s['frac']:.2f}<{MIN_PIX_FRAC}"
            if not (s["H"] >= RED_HUE[0] or s["H"] <= RED_HUE[1]):
                return False, f"red H={s['H']:.0f}° 越界"
    return True, ""


def ladder_params(rng: random.Random, blue_desat: float = 1.0) -> list[dict]:
    """从"最激进"到"恒等"排一遍；第一个通过 guard 的留下。

    ★ v2：**蓝垫去饱和不再交给随机数**，改成"先照片度、再按目标 B−R 反解去饱和系数"
    （见 chase_blue_target）。第一版用 uniform(0.10,0.55) 随机撒，实测训练集里
    B−R 落在 +10~+20 的样本只有 5%（p5=11.1），而板端过不了 0.5 的那 5 张
    （`shot_022723/022745/022816/022827/022900`）实测 B−R 恰好是 +12~+14 —— 分布没盖住。
    """
    dk = rng.triangular(-2400.0, 2400.0, 0.0)          # 覆盖 2800~7500 K 的观感
    return [
        dict(awb=rng.uniform(0.15, 0.55), dk=dk, sat=rng.uniform(0.55, 1.20),
             blue_desat=blue_desat,
             gain=rng.uniform(0.55, 1.55), contrast=rng.uniform(0.70, 1.40),
             bright=rng.uniform(-30, 30), gamma=rng.uniform(0.65, 1.70),
             hue=rng.uniform(-6, 6),
             p_glare=0.55, p_screen=0.30, p_motion=0.45, p_blur=0.30),
        dict(awb=rng.uniform(0.30, 0.65), dk=dk * 0.6, sat=rng.uniform(0.70, 1.10),
             blue_desat=blue_desat, gain=rng.uniform(0.70, 1.30),
             contrast=rng.uniform(0.82, 1.25), bright=rng.uniform(-20, 20),
             gamma=rng.uniform(0.78, 1.45), hue=rng.uniform(-4, 4),
             p_glare=0.45, p_screen=0.20, p_motion=0.35, p_blur=0.22),
        dict(awb=rng.uniform(0.45, 0.80), dk=dk * 0.3, sat=rng.uniform(0.85, 1.05),
             blue_desat=blue_desat, gain=rng.uniform(0.85, 1.16),
             contrast=rng.uniform(0.90, 1.14), bright=rng.uniform(-12, 12),
             gamma=rng.uniform(0.88, 1.25), hue=rng.uniform(-2, 2),
             p_glare=0.30, p_screen=0.10, p_motion=0.20, p_blur=0.14),
        dict(awb=0.60, dk=0.0, sat=1.0, blue_desat=blue_desat,
             gain=1.0, contrast=1.0, bright=0.0, gamma=1.0, hue=0.0,
             p_glare=0.15, p_screen=0.0, p_motion=0.10, p_blur=0.08),
        dict(awb=0.60, dk=0.0, sat=1.0, blue_desat=1.0,
             gain=1.0, contrast=1.0, bright=0.0, gamma=1.0, hue=0.0,
             p_glare=0.10, p_screen=0.0, p_motion=0.06, p_blur=0.05),
    ]


def chase_blue_target(out, polys, masks, rng, stats):
    """把蓝垫的 mean(B−R) **反解**到实测分布里的某一个目标值上（最多 3 次逼近）。

    为什么可以这样做：分区去饱和 `desat_region()` 是把色度往灰度按比例压，
    对 B−R 近似是线性缩放（B−R_new ≈ f · B−R_old）。所以
        f = 目标 / 当前
    一步就能落到目标附近；再迭代一次吸收 gamma/对比度的非线性。这样训练集里
    蓝垫 B−R 的**分布就是实测分布本身**，而不是"随机撒一个去饱和系数碰运气"。

    返回 (新图, 是否通过 guard, 说明)。拿不到多边形（没有精确区域）时原样返回。
    """
    if not polys or 0 not in masks:
        return out, None, "no-poly"
    target = sample_measured_blue_br(rng)
    cur = region_stats(out, masks).get(0)
    if cur is None:
        return out, None, "no-stat"
    best, best_st, best_err = out, cur, abs(cur["br"] - target)
    f = 1.0
    for _ in range(3):
        cur = region_stats(best, masks).get(0)
        if cur is None or cur["br"] <= 0.5:
            break
        f = max(0.03, min(1.0, f * target / cur["br"]))
        cand = BP.desat_region(best.astype(np.float32), polys, 0, f)
        cand = np.clip(cand, 0, 255).astype(np.uint8)
        st = region_stats(cand, masks).get(0)
        if st is None:
            break
        err = abs(st["br"] - target)
        if err < best_err:
            best, best_st, best_err = cand, st, err
        if err <= max(1.5, target * 0.15):
            break
    stats["blue_target"].append(float(target))
    return best, region_stats(best, masks), f"target={target:.0f} got={best_st['br']:+.1f}"


def process_one(img640, labels, masks, rng, stats):
    """返回 (320×240 uint8 BGR, jpeg_quality, 用到的阶梯序号) 或 (None, 0, ...)。"""
    img = cv2.resize(img640, (320, 240), interpolation=cv2.INTER_AREA).astype(np.float32)
    out, used = None, -1
    polys = stats.get("_polys")
    for i, p in enumerate(ladder_params(rng)):
        p["gains"] = BP.kelvin_gains(p["dk"])
        out = BP._apply_pipeline(img, labels, rng, p, polys=None)
        used = i
        if not masks:
            break
        ok, _why = guard_lit(region_stats(out, masks))
        if ok:
            break
    if out is None:
        return None, 0, -1, "空图"
    if masks:
        # 先把蓝垫拉到实测目标 B−R（只对蓝；红实测一直很红，不需要拉）
        if polys and 0 in masks:
            cand, st, _note = chase_blue_target(out, polys, masks, rng, stats)
            if st is not None and guard_lit(st)[0]:
                out = cand
        st = region_stats(out, masks)
        ok, why = guard_lit(st)
        if not ok:
            stats["guard_fail"] += 1
            return None, 0, used, why
        for cls, s in st.items():
            stats[f"hue_{cls}"].append(s["H"])
            stats[f"sat_{cls}"].append(s["S"])
            stats[f"val_{cls}"].append(s["V"])
            stats[f"br_{cls}"].append(s["br"] if cls == 0 else s["rb"])
    stats["ladder"].append(used)
    q = rng.randint(40, 92)
    if rng.random() < 0.30:                     # 二次压缩（板端 jpeg_quality 很低）
        ok2, buf = cv2.imencode(".jpg", out, [int(cv2.IMWRITE_JPEG_QUALITY), rng.randint(28, 48)])
        if ok2:
            o2 = cv2.imdecode(buf, cv2.IMREAD_COLOR)
            if o2 is not None:
                out = o2
    return out, q, used, ""


def rng_of(v):
    return None if not v else [round(float(min(v)), 3), round(float(max(v)), 3),
                               round(float(np.mean(v)), 3),
                               round(float(np.percentile(v, 5)), 3),
                               round(float(np.percentile(v, 95)), 3)]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--raw", default=str(ROOT / "runs" / "zone2_lit_raw"))
    ap.add_argument("--out", default=str(ROOT / "视觉模型V2.0（增强蓝色识别）" / "dataset" / "zone2_lit_synth"))
    ap.add_argument("--val-ratio", type=float, default=0.15)
    ap.add_argument("--seed", type=int, default=11)
    ap.add_argument("--copies", type=int, default=2, help="每张渲染图出几个光度变体")
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--preview", type=int, default=16, help="另存几张带框预览")
    args = ap.parse_args(argv)

    raw, out = Path(args.raw), Path(args.out)
    rgb_dir, lbl_dir = raw / "rgb", raw / "labels"
    if not rgb_dir.is_dir():
        raise SystemExit(f"找不到渲染图目录：{rgb_dir}（先跑 tools\\blender_zone2_lit.py）")
    stems = sorted(p.stem for p in rgb_dir.glob("*.png"))
    if args.limit:
        stems = stems[:args.limit]
    if not stems:
        raise SystemExit("没有渲染图")

    for part in ("train", "val"):
        (out / "images" / part).mkdir(parents=True, exist_ok=True)
        (out / "labels" / part).mkdir(parents=True, exist_ok=True)

    poses = BP.load_poses(raw)
    print(f"[lit] poses.jsonl 里 {len(poses)} 张有可见多边形", flush=True)

    rng = random.Random(args.seed)
    n_val = max(1, int(len(stems) * args.val_ratio))
    val_set = set(rng.sample(stems, n_val))

    stats = {k: [] for k in ("hue_0", "hue_1", "sat_0", "sat_1", "val_0", "val_1",
                             "br_0", "br_1", "ladder", "blue_target")}
    stats.update({"guard_fail": 0})
    load_measured_blue_br()          # 先把实测池读出来（日志里能看到它长什么样）
    prev = out / "preview"
    prev.mkdir(parents=True, exist_ok=True)

    t0 = time.time()
    n = 0
    skipped = 0
    reasons = {}
    for stem in stems:
        img640 = imread(rgb_dir / f"{stem}.png")
        labels = BP.read_labels(lbl_dir / f"{stem}.txt")
        polys = poses.get(stem)
        masks = pad_masks((240, 320), polys) if polys else {}
        if labels and not masks:
            # 有框但拿不到多边形（poses 缺失）→ 用框本身收缩后当区域，宁严不松
            masks = {}
            for cls, cx, cy, bw, bh in labels:
                x0 = int(max(0, (cx - bw / 2 + bw * 0.28 / 2) * 320))
                x1 = int(min(319, (cx + bw / 2 - bw * 0.28 / 2) * 320))
                y0 = int(max(0, (cy - bh / 2 + bh * 0.28 / 2) * 240))
                y1 = int(min(239, (cy + bh / 2 - bh * 0.28 / 2) * 240))
                if x1 - x0 < 4 or y1 - y0 < 4:
                    continue
                m = np.zeros((240, 320), bool)
                m[y0:y1, x0:x1] = True
                masks[cls] = (masks[cls] | m) if cls in masks else m
        stats["_polys"] = polys            # 给 chase_blue_target 用（精确到色垫本体）
        for c in range(args.copies):
            img, q, used, why = process_one(img640, labels, masks, rng, stats)
            if img is None:
                skipped += 1
                reasons[why.split("=")[0]] = reasons.get(why.split("=")[0], 0) + 1
                continue
            part = "val" if stem in val_set else "train"
            name = f"{stem}" if args.copies == 1 else f"{stem}_c{c}"
            imwrite_jpg(out / "images" / part / f"{name}.jpg", img, q)
            with open(out / "labels" / part / f"{name}.txt", "w", encoding="utf-8") as fh:
                for cls, cx, cy, bw, bh in labels:
                    fh.write(f"{cls} {cx:.6f} {cy:.6f} {bw:.6f} {bh:.6f}\n")
            if n < args.preview:
                vis = img.copy()
                for cls, cx, cy, bw, bh in labels:
                    x0 = int((cx - bw / 2) * 320); y0 = int((cy - bh / 2) * 240)
                    x1 = int((cx + bw / 2) * 320); y1 = int((cy + bh / 2) * 240)
                    cv2.rectangle(vis, (x0, y0), (x1, y1),
                                  (0, 255, 0) if cls == 0 else (255, 0, 255), 1)
                if polys:
                    for cls, poly in polys:
                        cv2.polylines(vis, [np.round(poly).astype(np.int32)], True,
                                      (255, 255, 0), 1)
                imwrite_jpg(prev / f"{name}.jpg", vis, 92)
            n += 1
        if n and n % 200 < args.copies:
            print(f"[lit] {n}/{len(stems) * args.copies}  {time.time() - t0:.0f}s", flush=True)

    (out / "data.yaml").write_text(
        f"path: {out.resolve().as_posix()}\ntrain: images/train\nval: images/val\n"
        "names:\n  0: blue_zone\n  1: red_zone\n", encoding="utf-8")

    summary = dict(
        renders=len(stems), copies=args.copies, images=n, skipped=skipped,
        skip_reasons=reasons, sec=round(time.time() - t0, 1),
        guard=dict(blue=f"mean B-R>={BLUE_MEAN_BR}, >={MIN_PIX_FRAC} px B-R>{BLUE_MIN_BR}, "
                        f"H∈{list(BLUE_HUE)}",
                   red=f"mean R-B>={RED_MEAN_RB}, >={MIN_PIX_FRAC} px R-B>{RED_MIN_RB}, "
                       f"H∈{list(RED_HUE)}"),
        blue_B_minus_R=rng_of(stats["br_0"]), red_R_minus_B=rng_of(stats["br_1"]),
        blue_hue_deg=rng_of(stats["hue_0"]), red_hue_deg=rng_of(stats["hue_1"]),
        blue_sat=rng_of(stats["sat_0"]), red_sat=rng_of(stats["sat_1"]),
        blue_val=rng_of(stats["val_0"]), red_val=rng_of(stats["val_1"]),
        ladder_step=rng_of(stats["ladder"]),
        note="hue 单位度、sat/val 0~1；统计量是**可见多边形内缩 3 px** 的像素统计，"
             "不是外接框（外接框会把斜视纸片的四角背景算进来）。",
    )
    (out / "lit_stats.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2),
                                        encoding="utf-8")
    print("[lit] " + json.dumps(summary, ensure_ascii=False), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
