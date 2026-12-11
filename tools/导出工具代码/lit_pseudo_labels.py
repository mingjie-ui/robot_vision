#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""lit_pseudo_labels.py —— ② 把真实照片变成训练数据（颜色掩膜伪标签 + 人工抽查图）

为什么必须用真实照片训练
------------------------
合成数据解决"数量"，真实照片解决"真实感"。此前 `site` 模型在 field_live 上有 0.851，
但在 `shot_20261125_022024.jpg` / `shot_20261125_014958.jpg` 上只有 0.088 / 0.029
（噪声级）—— 因为那两张的真实蓝色度是 **H≈181°、S≈0.12、B−R≈+25**，
和数字色卡的 H=206°/S=54%/B−R=+60 差着一个"白平衡漂移"。
只有拿真实照片当**正样本**，模型才会把这种偏青的蓝也认成 blue。

做法
----
1. 掩膜（和 lit_blue_stats.py 同一套判据）→ 最大连通块 → 外接框
2. 框**外扩 5%**（每边 2.5% 边长），再夹到图像内 —— 因为掩膜偏保守，框紧贴掩膜会把
   纸边/反光边漏在框外，训练时反而学成"框内才是蓝"
3. 统一缩放到 320×240（**和板端 QVGA 一致**，测试图也是这么缩的；域一致才不会掉点）
4. 每个框记 (`lit_real` 只保留真的找到了目标的图；一块都没有的图**丢掉而不当负样本** ——
   很可能是蓝得太淡被掩膜漏了，标成空标签会教模型"这种蓝不是蓝")
5. 抽查图：把框画上去 + 标注色度，存 `runs\\label_check\\`，拼成一张 montage 给人眼看

用法
----
    .venv\\Scripts\\python.exe tools\\lit_pseudo_labels.py
    .venv\\Scripts\\python.exe tools\\lit_pseudo_labels.py --dir runs\\shots\\决策训练素材 runs
    .venv\\Scripts\\python.exe tools\\lit_pseudo_labels.py --dry      # 只出抽查图，不写数据集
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
sys.path.insert(0, str(ROOT / "tools"))
from lit_blue_stats import BLUE_MASK, RED_MASK, biggest_blob, color_stats, imread  # noqa: E402

# 板端采集分辨率（固件 jpegDims 只接受 320×240）
TARGET_W, TARGET_H = 320, 240
NAMES = {0: "blue_zone", 1: "red_zone"}
COLORS = {0: (0, 255, 0), 1: (255, 0, 255)}

# ---- 色度可信门（**实测**出来的，见 runs\lit\blue_stats.md）----
# 光靠"B>R+8"会把**暖色水泥地/木地板**也算进红区：实测地面是 H≈39~44°、R−B≈+21~+23，
# 而真实红纸是 H≈0±4°、R−B≈+89~+116 —— 差得很开，所以红区再加 R−B≥+50 的硬门。
# 蓝区反过来：地面 R>B（B−R 是负的），真实蓝纸 B−R≥+8，掩膜本身已经分开了，只补色相范围。
GATE = dict(min_br_blue=8.0, blue_h=(150.0, 215.0),
            min_rb_red=50.0, red_h=(330.0, 25.0))     # red 跨 0°


def gate_ok(cls: int, st: dict) -> tuple[bool, str]:
    if cls == 0:
        if st["BR"] < GATE["min_br_blue"]:
            return False, f"blue B-R={st['BR']:+.1f}"
        h = st["H"]
        if not (GATE["blue_h"][0] <= h <= GATE["blue_h"][1]):
            return False, f"blue H={h:.0f}°"
        return True, ""
    if st["RB"] < GATE["min_rb_red"]:
        return False, f"red R-B={st['RB']:+.1f}（地板，不是红纸）"
    h = st["H"]
    if not (h >= GATE["red_h"][0] or h <= GATE["red_h"][1]):
        return False, f"red H={h:.0f}°（地板，不是红纸）"
    return True, ""


def boxes_from_image(img: np.ndarray, min_px: int, grow: float, verbose: str = ""):
    """返回 [(cls, x0, y0, x1, y1, 色度字典)]，原图坐标系。"""
    h, w = img.shape[:2]
    b = img[:, :, 0].astype(np.int16)
    g = img[:, :, 1].astype(np.int16)
    r = img[:, :, 2].astype(np.int16)
    v = img.max(axis=2).astype(np.int16)
    masks = {
        0: (b > r + BLUE_MASK["dbr"]) & (v > BLUE_MASK["vmin"]) & (b > BLUE_MASK["cmin"]),
        1: (r > b + RED_MASK["drb"]) & (v > RED_MASK["vmin"]) & (r > RED_MASK["cmin"]),
    }
    out = []
    for cls, mask in masks.items():
        bb = biggest_blob(mask, min_px)
        if not bb:
            continue
        npx, (x0, y0, x1, y1), sel = bb
        st = color_stats(img, sel)
        ok, why = gate_ok(cls, st)
        if not ok:
            if verbose:
                print(f"[pseudo]   {verbose} 丢掉 {NAMES[cls]} 候选：{why}", flush=True)
            continue
        bw, bh = (x1 - x0 + 1), (y1 - y0 + 1)
        gx, gy = bw * grow * 0.5, bh * grow * 0.5        # grow=0.05 → 每边 2.5% 边长
        X0 = int(round(max(0, x0 - gx)))
        Y0 = int(round(max(0, y0 - gy)))
        X1 = int(round(min(w - 1, x1 + gx)))
        Y1 = int(round(min(h - 1, y1 + gy)))
        out.append((cls, X0, Y0, X1, Y1, dict(st, px=npx, area=round(npx / (w * h), 4)),
                    round(float(((b - r) > 8).mean()), 3)))
    return out


def yolo_lines(boxes, w: int, h: int) -> str:
    ls = []
    for cls, x0, y0, x1, y1, _st, _fb in boxes:
        cx = ((x0 + x1) / 2) / w
        cy = ((y0 + y1) / 2) / h
        bw = (x1 - x0 + 1) / w
        bh = (y1 - y0 + 1) / h
        cx, cy = min(max(cx, 1e-6), 1 - 1e-6), min(max(cy, 1e-6), 1 - 1e-6)
        bw, bh = min(max(bw, 1e-6), 1 - 1e-6), min(max(bh, 1e-6), 1 - 1e-6)
        ls.append(f"{cls} {cx:.6f} {cy:.6f} {bw:.6f} {bh:.6f}")
    return "\n".join(ls) + ("\n" if ls else "")


def draw(img: np.ndarray, boxes, title: str) -> np.ndarray:
    vis = img.copy()
    for cls, x0, y0, x1, y1, st, fb in boxes:
        cv2.rectangle(vis, (x0, y0), (x1, y1), COLORS[cls], 2)
        tag = (f"{NAMES[cls]} H{st['H']:.0f} S{st['S']:.2f} BR{st['BR']:+.0f}"
               if cls == 0 else f"{NAMES[cls]} H{st['H']:.0f} RB{st['RB']:+.0f}")
        cv2.putText(vis, tag, (x0 + 3, max(12, y0 + 14)), cv2.FONT_HERSHEY_SIMPLEX,
                    0.42, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(vis, tag, (x0 + 3, max(12, y0 + 14)), cv2.FONT_HERSHEY_SIMPLEX,
                    0.42, COLORS[cls], 1, cv2.LINE_AA)
    cv2.putText(vis, title, (3, vis.shape[0] - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(vis, title, (3, vis.shape[0] - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                (255, 255, 255), 1, cv2.LINE_AA)
    return vis


def montage(tiles: list[np.ndarray], cols: int, pad: int = 4) -> np.ndarray:
    if not tiles:
        return np.zeros((32, 32, 3), np.uint8)
    th, tw = tiles[0].shape[:2]
    rows = (len(tiles) + cols - 1) // cols
    out = np.full((rows * (th + pad) + pad, cols * (tw + pad) + pad, 3), 32, np.uint8)
    for i, t in enumerate(tiles):
        r, c = divmod(i, cols)
        out[pad + r * (th + pad):pad + r * (th + pad) + th,
            pad + c * (tw + pad):pad + c * (tw + pad) + tw] = t
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="真实照片伪标签")
    ap.add_argument("--dir", nargs="+",
                    default=[str(ROOT / "runs" / "shots" / "决策训练素材")])
    ap.add_argument("--glob", default="*.jpg")
    ap.add_argument("--out", default=str(ROOT / "视觉模型V2.0（增强蓝色识别）" / "dataset" / "zone2_lit_real"),
                    help="伪标签数据集根目录（会写 images/ + labels/ + data.yaml）")
    ap.add_argument("--check", default=str(ROOT / "runs" / "label_check"))
    ap.add_argument("--min-px", type=int, default=600)
    ap.add_argument("--grow", type=float, default=0.05, help="外接框外扩比例（0.05 = 5%%）")
    ap.add_argument("--val-ratio", type=float, default=0.0,
                    help="真实照片划给 val 的比例。**默认 0**：只有 20 张时划走任何一张都亏 —— 实测"
                         "把 022723 划进 val 后，它板端只有 0.000（模型从没见过它）；改成全部进 "
                         "train 后升到 0.461。验证集交给合成集（205 张）即可。")
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--dry", action="store_true")
    args = ap.parse_args(argv)

    out = Path(args.out)
    chk = Path(args.check)
    chk.mkdir(parents=True, exist_ok=True)
    if not args.dry:
        for part in ("train", "val"):
            (out / "images" / part).mkdir(parents=True, exist_ok=True)
            (out / "labels" / part).mkdir(parents=True, exist_ok=True)
            # ★ 先清空：本脚本是"加照片→重跑"的入口，必须幂等。不清的话上一轮划进 val 的
            #   文件会留在磁盘上（实测：把 --val-ratio 从 0.15 改成 0 之后，
            #   `022723` 的旧 val 副本还在，于是它又被当成验证集，白丢一张真实样本）。
            for f in list((out / "images" / part).glob("*.jpg")) + \
                    list((out / "labels" / part).glob("*.txt")):
                f.unlink()

    files: list[Path] = []
    for d in args.dir:
        dp = Path(d)
        if not dp.is_absolute():
            dp = ROOT / dp
        files += sorted(dp.glob(args.glob))
    rng = random.Random(args.seed)

    recs, tiles, kept = [], [], []
    n_drop = 0
    for p in files:
        img = imread(p)
        if (img.shape[1], img.shape[0]) != (TARGET_W, TARGET_H):
            img = cv2.resize(img, (TARGET_W, TARGET_H), interpolation=cv2.INTER_AREA)
            # 缩到板端分辨率之后重新算掩膜：掩膜对尺度敏感（噪声/摩尔纹都被平均掉了）
        boxes = boxes_from_image(img, args.min_px, args.grow, verbose=p.stem)
        if not boxes:
            n_drop += 1
            print(f"[pseudo] 丢掉 {p.name}（找不到蓝/红最大连通块 → 不能当负样本）", flush=True)
            continue
        rec = dict(image=p.name, out_name=f"lit_{p.stem}.jpg",
                   boxes=[dict(cls=c, name=NAMES[c], box=[x0, y0, x1, y1],
                               area_frac=round(((x1 - x0 + 1) * (y1 - y0 + 1)) / (TARGET_W * TARGET_H), 4),
                               px=st["px"], H=st["H"], S=st["S"], V=st["V"],
                               **({"BR": st["BR"]} if c == 0 else {"RB": st["RB"]}))
                          for c, x0, y0, x1, y1, st, _fb in boxes],
                   src_size=[img.shape[1], img.shape[0]])
        recs.append(rec)
        kept.append((p, img, boxes, rec))
        tiles.append(draw(img, boxes, p.stem))

    # ---- 写数据集（按 8.5:1.5 划分）----
    # ★ --val-ratio 0 是**合法**的：真实照片只有 20 张，划走 15% 等于把稀缺的真实域样本
    #   丢掉；验证集交给合成集（190 张）就够了。只有 20 张时"留几张不训"换来的那点评测
    #   数字不值当 —— 真实效果由板端逐图验收（tools\lit_accept.py）判定。
    n_val = int(round(len(kept) * args.val_ratio)) if (len(kept) > 3 and args.val_ratio > 0) else 0
    val_idx = set(rng.sample(range(len(kept)), n_val)) if n_val else set()
    for i, (p, img, boxes, rec) in enumerate(kept):
        part = "val" if i in val_idx else "train"
        rec["split"] = part
        if args.dry:
            continue
        name = f"lit_{p.stem}"
        ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 88])
        buf.tofile(str(out / "images" / part / f"{name}.jpg"))
        (out / "labels" / part / f"{name}.txt").write_text(
            yolo_lines(boxes, TARGET_W, TARGET_H), encoding="utf-8")

    if not args.dry:
        (out / "data.yaml").write_text(
            f"path: {out.resolve().as_posix()}\ntrain: images/train\nval: images/val\n"
            "names:\n  0: blue_zone\n  1: red_zone\n", encoding="utf-8")

    # ---- 抽查图 ----
    if tiles:
        m = montage(tiles, cols=4)
        ok, buf = cv2.imencode(".jpg", m, [int(cv2.IMWRITE_JPEG_QUALITY), 90])
        buf.tofile(str(chk / "real_pseudo_all.jpg"))
        for t, rec in zip(tiles, recs):
            ok, b2 = cv2.imencode(".jpg", t, [int(cv2.IMWRITE_JPEG_QUALITY), 90])
            b2.tofile(str(chk / f"chk_{Path(rec['out_name']).stem}.jpg"))

    summary = dict(n_input=len(files), n_kept=len(kept), n_dropped=n_drop,
                   n_val=len(val_idx), n_train=len(kept) - len(val_idx),
                   target_size=[TARGET_W, TARGET_H], grow=args.grow, min_px=args.min_px,
                   gate={k: (list(v) if isinstance(v, tuple) else v) for k, v in GATE.items()},
                   mask=dict(blue=BLUE_MASK, red=RED_MASK),
                   n_blue=sum(1 for r in recs if any(b["cls"] == 0 for b in r["boxes"])),
                   n_red=sum(1 for r in recs if any(b["cls"] == 1 for b in r["boxes"])),
                   images=recs)
    js = (ROOT / "runs" / "lit" / "pseudo_labels.json")
    js.parent.mkdir(parents=True, exist_ok=True)
    js.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")

    print(f"\n[pseudo] 输入 {len(files)} 张 → 保留 {len(kept)}（蓝 {summary['n_blue']} / "
          f"红 {summary['n_red']}），丢掉 {n_drop}，train {summary['n_train']} / val {summary['n_val']}")
    for r in recs:
        bs = "  ".join(f"{b['name']}[{b['box'][0]},{b['box'][1]},{b['box'][2]},{b['box'][3]}]"
                       f" {b['area_frac']*100:.1f}%" for b in r["boxes"])
        print(f"  {r['image']:26s} {bs}")
    print(f"[out] {js}")
    print(f"[check] {chk}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
