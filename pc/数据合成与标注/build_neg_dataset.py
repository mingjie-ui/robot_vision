#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""build_neg_dataset.py —— 把上一轮的 A/B 数据集 + 新硬负样本组成本轮数据集（A2 / B2）

做什么
------
1. 以 `dataset\\zone2_bl_A`（或 `_B`）为**基线**：正样本、空标签、train/val 划分**一模一样**，
   一张不增一张不减 —— 这样新旧模型的差别只来自"多了负样本"，不会混进别的变量；
2. 追加 `pc\\neg_aug.py` 产出的硬负样本池（空标签），按 **整个数据集 25% 是空标签** 反解
   需要多少张，并**按基线的 val 比例**把它们分到 train/val；
3. 额外产出 `data_legacyval.yaml` —— val 只用**基线原有的 val 集**（不含新负样本），
   这样 mAP50 可以直接和上一轮的 0.9934 / 0.989 对比；
4. 文件用**硬链接**（同盘 NTFS 瞬间完成、不占额外空间；训练只读不写）。

负样本用哪几张（顺序即优先级）
------------------------------
真实照片变体优先（`real_*`，它们直接对应这次的假阳性），再补渲染图（`neg_*`）。
池子里用不完的留在 `runs\\zone2_neg_pool` 里，供下次扩充。

用法
----
    python pc\\build_neg_dataset.py --base dataset\\zone2_bl_A --out dataset\\zone2_bl_A2
    python pc\\build_neg_dataset.py --base dataset\\zone2_bl_B --out dataset\\zone2_bl_B2
"""

from __future__ import annotations

import argparse
import json
import os
import random
import shutil
import sys
from pathlib import Path

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass

ROOT = next((p for p in [Path(__file__).resolve()] + list(Path(__file__).resolve().parents)
        if (p / "esp32").is_dir()), Path(__file__).resolve().parents[2])   # 项目根（向上找含 esp32 的那一层）


def link_or_copy(src: Path, dst: Path) -> None:
    if dst.exists():
        return
    try:
        os.link(src, dst)                       # 硬链接：瞬间、不占空间
    except OSError:
        shutil.copy2(src, dst)


def count_empties(lbl_dir: Path) -> int:
    return sum(1 for p in lbl_dir.glob("*.txt") if p.stat().st_size == 0)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--base", required=True, help="上一轮的数据集目录（含 images/labels/data.yaml）")
    ap.add_argument("--negs", default=str(ROOT / "runs" / "zone2_neg_pool"))
    ap.add_argument("--out", required=True)
    ap.add_argument("--target-empty-frac", type=float, default=0.25,
                    help="整个数据集里空标签图的目标占比（任务要求 20~25%%）")
    ap.add_argument("--seed", type=int, default=21)
    args = ap.parse_args(argv)

    base, negs, out = Path(args.base), Path(args.negs), Path(args.out)
    if not (base / "images" / "train").is_dir():
        raise SystemExit(f"基线数据集不完整：{base}")
    if not (negs / "images").is_dir():
        raise SystemExit(f"负样本池不存在：{negs}（先跑 pc\\neg_aug.py）")

    b_tr = sorted((base / "images" / "train").glob("*.jpg"))
    b_va = sorted((base / "images" / "val").glob("*.jpg"))
    e_tr = count_empties(base / "labels" / "train")
    e_va = count_empties(base / "labels" / "val")
    T_all, E_all = len(b_tr) + len(b_va), e_tr + e_va

    target = args.target_empty_frac
    need = (target * T_all - E_all) / (1.0 - target)      # 要补多少张负样本
    need = int(round(need))
    val_frac = len(b_va) / float(T_all)
    n_val_neg = int(round(need * val_frac))
    n_tr_neg = need - n_val_neg

    # 负样本池：真实照片变体优先，其余用渲染图
    pool = sorted((negs / "images").glob("*.jpg"))
    reals = [p for p in pool if p.name.startswith("real_")]
    renders = [p for p in pool if not p.name.startswith("real_")]
    rng = random.Random(args.seed)
    rng.shuffle(renders)
    ordered = reals + renders
    if len(ordered) < need:
        raise SystemExit(f"负样本池只有 {len(ordered)} 张，需要 {need} 张；"
                         f"调低 --target-empty-frac 或多渲染一些")
    chosen = ordered[:need]
    rng.shuffle(chosen)
    neg_val = set(p.stem for p in chosen[:n_val_neg])
    picked_real = sum(1 for p in chosen if p.name.startswith("real_"))
    picked_render = need - picked_real

    # ---- 复制（硬链接）基线 + 追加负样本 ----
    for part, imgs, src_lbl in (("train", b_tr, base / "labels" / "train"),
                                ("val", b_va, base / "labels" / "val")):
        (out / "images" / part).mkdir(parents=True, exist_ok=True)
        (out / "labels" / part).mkdir(parents=True, exist_ok=True)
        for p in imgs:
            link_or_copy(p, out / "images" / part / p.name)
            lp = src_lbl / f"{p.stem}.txt"
            if lp.exists():
                link_or_copy(lp, out / "labels" / part / f"{p.stem}.txt")
            else:
                (out / "labels" / part / f"{p.stem}.txt").write_text("", encoding="utf-8")
    for p in chosen:
        part = "val" if p.stem in neg_val else "train"
        link_or_copy(p, out / "images" / part / p.name)
        (out / "labels" / part / f"{p.stem}.txt").write_text("", encoding="utf-8")

    # ---- legacy val（只放基线原有的 val，便于和上一轮的 mAP 直接对比）----
    (out / "images" / "val_legacy").mkdir(parents=True, exist_ok=True)
    (out / "labels" / "val_legacy").mkdir(parents=True, exist_ok=True)
    for p in b_va:
        link_or_copy(p, out / "images" / "val_legacy" / p.name)
        lp = base / "labels" / "val" / f"{p.stem}.txt"
        if lp.exists():
            link_or_copy(lp, out / "labels" / "val_legacy" / f"{p.stem}.txt")

    names = "names:\n  0: blue_zone\n  1: red_zone\n"
    (out / "data.yaml").write_text(
        f"path: {out.resolve().as_posix()}\ntrain: images/train\nval: images/val\n" + names,
        encoding="utf-8")
    (out / "data_legacyval.yaml").write_text(
        f"path: {out.resolve().as_posix()}\ntrain: images/train\nval: images/val_legacy\n" + names,
        encoding="utf-8")

    n_tr = len(list((out / 'images' / 'train').glob('*.jpg')))
    n_va = len(list((out / 'images' / 'val').glob('*.jpg')))
    e_tr2 = count_empties(out / "labels" / "train")
    e_va2 = count_empties(out / "labels" / "val")
    summary = {
        "base": str(base), "out": str(out),
        "base_train": len(b_tr), "base_val": len(b_va),
        "base_empty_train": e_tr, "base_empty_val": e_va,
        "target_empty_frac": target,
        "negatives_added": need,
        "negatives_from_real_photos": picked_real,
        "negatives_from_renders": picked_render,
        "negatives_train": n_tr_neg, "negatives_val": n_val_neg,
        "final_train": n_tr, "final_val": n_va,
        "final_empty_train": e_tr2, "final_empty_val": e_va2,
        "final_empty_frac_train": round(e_tr2 / max(1, n_tr), 4),
        "final_empty_frac_val": round(e_va2 / max(1, n_va), 4),
        "final_empty_frac_all": round((e_tr2 + e_va2) / max(1, n_tr + n_va), 4),
        "note": "负样本文件名 real_* = 真实照片变体，neg_* = Blender 无场地渲染；"
                "labels/*.txt 全是 0 字节。data_legacyval.yaml 的 val 不含新负样本。",
    }
    (out / "build_summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2),
                                            encoding="utf-8")
    print("[build] " + json.dumps(summary, ensure_ascii=False, indent=2), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
