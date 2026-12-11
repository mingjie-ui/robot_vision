#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""scan_conf_blue.py —— 蓝类门限（CONF_MIN_BLUE）扫描：先拿**原始分**，再决定门降到多少

为什么先做 PC 端
---------------
固件的门限是编译期常量，改一次要重烧一次。而"这张图到底有没有反应"本质是模型的
**原始分数**问题 —— 用板子上那个同一份 int8 模型（`weights\\zone2_site.tflite`）在 PC 上
复刻固件预处理与 decode()，就能先把"需要多低的门"算出来，烧板子只是最后核对。

复用（不重写）
-------------
* 读图：`probe_resample.imread_rgb`（cv2 + np.fromfile，能读中文路径）
* letterbox：`probe_resample.letterbox`（nearest = 固件 run() 的最近邻分支；
  bilinear/area/pil_bilinear 只用来量化"重采样方式"的影响）
* 解释器：`check_channel_order.load_interp`（ai_edge_litert）
* 量化公式：与 `check_channel_order.run_one` 完全一致（/255/scale + zp，夹到 int8）

**decode 按固件 decode() 逐行搬**（不是 run_one 里那个单阈值版）：
  蓝类用 CONF_MIN_BLUE、红类用 CONF_MIN，两类各自的 int8 门；贪心取全局最高分；
  同类 IoU>0.45 就地抹分；落在 letterbox 灰边里的框丢掉；再逆映射回 320×240 并夹边。
所以本脚本给出的框/分数可以和板端 `[u] det` 直接对照。

用法
----
    python pc\\scan_conf_blue.py                # 默认：那张斜视角图 + field_live + 5 张背景
    python pc\\scan_conf_blue.py --thr 0.35 0.25 0.15 0.10 0.05
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass

ROOT = next((p for p in [Path(__file__).resolve()] + list(Path(__file__).resolve().parents)
        if (p / "esp32").is_dir()), Path(__file__).resolve().parents[2])   # 项目根（向上找含 esp32 的那一层）
sys.path.insert(0, str(ROOT / "pc"))
from check_channel_order import load_interp                    # noqa: E402
from probe_resample import imread_rgb, letterbox              # noqa: E402

NAMES = {0: "blue", 1: "red"}
NMS_IOU = 0.45
MAX_DET = 8
OUT = ROOT / "runs" / "conf_scan"

# 目标图：runs\shots\决策训练素材\ 里那张是**电脑侧 640×480 标注图**（n=0 所以没画框），
# 板子真正吃进去的是 320×240 原帧 → 先用 INTER_AREA 还原到 320×240（板端 u 也只收 320×240），
# PC 端和后面板端喂图都用这同一份，保证两边可比。
TARGET_SRC = ROOT / "runs" / "shots" / "决策训练素材" / "shot_20261125_014958.jpg"
TARGET = OUT / "target_320x240.jpg"

BACKS = ["camera_proof.jpg", "infer_test.jpg", "pads_now.jpg", "blue_check.jpg", "mirror_fixed.jpg"]


# ---------------------------------------------------------------- 预处理 / 推理
def infer_int8(it, canvas: np.ndarray) -> tuple[np.ndarray, float, int]:
    """量化 + invoke，返回 (int8 输出 [6,S] 副本, out_scale, out_zp)。

    量化公式照抄 check_channel_order.run_one()：
        q = clip(round(canvas/255/in_scale) + in_zp, -128, 127)
    """
    inp = it.get_input_details()[0]
    out = it.get_output_details()[0]
    in_scale, in_zp = inp["quantization"]
    out_scale, out_zp = out["quantization"]
    q = np.clip(np.round(canvas.astype(np.float32) / 255.0 / in_scale) + in_zp,
                -128, 127).astype(np.int8)
    it.set_tensor(inp["index"], q[None])
    it.invoke()
    o = it.get_tensor(out["index"])[0].copy()
    return o, float(out_scale), int(out_zp)


def anchor_box(o: np.ndarray, i: int, out_scale: float, out_zp: int, in_w: int,
               src_w: int, src_h: int, lb_s: float, lb_ox: int, lb_oy: int):
    """把第 i 个 anchor 的 cx,cy,w,h 换成 320×240 像素框（含逆 letterbox + 夹边）。"""
    v = (o[0:4, i].astype(np.float32) - out_zp) * out_scale * in_w
    cx, cy, bw, bh = v
    nx0, ny0, nx1, ny1 = cx - bw / 2, cy - bh / 2, cx + bw / 2, cy + bh / 2
    x0 = (nx0 - lb_ox) / lb_s
    y0 = (ny0 - lb_oy) / lb_s
    x1 = (nx1 - lb_ox) / lb_s
    y1 = (ny1 - lb_oy) / lb_s
    if x1 <= 0 or y1 <= 0 or x0 >= src_w or y0 >= src_h:
        return None                      # 落在灰边里（固件同样丢弃）
    x0, y0 = max(0.0, x0), max(0.0, y0)
    x1, y1 = min(src_w - 1.0, x1), min(src_h - 1.0, y1)
    if x1 - x0 < 1.0 or y1 - y0 < 1.0:
        return None
    return (x0, y0, x1, y1)


def fw_decode(o: np.ndarray, out_scale: float, out_zp: int, conf_blue: float,
              conf_red: float, in_w: int, src_w: int, src_h: int,
              lb_s: float, lb_ox: int, lb_oy: int, max_det: int = MAX_DET):
    """逐行对照固件 `TflmInfer::decode()`：
       蓝类门 = CONF_MIN_BLUE、红类门 = CONF_MIN；各自在 int8 域比较；
       贪心取全局最高分 → 同类 IoU>0.45 抹分 → 抹自己 → 逆 letterbox 夹边。
    """
    def q(conf: float) -> int:
        v = int(math.ceil(conf / out_scale)) + out_zp
        return max(-128, min(127, v))

    thr = {0: q(conf_blue), 1: q(conf_red)}
    o = o.astype(np.int16).copy()
    S = o.shape[1]
    dets = []
    while len(dets) < max_det:
        q0, q1 = o[4], o[5]
        eff0 = np.where(q0 >= thr[0], q0, -999)
        eff1 = np.where(q1 >= thr[1], q1, -999)
        score = np.maximum(eff0, eff1)
        bi = int(score.argmax())
        if score[bi] <= -999:
            break
        bcls = 0 if eff0[bi] >= eff1[bi] else 1      # 同分时蓝优先，和固件一致
        bq = int(o[4 + bcls, bi])
        # ---- 同类抑制 ----
        bx = anchor_box(o.astype(np.float32), bi, out_scale, out_zp, in_w,
                        src_w, src_h, lb_s, lb_ox, lb_oy)
        row = o[4 + bcls]
        if bx is not None:
            x0, y0, x1, y1 = bx
            for j in range(S):
                if j == bi or row[j] < thr[bcls]:
                    continue
                jb = anchor_box(o.astype(np.float32), j, out_scale, out_zp, in_w,
                                src_w, src_h, lb_s, lb_ox, lb_oy)
                if jb is None:
                    continue
                jx0, jy0, jx1, jy1 = jb
                iw = min(x1, jx1) - max(x0, jx0)
                ih = min(y1, jy1) - max(y0, jy0)
                if iw <= 0 or ih <= 0:
                    continue
                inter = iw * ih
                union = (x1 - x0) * (y1 - y0) + (jx1 - jx0) * (jy1 - jy0) - inter
                if union > 0 and inter / union > NMS_IOU:
                    row[j] = out_zp
        row[bi] = out_zp
        if bx is not None:
            dets.append({"cls": bcls, "conf": (bq - out_zp) * out_scale, "box": bx})
    return dets


def analyze_image(it, path: Path, in_w: int, thrs: list[float], how: str = "nearest") -> dict:
    rgb = imread_rgb(path)
    src_h, src_w = rgb.shape[:2]
    canvas = letterbox(rgb, in_w, how)
    s = min(in_w / src_w, in_w / src_h)
    nw, nh = int(round(src_w * s)), int(round(src_h * s))
    lb_ox, lb_oy = (in_w - nw) // 2, (in_w - nh) // 2
    o, osc, ozp = infer_int8(it, canvas)

    def conf(int8v: int) -> float:
        return (int(int8v) - ozp) * osc

    # 两类各自的全图最高原始分（不受门限影响，最能说明"差一点"还是"完全没反应"）
    i_blue = int(np.argmax(o[4]))
    i_red = int(np.argmax(o[5]))
    top_blue = {"conf": conf(o[4, i_blue]),
                "box": anchor_box(o.astype(np.float32), i_blue, osc, ozp, in_w,
                                  src_w, src_h, s, lb_ox, lb_oy)}
    top_red = {"conf": conf(o[5, i_red]),
               "box": anchor_box(o.astype(np.float32), i_red, osc, ozp, in_w,
                                 src_w, src_h, s, lb_ox, lb_oy)}

    # 蓝类候选分布（前 8 个原始分最高的 anchor，不去重，只为看形状）
    order = np.argsort(-o[4].astype(np.int32))[:8]
    blue_cands = [{"conf": conf(o[4, i]),
                   "box": anchor_box(o.astype(np.float32), i, osc, ozp, in_w,
                                     src_w, src_h, s, lb_ox, lb_oy)} for i in order]

    per_thr = {}
    for t in thrs:
        dets = fw_decode(o, osc, ozp, t, 0.45, in_w, src_w, src_h, s, lb_ox, lb_oy)
        per_thr[f"{t:.2f}"] = dets
    return {"file": path.name, "size": [src_w, src_h], "raw_max_blue": top_blue["conf"],
            "raw_max_red": top_red["conf"], "top_blue": top_blue, "top_red": top_red,
            "blue_cands": blue_cands, "per_thr": per_thr}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default=str(ROOT / "视觉模型V2.0（增强蓝色识别）" / "zone2_site.tflite"))
    ap.add_argument("--imgsz", type=int, default=128)
    ap.add_argument("--thr", nargs="*", type=float, default=[0.35, 0.25, 0.15, 0.10, 0.05])
    ap.add_argument("--how", default="nearest",
                    help="letterbox 重采样（nearest=固件那支；bilinear/area 只作对照）")
    args = ap.parse_args(argv)

    OUT.mkdir(parents=True, exist_ok=True)
    if not TARGET.exists():
        from PIL import Image
        im = Image.open(TARGET_SRC).convert("RGB")
        im.resize((320, 240), Image.LANCZOS).save(TARGET, quality=92)
        print(f"[prep] 目标图 640×480 → 320×240（板端原帧尺寸）: {TARGET}")

    model = Path(args.model)
    it = load_interp(model)
    inp, out = it.get_input_details()[0], it.get_output_details()[0]
    print(f"[model] {model.name}  {model.stat().st_size} B  输入 {args.imgsz}×{args.imgsz}")
    print(f"[model] in {inp['dtype'].__name__}{inp['shape'].tolist()} q={inp['quantization']}"
          f"  out {out['dtype'].__name__}{out['shape'].tolist()} q={out['quantization']}")
    print(f"[letterbox] {args.how}（nearest = 固件 run() 的最近邻分支）  门限扫描 {args.thr}")

    files = [TARGET] + [ROOT / "runs" / n for n in BACKS] + [ROOT / "runs" / "field_live.jpg"]
    results = []
    for p in files:
        if not p.exists():
            print(f"[skip] 不存在 {p}")
            continue
        r = analyze_image(it, p, args.imgsz, args.thr, args.how)
        results.append(r)
        print(f"\n### {r['file']}  ({r['size'][0]}×{r['size'][1]})")
        print(f"  原始最高分：blue={r['raw_max_blue']:.3f}   red={r['raw_max_red']:.3f}")
        tb = r["top_blue"]
        box = tb["box"]
        bs = ("灰边/无效" if box is None else
              f"({box[0]:.0f},{box[1]:.0f})-({box[2]:.0f},{box[3]:.0f})")
        print(f"  蓝类最高那个框：conf={tb['conf']:.3f}  {bs}")
        print("  蓝类原始分前 5 个 anchor：" + ", ".join(
            f"{c['conf']:.3f}" for c in r["blue_cands"][:5]))
        for t in args.thr:
            dets = r["per_thr"][f"{t:.2f}"]
            names = ", ".join(f"{NAMES[d['cls']]} {d['conf']:.3f}" for d in dets) or "无框"
            print(f"    CONF_MIN_BLUE>={t:.2f}: {names}")

    # ---- 汇总表 ----
    print("\n================ 汇总：每个门限下各图会不会出蓝框 ================")
    order = [TARGET.name, "field_live.jpg"] + BACKS
    hdr = f"{'图':38s}" + "".join(f"{('>=' + format(t, '.2f')):>10s}" for t in args.thr)
    print(hdr)
    for name in order:
        r = next((x for x in results if x["file"] == name), None)
        if not r:
            continue
        cells = []
        for t in args.thr:
            blues = [d for d in r["per_thr"][f"{t:.2f}"] if d["cls"] == 0]
            cells.append(f"{max(d['conf'] for d in blues):.3f}" if blues else "-")
        print(f"{name:38s}" + "".join(f"{c:>10s}" for c in cells))

    (OUT / "scan.json").write_text(
        json.dumps({"model": model.name, "imgsz": args.imgsz, "how": args.how,
                    "thr": args.thr, "results": results},
                   ensure_ascii=False, indent=2, default=float), encoding="utf-8")
    print(f"\n[out] {OUT / 'scan.json'}")

    # ---- 敏感性：结论不能是"我把 2× 标注图缩回去"造成的 ----
    print("\n================ 敏感性检查：目标图换重采样方式 / 直接用 640×480 ================")
    for how in ("nearest", "bilinear", "area", "pil_bilinear"):
        rgb = imread_rgb(TARGET)
        canvas = letterbox(rgb, args.imgsz, how)
        o, osc, ozp = infer_int8(it, canvas)
        print(f"  320×240 · {how:>12s}: raw_max blue={(int(o[4].max()) - ozp) * osc:.3f}"
              f"  red={(int(o[5].max()) - ozp) * osc:.3f}")
    if TARGET_SRC.exists():
        r = analyze_image(it, TARGET_SRC, args.imgsz, args.thr, "nearest")
        print(f"  640×480 原标注图 · nearest: raw_max blue={r['raw_max_blue']:.3f}"
              f"  red={r['raw_max_red']:.3f}  （letterbox 缩放比不同，分支也不同）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
