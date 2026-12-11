#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""lit_eval.py —— 在 PC 上**逐像素复刻板端预处理**，比较模型 / 重采样方式（不烧板也能迭代）

为什么要有它
------------
板端 `run()` 的输入链是固定的：
    JPEG 320×240 解码 → 等比 letterbox 到 128×128（灰边 114，scale=0.4，上下各 16 行）
    → 量化 int8（scale=1/255, zp=-128）→ Invoke → 取 [1,6,N]，rows=cx,cy,w,h,c0,c1
    → 蓝类阈值 0.35 / 红类 0.45 → 贪心同类 NMS（IoU 0.45）
只要这里逐条对上，PC 上的数字就能**预测**板端 `[u] det` 的结果；烧板只用来做最终验收。

`--resample` 三档对应三种重采样：
    nearest   老固件（`sx=(int)(x/s)`）
    area      新固件（面积加权 box，等价 cv2.INTER_AREA）
    bilinear  ultralytics 训练时的 letterbox（cv2.INTER_LINEAR）

用法
----
    .venv\\Scripts\\python.exe tools\\lit_eval.py --model weights\\zone2_lit.tflite \\
        --dir runs\\shots\\决策训练素材
    .venv\\Scripts\\python.exe tools\\lit_eval.py --model A --model B --resample area nearest \\
        runs\\field_live.jpg runs\\camera_proof.jpg ...
"""

from __future__ import annotations

import argparse
import json
import math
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
NAMES = {0: "blue", 1: "red"}
CONF_MIN_BLUE = 0.35
CONF_MIN_RED = 0.45
NMS_IOU = 0.45
MAX_DET = 8
PAD_VAL = 114
TARGET = (320, 240)          # 板端采集/上传分辨率（固件 jpegDims 只接受 320×240）
CV_INTERP = {"nearest": cv2.INTER_NEAREST, "area": cv2.INTER_AREA,
             "bilinear": cv2.INTER_LINEAR}


def imread_rgb(path: Path) -> np.ndarray:
    buf = np.fromfile(str(path), dtype=np.uint8)
    bgr = cv2.imdecode(buf, cv2.IMREAD_COLOR)
    if bgr is None:
        raise IOError(f"读不了图：{path}")
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)


def to_qvga(rgb: np.ndarray) -> np.ndarray:
    """板端拿到的是 320×240 JPEG；这里按同一尺寸/插值复刻（640×480 的输入先缩下来）。"""
    if (rgb.shape[1], rgb.shape[0]) == TARGET:
        return rgb
    return cv2.resize(rgb, TARGET, interpolation=cv2.INTER_AREA)


def letterbox(rgb: np.ndarray, in_w: int, how: str):
    h, w = rgb.shape[:2]
    s = min(in_w / w, in_w / h)
    nw, nh = int(round(w * s)), int(round(h * s))
    small = cv2.resize(rgb, (nw, nh), interpolation=CV_INTERP[how])
    canvas = np.full((in_w, in_w, 3), PAD_VAL, np.uint8)
    ox, oy = (in_w - nw) // 2, (in_w - nh) // 2
    canvas[oy:oy + nh, ox:ox + nw] = small
    return canvas, (s, ox, oy, nw, nh)


def load(model: Path):
    import ai_edge_litert.interpreter as litert
    it = litert.Interpreter(model_path=str(model))
    it.allocate_tensors()
    return it


def infer(it, canvas: np.ndarray, in_w: int):
    """复刻固件 decode()：按类阈值 + 贪心同类 NMS，返回 (dets, raw_max_per_class)。"""
    inp, out = it.get_input_details()[0], it.get_output_details()[0]
    in_scale, in_zp = inp["quantization"]
    out_scale, out_zp = out["quantization"]
    q = np.clip(np.round(canvas.astype(np.float32) / 255.0 / in_scale) + in_zp,
                -128, 127).astype(np.int8)
    it.set_tensor(inp["index"], q[None])
    it.invoke()
    o = it.get_tensor(out["index"])[0].copy()          # [6, N] int8
    rows, S = o.shape
    f = lambda v: (float(v) - out_zp) * out_scale
    raw_max = [f(o[4, :].max()), f(o[5, :].max())] if rows >= 6 else [0.0, 0.0]

    thrQ = [int(math.ceil(CONF_MIN_BLUE / out_scale)) + out_zp,
            int(math.ceil(CONF_MIN_RED / out_scale)) + out_zp]
    dets = []
    while len(dets) < MAX_DET:
        cand = o[4:6].max(axis=0).astype(np.int32)
        i = int(cand.argmax())
        cls = int(np.argmax(o[4:6, i]))
        if o[4 + cls, i] < thrQ[cls] or o[4 + cls, i] <= -128:
            break
        conf = f(o[4 + cls, i])
        cx, cy, bw, bh = (f(o[k, i]) for k in range(4))     # 归一化到 in_w
        x0, y0 = (cx - bw / 2) * in_w, (cy - bh / 2) * in_w
        x1, y1 = (cx + bw / 2) * in_w, (cy + bh / 2) * in_w
        dets.append(dict(cls=cls, conf=round(conf, 3),
                         box=[round(v, 1) for v in (x0, y0, x1, y1)]))
        # 同类抑制：把 IoU 超阈的 anchor 分数抹掉
        for j in range(S):
            if o[4 + cls, j] <= -128:
                continue
            jx, jy, jw, jh = (f(o[k, j]) for k in range(4))
            bx0, by0 = (jx - jw / 2) * in_w, (jy - jh / 2) * in_w
            bx1, by1 = (jx + jw / 2) * in_w, (jy + jh / 2) * in_w
            ix0, iy0 = max(x0, bx0), max(y0, by0)
            ix1, iy1 = min(x1, bx1), min(y1, by1)
            iw, ih = max(0.0, ix1 - ix0), max(0.0, iy1 - iy0)
            inter = iw * ih
            uni = (x1 - x0) * (y1 - y0) + (bx1 - bx0) * (by1 - by0) - inter
            if uni > 0 and inter / uni > NMS_IOU:
                o[4 + cls, j] = -128
    return dets, raw_max


def collect(paths: list[str], dirs: list[str], glob: str) -> list[Path]:
    out = []
    for d in dirs:
        dp = Path(d)
        if not dp.is_absolute():
            dp = ROOT / dp
        out += sorted(dp.glob(glob))
    for p in paths:
        pp = Path(p)
        out.append(pp if pp.is_absolute() else ROOT / pp)
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="板端预处理复刻评估")
    ap.add_argument("--model", nargs="+", required=True)
    ap.add_argument("--resample", nargs="+", default=["area"],
                    choices=list(CV_INTERP), help="可给多个做对照")
    ap.add_argument("--dir", action="append", default=[],
                    help="图片目录（可重复给；用 append 是为了不吃掉位置参数）")
    ap.add_argument("--glob", default="*.jpg")
    ap.add_argument("--json", default="")
    ap.add_argument("images", nargs="*")
    args = ap.parse_args(argv)

    paths = collect(args.images, args.dir, args.glob)
    if not paths:
        raise SystemExit("没有输入图")
    print(f"[eval] {len(paths)} 张图，{len(args.model)} 个模型 × {len(args.resample)} 种重采样")

    rows = []
    for mp in args.model:
        mpath = Path(mp) if Path(mp).is_absolute() else ROOT / mp
        it = load(mpath)
        in_w = int(it.get_input_details()[0]["shape"][1])
        for how in args.resample:
            key = f"{mpath.stem}|{how}"
            print(f"\n### 模型 {mpath.name}  重采样 {how}  输入 {in_w}")
            print(f"{'图':34s} {'蓝conf':>7} {'蓝框':>4} {'红conf':>7} {'红框':>4}")
            rec = dict(model=mpath.name, resample=how, input=in_w, images=[])
            for p in paths:
                rgb = to_qvga(imread_rgb(p))
                canvas, _lb = letterbox(rgb, in_w, how)
                dets, raw = infer(it, canvas, in_w)
                best = {}
                for d in dets:
                    k = NAMES[d["cls"]]
                    if k not in best or d["conf"] > best[k]["conf"]:
                        best[k] = d
                bb = best.get("blue", {}).get("conf", 0.0)
                rr = best.get("red", {}).get("conf", 0.0)
                print(f"{p.name:34s} {bb:7.3f} {('Y' if 'blue' in best else '-'):>4} "
                      f"{rr:7.3f} {('Y' if 'red' in best else '-'):>4}")
                rec["images"].append(dict(image=p.name, blue=round(bb, 3),
                                          blue_box="blue" in best, red=round(rr, 3),
                                          red_box="red" in best,
                                          raw_blue=round(raw[0], 3), raw_red=round(raw[1], 3)))
            rows.append(rec)

    if args.json:
        jp = Path(args.json)
        jp.parent.mkdir(parents=True, exist_ok=True)
        jp.write_text(json.dumps(rows, ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"\n[json] {jp}")

    # ---- 汇总：谁过 0.5、谁不过 ----
    print("\n===== 汇总（蓝 conf，门限 0.5 是本次验收线；板端门限仍是 0.35）=====")
    for rec in rows:
        ok = [i["image"] for i in rec["images"] if i["blue"] >= 0.5]
        bad = [(i["image"], i["blue"]) for i in rec["images"] if i["blue"] < 0.5]
        print(f"{rec['model']:26s} {rec['resample']:>8s}  过 {len(ok)}/{len(rec['images'])}"
              + (f"   未过: {', '.join(f'{n}({c:.2f})' for n, c in bad)}" if bad else ""))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
