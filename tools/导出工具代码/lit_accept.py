#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""lit_accept.py —— ⑤ 板端逐图验收（走固件自带的 `u` 上传推理，先读后写）

和 tools\\board_accept.py 的分工
------------------------------
`board_accept.py` 只管"把图喂进去、把 `[u] det` 抓回来"，串口只开一次（反复开关会因
DTR/RTS 把 ESP32-S3 复位，实测第一张就 timeout）。本脚本复用它的 `push_one/wait_ready`，
另外多做四件事：

1. **统一成 320×240**：固件 `jpegDims()` 只接受 320×240（不是这个尺寸直接拒绝并回
   `[u] 尺寸 WxH，只接受 320x240`）。所以先把每张源图缩到 QVGA 再喂 —— 这也正是板端
   真实工作分辨率（OV3660 QVGA 采集）。
2. 按任务书的表头出表：`| 图 | 蓝类 conf | 是否出框 | 红类 conf |`。
3. **对照验收线**（不是板端门限）：含蓝区的图 blue ≥ 0.5 且出框；`field_live.jpg` 的
   blue 不低于 0.85；5 张背景图不能有蓝假阳。板端 `CONF_MIN_BLUE=0.35` 一个字都没改。
4. 落到 `runs\\lit\\accept_report.md` + `runs\\lit\\accept.json`（Python 写，utf-8）。

用法
----
    .venv\\Scripts\\python.exe tools\\lit_accept.py --tag lit_v1
    .venv\\Scripts\\python.exe tools\\lit_accept.py --only runs\\field_live.jpg   # 单张
"""

from __future__ import annotations

import argparse
import json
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
sys.path.insert(0, str(ROOT / "tools"))
import board_accept as BA  # noqa: E402  复用它的单会话串口协议

BLUE_ACCEPT = 0.50          # 任务书验收线（板端门限仍是 0.35，没动）
FIELD_LIVE_MIN = 0.85
BG_IMAGES = ["camera_proof.jpg", "infer_test.jpg", "pads_now.jpg", "blue_check.jpg",
             "mirror_fixed.jpg"]
TARGET = (320, 240)


def imread(path: Path) -> np.ndarray:
    img = cv2.imdecode(np.fromfile(str(path), dtype=np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        raise IOError(f"读不了图：{path}")
    return img


def to_qvga(src: Path, dst: Path, q: int = 88) -> Path:
    img = imread(src)
    if (img.shape[1], img.shape[0]) != TARGET:
        img = cv2.resize(img, TARGET, interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), q])
    if not ok:
        raise IOError(f"JPEG 编码失败：{src}")
    buf.tofile(str(dst))
    return dst


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="板端逐图验收")
    ap.add_argument("--port", default="COM4")
    ap.add_argument("--tag", default="lit")
    ap.add_argument("--dir", default=str(ROOT / "runs" / "shots" / "决策训练素材"))
    ap.add_argument("--only", nargs="*", default=[], help="只测这几张（相对 ROOT 或绝对）")
    ap.add_argument("--qvga-dir", default=str(ROOT / "runs" / "lit" / "accept_qvga"))
    ap.add_argument("--boot-wait", type=float, default=30.0)
    ap.add_argument("--json", default="")
    ap.add_argument("--md", default="")
    args = ap.parse_args(argv)

    # ---- 组装图清单：决策训练素材全部 + 回归 6 张 ----
    if args.only:
        srcs = [Path(p) if Path(p).is_absolute() else ROOT / p for p in args.only]
    else:
        srcs = sorted(Path(args.dir).glob("*.jpg"))
        srcs += [ROOT / "runs" / n for n in ["field_live.jpg"] + BG_IMAGES]
    srcs = [p for p in srcs if p.exists()]
    if not srcs:
        raise SystemExit("没有图")

    qdir = Path(args.qvga_dir)
    qdir.mkdir(parents=True, exist_ok=True)
    paths = []
    for p in srcs:
        paths.append(to_qvga(p, qdir / f"{p.parent.name}_{p.stem}.jpg".replace(" ", "_")))
    print(f"[accept] {len(paths)} 张 → 已统一成 320×240（{qdir}）", flush=True)

    import serial
    sp = serial.Serial(args.port, 115200, timeout=0.3, write_timeout=8.0)
    try:
        sp.dtr = False
        sp.rts = False
    except Exception:
        pass
    rows = []
    try:
        if not BA.wait_ready(sp, args.boot_wait):
            print("[warn] 没看到 yolo ready，仍然继续", flush=True)
        for src, p in zip(srcs, paths):
            dets, res, dec, lines = BA.push_one(sp, p)
            best = {}
            for d in dets or []:
                k = BA.CLS[d["cls"]]
                if k not in best or d["conf"] > best[k]["conf"]:
                    best[k] = d
            bb = round(best["blue"]["conf"], 3) if "blue" in best else 0.0
            rr = round(best["red"]["conf"], 3) if "red" in best else 0.0
            rows.append(dict(image=src.name, blue=bb, blue_box="blue" in best,
                             red=rr, red_box="red" in best,
                             n=(res or {}).get("n"), infer_ms=(res or {}).get("infer_ms"),
                             dec_ms=(res or {}).get("dec_ms"),
                             box_blue=best.get("blue", {}).get("box"),
                             box_red=best.get("red", {}).get("box"),
                             lines=lines))
            print(f"[{src.name:28s}] 蓝 {bb:.3f} {'Y' if 'blue' in best else '-'}   "
                  f"红 {rr:.3f} {'Y' if 'red' in best else '-'}   "
                  f"n={rows[-1]['n']} infer={rows[-1]['infer_ms']}ms", flush=True)
            time.sleep(0.3)
    finally:
        sp.close()

    # ---- 判定 ----
    def is_bg(n):
        return n in BG_IMAGES

    def is_field(n):
        return n == "field_live.jpg"

    fails = []
    for r in rows:
        n = r["image"]
        if is_field(n):
            if r["blue"] < FIELD_LIVE_MIN:
                fails.append(f"{n}: field_live 回归 blue={r['blue']:.3f} < {FIELD_LIVE_MIN}")
            continue
        if is_bg(n):
            if r["blue_box"] or r["blue"] > 0:
                fails.append(f"{n}: 背景图出现蓝假阳 blue={r['blue']:.3f}")
            continue
        if r["blue"] < BLUE_ACCEPT or not r["blue_box"]:
            fails.append(f"{n}: blue={r['blue']:.3f} 出框={r['blue_box']}")

    # ---- 出表 ----
    md = [f"# 板端逐图验收 · {args.tag}", "",
          f"- 时间：{time.strftime('%Y-%m-%d %H:%M:%S')}  串口 {args.port}",
          f"- 协议：`u <nbytes>` 上传 320×240 JPEG → 固件解一帧 + 跑一次推理 → `[u] det`",
          f"- 验收线：含蓝图 **blue ≥ {BLUE_ACCEPT} 且出框**；`field_live.jpg` blue ≥ "
          f"{FIELD_LIVE_MIN}；5 张背景图**无蓝假阳**。板端 `CONF_MIN_BLUE=0.35` 未改动。", "",
          "| 图 | 蓝类 conf | 是否出框 | 红类 conf | 备注 |", "|---|---|---|---|---|"]
    for r in rows:
        note = ""
        if is_bg(r["image"]):
            note = "背景图（要求无蓝）"
        elif is_field(r["image"]):
            note = "回归基线"
        md.append(f"| `{r['image']}` | {r['blue']:.3f} | {'✅' if r['blue_box'] else '—'} | "
                  f"{r['red']:.3f} | {note} |")
    md += ["", f"## 结论：{'全部通过 ✅' if not fails else '有未通过项 ❌'}", ""]
    md += [f"- ❌ {f}" for f in fails] or ["- 全部满足验收线"]

    md_p = Path(args.md) if args.md else ROOT / "runs" / "lit" / f"accept_report_{args.tag}.md"
    md_p.parent.mkdir(parents=True, exist_ok=True)
    md_p.write_text("\n".join(md) + "\n", encoding="utf-8")

    js_p = Path(args.json) if args.json else ROOT / "runs" / "lit" / f"accept_{args.tag}.json"
    js_p.write_text(json.dumps(dict(tag=args.tag, port=args.port, rows=rows, fails=fails),
                               ensure_ascii=False, indent=2), encoding="utf-8")
    print("\n".join(md))
    print(f"\n[md] {md_p}\n[json] {js_p}")
    return 0 if not fails else 2


if __name__ == "__main__":
    raise SystemExit(main())
