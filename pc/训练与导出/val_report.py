#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""val_report.py —— 一个 .pt 在**多份 data.yaml** 上的指标表（含逐类 AP50）

为什么要这个脚本
----------------
上一轮报告的 mAP50（0.9934 / 0.989）是在"只有场地、没有真实干扰"的 val 上算的。
本轮加了硬负样本，val 分布变了，**新旧 mAP 不能直接比**。所以这里对每个模型跑两次：

* `data.yaml`            → 新 val（基线 val + 新硬负样本），看新分布下掉多少
* `data_legacyval.yaml`  → **只有基线原有 val**（和上一轮完全同一批图），
                           和 0.9934 / 0.989 **可以直接对比**

另外逐类报 AP50（`blue_zone` / `red_zone`），因为任务的关键约束是
"假阳性压下去，但**不能牺牲蓝区召回**" —— 逐类 AP50 就是这件事的量化证据。

用法
----
    python pc\\val_report.py --model runs\\zone2_blA2\\weights\\best.pt --imgsz 128 ^
        --data dataset\\zone2_bl_A2\\data.yaml dataset\\zone2_bl_A2\\data_legacyval.yaml
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass

ROOT = next((p for p in [Path(__file__).resolve()] + list(Path(__file__).resolve().parents)
        if (p / "esp32").is_dir()), Path(__file__).resolve().parents[2])   # 项目根（向上找含 esp32 的那一层）


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", required=True)
    ap.add_argument("--data", nargs="+", required=True)
    ap.add_argument("--imgsz", type=int, default=128)
    ap.add_argument("--device", default="0")
    ap.add_argument("--tag", default="")
    ap.add_argument("--out", default="")
    args = ap.parse_args(argv)

    from ultralytics import YOLO

    model = YOLO(args.model)
    names = model.names
    rows = []
    for d in args.data:
        m = model.val(data=str(Path(d).resolve()), imgsz=args.imgsz, device=args.device,
                      plots=False, verbose=False)
        per_cls = {}
        try:
            idx = list(m.box.ap_class_index)
            ap50 = list(m.box.ap50)
            ap = list(m.box.maps)
            for k, i in enumerate(idx):
                per_cls[names.get(int(i), str(i))] = dict(
                    AP50=round(float(ap50[k]), 4) if k < len(ap50) else None,
                    AP50_95=round(float(ap[k]), 4) if k < len(ap) else None)
        except Exception as e:                        # noqa: BLE001
            per_cls = {"error": str(e)}
        rec = dict(data=str(d), model=Path(args.model).name, tag=args.tag,
                   mAP50=round(float(m.box.map50), 5), mAP50_95=round(float(m.box.map), 5),
                   precision=round(float(m.box.mp), 4), recall=round(float(m.box.mr), 4),
                   per_class=per_cls)
        rows.append(rec)
        print(f"[val] {Path(d).name:24s} mAP50={rec['mAP50']:.5f} mAP50-95={rec['mAP50_95']:.5f} "
              f"P={rec['precision']:.4f} R={rec['recall']:.4f} per_class={per_cls}", flush=True)

    if args.out:
        Path(args.out).write_text(json.dumps(rows, ensure_ascii=False, indent=2),
                                  encoding="utf-8")
        print(f"[out] {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
