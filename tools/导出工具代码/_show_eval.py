#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""_show_eval.py —— 打印 lit_eval.py 的 json 里指定图的原始分数（排障用）"""
import json
import sys
from pathlib import Path

ROOT = next((p for p in [Path(__file__).resolve()] + list(Path(__file__).resolve().parents)
        if (p / "esp32").is_dir()), Path(__file__).resolve().parents[2])   # 项目根（向上找含 esp32 的那一层）
js = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "runs" / "lit" / "eval_lit_3way.json"
want = sys.argv[2:] or None
rows = json.loads(Path(js).read_text(encoding="utf-8"))
for r in rows:
    print(f"=== {r['model']} / {r['resample']} ===")
    print(f"{'图':32s} {'blue':>6} {'rawB':>6} {'red':>6} {'rawR':>6}")
    for i in r["images"]:
        if want and i["image"] not in want:
            continue
        print(f"{i['image']:32s} {i['blue']:6.3f} {i['raw_blue']:6.3f} "
              f"{i['red']:6.3f} {i['raw_red']:6.3f}")
    print()
