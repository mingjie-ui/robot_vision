#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""lit_lb_compare.py —— 把 lit_eval.py 的 json 拼成「letterbox 改动前后」对照表

为什么用 raw_blue 而不是出框 conf：conf 是**过阈值后**的数，一堆图都在阈值以下被截成
0.000，看不出重采样方式的影响；raw_blue 是蓝类在所有 anchor 上的最大原始分数
（= 板端 `decode()` 里 `o[4,:].max()` 反量化后的值），对重采样最敏感。

用法
----
    .venv\\Scripts\\python.exe tools\\lit_lb_compare.py ^
        --before runs\\lit\\eval_site_3way.json --after runs\\lit\\eval_lit_3way.json ^
        --md runs\\lit\\letterbox_compare.md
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


def index(js: Path) -> dict:
    """(model, resample) → {image: rec}"""
    rows = json.loads(Path(js).read_text(encoding="utf-8"))
    out = {}
    for rec in rows:
        out[(rec["model"], rec["resample"])] = {i["image"]: i for i in rec["images"]}
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--before", required=True)
    ap.add_argument("--after", required=True)
    ap.add_argument("--md", default="")
    a = ap.parse_args(argv)

    before, after = index(Path(a.before)), index(Path(a.after))
    models = sorted({k[0] for k in before} | {k[0] for k in after})
    hows = ["nearest", "bilinear", "area"]
    imgs = sorted({i for m in models for h in hows
                   for i in list(before.get((m, h), {})) + list(after.get((m, h), {}))})

    lines = ["| 图 | 模型 | nearest | bilinear | area(新固件) | area−nearest |",
             "|---|---|---|---|---|---|"]
    md_rows = []
    for m in models:
        for img in imgs:
            vals = []
            for h in hows:
                src = before if (m, h) in before else after
                r = src.get((m, h), {}).get(img)
                vals.append(None if r is None else r.get("raw_blue"))
            if all(v is None for v in vals):
                continue
            d = None if (vals[0] is None or vals[2] is None) else vals[2] - vals[0]
            lines.append("| `{}` | {} | {} | {} | {} | {} |".format(
                img, m.replace("zone2_int8_full_128.", "").replace(".tflite", ""),
                *[("—" if v is None else f"{v:.3f}") for v in vals],
                ("—" if d is None else f"{d:+.3f}")))
            md_rows.append((m, img, vals, d))

    print("\n".join(lines))
    # 统计：area vs nearest 的平均差
    print("\n===== area − nearest（raw_blue）汇总 =====")
    for m in models:
        ds = [r[3] for r in md_rows if r[0] == m and r[3] is not None]
        if not ds:
            continue
        print(f"{m}: n={len(ds)}  平均 {sum(ds)/len(ds):+.4f}  "
              f"最大 {max(ds):+.3f}  最小 {min(ds):+.3f}  "
              f"变好 {sum(1 for x in ds if x > 0.005)} / 变差 {sum(1 for x in ds if x < -0.005)}")

    if a.md:
        mp = Path(a.md)
        mp.parent.mkdir(parents=True, exist_ok=True)
        mp.write_text("\n".join(lines) + "\n", encoding="utf-8")
        print(f"\n[md] {mp}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
