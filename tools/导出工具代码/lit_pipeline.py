#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""lit_pipeline.py —— 一条命令跑完全链（用户往 `决策训练素材` 里加照片后的标准动作）

    .venv\\Scripts\\python.exe tools\\lit_pipeline.py

它按顺序做 8 步，每步都是独立可重跑的子命令，任何一步失败就停在那里并打印原因：

| # | 步骤 | 产物 |
|---|---|---|
| 1 | 量真实蓝分布（①） | `runs\\lit\\blue_stats.{json,md}` |
| 2 | 真实照片伪标签（②） | `dataset\\zone2_lit_real\\`、`runs\\label_check\\` |
| 3 | 真实照片光度扩样（②） | `dataset\\zone2_lit_real_aug\\` |
| 4 | 按实测色渲染合成集（③） | `runs\\zone2_lit_raw\\`（Blender） |
| 5 | 后处理 + 色度守护（③） | `dataset\\zone2_lit_synth\\` |
| 6 | 合并 + 训练 128 + 导出全整数 int8（④） | `weights\\zone2_lit_full.tflite` |
| 7 | 分组卷积手术（④） | `weights\\zone2_lit.tflite` |
| 8 | 打包进固件（④） | `esp32\\zone2_nav\\zone2_model_data.cpp` |

可选（不在默认流程里，因为要动硬件）：
    --push-sd     步骤 9：`sd_bringup.py --step push:weights\\zone2_lit.tflite` 推到 SD
    --flash       步骤 10：`sd_bringup.py --flash`（编译到 esp32\\build_sd_own + 烧录）
    --accept      步骤 11：板端逐图验收（`tools\\lit_accept.py`）

常用组合
--------
    # 只加了照片、还没想重训：只重算 ①②（看新照片的色度是否还在范围内）
    .venv\\Scripts\\python.exe tools\\lit_pipeline.py --steps 1 2

    # 照片加够了，重训一版（跳过渲染，复用已有渲染图，省 15 分钟）
    .venv\\Scripts\\python.exe tools\\lit_pipeline.py --skip-render

    # 全流程 + 上板 + 验收
    .venv\\Scripts\\python.exe tools\\lit_pipeline.py --push-sd --flash --accept
"""

from __future__ import annotations

import argparse
import subprocess
import sys
import time
from pathlib import Path

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass

ROOT = next((p for p in [Path(__file__).resolve()] + list(Path(__file__).resolve().parents)
        if (p / "esp32").is_dir()), Path(__file__).resolve().parents[2])   # 项目根（向上找含 esp32 的那一层）
PY = str(ROOT / ".venv" / "Scripts" / "python.exe")
BLENDER = r"D:\blender\blender-5.2.3-windows-x64\blender.exe"
PHOTO_DIR = r"runs\shots\决策训练素材"


def run(cmd: list[str], title: str) -> None:
    print("\n" + "=" * 78)
    print(f"### {title}")
    print("  " + " ".join(cmd))
    print("=" * 78, flush=True)
    t0 = time.time()
    p = subprocess.run(cmd, cwd=str(ROOT))
    dt = time.time() - t0
    if p.returncode != 0:
        raise SystemExit(f"[FAIL] {title} 返回 {p.returncode}（耗时 {dt:.0f}s）")
    print(f"[OK] {title}  {dt:.0f}s", flush=True)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="lit 全流程一条命令")
    ap.add_argument("--steps", nargs="*", type=int, default=[1, 2, 3, 4, 5, 6, 7, 8])
    ap.add_argument("--photos", default=PHOTO_DIR)
    ap.add_argument("--count", type=int, default=900, help="Blender 渲染张数（步骤 4）")
    ap.add_argument("--copies", type=int, default=2, help="每张渲染图出几个光度变体（步骤 5）")
    ap.add_argument("--real-copies", type=int, default=12, help="每张真实照片扩几张（步骤 3）")
    ap.add_argument("--epochs", type=int, default=40)
    ap.add_argument("--seed", type=int, default=31)
    ap.add_argument("--skip-render", action="store_true", help="跳过步骤 4（复用已有渲染图）")
    ap.add_argument("--push-sd", action="store_true")
    ap.add_argument("--flash", action="store_true")
    ap.add_argument("--accept", action="store_true")
    ap.add_argument("--tag", default="lit")
    args = ap.parse_args(argv)

    steps = set(args.steps)
    t_all = time.time()

    if 1 in steps:
        run([PY, r"tools\lit_blue_stats.py", "--dir", args.photos], "① 量真实蓝分布")
    if 2 in steps:
        # --val-ratio 0：20 张实拍**全部进训练集**。实测把 022723 划进 val 之后它在板端只有
        # 0.000（模型没见过它），改成全进训练后升到 0.461。真实效果由板端验收判定。
        run([PY, r"tools\lit_pseudo_labels.py", "--dir", args.photos, "--val-ratio", "0"],
            "② 真实照片伪标签")
    if 3 in steps:
        run([PY, r"tools\lit_real_aug.py", "--copies", str(args.real_copies)],
            "②b 真实照片光度扩样")
    if 4 in steps and not args.skip_render:
        run([BLENDER, "-b", "-P", r"tools\blender_zone2_lit.py", "--",
             "--out", str(ROOT / "runs" / "zone2_lit_raw"), "--count", str(args.count),
             "--seed", str(args.seed), "--paper-frac", "0.6"], "③ 渲染合成集（Blender）")
    if 5 in steps:
        run([PY, r"pc\数据合成与标注\lit_post.py", "--copies", str(args.copies)], "③b 后处理 + 色度守护")
    if 6 in steps:
        run([PY, r"pc\训练与导出\train_lit.py", "--epochs", str(args.epochs), "--tag", args.tag],
            "④ 合并 + 训练 128 + 导出全整数 int8")
    if 7 in steps:
        run([PY, r"pc\训练与导出\fix_depthwise.py",
             "--src", str(ROOT / "视觉模型V2.0（增强蓝色识别）" / "zone2_lit_full.tflite"),
             "--out", str(ROOT / "视觉模型V2.0（增强蓝色识别）" / "zone2_lit.tflite"),
             "--tag", args.tag], "④b 分组卷积 → DEPTHWISE_CONV_2D")
    if 8 in steps:
        run([PY, r"pc\训练与导出\pack_model.py",
             "--model", str(ROOT / "视觉模型V2.0（增强蓝色识别）" / "zone2_lit.tflite"),
             "--cpp", str(ROOT / "esp32" / "zone2_nav" / "zone2_model_data.cpp"),
             "--header", str(ROOT / "esp32" / "zone2_nav" / "zone2_model_data.h")],
            "④c 打包进固件（zone2_model_data.cpp）")

    if args.push_sd:
        run([PY, r"tools\sd_bringup.py",
             "--step", "push:视觉模型V2.0（增强蓝色识别）\\zone2_lit.tflite",
             "--out", str(ROOT / "runs" / "lit" / "sd_push.txt"),
             "--json", str(ROOT / "runs" / "lit" / "sd_push.json")],
            "⑤ 推到 SD（板上优先用 SD 模型，必须和内置一致）")
    if args.flash:
        run([PY, r"tools\sd_bringup.py", "--flash",
             "--out", str(ROOT / "runs" / "lit" / "flash.txt")],
            "⑤b 编译到 esp32\\build_sd_own + 烧录 COM4")
    if args.accept:
        run([PY, r"tools\lit_accept.py", "--tag", args.tag], "⑤c 板端逐图验收")

    print(f"\n[pipeline] 全部完成，总耗时 {(time.time() - t_all) / 60:.1f} 分钟")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
