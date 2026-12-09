# -*- coding: utf-8 -*-
"""compare_board.py —— 板端 [ts] 结果 vs Python（同一张图，逐张对表）

数据来源：
  * 板端：tools\\mk\\board_frames.py 输出的 sim\\ts_host\\board_ts.json
    （固件里跑的**同一份** ts_port.cpp，见 [ts] 日志行）
  * Python：这里现场用 sim\\three_stage.py 解同一批图（参数与固件完全一致）

用法：
    python sim\\ts_host\\compare_board.py
    python sim\\ts_host\\compare_board.py --board sim\\ts_host\\board_ts.json
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image

RV = Path(r"D:\robot_vision")
SIM = RV / "sim"
POSE_LIB = SIM / "pose_lib"
OUT_MD = SIM / "ts_host" / "ALIGN_BOARD.md"

sys.path.insert(0, str(SIM))
import three_stage as TS  # noqa: E402

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass


def stem_of(sd_path: str) -> str:
    """SD 上的名字 → pose_lib 的 stem（去掉 NN_ 前缀和 .jpg）"""
    nm = Path(sd_path).name
    if nm.lower().endswith((".jpg", ".jpeg")):
        nm = nm.rsplit(".", 1)[0]
    if len(nm) > 3 and nm[:2].isdigit() and nm[2] == "_":
        nm = nm[3:]
    return nm


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--board", default=str(SIM / "ts_host" / "board_ts.json"))
    args = ap.parse_args(argv)

    rows_in = json.loads(Path(args.board).read_text(encoding="utf-8"))
    if not rows_in:
        print("[err] board_ts.json 是空的", file=sys.stderr)
        return 2

    cfg = TS.SolverCfg(edge_near=762.05, edge_far=1482.50,
                       pitch_fixed=25.120953639635477,
                       u_bias=0.7385076478503976, use_yaw=True)
    cfg0 = TS.SolverCfg(edge_near=762.05, edge_far=1482.50,
                        pitch_fixed=25.120953639635477,
                        u_bias=0.7385076478503976)

    rows = []
    maxd = dict(phi=0.0, x=0.0, y=0.0)
    n_cmp = 0
    for r in rows_in:
        st = stem_of(r["path"])
        p = POSE_LIB / (st + ".png")
        if not p.is_file():
            print("[warn] 找不到 %s" % p.name, file=sys.stderr)
            continue
        img = np.asarray(Image.open(p).convert("RGB"))
        det = TS.detect(img)
        s = TS.solve_detection(det, cfg0)
        psi = TS.yaw_from_vline(det.v750, s["phi"] or cfg0.pitch_fixed)
        if psi is not None and abs(psi) >= 0.5:
            s = TS.solve_detection(det, cfg, yaw_deg=psi)
        d_phi = d_x = d_y = None
        if s["phi"] is not None and r.get("phi") is not None:
            d_phi = r["phi"] - s["phi"]
            maxd["phi"] = max(maxd["phi"], abs(d_phi))
        if s["x"] is not None and r.get("x") is not None:
            d_x = r["x"] - s["x"]
            maxd["x"] = max(maxd["x"], abs(d_x))
        if s["y"] is not None and r.get("y") is not None:
            d_y = r["y"] - s["y"]
            maxd["y"] = max(maxd["y"], abs(d_y))
        if d_phi is not None or d_y is not None:
            n_cmp += 1
        rows.append(dict(st=st, stage_py=s["stage"], stage_bd=r.get("stage"),
                         phi_py=s["phi"], phi_bd=r.get("phi"), d_phi=d_phi,
                         x_py=s["x"], x_bd=r.get("x"), d_x=d_x,
                         y_py=s["y"], y_bd=r.get("y"), d_y=d_y,
                         psi_bd=r.get("psi"),
                         det_ms=r.get("det_ms"), solve_ms=r.get("solve_ms")))

    bad_stage = [r for r in rows if r["stage_py"] != r["stage_bd"]]

    def fx(v, nd=2):
        return "—" if v is None else ("%.*f" % (nd, v))

    def fd(v, nd=2):
        return "—" if v is None else ("%+.*f" % (nd, v))

    det = [r["det_ms"] for r in rows if r["det_ms"]]
    sol = [r["solve_ms"] for r in rows if r["solve_ms"]]
    lines = []
    lines.append("# 板端 ↔ Python 三阶段解算对齐表（同一份 ts_port.cpp 跑在 ESP32-S3 上）\n")
    lines.append("- 板端：`ts <SD 上的 jpg>` → 固件 `tsRunOnRgb()`（**就是 PC 上对过表的那份 "
                 "`ts_port.cpp`**）")
    lines.append("- Python：`sim/three_stage.py`，参数完全一致（padnear=762.05、padfar=1482.50、"
                 "tspitch=25.120954、ubias=0.738508）")
    lines.append("- 两边都走**两遍解算**（先 yaw=0，再用 V750 自估的 ψ 重解）\n")
    lines.append("## 1. 最大差异\n")
    lines.append("| 量 | 最大 \\|Δ\\| |")
    lines.append("| --- | --- |")
    lines.append("| φ 俯角 | %.4f° |" % maxd["phi"])
    lines.append("| x 横向 | %.2f mm |" % maxd["x"])
    lines.append("| y 纵向 | %.2f mm |" % maxd["y"])
    lines.append("")
    lines.append("- 参与对比 %d / %d 张；阶段判定不一致 %d 张"
                 % (n_cmp, len(rows), len(bad_stage)))
    if bad_stage:
        for r in bad_stage[:10]:
            lines.append("  - `%s`：Python=%s 板端=%s" % (r["st"], r["stage_py"], r["stage_bd"]))
    if det:
        lines.append("- 板端耗时：检测 中位 %.1f ms / 最大 %.1f ms；"
                     "解算 中位 %.2f ms / 最大 %.2f ms"
                     % (float(np.median(det)), max(det),
                        float(np.median(sol)) if sol else 0, max(sol) if sol else 0))
    lines.append("")
    lines.append("## 2. 逐张对比\n")
    lines.append("| # | 图 | 阶段(Py/板) | φ Py | φ 板 | Δφ | x Py | x 板 | Δx | "
                 "y Py | y 板 | Δy |")
    lines.append("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |")
    for i, r in enumerate(rows, 1):
        lines.append("| %d | `%s` | %s/%s | %s | %s | %s | %s | %s | %s | %s | %s | %s |"
                     % (i, r["st"], r["stage_py"], r["stage_bd"],
                        fx(r["phi_py"], 3), fx(r["phi_bd"], 3), fd(r["d_phi"], 4),
                        fx(r["x_py"], 1), fx(r["x_bd"], 1), fd(r["d_x"], 2),
                        fx(r["y_py"], 1), fx(r["y_bd"], 1), fd(r["d_y"], 2)))
    lines.append("")
    OUT_MD.write_text("\n".join(lines), encoding="utf-8")
    print("[board-align] 最大差异 phi=%.4f°  x=%.2f mm  y=%.2f mm  (n=%d, stage_bad=%d)"
          % (maxd["phi"], maxd["x"], maxd["y"], n_cmp, len(bad_stage)))
    print("[board-align] -> %s" % OUT_MD)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
