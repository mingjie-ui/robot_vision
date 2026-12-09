# -*- coding: utf-8 -*-
"""virtual_analysis.py —— 虚拟闭环的**归因分析**（报告 §5/§6 的数字都来自这里）

三件事：
  1. 逐张比"真模型 bbox"和"几何投影 bbox"：上边差几像素、换算成 yest 差多少 mm
     （回答"感知损失到底来自哪里"）
  2. 统计闭环里 yest 的系统偏差（按距离分段）
  3. 终点 |e| 与真实 R5 的关系（回答"e_max 收紧到 0.20 有没有必要"）

用法
----
    .venv\\Scripts\\python.exe sim\\virtual_analysis.py
产物：sim\\_virtual_analysis.json + 控制台表
"""

from __future__ import annotations

import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
for _p in (HERE, os.path.join(ROOT, "tools")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import geometry as G
from geometry import Pose, Camera
import virtual_loop as V

OUT = os.path.join(HERE, "_virtual_analysis.json")


def main() -> int:
    mc = json.load(open(os.path.join(HERE, "_virtual_results.json"), "r", encoding="utf-8"))
    cache = json.load(open(os.path.join(HERE, "pose_lib", "_dets.json"), "r",
                          encoding="utf-8"))
    idx = json.load(open(os.path.join(HERE, "pose_lib", "index.json"), "r",
                         encoding="utf-8"))
    meta = idx["meta"]
    cam = Camera(meta["cam_h_mm"], meta["pitch_deg"])
    res = {}

    # ---------- 1) 模型 bbox vs 几何投影（只算主网格 normal） ----------
    rows = []
    for k, e in idx["poses"].items():
        if e["light"] != "normal" or abs(e["yaw"]) > 20.0:
            continue
        if not (-20.0 <= e["x"] <= 1520.0 and -20.0 <= e["y"] <= 1520.0):
            continue
        pv = G.pad_view(Pose(e["x"], e["y"], e["yaw"]), G.BLUE_RECT, cam, "blue")
        dets = [d for d in cache.get(k, []) if d["cls"] == "blue" and d["conf"] >= 0.35]
        if pv is None or not dets or pv.vis_frac < 0.02:
            continue
        m = max(dets, key=lambda d: d["conf"])
        rows.append(dict(
            key=k, x=e["x"], y=e["y"], yaw=e["yaw"], vis=pv.vis_frac,
            top_geo=pv.bbox[1] / 240.0, top_model=m["box"][1] / 240.0,
            btm_geo=pv.bbox[3] / 240.0, btm_model=m["box"][3] / 240.0,
            yest_geo=G.est_y_from_row(cam, pv.bbox[1] / 240.0, 1500.0),
            yest_model=G.est_y_from_row(cam, m["box"][1] / 240.0, 1500.0),
            yest_model_near=G.est_y_from_row(cam, m["box"][3] / 240.0, 750.0),
            conf=m["conf"]))
    if rows:
        dtop = np.array([(r["top_geo"] - r["top_model"]) * 240.0 for r in rows])
        dyest = np.array([r["yest_model"] - r["y"] for r in rows])
        dyest_near = np.array([r["yest_model_near"] - r["y"] for r in rows])
        per_px = []
        for r in rows:
            d = r["yest_geo"] - r["y"]
            per_px.append((r["yest_model"] - r["yest_geo"]) / max(1e-6, (r["top_geo"] - r["top_model"]) * 240.0))
        res["bbox"] = dict(
            n=len(rows),
            top_bias_px_median=float(np.median(dtop)),
            top_bias_px_mean=float(np.mean(dtop)),
            abs_top_bias_px_median=float(np.median(np.abs(dtop))),
            yest_err_median=float(np.median(dyest)),
            yest_err_mean=float(np.mean(dyest)),
            yest_err_p10=float(np.percentile(dyest, 10)),
            yest_err_p90=float(np.percentile(dyest, 90)),
            yest_near_err_median=float(np.median(dyest_near)),
            yest_near_err_p10=float(np.percentile(dyest_near, 10)),
            yest_near_err_p90=float(np.percentile(dyest_near, 90)),
            mm_per_px_top_median=float(np.median(per_px)),
        )
        print("== 模型 bbox vs 几何投影（蓝色，主网格 normal，n=%d）" % len(rows))
        print("  上边偏差（模型比几何高多少像素）中位 %+.1f px / 绝对中位 %.1f px"
              % (res["bbox"]["top_bias_px_median"], res["bbox"]["abs_top_bias_px_median"]))
        print("  远边反推 yest 误差：中位 %+.0f mm（P10 %+.0f / P90 %+.0f），≈ %.1f mm/px"
              % (res["bbox"]["yest_err_median"], res["bbox"]["yest_err_p10"],
                 res["bbox"]["yest_err_p90"], res["bbox"]["mm_per_px_top_median"]))
        print("  近边反推 yest 误差：中位 %+.0f mm（P10 %+.0f / P90 %+.0f）"
              % (res["bbox"]["yest_near_err_median"], res["bbox"]["yest_near_err_p10"],
                 res["bbox"]["yest_near_err_p90"]))
    res["bbox_rows"] = rows

    # ---------- 2) 闭环里 yest 的系统偏差（按距离分段） ----------
    shots = []
    for tag, runs in (("mc", (mc.get("mc") or {}).get("runs") or []),
                      ("edge", mc.get("edges") or [])):
        for r in runs:
            for s in r.get("photo_log") or []:
                if s.get("has_blue"):
                    shots.append(dict(src=tag, name=r["name"], y=s["y"], yest=s["yest"],
                                      e=s["e"], key=s["key"], light=s["light"]))
    res["shots"] = shots
    err = np.array([s["yest"] - s["y"] for s in shots]) if shots else np.array([0.0])
    res["yest_bias"] = dict(n=len(shots), median=float(np.median(err)),
                            mean=float(np.mean(err)),
                            frac_over_100=float(np.mean(np.abs(err) > 100.0)))
    print("\n== 闭环里 yest 偏差（%d 张有蓝的照片）" % len(shots))
    print("  中位 %+.0f mm / 均值 %+.0f mm / |偏差|>100mm 占 %.0f%%"
          % (res["yest_bias"]["median"], res["yest_bias"]["mean"],
             res["yest_bias"]["fraction"] if "fraction" in res["yest_bias"]
             else res["yest_bias"]["frac_over_100"] * 100))
    bins = []
    for lo, hi in ((0, 600), (600, 900), (900, 1100), (1100, 1250), (1250, 1400)):
        sel = [s for s in shots if lo <= s["y"] < hi]
        if sel:
            e2 = np.array([s["yest"] - s["y"] for s in sel])
            bins.append(dict(lo=lo, hi=hi, n=len(sel), median=float(np.median(e2))))
            print("  车头 y∈[%4d,%4d) n=%2d  yest−y 中位 %+6.0f mm"
                  % (lo, hi, len(sel), np.median(e2)))
    res["yest_bins"] = bins

    # ---------- 3) 终点 |e| vs R5 ----------
    fin = []
    for tag, runs in (("mc", (mc.get("mc") or {}).get("runs") or []),
                      ("edge", mc.get("edges") or [])):
        for r in runs:
            if not r.get("photo_log"):
                continue
            last = r["photo_log"][-1]
            fin.append(dict(src=tag, name=r["name"], success=r["success"], r5=r["r5"],
                            r5_frac=r["r5_frac"], e=last.get("e", 0.0),
                            x=r["final"][0], y=r["final"][1]))
    res["final"] = fin
    succ = [f for f in fin if f["success"]]
    if succ:
        tab = []
        for lo, hi in ((0, 0.1), (0.1, 0.2), (0.2, 0.3), (0.3, 0.5)):
            sel = [f for f in succ if lo <= abs(f["e"]) < hi]
            if sel:
                tab.append(dict(lo=lo, hi=hi, n=len(sel),
                                r5_pass=float(np.mean([f["r5"] for f in sel])),
                                r5_frac=float(np.mean([f["r5_frac"] for f in sel]))))
                print("  终点 |e|∈[%.1f,%.1f) n=%2d  R5 成立 %.0f%%  平均入蓝 %.0f%%"
                      % (lo, hi, len(sel), np.mean([f["r5"] for f in sel]) * 100,
                         np.mean([f["r5_frac"] for f in sel]) * 100))
        res["final_e_bins"] = tab
        res["final_abs_e_p90"] = float(np.percentile([abs(f["e"]) for f in succ], 90))

    with open(OUT, "w", encoding="utf-8") as fh:
        json.dump(res, fh, ensure_ascii=False, indent=1)
    print("\n→ %s" % OUT)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
