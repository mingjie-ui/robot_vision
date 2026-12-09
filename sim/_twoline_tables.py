# -*- coding: utf-8 -*-
"""生成 TWOLINE_REPORT.md（含 B/C 逐图表、内参表、ESP32 估算）。"""
import json
import math
import os
import time

import numpy as np

import twoline_calib as T

OUT = T.OUT_DIR
CACHE = T.CACHE_DIR
D = json.load(open(os.path.join(CACHE, "summary.json"), encoding="utf-8"))
R = json.load(open(os.path.join(CACHE, "renders.json"), encoding="utf-8"))
P = json.load(open(os.path.join(CACHE, "photos.json"), encoding="utf-8"))
rr, pp = R["rows"], P["rows"]

# ---------------- ESP32 / PC 计时 ----------------
sel, idx = T.select_renders()
imgs = [T.imread_u(os.path.join(T.POSE_LIB, p["file"])) for p in sel[:24]]
# 预热
for im in imgs[:3]:
    T.detect_lines(im)
t0 = time.perf_counter()
for _ in range(3):
    for im in imgs:
        T.detect_lines(im)
core_pc_ms = (time.perf_counter() - t0) / (3 * len(imgs)) * 1000.0

# 单次行投影 profiling
img = imgs[0]
x0, x1 = int(320 * T.COL_LO), int(320 * T.COL_HI)
t0 = time.perf_counter()
for _ in range(200):
    T._profiles(img, x0, x1)
proj_pc_ms = (time.perf_counter() - t0) / 200 * 1000.0


def esp_ms(nc, cycles_per_px=20.0, f_mhz=240.0, extra_cycles=6000):
    px = nc * 240
    cyc = px * cycles_per_px + extra_cycles
    return cyc / (f_mhz * 1e6) * 1000.0


def md_table(headers, rows):
    s = "| " + " | ".join(headers) + " |\n"
    s += "|" + "|".join(["---"] * len(headers)) + "|\n"
    for r in rows:
        s += "| " + " | ".join("" if c is None else str(c) for c in r) + " |\n"
    return s


# ---------------- B 表 ----------------
brows = []
for r in sorted(rr, key=lambda x: (x["y"], x["yaw"], x["x"])):
    brows.append([
        r["file"].replace("_normal.png", ""),
        "%.0f" % r["y"],
        "%.1f" % r["car_y"] if r["car_y"] is not None else "失败",
        "%+.1f" % r["e_y"] if r["e_y"] is not None else "-",
        "25.00",
        "%.2f" % r["phi"] if r["phi"] is not None else "失败",
        "%+.2f" % r["e_phi"] if r["e_phi"] is not None else "-",
        "%.1f" % (r["v1"] - r["v2"]) if (r["v1"] and r["v2"]) else "-",
        "%.2f" % r["conf"],
    ])
b_tbl = md_table(["图名（x_y_yaw）", "真 y(mm)", "解 y(mm)", "Δy(mm)", "真 pitch(°)",
                  "解 pitch(°)", "Δpitch(°)", "行距(px)", "conf"], brows)

# ---------------- C 表 ----------------
crows = []
for r in pp:
    mode = r["mode"]
    if mode == "two" and r["phi"] is not None:
        judge = "两侧判据报警" if r["note"] else "OK"
        crows.append([r["name"], "%dx%d" % (r["w"], r["h"]), "two", "%.1f" % r["v1"],
                      "%.1f" % r["v2"], "%.2f" % r["phi"], "%.0f" % r["car_y"],
                      "%.2f" % r["conf"], judge])
    elif mode == "one":
        v = r["v1"] if r["v1"] is not None else r["v2"]
        which = "L1(y750)" if r["v1"] is not None else "L2(y1500)"
        crows.append([r["name"], "%dx%d" % (r["w"], r["h"]), "one", "-" if r["v1"] is None else "%.1f" % r["v1"],
                      "-" if r["v2"] is None else "%.1f" % r["v2"], "-", "-", "-",
                      "只看到 %s" % which])
    else:
        crows.append([r["name"], "%dx%d" % (r["w"], r["h"]), "none", "-", "-", "-", "-", "-",
                      "无色垫带/两条都看不到"])
c_tbl = md_table(["图名", "尺寸", "mode", "v1", "v2", "解 pitch", "解 car_y", "conf", "备注"], crows)

# ---------------- 内参表 ----------------
sens, (sv1, sv2) = T.sensitivity_table()
srows = []
for tag, fy, cy, ep, ey, st in sens:
    srows.append([tag, "%.2f" % fy, "%.2f" % cy,
                  "%+.3f" % ep if ep is not None else "-",
                  "%+.1f" % ey if ey is not None else "-", st])
s_tbl = md_table(["内参扰动", "fy", "cy", "Δpitch(°)", "Δcar_y(mm)", "状态"], srows)

# ---------------- 前向窗口表 ----------------
prows = []
for pitch, cyv, v1, v2, sep, ok1, ok2 in T.pitch_sweep_table():
    tag = "两条都在" if (ok1 and ok2) else ("缺 y1500" if not ok2 else "缺 y750")
    prows.append(["%.0f" % pitch, "%.0f" % cyv,
                  "-" if v1 is None else "%.1f" % v1,
                  "-" if v2 is None else "%.1f" % v2,
                  "-" if sep is None else "%.1f" % sep, tag])
p_tbl = md_table(["真 pitch", "真 car_y", "v1(y750)", "v2(y1500)", "行距(px)", "状态"], prows)

# ---------------- 噪声 MC ----------------
mc = T.noise_mc(trials=4000)
mrows = [[("%.1f" % m["sigma"]), m["n"], "%.3f" % m["p_mean"], "%.3f" % m["p_p95"],
          "%.3f" % m["p_max"], "%.1f" % m["y_mean"], "%.1f" % m["y_p95"], "%.1f" % m["y_max"]]
         for m in mc]
m_tbl = md_table(["线检测噪声 σ(px)", "有效样本", "Δpitch 均值(°)", "Δpitch p95(°)",
                  "Δpitch max(°)", "Δcar_y 均值(mm)", "Δcar_y p95(mm)", "Δcar_y max(mm)"], mrows)

# ---------------- 单线降级表 ----------------
srows2 = []
for cyv in (200.0, 300.0, 400.0, 500.0):
    v1, v2 = T.row_of_pitch_distance(25.0, cyv)
    y1 = T.solve_single_line(v1, "near", 25.0)
    y2 = T.solve_single_line(v2, "far", 25.0)
    srows2.append(["%.0f" % cyv, "%.2f" % v1, "%.1f" % y1, "%+.1f" % (y1 - cyv),
                   "%.2f" % v2, "%.1f" % y2, "%+.1f" % (y2 - cyv)])
s2_tbl = md_table(["真 car_y", "v1(y750)", "近线反推 y", "误差(mm)", "v2(y1500)", "远线反推 y",
                   "误差(mm)"], srows2)

# ---------------- ESP32 表 ----------------
erows = []
for nc, note in ((40, "推荐：每 8 列取 1（0.22~0.78W 内）"),
                 (80, "每 4 列取 1"),
                 (160, "每 2 列取 1"),
                 (320, "整宽（不降采样）")):
    erows.append([nc, nc * 240, "%.2f" % esp_ms(nc), note])
e_tbl = md_table(["列采样数 NC", "像素数/帧", "估算耗时(ms) @240MHz,20cyc/px", "说明"], erows)

rep = {
    "b_tbl": b_tbl, "c_tbl": c_tbl, "s_tbl": s_tbl, "p_tbl": p_tbl, "m_tbl": m_tbl,
    "s2_tbl": s2_tbl, "e_tbl": e_tbl, "core_pc_ms": core_pc_ms, "proj_pc_ms": proj_pc_ms,
}
# 两侧统计的实测均值（渲染 / 实拍）
ok = [r for r in rr if r.get("ok")]
rep["r_sat"] = [float(np.mean([r[k] for r in ok])) for k in ("sat_in", "sat_abv", "sat_bel")]
rep["r_gray"] = [float(np.mean([r[k] for r in ok])) for k in ("gray_in", "gray_abv", "gray_bel")]
okp = [r for r in pp if r.get("phi") is not None]
rep["p_sat"] = [float(np.mean([r[k] for r in okp])) for k in ("sat_in", "sat_abv", "sat_bel")]
rep["p_gray"] = [float(np.mean([r[k] for r in okp])) for k in ("gray_in", "gray_abv", "gray_bel")]
json.dump(rep, open(os.path.join(CACHE, "tables.json"), "w", encoding="utf-8"),
          ensure_ascii=False)
print("core_pc_ms %.2f  proj_pc_ms %.3f" % (core_pc_ms, proj_pc_ms))
print("esp:", [(nc, round(esp_ms(nc), 2)) for nc in (40, 80, 160, 320)])
print("tables ready")
