# -*- coding: utf-8 -*-
"""汇总 B/C 结果 -> 生成 KEY 对比图 + 各种统计量（供报告引用）。"""
import json
import math
import os

import numpy as np
from PIL import Image, ImageDraw, ImageFont

import twoline_calib as T

OUT = T.OUT_DIR
CACHE = T.CACHE_DIR
FN = r"C:\Windows\Fonts\msyh.ttc"


def font(sz):
    return ImageFont.truetype(FN, sz)


R = json.load(open(os.path.join(CACHE, "renders.json"), encoding="utf-8"))
P = json.load(open(os.path.join(CACHE, "photos.json"), encoding="utf-8"))
rr, pp = R["rows"], P["rows"]
pitch_true = R["pitch_true"]

# ---------------- B 统计 ----------------
ok = [r for r in rr if r.get("ok")]
nb = len(rr)
nb_ok = len(ok)
e_phi = np.array([r["e_phi"] for r in ok])
e_y = np.array([r["e_y"] for r in ok])
d = dict(
    n_render=nb, n_render_ok=nb_ok,
    rate_render=100.0 * nb_ok / nb,
    phi_bias=float(e_phi.mean()), phi_sd=float(e_phi.std(ddof=1)),
    phi_p95=float(np.percentile(np.abs(e_phi), 95)), phi_max=float(np.abs(e_phi).max()),
    y_bias=float(e_y.mean()), y_sd=float(e_y.std(ddof=1)),
    y_p95=float(np.percentile(np.abs(e_y), 95)), y_max=float(np.abs(e_y).max()),
    dv1_mean=float(np.mean([r["dv1"] for r in rr])), dv2_mean=float(np.mean([r["dv2"] for r in rr])),
)
# 按 y 分组
for y in (200.0, 300.0, 400.0, 500.0):
    sub = [r for r in ok if r["y"] == y]
    d["y%g_n" % y] = len(sub)
    d["y%g_phi_bias" % y] = float(np.mean([r["e_phi"] for r in sub]))
    d["y%g_y_bias" % y] = float(np.mean([r["e_y"] for r in sub]))
    d["y%g_y_sd" % y] = float(np.std([r["e_y"] for r in sub], ddof=1))
# 按 yaw 分组
for ya in (-10.0, 0.0, 10.0):
    sub = [r for r in ok if r["yaw"] == ya]
    d["yaw%+g_phi_bias" % ya] = float(np.mean([r["e_phi"] for r in sub]))
    d["yaw%+g_phi_sd" % ya] = float(np.std([r["e_phi"] for r in sub], ddof=1))

# 内参自标定
Hc, D, Y1, Y2 = T.H_CAM, T.D_LINES, T.Y_LINE_NEAR, T.Y_LINE_FAR
t = math.tan(math.radians(pitch_true))


def u_of(dd):
    return (Hc - dd * t) / (dd + Hc * t)


fys, cys = [], []
for r in ok:
    u1, u2 = u_of(Y1 - r["y"]), u_of(Y2 - r["y"])
    fy = (r["v1"] - r["v2"]) / (u1 - u2)
    fys.append(fy)
    cys.append(r["v1"] - fy * u1)
fys, cys = np.array(fys), np.array(cys)
d["fy_implied"] = float(fys.mean())
d["fy_implied_sd"] = float(fys.std(ddof=1))
d["cy_implied"] = float(cys.mean())
d["cy_implied_sd"] = float(cys.std(ddof=1))
d["fov_implied"] = 2 * math.degrees(math.atan(160.0 / fys.mean()))
e2_phi, e2_y = [], []
for r in ok:
    phi, cyy, st = T.solve_two_line(r["v1"], r["v2"], fy=fys.mean(), cy=cys.mean())
    e2_phi.append(phi - pitch_true)
    e2_y.append(cyy - r["y"])
e2_phi, e2_y = np.array(e2_phi), np.array(e2_y)
d["phi_bias_cal"] = float(e2_phi.mean())
d["phi_sd_cal"] = float(e2_phi.std(ddof=1))
d["phi_p95_cal"] = float(np.percentile(np.abs(e2_phi), 95))
d["phi_max_cal"] = float(np.abs(e2_phi).max())
d["y_p95_cal"] = float(np.percentile(np.abs(e2_y), 95))
d["y_max_cal"] = float(np.abs(e2_y).max())

# ---------------- C 统计 ----------------
okp = [r for r in pp if r.get("phi") is not None]
np_ = len(pp)
d["n_photo"] = np_
d["n_photo_two"] = len(okp)
d["rate_photo"] = 100.0 * len(okp) / np_
ph = np.array([r["phi"] for r in okp])
d["c_phi_mean"] = float(ph.mean())
d["c_phi_sd"] = float(ph.std(ddof=1))
d["c_phi_min"] = float(ph.min())
d["c_phi_max"] = float(ph.max())
d["c_phi_med"] = float(np.median(ph))
d["c_in_band"] = int(((ph >= 15) & (ph <= 35)).sum())
d["c_flagged"] = int(sum(1 for r in okp if r["note"]))
yy = np.array([r["car_y"] for r in okp])
d["c_y_med"] = float(np.median(yy))
d["c_y_min"] = float(yy.min())
d["c_y_max"] = float(yy.max())

# 同姿态重复性：v2 相近（<1.5px）的组内 phi 极差
groups = {}
for r in okp:
    groups.setdefault(round(r["v2"] / 1.5), []).append(r)
rep = []
for k, g in groups.items():
    if len(g) >= 2:
        v = [x["phi"] for x in g]
        rep.append(dict(n=len(g), names=[x["name"] for x in g], phi=v,
                        spread=max(v) - min(v)))
d["repeat_groups"] = rep

# 单线情况：用假设 pitch=25 反推 car_y
single = [r for r in pp if r.get("v1") is None and r.get("v2") is not None]
d["n_single_far"] = len(single)
single_near = [r for r in pp if r.get("v2") is None and r.get("v1") is not None]
d["n_single_near"] = len(single_near)
d["n_none"] = sum(1 for r in pp if r.get("v1") is None and r.get("v2") is None)
d["n_photo_errors_note"] = int(sum(1 for r in okp if ("bright_inverted" in (r["note"] or ""))))

json.dump(d, open(os.path.join(CACHE, "summary.json"), "w", encoding="utf-8"),
          ensure_ascii=False, indent=1, default=float)
for k in sorted(d):
    if k != "repeat_groups":
        print("%-20s %s" % (k, d[k]))
print("repeat groups:", [(g["n"], round(g["spread"], 3)) for g in rep])

# ---------------- KEY 图 ----------------
W, H = 1500, 1108
img = Image.new("RGB", (W, H), (248, 248, 246))
dr = ImageDraw.Draw(img)
f14, f16, f18, f13, f12 = font(14), font(16), font(18), font(13), font(12)


def paste_fit(path, box):
    im = Image.open(path).convert("RGB")
    x0, y0, w, h = box
    r = min(w / im.width, h / im.height)
    im = im.resize((int(im.width * r), int(im.height * r)), Image.LANCZOS)
    img.paste(im, (x0 + (w - im.width) // 2, y0 + (h - im.height) // 2))


dr.text((16, 10), "两横线自标定：Blender 渲染（有真值） vs 真实照片（无真值）—— 检测与解算对比",
        font=f18, fill=(20, 20, 20))
paste_fit(os.path.join(OUT, "render__x0620_y0200_yaw+00_normal__det.png"), (16, 66, 700, 470))
paste_fit(os.path.join(OUT, "photo__decision__shot_20261125_014937__det.png"), (766, 66, 700, 470))
dr.text((16, 44), "① 渲染图 x0620_y0200_yaw+00（真值 pitch=25.00°, car_y=200mm）",
        font=f14, fill=(150, 20, 20))
dr.text((766, 44), "② 真实照片 shot_20261125_014937（俯角真值未知，只能看检测是否合理）",
        font=f14, fill=(20, 60, 150))

# 面板 c: 渲染 car_y 解算 vs 真值
px0, py0, pw, phh = 90, 612, 620, 420
dr.rectangle([px0, py0, px0 + pw, py0 + phh], outline=(120, 120, 120))
dr.text((px0, py0 - 24), "③ 渲染图 72 张：car_y 解算 vs 真值（对角虚线=完美）", font=f14,
        fill=(20, 20, 20))
xmin, xmax = 150, 550
ymin, ymax = 150, 550


def sx(v):
    return px0 + (v - xmin) / (xmax - xmin) * pw


def sy(v):
    return py0 + phh - (v - ymin) / (ymax - ymin) * phh


for gv in range(150, 551, 50):
    dr.line([(sx(gv), py0), (sx(gv), py0 + phh)], fill=(230, 230, 230))
    dr.line([(px0, sy(gv)), (px0 + pw, sy(gv))], fill=(230, 230, 230))
    dr.text((sx(gv) - 12, py0 + phh + 3), str(gv), font=f12, fill=(90, 90, 90))
    dr.text((px0 - 34, sy(gv) - 7), str(gv), font=f12, fill=(90, 90, 90))
dr.line([(sx(xmin), sy(ymin)), (sx(xmax), sy(ymax))], fill=(120, 120, 120), width=1)
for r in ok:
    dr.ellipse([sx(r["car_y"]) - 3, sy(r["car_y"]) - 3, sx(r["car_y"]) + 3, sy(r["car_y"]) + 3],
               outline=(180, 40, 40), fill=(230, 120, 120))
dr.text((px0 + pw // 2 - 90, py0 + phh + 18), "真值 car_y (mm)", font=f13, fill=(60, 60, 60))
dr.text((px0 - 60, py0 + phh // 2), "解\n算\ncar_y", font=f13, fill=(60, 60, 60))
dr.text((px0 + 12, py0 + 10),
        "偏差 %+0.1f mm   sd %.1f mm   p95|e| %.1f   max %.1f" % (d["y_bias"], d["y_sd"],
                                                                d["y_p95"], d["y_max"]),
        font=f13, fill=(20, 60, 20))

# 面板 d: 真实照片 phi 分布
qx0, qy0, qw, qhh = 830, 612, 640, 420
dr.text((qx0, qy0 - 24), "④ 真实照片：解出的俯角（无真值，仅看是否落在 15~35° 且一致）",
        font=f14, fill=(20, 20, 20))
dr.rectangle([qx0, qy0, qx0 + qw, qy0 + qhh], outline=(120, 120, 120))
lo, hi = 0.0, 42.0


def ty(v):
    return qy0 + qhh - (v - lo) / (hi - lo) * qhh


dr.rectangle([qx0, ty(35), qx0 + qw, ty(15)], fill=(226, 240, 226))
dr.line([(qx0, ty(25)), (qx0 + qw, ty(25))], fill=(30, 130, 30), width=2)
dr.text((qx0 + 6, ty(25) - 18), "设计值 25°", font=f12, fill=(30, 130, 30))
for gv in range(0, 43, 5):
    dr.text((qx0 - 26, ty(gv) - 7), str(gv), font=f12, fill=(90, 90, 90))
n = len(okp)
for i, r in enumerate(sorted(okp, key=lambda x: x["phi"])):
    xc = qx0 + 20 + i * (qw - 40) / max(n - 1, 1)
    col = (180, 40, 40) if not r["note"] else (200, 150, 40)
    dr.line([(xc, ty(25)), (xc, ty(r["phi"]))], fill=(220, 220, 220))
    dr.ellipse([xc - 3, ty(r["phi"]) - 3, xc + 3, ty(r["phi"]) + 3], fill=col)
dr.text((qx0 + qw // 2 - 60, qy0 + qhh + 18), "55 张真实照片中能解出的 %d 张" % n, font=f13,
        fill=(60, 60, 60))
dr.text((qx0 + 8, qy0 + 8), "中位 %.1f°  sd %.1f°  落在 15~35°: %d/%d" % (
    d["c_phi_med"], d["c_phi_sd"], d["c_in_band"], n), font=f13, fill=(20, 60, 20))
dr.text((qx0 + 8, qy0 + 26), "橙点 = 两侧判据报警（可疑）", font=f12, fill=(150, 110, 20))

dr.text((16, H - 26),
        "左①②红色=v1(y=750) 蓝色=v2(y=1500) 绿线=真值；渲染图 φ 偏差 %+0.2f° (sd %.2f°)，"
        "经一次性内参/边界偏置校正后 %+0.2f° (sd %.2f°)。" % (
            d["phi_bias"], d["phi_sd"], d["phi_bias_cal"], d["phi_sd_cal"]),
        font=f13, fill=(40, 40, 40))
img.save(os.path.join(OUT, "KEY_compare.png"))
print("KEY saved", img.size)
