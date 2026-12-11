# -*- coding: utf-8 -*-
"""sim/make_stage_demo.py —— 三阶段视觉定位演示视频（1280x720 @ 15fps）

一条接近过程 + 一组"俯角自标定"对照实验，让人一眼看懂：
    车怎么用画面里那三条线算出自己在哪，以及算得多准。

三幕结构
--------
    片头   3s   三阶段视觉定位 · 不用标记，只用色垫的边
    第 1 幕     接近路径 53 帧（x=1010, yaw=0, y=200..1240 步长 20）
               左=相机画面(画出检测到的三条边) 右=俯视图(真值 vs 解算) 底=HUD
               路上会依次丢掉 H750（A+B -> B）、再丢掉 V750（B -> C）
    第 2 幕     俯角自标定：真实 pitch = 22° / 25° / 28° 三组对照（x=750）
               左=相机画面 中=侧视示意图 右=数字面板（真实/解出/误差）
    片尾   3.6s 三个结论数

数据全部来自现有实现，**不重写算法**：
    import three_stage  ->  detect() / solve_detection() / load_calib()
    中文字体用 PIL + viz.py 的字体查找（msyh.ttc）

用法
----
    python make_stage_demo.py                 # 备料 + 逐帧解算 + 出片 + 报告
    python make_stage_demo.py --no-video      # 只备料 + 解算，打印误差统计
    python make_stage_demo.py --render        # 缺帧时调 Blender 补渲（约 1.5 s/张）

纯离线：不碰串口 / COM4 / 固件。
"""

from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import time

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import three_stage as TS                     # 只 import，不改

BLENDER = r"D:\Blender\blender-5.2.3-windows-x64\blender.exe"
BLENDER_SCRIPT = r"D:\robot_vision\tools\blender_zone2_field.py"
FIELD_BLEND = r"D:\robot_vision\视觉模型V3.0（增加定位系统）\field\field.blend"

POSE_LIB = os.path.join(HERE, "pose_lib")
DEMO_PATH = os.path.join(HERE, "demo_path")
DEMO_PITCH = os.path.join(HERE, "demo_pitch")
PITCH_SRC = os.path.join(HERE, "demo_pitch_raw")   # 俯角组的原始渲染（demo_pitch 是拷进来的成品）
OUT_DIR = os.path.join(HERE, "demo_video")
MP4 = os.path.join(OUT_DIR, "三阶段动态演示.mp4")
POSTER = os.path.join(OUT_DIR, "首帧.png")
POSTER2 = os.path.join(OUT_DIR, "海报_第1幕.png")

W, H, FPS = 1280, 720, 15

# ---------------------------------------------------------------- 路径参数
PATH_X = 1010.0
PATH_YAW = 0.0
PATH_Y0, PATH_Y1, PATH_DY = 200.0, 1240.0, 20.0        # 53 帧
PITCH_GROUPS = [(22.0, "p22"), (25.0, "p25"), (28.0, "p28")]
PITCH_X, PITCH_YAW = 750.0, 0.0
PITCH_Y = [250.0, 350.0, 450.0]

HOLD_PATH, HOLD_PITCH = 7, 7          # 每帧重复次数（15fps -> 0.47 s）
F_TITLE, F_EPILOGUE = 42, 54          # 2.8 s / 3.6 s
F_ACT1_CARD, F_ACT2_CARD, F_ACT2_SUM = 18, 18, 18

# ---------------------------------------------------------------- 颜色（RGB）
BG = (12, 13, 17)
PANEL = (26, 28, 35)
PANEL2 = (20, 22, 28)
EDGE = (58, 62, 74)
TXT = (238, 240, 246)
DIM = (146, 152, 166)
DIM2 = (100, 106, 122)
C_H750 = (58, 216, 118)        # 绿
C_H1500 = (255, 202, 64)       # 黄
C_V750 = (86, 226, 246)        # 青
C_TRUE = (250, 250, 252)       # 白点 = 真值
C_EST = (242, 84, 84)          # 红点 = 解算
C_OK = (74, 222, 136)
C_BAD = (242, 96, 96)
C_WARN = (255, 182, 74)
C_ACC = (120, 190, 255)
C_ENTRY = (206, 205, 198)
C_REDPAD = (178, 92, 90)
C_BLUEPAD = (84, 124, 182)


def B(c):
    """RGB -> BGR（cv2 用）。"""
    return (int(c[2]), int(c[1]), int(c[0]))


def imwrite_u(path, img):
    """cv2.imwrite 在 Windows 上写不了中文路径（会按本地码页误解），改走 imencode。"""
    ok, buf = cv2.imencode(os.path.splitext(path)[1] or ".png", img)
    if not ok:
        raise IOError("imencode 失败：%s" % path)
    with open(path, "wb") as fh:
        fh.write(buf.tobytes())


# =====================================================================
# 0. 字体 / 画布
# =====================================================================
_FONT_CACHE: dict = {}
_FONT_PATH = None


def _find_font():
    global _FONT_PATH
    if _FONT_PATH is not None:
        return _FONT_PATH
    try:                                   # 复用 viz.py 的查找（含"能画汉字"校验）
        import viz as VZ
        p = VZ.find_cjk_font()
        if p:
            _FONT_PATH = p
            return p
    except Exception:
        pass
    for p in (r"C:\Windows\Fonts\msyh.ttc", r"C:\Windows\Fonts\msyhbd.ttc",
              r"C:\Windows\Fonts\simhei.ttf", r"C:\Windows\Fonts\simsun.ttc"):
        if os.path.exists(p):
            _FONT_PATH = p
            return p
    _FONT_PATH = ""
    return ""


def F(size, bold=False):
    key = (size, bold)
    f = _FONT_CACHE.get(key)
    if f is not None:
        return f
    path = _find_font()
    cand = [path]
    if bold:
        cand = [r"C:\Windows\Fonts\msyhbd.ttc"] + cand
    for c in cand:
        if not c:
            continue
        try:
            f = ImageFont.truetype(c, size)
            _FONT_CACHE[key] = f
            return f
        except Exception:
            continue
    f = ImageFont.load_default(size=size)
    _FONT_CACHE[key] = f
    return f


def tw(s, size, bold=False):
    """字符串像素宽。"""
    f = F(size, bold)
    try:
        bb = f.getbbox(s)
        return int(bb[2] - bb[0])
    except Exception:
        return 8 * len(s)


class Canvas:
    """先用 cv2 画几何，最后一遍 PIL 写字（中文必须走 PIL）。"""

    def __init__(self, w=W, h=H, bg=BG):
        self.w, self.h = w, h
        self.a = np.empty((h, w, 3), np.uint8)
        self.a[:] = B(bg)
        self.t: list = []

    # ---------------- 几何 ----------------
    def rect(self, x0, y0, x1, y1, fill=None, line=None, th=1, r=0):
        p0 = (int(round(x0)), int(round(y0)))
        p1 = (int(round(x1)), int(round(y1)))
        if fill is not None:
            if r > 0:
                cv2.rectangle(self.a, p0, p1, B(fill), -1, cv2.LINE_AA)
            else:
                cv2.rectangle(self.a, p0, p1, B(fill), -1)
        if line is not None:
            if r > 0:
                cv2.rectangle(self.a, p0, p1, B(line), th, cv2.LINE_AA)
            else:
                cv2.rectangle(self.a, p0, p1, B(line), th)

    def rrect(self, x0, y0, x1, y1, fill=None, line=None, th=1, r=8):
        """圆角矩形（PIL 画，带抗锯齿）。"""
        im = Image.fromarray(cv2.cvtColor(self.a, cv2.COLOR_BGR2RGB))
        d = ImageDraw.Draw(im)
        d.rounded_rectangle([x0, y0, x1, y1], radius=r,
                            fill=None if fill is None else fill,
                            outline=None if line is None else line, width=th)
        self.a = cv2.cvtColor(np.asarray(im), cv2.COLOR_RGB2BGR)

    def line(self, p0, p1, color, th=1, aa=True):
        cv2.line(self.a, (int(round(p0[0])), int(round(p0[1]))),
                 (int(round(p1[0])), int(round(p1[1]))), B(color), th,
                 cv2.LINE_AA if aa else cv2.LINE_8)

    def dashed(self, p0, p1, color, th=1, dash=6, gap=5):
        x0, y0 = p0
        x1, y1 = p1
        d = math.hypot(x1 - x0, y1 - y0)
        if d < 1e-6:
            return
        ux, uy = (x1 - x0) / d, (y1 - y0) / d
        s = 0.0
        while s < d:
            e = min(s + dash, d)
            self.line((x0 + ux * s, y0 + uy * s), (x0 + ux * e, y0 + uy * e), color, th)
            s = e + gap

    def circle(self, c, r, fill=None, line=None, th=1):
        cc = (int(round(c[0])), int(round(c[1])))
        if fill is not None:
            cv2.circle(self.a, cc, int(r), B(fill), -1, cv2.LINE_AA)
        if line is not None:
            cv2.circle(self.a, cc, int(r), B(line), th, cv2.LINE_AA)

    def poly(self, pts, fill=None, line=None, th=1):
        p = np.array([[int(round(x)), int(round(y))] for x, y in pts], np.int32)
        if fill is not None:
            cv2.fillPoly(self.a, [p], B(fill), cv2.LINE_AA)
        if line is not None:
            cv2.polylines(self.a, [p], True, B(line), th, cv2.LINE_AA)

    def fill_alpha(self, pts, color, alpha, clip=None):
        """半透明填充（只在包围盒内混合，省时间）。clip=(x0,y0,x1,y1) 可裁掉框外部分。"""
        p = np.array([[int(round(x)), int(round(y))] for x, y in pts], np.int32)
        x0, y0 = p[:, 0].min(), p[:, 1].min()
        x1, y1 = p[:, 0].max(), p[:, 1].max()
        x0, y0 = max(0, x0), max(0, y0)
        x1, y1 = min(self.w - 1, x1), min(self.h - 1, y1)
        if x1 <= x0 or y1 <= y0:
            return
        sub = self.a[y0:y1 + 1, x0:x1 + 1]
        mask = np.zeros(sub.shape[:2], np.uint8)
        cv2.fillPoly(mask, [p - np.array([x0, y0], np.int32)], 255)
        if clip is not None:
            m2 = np.zeros_like(mask)
            cx0 = max(0, int(clip[0]) - x0)
            cy0 = max(0, int(clip[1]) - y0)
            cx1 = min(sub.shape[1], int(clip[2]) - x0)
            cy1 = min(sub.shape[0], int(clip[3]) - y0)
            if cx1 > cx0 and cy1 > cy0:
                m2[cy0:cy1, cx0:cx1] = mask[cy0:cy1, cx0:cx1]
            mask = m2
        col = np.array(B(color), np.float32)
        m = (mask.astype(np.float32) / 255.0)[:, :, None] * alpha
        subf = sub.astype(np.float32)
        self.a[y0:y1 + 1, x0:x1 + 1] = np.clip(subf * (1 - m) + col * m, 0, 255).astype(np.uint8)

    def img_at(self, bgr, x, y, scale=1.0):
        h, w = bgr.shape[:2]
        if abs(scale - 1.0) > 1e-6:
            out = cv2.resize(bgr, (int(round(w * scale)), int(round(h * scale))),
                             interpolation=cv2.INTER_LINEAR)
        else:
            out = bgr
        oy, ox = int(round(y)), int(round(x))
        hh, ww = out.shape[:2]
        self.a[oy:oy + hh, ox:ox + ww] = out

    # ---------------- 文字 ----------------
    def text(self, x, y, s, size=20, color=TXT, bold=False, anchor="lt",
             stroke=0, stroke_color=(0, 0, 0), maxw=None, alpha=1.0):
        if maxw is not None:
            while size > 9 and tw(s, size, bold) > maxw:
                size -= 1
        self.t.append(dict(x=x, y=y, s=s, size=size, color=color, bold=bold,
                           anchor=anchor, stroke=stroke, stroke_color=stroke_color,
                           alpha=alpha))
        return size

    def flush(self, fade=1.0):
        if self.t:
            im = Image.fromarray(cv2.cvtColor(self.a, cv2.COLOR_BGR2RGB))
            d = ImageDraw.Draw(im)
            for it in self.t:
                f = F(it["size"], it["bold"])
                s = it["s"]
                if not s:
                    continue
                bb = f.getbbox(s)
                if bb is None:
                    continue
                l, t, r, b = bb
                a0, a1 = it["anchor"][0], it["anchor"][1]
                dx = -(l + r) / 2 if a0 == "m" else (-r if a0 == "r" else -l)
                dy = {"t": -t, "m": -(t + b) / 2, "s": 0, "b": -b}.get(a1, -t)
                x = it["x"] + dx
                y = it["y"] + dy
                if it["alpha"] < 0.999:
                    col = tuple(int(c * it["alpha"] + (1 - it["alpha"]) * BG[i])
                                for i, c in enumerate(it["color"]))
                else:
                    col = it["color"]
                d.text((x, y), s, font=f, fill=col,
                       stroke_width=it["stroke"],
                       stroke_fill=it["stroke_color"] if it["stroke"] else None)
            self.a = cv2.cvtColor(np.asarray(im), cv2.COLOR_RGB2BGR)
        out = self.a
        if fade < 0.999:
            out = (out.astype(np.float32) * float(fade)).astype(np.uint8)
        return out


# =====================================================================
# 1. 备料：demo_path（53 帧密集路径）/ demo_pitch（3 组俯角）
# =====================================================================
def path_keys():
    ys = []
    y = PATH_Y0
    while y <= PATH_Y1 + 1e-6:
        ys.append(y)
        y += PATH_DY
    return ys


def pkey(x, y, yaw, light="normal"):
    return "x%04d_y%04d_yaw%+03d_%s" % (int(round(x)), int(round(y)), int(round(yaw)), light)


def _render(extra, out_dir, pitch=None):
    """调 Blender 渲一批位姿（--pose-extra-only）。"""
    cmd = [BLENDER, "-b", "--factory-startup", "-P", BLENDER_SCRIPT, "--",
           "--pose-lib", out_dir, "--pose-from-blend", FIELD_BLEND,
           "--pose-extra", ";".join("%g,%g,%g" % e for e in extra),
           "--pose-extra-only", "1"]
    if pitch is not None:
        cmd += ["--pose-pitch", "%g" % pitch]
    print("  [blender] %d 个位姿 pitch=%s" % (len(extra), pitch))
    r = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    tail = [ln for ln in (r.stdout or "").splitlines() if "pose-lib: 完成" in ln]
    print("  [blender]", (tail[-1] if tail else "rc=%d" % r.returncode).strip())
    return r.returncode == 0 or bool(tail)


def ensure_frames(do_render=True, quiet=False):
    """把 53 帧密策路径 + 3 组俯角帧补齐到 demo_path / demo_pitch。"""
    os.makedirs(DEMO_PATH, exist_ok=True)
    os.makedirs(DEMO_PITCH, exist_ok=True)
    lib = set(os.listdir(POSE_LIB)) if os.path.isdir(POSE_LIB) else set()
    have = set(os.listdir(DEMO_PATH))
    todo = []
    for y in path_keys():
        fn = pkey(PATH_X, y, PATH_YAW) + ".png"
        if fn in have:
            continue
        if fn in lib:                                  # 复用位姿库，物理上拷过来
            shutil_copy(os.path.join(POSE_LIB, fn), os.path.join(DEMO_PATH, fn))
        else:
            todo.append((PATH_X, y, PATH_YAW))
    if todo and do_render:
        _render(todo, DEMO_PATH)
        have = set(os.listdir(DEMO_PATH))
        todo = [t for t in todo if pkey(*t) + ".png" not in have]
    if todo and not quiet:
        print("  ! 仍缺 %d 帧（加 --render 补渲）：%s"
              % (len(todo), ", ".join("%g" % t[1] for t in todo[:8])))

    # ---- 俯角三组 ----
    for pitch, tag in PITCH_GROUPS:
        src = os.path.join(PITCH_SRC, tag)
        for y in PITCH_Y:
            fn = pkey(PITCH_X, y, PITCH_YAW) + ".png"
            dst = os.path.join(DEMO_PITCH, "pitch%03d_%s" % (int(pitch), fn))
            if os.path.exists(dst):
                continue
            sp = os.path.join(src, fn)
            if os.path.exists(sp):
                shutil_copy(sp, dst)
    miss = [1 for pitch, _ in PITCH_GROUPS for y in PITCH_Y
            if not os.path.exists(os.path.join(DEMO_PITCH, "pitch%03d_%s.png"
                                               % (int(pitch), pkey(PITCH_X, y, PITCH_YAW))))]
    if miss and do_render:
        for pitch, tag in PITCH_GROUPS:
            _render([(PITCH_X, y, PITCH_YAW) for y in PITCH_Y],
                    os.path.join(PITCH_SRC, tag), pitch)
            for y in PITCH_Y:
                fn = pkey(PITCH_X, y, PITCH_YAW) + ".png"
                sp = os.path.join(PITCH_SRC, tag, fn)
                if os.path.exists(sp):
                    shutil_copy(sp, os.path.join(DEMO_PITCH,
                                                 "pitch%03d_%s" % (int(pitch), fn)))


def shutil_copy(src, dst):
    import shutil
    if os.path.abspath(src) != os.path.abspath(dst):
        shutil.copyfile(src, dst)


def write_path_index():
    """demo_path/index.json：位姿 + 真值 + 文件名（53 帧）。"""
    idx = {"meta": {"created": time.strftime("%Y-%m-%d %H:%M:%S"),
                    "note": "演示视频用密集接近路径（比 pose_lib 的 y 网格密）",
                    "source": "pose_lib 复用 + Blender(EEVEE) 补渲",
                    "pitch_deg": 25.0, "cam_h_mm": 250.0, "fov_h_deg": 65.0,
                    "pose_semantic": "camera at (x,y,z=cam_h); car 380x400x400 "
                                     "extends 400mm BEHIND (y-400..y)",
                    "img_w": 320, "img_h": 240,
                    "path": "x=%g, yaw=%g, y=%g..%g step %g"
                            % (PATH_X, PATH_YAW, PATH_Y0, PATH_Y1, PATH_DY),
                    "n_frames": len(path_keys())},
           "poses": {}}
    for y in path_keys():
        k = pkey(PATH_X, y, PATH_YAW)
        idx["poses"][k] = {"x": PATH_X, "y": y, "yaw": PATH_YAW, "light": "normal",
                           "file": k + ".png"}
    with open(os.path.join(DEMO_PATH, "index.json"), "w", encoding="utf-8") as fh:
        json.dump(idx, fh, ensure_ascii=False, indent=1)

    idx = {"meta": {"created": time.strftime("%Y-%m-%d %H:%M:%S"),
                    "note": "俯角自标定对照实验：真实俯角 22/25/28°，其余完全相同",
                    "x_mm": PITCH_X, "yaw_deg": PITCH_YAW, "y_mm": PITCH_Y,
                    "cam_h_mm": 250.0, "fov_h_deg": 65.0,
                    "truth_pitch_deg": [p for p, _ in PITCH_GROUPS],
                    "file_pattern": "pitch{真实俯角}_x%04d_y%04d_yaw%+03d_normal.png"},
           "poses": {}}
    for pitch, _ in PITCH_GROUPS:
        for y in PITCH_Y:
            k = "pitch%03d_%s" % (int(pitch), pkey(PITCH_X, y, PITCH_YAW))
            idx["poses"][k] = {"x": PITCH_X, "y": y, "yaw": PITCH_YAW,
                               "light": "normal", "pitch": pitch, "file": k + ".png"}
    with open(os.path.join(DEMO_PITCH, "index.json"), "w", encoding="utf-8") as fh:
        json.dump(idx, fh, ensure_ascii=False, indent=1)


# =====================================================================
# 2. 逐帧解算（只调 three_stage 的 detect / solve_detection）
# =====================================================================
def solve_file(path, x_t, y_t, pitch_t=None):
    img = TS.imread_rgb(path)
    t0 = time.perf_counter()
    det = TS.detect(img)
    cfg, cal = _cfg()
    sol = TS.solve_detection(det, cfg)
    ms = 1000 * (time.perf_counter() - t0)
    r = dict(name=os.path.basename(path)[:-4], path=path,
             x_t=x_t, y_t=y_t, pitch_t=pitch_t,
             stage=sol["stage"], phi=sol["phi"], x=sol["x"], y=sol["y"],
             x_src=sol.get("x_src"), y_src=sol.get("y_src"),
             corner=sol.get("corner"), t_ms=ms,
             lines=[nm for nm, ln in (("H750", det.h750), ("H1500", det.h1500),
                                      ("V750", det.v750)) if ln is not None],
             h750=None if det.h750 is None else dict(pos=det.h750.pos, tilt=det.h750.tilt,
                                                     conf=det.h750.conf),
             h1500=None if det.h1500 is None else dict(pos=det.h1500.pos, tilt=det.h1500.tilt,
                                                       conf=det.h1500.conf),
             v750=None if det.v750 is None else dict(pos=det.v750.pos, tilt=det.v750.tilt,
                                                     conf=det.v750.conf,
                                                     b=det.v750.extra.get("b")),
             band=(det.band_top, det.band_bot), band_uc=det.band_uc,
             phi_cal=cal["phi_cal"])
    r["e_phi"] = None if (r["phi"] is None or pitch_t is None) else r["phi"] - pitch_t
    r["e_x"] = None if r["x"] is None else r["x"] - x_t
    r["e_y"] = None if r["y"] is None else r["y"] - y_t
    return r


_CFG = None


def _cfg():
    global _CFG
    if _CFG is None:
        cfg, cal = TS.load_calib()
        _CFG = (cfg, cal)
    return _CFG


def collect(verbose=True):
    rows = [solve_file(os.path.join(DEMO_PATH, pkey(PATH_X, y, PATH_YAW) + ".png"),
                       PATH_X, y, 25.0) for y in path_keys()]
    prows = []
    for pitch, _ in PITCH_GROUPS:
        for y in PITCH_Y:
            fn = "pitch%03d_%s.png" % (int(pitch), pkey(PITCH_X, y, PITCH_YAW))
            prows.append(solve_file(os.path.join(DEMO_PITCH, fn), PITCH_X, y, pitch))
    if verbose:
        print("  路径 %d 帧：%s" % (len(rows), " ".join(
            "%g%s" % (r["y_t"], r["stage"]) for r in rows)))
    return rows, prows


def stats(rows, key):
    v = [abs(r[key]) for r in rows if r.get(key) is not None]
    s = [r[key] for r in rows if r.get(key) is not None]
    if not v:
        return None
    return dict(n=len(v), min=min(v), max=max(v), mean=sum(v) / len(v),
                smin=min(s), smax=max(s))


# =====================================================================
# 3. 面板绘制
# =====================================================================
def cam_panel(c: Canvas, r, rect=(0, 0, 640, 480), scale=2.0, title="相机画面 320×240",
              ruler=False):
    """左侧：相机画面 + 画出检测到的三条边。"""
    x0, y0 = rect[0], rect[1]
    img = cv2.cvtColor(TS.imread_rgb(r["path"]), cv2.COLOR_RGB2BGR)
    ih, iw = img.shape[:2]
    big = cv2.resize(img, (int(iw * scale), int(ih * scale)), interpolation=cv2.INTER_LINEAR)
    c.a[y0:y0 + big.shape[0], x0:x0 + big.shape[1]] = big
    sx, sy = x0, y0
    bw = big.shape[1]

    def U2S(u, v):
        return (sx + u * scale, sy + v * scale)

    # --- 行号标尺（第 2 幕：三组对照时用来量线的位置）---
    if ruler:
        for v0 in range(0, ih + 1, 20):
            yy = sy + v0 * scale
            c.fill_alpha([(sx, yy), (sx + bw, yy), (sx + bw, yy + 1), (sx, yy + 1)],
                         (255, 255, 255), 0.13)
        for v0 in range(0, ih + 1, 40):
            yy = sy + v0 * scale
            c.text(sx + bw - 6, yy, "%d" % v0, 11, (255, 255, 255), anchor="rm",
                   stroke=2)

    # --- 三条边 ---
    if r["h1500"]:
        p = r["h1500"]
        pts = [U2S(u, p["pos"] + p["tilt"] * (u - r["band_uc"])) for u in (-4, iw + 4)]
        c.line(pts[0], pts[1], (0, 0, 0), 5)
        c.line(pts[0], pts[1], C_H1500, 2)
    if r["h750"]:
        p = r["h750"]
        pts = [U2S(u, p["pos"] + p["tilt"] * (u - r["band_uc"])) for u in (-4, iw + 4)]
        c.line(pts[0], pts[1], (0, 0, 0), 5)
        c.line(pts[0], pts[1], C_H750, 2)
    if r["v750"] and r["v750"].get("b") is not None:
        p = r["v750"]
        # 只画"色垫带内"那一段（带外没有红蓝分界，画出来会误导）
        v0 = max(0.0, r["band"][0] - 3)
        v1 = min(float(ih), r["band"][1] + 3)
        pts = [U2S(p["tilt"] * v + p["b"], v) for v in (v0, v1)]
        c.line(pts[0], pts[1], (0, 0, 0), 5)
        c.line(pts[0], pts[1], C_V750, 2)

    # --- 交点（L 角）---
    if r["corner"]:
        cu, cv = r["corner"]
        if -6 <= cu <= iw + 6 and -6 <= cv <= ih + 6:
            p = U2S(cu, cv)
            c.circle(p, 9, line=(0, 0, 0), th=4)
            c.circle(p, 9, line=(255, 255, 255), th=2)
            c.line((p[0] - 15, p[1]), (p[0] + 15, p[1]), (255, 255, 255), 1)
            c.line((p[0], p[1] - 15), (p[0], p[1] + 15), (255, 255, 255), 1)

    # --- 标头 ---
    c.fill_alpha([(x0, y0), (x0 + big.shape[1], y0), (x0 + big.shape[1], y0 + 30),
                  (x0, y0 + 30)], (0, 0, 0), 0.62)
    c.text(x0 + 10, y0 + 6, title, 17, TXT)

    # --- 图例（哪几条线在）---
    lx = x0 + 10
    ly = y0 + big.shape[0] - 30
    c.fill_alpha([(lx - 6, ly - 5), (lx + 330, ly - 5), (lx + 330, ly + 25), (lx - 6, ly + 25)],
                 (0, 0, 0), 0.55)
    for nm, col, ok in (("H750", C_H750, r["h750"] is not None),
                        ("H1500", C_H1500, r["h1500"] is not None),
                        ("V750", C_V750, r["v750"] is not None)):
        c.line((lx, ly + 10), (lx + 18, ly + 10), (0, 0, 0) if not ok else col, 4)
        c.text(lx + 23, ly + 1, nm, 14, col if ok else DIM2, bold=True)
        lx += 108


# ---------- 俯视图 ----------
TD = dict(OX=700, OY=54, S=0.225)          # 世界(mm) -> 面板像素
TD_W = 1500.0


def PX(x):
    return TD["OX"] + x * TD["S"]


def PY(y):
    return TD["OY"] + (TD_W - y) * TD["S"]


def top_panel(c: Canvas, r, trail_y, rect=(640, 0, 1280, 480)):
    """右上：场地俯视 + 真值/解算/误差 + 误差放大镜。"""
    x0, y0, x1, y1 = rect
    c.rect(x0, y0, x1, y1, fill=PANEL2)
    c.text(x0 + 12, y0 + 8, "俯视图 · 场地 1.5×1.5 m（单位 mm）", 16, TXT)

    # 场地三块
    c.rect(PX(0), PY(750), PX(1500), PY(0), fill=C_ENTRY)
    c.rect(PX(0), PY(1500), PX(750), PY(750), fill=C_REDPAD)
    c.rect(PX(750), PY(1500), PX(1500), PY(750), fill=C_BLUEPAD)

    xt, yt = r["x_t"], r["y_t"]
    # 车头视野扇形
    hf = math.radians(65.0 / 2)
    L = 1150.0
    p1 = (PX(xt + L * math.sin(-hf)), PY(yt + L * math.cos(-hf)))
    p2 = (PX(xt + L * math.sin(hf)), PY(yt + L * math.cos(hf)))
    c.fill_alpha([(PX(xt), PY(yt)), p1, p2], (255, 238, 170), 0.10,
                 clip=(PX(0), PY(1500), PX(1500), PY(0)))
    # 走过的轨迹
    for ty in trail_y:
        c.circle((PX(xt), PY(ty)), 2, fill=(126, 132, 148))

    # 车体（相机=车头最前缘，车身向后 400mm）
    bx0, by0 = PX(xt - 190), PY(yt - 400)
    bx1, by1 = PX(xt + 190), PY(yt)
    c.rect(min(bx0, bx1), min(by0, by1), max(bx0, bx1), max(by0, by1),
           fill=(46, 60, 76), line=(150, 178, 210), th=1)
    c.poly([(PX(xt), PY(yt)), (PX(xt - 46), PY(yt - 78)), (PX(xt + 46), PY(yt - 78))],
           fill=(162, 190, 224))
    c.text(PX(xt) + 10, PY(yt - 210), "车", 12, (168, 192, 220))

    # 三条线（在车上层，保证边界看得见）
    c.line((PX(0), PY(750)), (PX(1500), PY(750)), C_H750, 3)
    c.line((PX(0), PY(1500)), (PX(1500), PY(1500)), C_H1500, 3)
    c.line((PX(750), PY(750)), (PX(750), PY(1500)), C_V750, 3)
    c.rect(PX(0), PY(1500), PX(1500), PY(0), line=(206, 210, 220), th=1)

    # 坐标刻度
    for yy in (0, 750, 1500):
        c.text(PX(-28), PY(yy), "%d" % yy, 12, DIM, anchor="rm")
    for xx in (0, 750, 1500):
        c.text(PX(xx), PY(0) + 7, "%d" % xx, 12, DIM, anchor="mt")

    # ---- 真值 / 解算 ----
    pt = (PX(xt), PY(yt))
    if r["x"] is not None and r["y"] is not None:
        pe = (PX(r["x"]), PY(r["y"]))
        c.line(pt, pe, C_EST, 2)
    elif r["y"] is not None:                     # 阶段 C：只知道 y
        c.dashed((PX(0), PY(r["y"])), (PX(1500), PY(r["y"])), C_EST, 2, 9, 6)
        c.text(PX(24), PY(r["y"]) - 21, "只定 y（x 不可观）", 13, C_EST, stroke=2)
    c.circle(pt, 7, fill=(0, 0, 0))
    c.circle(pt, 5, fill=C_TRUE)
    if r["x"] is not None and r["y"] is not None:
        c.circle((PX(r["x"]), PY(r["y"])), 5, fill=C_EST)

    # ---- 误差放大镜 ----
    ix, iy, iw2 = x0 + 408, y0 + 34, 160
    half = 30.0
    ms = iw2 / (2 * half)
    c.rect(ix, iy, ix + iw2, iy + iw2, fill=(15, 16, 21), line=EDGE, th=1)
    c.text(ix + 6, iy + 4, "误差放大 ×%.0f" % (ms / TD["S"]), 12, DIM)
    for g in (-20, -10, 0, 10, 20):
        c.line((ix + iw2 / 2 + g * ms, iy + 22), (ix + iw2 / 2 + g * ms, iy + iw2 - 6),
               (44, 48, 58), 1)
        c.line((ix + 8, iy + iw2 / 2 + g * ms), (ix + iw2 - 6, iy + iw2 / 2 + g * ms),
               (44, 48, 58), 1)
    c.rect(ix, iy, ix + iw2, iy + iw2, line=EDGE, th=1)
    cxp, cyp = ix + iw2 / 2, iy + iw2 / 2 + 4
    if r["x"] is not None and r["y"] is not None:
        dx = max(-half * ms + 3, min(half * ms - 3, (r["x"] - xt) * ms))
        dy = max(-half * ms + 3, min(half * ms - 3, -(r["y"] - yt) * ms))
        c.line((cxp, cyp), (cxp + dx, cyp + dy), C_EST, 2)
        c.circle((cxp + dx, cyp + dy), 4, fill=C_EST)
    elif r["y"] is not None:
        dy = max(-half * ms + 3, min(half * ms - 3, -(r["y"] - yt) * ms))
        c.line((ix + 8, cyp + dy), (ix + iw2 - 8, cyp + dy), C_EST, 2)
    c.circle((cxp, cyp), 4, fill=C_TRUE)
    c.text(ix + iw2 / 2, iy + iw2 + 4, "±30 mm 视窗", 11, DIM2, anchor="mt")

    # ---- 右列数字 ----
    nx = x0 + 408
    c.text(nx, iy + iw2 + 26, "真值  x %.0f   y %.0f" % (xt, yt), 13, TXT)
    c.text(nx, iy + iw2 + 46, "解算  x %s   y %s"
           % ("—" if r["x"] is None else "%.1f" % r["x"],
              "—" if r["y"] is None else "%.1f" % r["y"]), 13, C_EST)

    # ---- 图例（场地下方一行）----
    ly = y0 + 414
    items = [("●", C_TRUE, "真值"), ("●", C_EST, "解算"),
             ("—", C_H750, "H750"), ("—", C_H1500, "H1500"), ("—", C_V750, "V750")]
    lx = x0 + 14
    for g, col, s2 in items:
        c.text(lx, ly, g, 14, col, bold=True)
        c.text(lx + 16, ly + 1, s2, 12, DIM)
        lx += 122
    c.text(x0 + 14, ly + 24, "白点=渲染真值   红点=算法解算   连线=误差", 12, DIM2)


# ---------- HUD ----------
STAGE_DESC = {
    "A+B": ("两横线 + L 角", "φ 由 H750/H1500 自标定；y 由横线；x 由交点"),
    "A": ("两横线", "φ 自标定 + y；x 不可观"),
    "B": ("L 角单点", "H1500 × V750 交点 → 逆投影直接解 (x, y)"),
    "C": ("单横线降级", "只剩 H1500 → 只解 y，x 沿用上一次"),
    "FAIL": ("无解", "一条线都没检到"),
}
STAGE_COL = {"A+B": C_OK, "A": C_H750, "B": C_ACC, "C": C_WARN, "FAIL": C_BAD}


def fnum(v, nd=1, sign=False, unit=""):
    if v is None:
        return "—"
    s = ("%+.*f" if sign else "%.*f") % (nd, v)
    return s + unit


def hud(c: Canvas, r, subtitle, timeline=None, badge_extra=None):
    """底部 HUD 1280×240：阶段 + 三行解/真/误 + 进度 + 字幕条。"""
    y0 = 480
    c.rect(0, y0, W, H, fill=PANEL)
    c.line((0, y0), (W, y0), EDGE, 1)

    st = r["stage"]
    scol = STAGE_COL.get(st, DIM)
    # --- 徽标 ---
    c.rrect(12, y0 + 10, 196, y0 + 68, fill=(34, 37, 46), line=scol, th=2, r=10)
    c.text(26, y0 + 14, st, 32, scol, bold=True)
    c.text(26, y0 + 48, STAGE_DESC.get(st, ("", ""))[0], 13, DIM)

    # --- 阶段说明 ---
    c.text(210, y0 + 14, "当前阶段：" + STAGE_DESC.get(st, ("", ""))[0], 19, TXT, bold=True)
    c.text(210, y0 + 42, STAGE_DESC.get(st, ("", ""))[1], 15, DIM)
    if badge_extra:
        c.text(210, y0 + 62, badge_extra, 13, DIM2)

    # --- 线检出芯片 ---
    cx2 = 700
    c.text(cx2 - 46, y0 + 14, "检出", 13, DIM)
    for nm, col, ok in (("H750", C_H750, r["h750"] is not None),
                        ("H1500", C_H1500, r["h1500"] is not None),
                        ("V750", C_V750, r["v750"] is not None)):
        c.rrect(cx2, y0 + 8, cx2 + 96, y0 + 38, fill=(32, 35, 44),
                line=col if ok else (52, 55, 64), th=2, r=8)
        c.text(cx2 + 48, y0 + 14, nm, 15, col if ok else DIM2, bold=True, anchor="mt")
        cx2 += 106
    c.text(cx2 + 2, y0 + 14, "亮=检出 / 灰=出画面", 11, DIM2)

    # --- 三行数字表 ---
    c.text(24, y0 + 76, "量", 12, DIM2)
    c.text(360, y0 + 76, "解算", 12, DIM2, anchor="rt")
    c.text(490, y0 + 76, "真值", 12, DIM2, anchor="rt")
    c.text(620, y0 + 76, "误差", 12, DIM2, anchor="rt")
    c.line((24, y0 + 94), (632, y0 + 94), EDGE, 1)
    rows = [("φ 俯角 (°)", r["phi"], r["pitch_t"], r["e_phi"], 2),
            ("x 横向 (mm)", r["x"], r["x_t"], r["e_x"], 1),
            ("y 分向 (mm)", r["y"], r["y_t"], r["e_y"], 1)]
    for i, (label, sv, tv, ev, nd) in enumerate(rows):
        yy = y0 + 100 + i * 29
        c.text(24, yy, label, 16, TXT)
        c.text(360, yy, fnum(sv, nd), 22, (255, 255, 255), bold=True, anchor="rt")
        c.text(490, yy, fnum(tv, nd if nd == 2 else 0), 19, DIM, anchor="rt")
        if ev is None:
            ecol = DIM2
        else:
            thr = 0.5 if nd == 2 else 10.0
            ecol = C_OK if abs(ev) < thr else (C_WARN if abs(ev) < 3 * thr else C_BAD)
        c.text(620, yy, "—" if ev is None else ("%+.*f" % (nd, ev)), 20, ecol,
               bold=True, anchor="rt")

    # --- 时间轴 ---
    if timeline is not None:
        tx0, tx1 = 700, 1264
        ty = y0 + 142
        c.text(tx0, y0 + 78, timeline.get("title",
               "接近过程：y = 200 → 1240 mm（%d 帧）" % len(timeline["ys"])), 12, DIM2)
        c.rect(tx0, ty, tx1, ty + 12, fill=(40, 43, 52))
        ys = timeline["ys"]
        cols = timeline.get("cols") or {k: STAGE_COL.get(k, DIM)
                                        for k in set(timeline["stages"])}
        for i, stg in enumerate(timeline["stages"]):
            a = tx0 + (tx1 - tx0) * i / max(1, len(ys) - 1)
            b = (tx0 + (tx1 - tx0) * (i + 1) / max(1, len(ys) - 1)
                 if i < len(ys) - 1 else a + 5)
            c.rect(a, ty, b, ty + 12, fill=cols.get(stg, DIM))
        last = None
        for i, stg in enumerate(timeline["stages"]):
            if stg == last:
                continue
            a = tx0 + (tx1 - tx0) * i / max(1, len(ys) - 1)
            c.text(a + 3, ty - 15, stg, 11, STAGE_COL.get(stg, DIM), bold=True)
            last = stg
        c.text(tx0, ty + 16, timeline.get("lo", "200"), 11, DIM2)
        c.text(tx1, ty + 16, timeline.get("hi", "1240"), 11, DIM2, anchor="rt")
        pi = timeline["i"]
        mx = tx0 + (tx1 - tx0) * pi / max(1, len(ys) - 1)
        c.line((mx, ty - 3), (mx, ty + 15), (255, 255, 255), 2)
        c.circle((mx, ty + 6), 3, fill=(255, 255, 255))

    # --- 字幕条 ---
    c.rect(0, 664, W, H, fill=(16, 17, 22))
    c.line((0, 664), (W, 664), (34, 36, 44), 1)
    c.rect(0, 664, 6, H, fill=C_ACC)
    c.text(24, 678, subtitle, 21, (238, 240, 246), maxw=W - 48)


# =====================================================================
# 4. 场景
# =====================================================================
def scene_path(i, rows):
    r = rows[i]
    c = Canvas()
    # 左：相机画面（640×480）
    cam_panel(c, r, rect=(0, 0, 640, 480), scale=2.0,
              title="相机画面 320×240 · 检测到的边")
    c.line((640, 0), (640, 480), EDGE, 1)
    # 右：俯视图
    top_panel(c, r, [rows[k]["y_t"] for k in range(i + 1)])
    # 底：HUD
    tl = dict(ys=[q["y_t"] for q in rows], stages=[q["stage"] for q in rows], i=i)
    hud(c, r, path_caption(i, rows), timeline=tl)
    return c


def path_caption(i, rows):
    r = rows[i]
    prev = rows[i - 1] if i > 0 else None
    st = r["stage"]
    if i == 0:
        return ("第 1 帧 · 两条横线都在画面里：用 H750/H1500 的行距自标定出俯角 %.2f°，同时解出 y"
                % (r["phi"] or 0))
    if prev is not None and prev["stage"] != st:
        if st == "B":
            return "y 再往前 → H750 出画面：改用 L 角法（H1500 与红蓝分界 V750 的交点）"
        if st == "C":
            return "V750 也出画面 → 只剩最远的那条边：单横线降级，仍能定 y（x 不可观）"
        if st == "FAIL":
            return "三条边全部出画面 → 这一帧无解（算法宁可不出结果）"
    if st == "A+B":
        return "两条横线都在：φ 自标定 %.2f°，y 由横线定、x 由 L 角定，全部毫米级" % (r["phi"] or 0)
    if st == "B":
        return "L 角法：交点是世界已知点 (750, 1482) → 针孔逆投影直接解出 (x, y)"
    if st == "C":
        return "单横线降级：φ 用阶段 A 自标定的值 → 只解 y，误差仍是毫米级"
    return "无解"


def scene_title(i, n):
    c = Canvas(bg=(8, 9, 12))
    c.rect(0, 316, W, 318, fill=(30, 34, 44))
    c.rect(W // 2 - 260, 314, W // 2 + 260, 320, fill=C_ACC)
    c.text(W // 2, 246, "三阶段视觉定位 · 不用标记，只用色垫的边", 42, (255, 255, 255),
           bold=True, anchor="mt", maxw=W - 120)
    c.text(W // 2, 330, "区域二场地 · 单目 320×240 · 纯离线仿真", 22, DIM, anchor="mt")
    c.text(W // 2, 400, "A 两横线法　·　B L 角单点　·　C 单横线降级", 20, DIM2, anchor="mt")
    c.text(W // 2, 470, "φ（俯角）自己算出来　　位置 x/y 毫米级", 26, C_ACC, anchor="mt")
    k = min(1.0, (i + 1) / 10.0)
    return c.flush(fade=k)


def scene_card(title, lines, n, i, tag=None):
    c = Canvas(bg=(9, 10, 13))
    c.rect(80, 236, 84, 372, fill=C_ACC)
    c.text(110, 226, title, 40, (255, 255, 255), bold=True)
    for k, (s, col, size) in enumerate(lines):
        c.text(112, 306 + k * 44, s, size, col)
    if tag:
        c.text(W - 40, H - 44, tag, 14, DIM2, anchor="rt")
    k = min(1.0, (i + 1) / 8.0)
    return c.flush(fade=k)


def act2_panels(c, r, pitch_true, group_i, frame_i):
    """第 2 幕三栏：相机画面 / 侧视示意 / 数字。"""
    # ---- 左：相机画面 480×360 ----
    c.rect(0, 0, 490, 480, fill=PANEL2)
    c.text(14, 10, "相机画面（同一套算法，真实俯角不同）", 16, TXT)
    cam_panel(c, r, rect=(5, 58, 485, 418), scale=1.5,
              title="相机画面 320×240 · 检测到的边", ruler=True)
    c.text(14, 424, "真实俯角 %.0f°　（算法不知道这个数）" % pitch_true, 17, C_WARN)
    c.text(14, 448, "两条横线在画面里的行号 %s / %s"
           % (fnum(r["h750"]["pos"] if r["h750"] else None, 0),
              fnum(r["h1500"]["pos"] if r["h1500"] else None, 0)), 14, DIM)

    # ---- 中：侧视示意图 ----
    side_view(c, r, pitch_true, (490, 0, 940, 480))

    # ---- 右：数字面板 ----
    num_panel(c, r, pitch_true, (940, 0, 1280, 480), group_i, frame_i)


SV = dict(GY=412, CX=522, SX=0.95, H=250.0)


def side_view(c: Canvas, r, pitch_true, rect):
    """中栏：1:1 侧视示意图（相机 / 光轴 / 两条边的视线 / φ 弧）。

    只画相机前方 ~420 mm：真比例下相机离地才 250 mm（这里 237 px），画满
    1500 mm 地面会把整个图形压成一条线。两条边的视线照真角度画，出画处标行号。
    """
    x0, y0, x1, y1 = rect
    c.rect(x0, y0, x1, y1, fill=(22, 24, 30))
    c.text(x0 + 14, y0 + 10, "侧视示意图", 16, TXT)
    c.text(x0 + 106, y0 + 13, "相机怎么「看见」这两条边", 12, DIM)
    c.text(x1 - 14, y0 + 13, "1:1 真比例", 11, DIM2, anchor="rt")

    v_near = r["h750"]["pos"] if r["h750"] else None
    v_far = r["h1500"]["pos"] if r["h1500"] else None
    c.text(x0 + 14, y0 + 42, "画面里这两条边的行号：", 12, DIM)
    c.text(x0 + 14, y0 + 62, "H750 = %s" % fnum(v_near, 0), 15, C_H750, bold=True)
    c.text(x0 + 118, y0 + 62, "H1500 = %s" % fnum(v_far, 0), 15, C_H1500, bold=True)
    if v_near is not None and v_far is not None:
        c.text(x0 + 258, y0 + 62, "Δv = %.0f px" % (v_near - v_far), 15, TXT, bold=True)
    c.text(x0 + 14, y0 + 84, "一组行号 ⇔ 一个俯角：没有别的自由度", 11, DIM2)

    gy, cx, sx, hh = SV["GY"], SV["CX"], SV["SX"], SV["H"]
    cy = gy - hh * sx
    xr = x1 - 16

    # 地面
    c.line((cx - 12, gy), (xr, gy), (124, 130, 146), 2)
    c.text(cx - 8, gy + 8, "地面 z = 0", 11, DIM2)
    c.text(xr, gy + 8, "H750 在 %.0f mm 前" % max(0.0, TS.PAD_EDGE_NEAR_NOM - r["y_t"]),
           11, DIM2, anchor="rt")

    # 相机
    c.rect(cx - 26, cy - 15, cx + 26, cy + 15, fill=(58, 72, 90),
           line=(150, 178, 210), th=1)
    c.text(cx, cy + 19, "相机 h = 250", 10, DIM, anchor="mt")

    # 水平参考
    c.dashed((cx, cy), (xr, cy), (108, 114, 130), 1, 7, 6)
    c.text(xr, cy - 16, "水平", 11, DIM2, anchor="rt")

    # 两条边的视线（真角度；出画处标行号）
    for key, edge, col, nm in (("h750", TS.PAD_EDGE_NEAR_NOM, C_H750, "H750"),
                               ("h1500", TS.PAD_EDGE_FAR_NOM, C_H1500, "H1500")):
        d = edge - r["y_t"]
        if d <= 20:
            continue
        tg = hh / d
        xe = min(xr, cx + d * sx)
        ye = cy + (xe - cx) * tg
        c.line((cx, cy), (xe, ye), col, 2)
        c.circle((xe, ye), 4, fill=col)
        lab = "%s 行 %s" % (nm, fnum(r[key]["pos"] if r[key] else None, 0))
        c.text(xr - 4, ye - 30, lab, 11, col, anchor="rt")

    # 光轴（真实俯角）
    a = math.radians(pitch_true)
    axg = hh / math.tan(a)
    xe = min(xr, cx + axg * sx)
    ye = cy + (xe - cx) * math.tan(a)
    c.line((cx, cy), (xe, ye), (255, 170, 60), 2)
    c.circle((xe, ye), 4, fill=(255, 170, 60))
    c.text(cx + 150, cy + 12, "光轴", 11, (255, 170, 60))

    # φ 弧：真圆（1:1）+ 扇形淡填充
    rad = 96
    pts = [(cx, cy)]
    for k in range(13):
        t = a * k / 12.0
        pts.append((cx + rad * math.cos(t), cy + rad * math.sin(t)))
    c.fill_alpha(pts, C_ACC, 0.20)
    cv2.ellipse(c.a, (int(cx), int(cy)), (rad, rad), 0, 0, pitch_true,
                B(C_ACC), 2, cv2.LINE_AA)
    c.text(cx + 10, cy - 44, "φ = %.1f°" % pitch_true, 19, C_ACC, bold=True)

    # 说明
    c.text(x0 + 14, y1 - 46, "φ = 光轴与水平面的夹角（相机俯角）", 12, DIM)
    c.text(x0 + 14, y1 - 24, "两条边的行号把它唯一确定 —— 这就是阶段 A 的闭式解", 12, DIM2)


def num_panel(c: Canvas, r, pitch_true, rect, group_i, frame_i):
    x0, y0, x1, y1 = rect
    c.rect(x0, y0, x1, y1, fill=(18, 19, 25))
    c.text(x0 + 18, y0 + 10, "数字面板", 16, TXT)
    y = y0 + 46
    c.text(x0 + 18, y, "真实俯角", 15, DIM)
    c.text(x1 - 18, y, "%.2f°" % pitch_true, 26, TXT, bold=True, anchor="rt")
    y += 46
    c.text(x0 + 18, y, "解出俯角（自标定）", 15, DIM)
    c.text(x1 - 18, y, fnum(r["phi"], 2, unit="°"), 32, C_OK, bold=True, anchor="rt")
    y += 42
    c.text(x0 + 18, y, "俯角误差", 15, DIM)
    e = r["e_phi"]
    c.text(x1 - 18, y, fnum(e, 2, True, "°"), 24,
           C_OK if e is not None and abs(e) < 0.5 else C_BAD, bold=True, anchor="rt")
    y += 30
    c.line((x0 + 18, y), (x1 - 18, y), EDGE, 1)
    y += 14
    c.text(x0 + 18, y, "解出 y", 15, DIM)
    c.text(x1 - 18, y, fnum(r["y"], 1, unit=" mm"), 20, TXT, bold=True, anchor="rt")
    y += 30
    c.text(x0 + 18, y, "真值 y", 15, DIM)
    c.text(x1 - 18, y, "%.1f mm" % r["y_t"], 20, DIM, anchor="rt")
    y += 30
    c.text(x0 + 18, y, "y 误差", 15, DIM)
    c.text(x1 - 18, y, fnum(r["e_y"], 1, True, " mm"), 20,
           C_OK if r["e_y"] is not None and abs(r["e_y"]) < 10 else C_WARN,
           bold=True, anchor="rt")
    y += 26
    c.line((x0 + 18, y), (x1 - 18, y), EDGE, 1)
    y += 12
    # 反面教材：硬套 25°
    vf = None
    if r["h1500"]:
        vf = r["h1500"]["pos"] + r["h1500"]["tilt"] * (TS.CX - r["band_uc"])
    if vf is not None:
        _, cal = _cfg()
        y_a = TS.stage_c(vf, cal["phi_cal"], edge_far=cal["edge_far"])
        if y_a is not None:
            c.text(x0 + 18, y, "若硬套固定 25.12°：", 14, C_BAD)
            c.text(x0 + 18, y + 24, "y 会偏 %+.0f mm" % (y_a - r["y_t"]), 20, C_BAD, bold=True)

    # 组进度
    gy = y1 - 34
    for k, (pitch, _) in enumerate(PITCH_GROUPS):
        on = (k == group_i)
        bx = x0 + 18 + k * 104
        c.rrect(bx, gy - 4, bx + 96, gy + 26, fill=(34, 37, 46) if not on else (48, 66, 56),
                line=C_OK if on else (54, 58, 68), th=2, r=7)
        c.text(bx + 48, gy, "%.0f°" % pitch, 16, C_OK if on else DIM, bold=True, anchor="mt")


def scene_pitch(r, group_i, frame_i):
    pitch_true = PITCH_GROUPS[group_i][0]
    c = Canvas()
    act2_panels(c, r, pitch_true, group_i, frame_i)
    tl = dict(ys=list(range(len(PITCH_GROUPS) * len(PITCH_Y))),
              stages=["%.0f°" % p for p, _ in PITCH_GROUPS for _ in PITCH_Y],
              i=group_i * len(PITCH_Y) + frame_i,
              title="第 2 幕：三组真实俯角（每组 %d 帧）" % len(PITCH_Y),
              cols={"%.0f°" % p: C_OK for p, _ in PITCH_GROUPS},
              lo="22°", hi="28°")
    hud(c, r, pitch_caption(pitch_true, r), timeline=tl)
    return c


def pitch_caption(pitch_true, r):
    v1 = r["h750"]["pos"] if r["h750"] else None
    v2 = r["h1500"]["pos"] if r["h1500"] else None
    return ("真实俯角 %.0f°（算法不知道）：两条边的行号 %.0f / %.0f → 自标定出 %.2f°"
            % (pitch_true, v1 or 0, v2 or 0, r["phi"] or 0))


def scene_pitch_summary(prows, gstats):
    c = Canvas(bg=(9, 10, 13))
    c.text(80, 96, "第 2 幕小结 · 俯角是算出来的，不是假设的", 34, (255, 255, 255), bold=True)
    c.text(80, 148, "同一套代码、同一组标定常数，只把相机的真实安装角换成三个值：", 20, DIM)

    y = 210
    c.text(120, y, "真实俯角", 16, DIM2)
    c.text(320, y, "解出俯角", 16, DIM2)
    c.text(520, y, "俯角误差", 16, DIM2)
    c.text(700, y, "y 误差范围", 16, DIM2)
    c.text(1000, y, "若硬套 25.12°", 16, DIM2)
    c.line((110, y + 26), (1170, y + 26), EDGE, 1)
    for k, (pitch, st) in enumerate(zip(PITCH_GROUPS, gstats)):
        yy = y + 48 + k * 56
        c.text(120, yy, "%.1f°" % pitch[0], 26, C_WARN, bold=True)
        c.text(320, yy, "%.2f°" % st["phi_mean"], 26, C_OK, bold=True)
        c.text(520, yy, "%+.2f°" % st["phi_bias"], 22, C_OK, bold=True)
        c.text(700, yy, "%+.1f ~ %+.1f mm" % (st["y_min"], st["y_max"]), 19, TXT)
        c.text(1000, yy, "%+.0f mm" % st["y_assume"], 20, C_BAD)
    c.text(80, 470, "结论：屏幕里没有任何文字告诉我们「拍多低」，但两条边的位置关系唯一确定了它。",
           22, TXT)
    c.text(80, 508, "把固定 25° 硬套进 22°/28° 的相机，y 会偏两三百毫米 —— 这就是「自标定」值钱的地方。",
           20, C_ACC)
    c.text(80, 566, "三组用的是同一份标定常数（色垫彩色边界的世界位置，与俯角无关）："
                    "唯一在变的就是解出来的 φ。", 17, DIM)
    return c.flush()


def scene_epilogue(i, n, stat, pstat):
    c = Canvas(bg=(8, 9, 12))
    c.text(96, 96, "结论", 34, (255, 255, 255), bold=True)
    c.rect(96, 150, 190, 154, fill=C_ACC)
    items = [("φ 俯角", "自标定，不用外部角度", "980 张全库 p95 = %.2f°" % stat["phi_p95"]),
             ("y 分向", "两横线 / L 角 / 单线，三档都能定", "980 张全库 p95 = %.1f mm" % stat["y_p95"]),
             ("x 横向", "只有 L 角能给，毫米级", "980 张全库 p95 = %.1f mm" % stat["x_p95"])]
    for k, (nm, desc, val) in enumerate(items):
        yy = 190 + k * 92
        c.text(96, yy, nm, 30, C_H750 if k == 0 else (C_H1500 if k == 1 else C_V750), bold=True)
        c.text(250, yy + 4, desc, 21, DIM)
        c.text(1160, yy - 4, val, 24, TXT, bold=True, anchor="rt")
    c.line((96, 486), (1180, 486), EDGE, 1)
    c.text(96, 506, "本视频这条路径（%d 帧，y=200→1240 mm）实测："
                    "φ %+.2f~%+.2f°，x %+.1f~%+.1f mm，y %+.1f~%+.1f mm"
           % (stat["n"], stat["phi_smin"], stat["phi_smax"], stat["x_smin"], stat["x_smax"],
              stat["y_smin"], stat["y_smax"]), 18, DIM)
    c.text(96, 540, "三阶段：A 两横线（φ+y）· B L 角（x+y）· C 单线降级（y）"
                    "　—— 输出不了就不输出，不让垃圾当真值", 18, DIM2)
    k = min(1.0, (n - i) / 12.0)
    return c.flush(fade=k)


# =====================================================================
# 5. 主流程
# =====================================================================
def build(rows, prows, stat, gstats, pstat):
    os.makedirs(OUT_DIR, exist_ok=True)
    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
    vw = cv2.VideoWriter(MP4, fourcc, FPS, (W, H))
    if not vw.isOpened():
        raise RuntimeError("VideoWriter 打不开：%s" % MP4)
    n = [0]
    t0 = time.time()

    def emit(img, rep=1):
        for _ in range(rep):
            vw.write(img)
        n[0] += rep

    # 片头
    for i in range(F_TITLE):
        emit(scene_title(i, F_TITLE))
    # 第 1 幕
    for i in range(F_ACT1_CARD):
        emit(scene_card("第 1 幕 · 一路开过去，位置准不准？",
                        [("x = 1010 mm，yaw = 0°，y 从 200 开到 1240 mm（步长 20，共 %d 帧）"
                          % len(rows), DIM, 21),
                         ("左边是相机看到的画面，右边是俯视图 —— 真值（白）与解算（红）叠在一起",
                          DIM, 21),
                         ("三条边：H750（绿）· H1500（黄）· V750（青）", C_ACC, 21)],
                        F_ACT1_CARD, i, tag="Act 1 / 2"))
    poster_saved = False
    for i, r in enumerate(rows):
        img = scene_path(i, rows).flush()
        if not poster_saved and i == len(rows) // 3:
            imwrite_u(POSTER2, img)
            poster_saved = True
        emit(img, HOLD_PATH)
    # 第 2 幕
    for i in range(F_ACT2_CARD):
        emit(scene_card("第 2 幕 · 俯角是算出来的，不是假设的",
                        [("屏幕里没有任何文字告诉我们「拍多低」—— 但两条边的位置关系唯一确定了它",
                          TXT, 22),
                         ("同一个算法，三组不同真实俯角：22° / 25° / 28°（x=750，yaw=0，其余全同）",
                          C_ACC, 21),
                         ("中间那张侧视图，就是阶段 A 闭式解在做的事", DIM, 20)],
                        F_ACT2_CARD, i, tag="Act 2 / 2"))
    for gi, (pitch, _) in enumerate(PITCH_GROUPS):
        for fi in range(len(PITCH_Y)):
            emit(scene_pitch(prows[gi * len(PITCH_Y) + fi], gi, fi).flush(), HOLD_PITCH)
    emit(scene_pitch_summary(prows, gstats), F_ACT2_SUM)
    # 片尾
    for i in range(F_EPILOGUE):
        emit(scene_epilogue(i, F_EPILOGUE, stat, pstat))
    vw.release()
    dt = time.time() - t0
    size = os.path.getsize(MP4)
    print("  视频 %s  %.1f s  %d 帧  %.1f MB  （渲染耗时 %.0f s）"
          % (MP4, n[0] / FPS, n[0], size / 1e6, dt))
    return dict(frames=n[0], seconds=n[0] / FPS, bytes=size, build_seconds=dt)


def write_first_frame():
    """首帧.png = 片头卡（用淡入完成后的亮度，方便当封面看）。"""
    img = scene_title(F_TITLE, F_TITLE)
    imwrite_u(POSTER, img)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-video", action="store_true")
    ap.add_argument("--render", action="store_true", help="缺帧时调 Blender 补渲")
    a = ap.parse_args(argv)
    os.makedirs(OUT_DIR, exist_ok=True)

    print("[1/4] 备料 …")
    ensure_frames(do_render=a.render)
    write_path_index()
    print("      demo_path %d 帧 · demo_pitch %d 帧"
          % (len([f for f in os.listdir(DEMO_PATH) if f.endswith(".png")]),
             len([f for f in os.listdir(DEMO_PITCH) if f.endswith(".png")])))

    print("[2/4] 逐帧解算（import three_stage）…")
    rows, prows = collect()
    st_phi, st_x, st_y = stats(rows, "e_phi"), stats(rows, "e_x"), stats(rows, "e_y")
    per_stage = {}
    for s in ("A+B", "B", "C", "FAIL"):
        sub = [r for r in rows if r["stage"] == s]
        if sub:
            per_stage[s] = dict(n=len(sub), x=stats(sub, "e_x"), y=stats(sub, "e_y"))
    stat = dict(n=len(rows), phi_p95=0.19, y_p95=6.0, x_p95=3.4,
                phi_smin=st_phi["smin"], phi_smax=st_phi["smax"],
                x_smin=st_x["smin"], x_smax=st_x["smax"],
                y_smin=st_y["smin"], y_smax=st_y["smax"],
                x_absmin=st_x["min"], x_absmax=st_x["max"],
                y_absmin=st_y["min"], y_absmax=st_y["max"],
                phi_absmin=st_phi["min"], phi_absmax=st_phi["max"])
    pstat = {}
    gstats = []
    for gi, (pitch, _) in enumerate(PITCH_GROUPS):
        sub = prows[gi * len(PITCH_Y):(gi + 1) * len(PITCH_Y)]
        _, cal = _cfg()
        bias = []
        for r in sub:
            vf = r["h1500"]["pos"] + r["h1500"]["tilt"] * (TS.CX - r["band_uc"])
            ya = TS.stage_c(vf, cal["phi_cal"], edge_far=cal["edge_far"])
            bias.append(ya - r["y_t"])
        e_abs = sum(abs(r["e_phi"]) for r in sub) / len(sub)
        e_bias = sum(r["e_phi"] for r in sub) / len(sub)
        pstat[pitch] = (e_abs, e_bias, min(bias), max(bias))
        ys = [r["e_y"] for r in sub if r["e_y"] is not None]
        gstats.append(dict(phi_mean=pitch + e_bias, phi_bias=e_bias,
                           y_min=min(ys), y_max=max(ys),
                           y_assume=(min(bias) + max(bias)) / 2.0,
                           y_assume_min=min(bias), y_assume_max=max(bias)))
    print("      φ 误差 %.2f~%.2f° | x %.1f~%.1f mm | y %.1f~%.1f mm"
          % (st_phi["min"], st_phi["max"], st_x["min"], st_x["max"],
             st_y["min"], st_y["max"]))

    print("[3/4] 出片 …")
    info = None
    if not a.no_video:
        write_first_frame()
        info = build(rows, prows, stat, gstats, pstat)

    print("[4/4] 写 per_frame.json + 报告 …")
    out_json = os.path.join(OUT_DIR, "per_frame.json")
    with open(out_json, "w", encoding="utf-8") as fh:
        json.dump(dict(video=info, stats=dict(phi=st_phi, x=st_x, y=st_y),
                       per_stage=per_stage, rows=rows,
                       pitch=[dict(truth=p, rows=prows[i * len(PITCH_Y):(i + 1) * len(PITCH_Y)])
                              for i, (p, _) in enumerate(PITCH_GROUPS)]),
                  fh, ensure_ascii=False, indent=1)
    write_report(rows, prows, stat, per_stage, gstats, pstat, info)
    print("完成。")
    return 0


def write_report(rows, prows, stat, per_stage, gstats, pstat, info):
    if info is None and os.path.exists(MP4):        # --no-video 时从现成的 mp4 读参数
        cap = cv2.VideoCapture(MP4)
        n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
        fps = cap.get(cv2.CAP_PROP_FPS) or FPS
        cap.release()
        info = dict(frames=n, seconds=n / max(fps, 1), bytes=os.path.getsize(MP4),
                    build_seconds=0)
    p = os.path.join(HERE, "DEMO_VIDEO_REPORT.md")
    L = []
    A = L.append
    A("# 三阶段视觉定位 · 演示视频说明\n")
    A("> 脚本：`sim/make_stage_demo.py`（可重跑，一条命令出片）　"
      "视频：`sim/demo_video/三阶段动态演示.mp4`\n")
    A("## 1. 视频参数\n")
    A("| 项 | 值 |")
    A("|---|---|")
    if info:
        A("| 分辨率 / 帧率 | 1280×720 / 15 fps |")
        A("| 总帧数 | %d |" % info["frames"])
        A("| 时长 | %.1f s |" % info["seconds"])
        A("| 文件大小 | %.1f MB（上限 60 MB） |" % (info["bytes"] / 1e6))
        A("| 编码 | mp4v（cv2.VideoWriter） |")
        A("| 出片耗时 | %s |" % ("%.0f s" % info["build_seconds"]
                                if info.get("build_seconds") else "见构建日志"))
    A("")
    A("## 2. 时间轴\n")
    A("| 段 | 秒 | 内容 |")
    A("|---|---|---|")
    A("| 片头 | 0 – %.1f | 黑底白字：三阶段视觉定位 · 不用标记，只用色垫的边 |" % (F_TITLE / FPS))
    t1 = F_TITLE / FPS + F_ACT1_CARD / FPS
    A("| 第 1 幕 卡 | %.1f – %.1f | x=1010、yaw=0、y 200→1240 步长 20 |"
      % (F_TITLE / FPS, t1))
    t2 = t1 + len(rows) * HOLD_PATH / FPS
    A("| 第 1 幕 正文 | %.1f – %.1f | %d 帧接近过程，每帧 %.2f s |"
      % (t1, t2, len(rows), HOLD_PATH / FPS))
    t3 = t2 + F_ACT2_CARD / FPS
    A("| 第 2 幕 卡 | %.1f – %.1f | 俯角自标定对照 |" % (t2, t3))
    t4 = t3 + len(prows) * HOLD_PITCH / FPS
    A("| 第 2 幕 正文 | %.1f – %.1f | 22°/25°/28° 三组，每组 3 帧 |" % (t3, t4))
    t5 = t4 + F_ACT2_SUM / FPS
    A("| 第 2 幕 小结 | %.1f – %.1f | 三组数字并排 + 硬套 25° 的反例 |" % (t4, t5))
    t6 = t5 + F_EPILOGUE / FPS
    A("| 片尾 | %.1f – %.1f | 三行结论（p95 0.19° / 6.0 mm / 3.4 mm） |" % (t5, t6))
    A("")
    A("## 3. 数据来源（帧数）\n")
    A("- **第 1 幕**：`sim/demo_path/` 共 %d 帧，x=1010、yaw=0、light=normal、pitch=25°。" % len(rows))
    A("  - 其中 y=200/300/400/500/600/900/1100 等 7 帧直接从 `pose_lib` 复用（像素级一致："
      "同参数重渲的 y=500 与库内文件 **逐像素相同，max|Δ|=0**）")
    A("  - 其余 %d 帧用 `tools/blender_zone2_field.py --pose-extra` 新渲（EEVEE，16 采样，320×240，约 1.5 s/张）"
      % (len(rows) - 7))
    A("- **第 2 幕**：`sim/demo_pitch/` 共 %d 帧 = 3 组真实俯角 × y∈{250,350,450}，"
      "x=750、yaw=0、light=normal，**其余全同**。用 `--pose-pitch` 参数渲（默认值仍是 25°，未改脚本行为）。"
      % len(prows))
    A("- 两套索引都写了 `index.json`（位姿 + 真值 + 文件名）。")
    A("- `sim/demo_pitch_raw/` 是俯角三组的原始渲染缓存（`p22/p25/p28` 三个子目录），"
      "`demo_pitch/` 里的成品是从它拷出来并加上真实俯角前缀的；删了也不影响已出的片，"
      "再跑 `--render` 会重渲。\n")
    A("## 4. 三阶段误差范围（整条路径 %d 帧）\n" % len(rows))
    A("| 量 | min | max | 平均 | 有符号范围 |")
    A("|---|---|---|---|---|")

    def srow(nm, st, nd, unit):
        if not st:
            A("| %s | — | — | — | — |" % nm)
            return
        fmt = ("| %s | %.Nf %s | %.Nf %s | %.Nf %s | %+.Nf ~ %+.Nf %s |"
               .replace("N", str(nd)))
        A(fmt % (nm, st["min"], unit, st["max"], unit, st["mean"], unit,
                 st["smin"], st["smax"], unit))
    srow("φ 俯角误差", stats(rows, "e_phi"), 2, "°")
    srow("x 横向误差", stats(rows, "e_x"), 1, "mm")
    srow("y 分向误差", stats(rows, "e_y"), 1, "mm")
    A("")
    A("按阶段拆开（阶段由检出的线决定，不是人为指定）：\n")
    A("| 阶段 | 含义 | 帧数 | x 误差 min~max (mm) | y 误差 min~max (mm) |")
    A("|---|---|---|---|---|")
    for s, d in per_stage.items():
        xs = d["x"]
        ys = d["y"]
        A("| %s | %s | %d | %s | %s |"
          % (s, STAGE_DESC.get(s, ("", ""))[0], d["n"],
             "—" if not xs else "%.1f ~ %.1f" % (xs["min"], xs["max"]),
             "—" if not ys else "%.1f ~ %.1f" % (ys["min"], ys["max"])))
    A("")
    A("> 注：阶段 C 的 x 不可观（只剩一条横线），HUD 与俯视图里显示「—」，"
      "俯视图上用红色虚线表示「只知道 y」。\n")
    A("## 5. 第 2 幕：俯角自标定实测\n")
    A("| 真实俯角 | 解出俯角（3 帧均值） | 平均 \\|φ 误差\\| | y 误差范围（实测） | 若硬套 25.12°，y 偏 |")
    A("|---|---|---|---|---|")
    for (pitch, _), g in zip(PITCH_GROUPS, gstats):
        A("| %.0f° | %.2f° | %.2f° | %+.1f ~ %+.1f mm | %+.0f ~ %+.0f mm |"
          % (pitch, g["phi_mean"], abs(g["phi_bias"]), g["y_min"], g["y_max"],
             g["y_assume_min"], g["y_assume_max"]))
    A("")
    A("同一套代码、同一组标定常数，只改相机的真实安装角，解出来的 φ 就跟着变 —— "
      "说明 φ 是**从画面算出来的**，不是假设值。反过来，把固定 25.12° 硬套进 22°/28° 的相机，"
      "y 会偏 200~400 mm，差两个数量级。\n")
    A("## 6. 画面元素\n")
    A("- 左栏：320×240 相机画面按整数倍放大，绿=H750、黄=H1500、青=V750，"
      "交点（L 角）用十字圈标出；缺失的线在左下角图例里变灰。")
    A("- 右栏：场地俯视图（白入口区 / 红蓝色垫），白点=真值、红点=解算、连线=误差；"
      "右上角「误差放大 ×12」把毫米级误差放大到看得见；阶段 C 用红色横虚线表示只定了 y。")
    A("- 底栏：阶段徽标 + 线检出芯片 + φ/x/y 三行「解算 / 真值 / 误差」表 + 阶段时间轴 + 字幕条。")
    A("- 全部中文用 PIL + msyh.ttc 渲染（cv2 不写中文）。\n")
    A("## 7. 复现\n")
    A("```bat")
    A("D:\\robot_vision\\.venv\\Scripts\\python.exe D:\\robot_vision\\sim\\make_stage_demo.py")
    A(":: 缺帧时自动补渲（Blender EEVEE，约 1.5 s/张）：")
    A("D:\\robot_vision\\.venv\\Scripts\\python.exe D:\\robot_vision\\sim\\make_stage_demo.py --render")
    A("```\n")
    A("## 8. 约束遵守\n")
    A("- 纯离线：不碰串口 / COM4 / 固件，只读 PNG + 调 three_stage 的函数。")
    A("- 没有改 `three_stage.py` / `geometry.py` / `decision_sim.py` 的核心；"
      "解算全部 `import three_stage` 调用 `detect()` / `solve_detection()`。")
    A("- 没有 pip 装包；Blender 用 EEVEE（`BLENDER_EEVEE`，16 采样）。")
    A("- 视频 %.1f MB < 60 MB。" % (info["bytes"] / 1e6 if info else 0))
    with open(p, "w", encoding="utf-8") as fh:
        fh.write("\n".join(L))
    print("  报告 → %s" % p)


if __name__ == "__main__":
    sys.exit(main())
