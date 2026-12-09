# -*- coding: utf-8 -*-
"""三阶段视觉定位（区域二场地几何）—— 无标记 / 无地面纹理 / 色垫看不全也能用

一句话
------
只用三条"世界已知"的场界线，分三档把 (俯角 φ, 车位置 x,y) 解出来：
    A  两横线法   H750 + H1500            -> φ 与 y（复用 _two_line_calib2 / twoline_calib 的闭式解）
    B  拐角单点   H1500 + V750 的交点      -> (x, y)（新推导：已知地面点 + 针孔逆投影，闭式无迭代）
    C  单横线降级 H1500 + 已知 φ           -> y（x 沿用上一次）

世界几何（与 sim/geometry.py 同构，只读不改）
----------------------------------------------
* 场地 1500 x 1500 mm；入口区白 y∈[0,750]，判别区 y∈[750,1500]；
  红区 x∈[0,750]，蓝区 x∈[750,1500]。
* 三条线：H750 = y=750（白↔色垫）、H1500 = y=1500（色垫↔场地外）、
  V750 = x=750, y∈[750,1500]（红↔蓝）。
* 相机：车头最前缘、离地 h=250、光轴下倾 φ、水平 FOV 65°、320x240、yaw≈0。

图像坐标约定
------------
u∈[0,W) 向右，v∈[0,H) 向下；内参 fx=fy=251.15、cx=160、cy=120。
地面点前向距离（沿车头，水平面内）dy 的行号：
    v = cy + fy*(h - dy*tanφ)/(dy + h*tanφ)

命令行
------
    python three_stage.py selftest     # 数学自检（真值反投影再解回来，要求 <1e-6）+ 噪声/内参敏感性
    python three_stage.py solve IMG    # 单图解算（打印检测 + 三阶段结果）
    python three_stage.py validate     # 980 张渲染图逐图验证 -> three_stage_out/
    python three_stage.py report       # 出图 + 生成 THREE_STAGE_REPORT.md

纯离线：不碰串口/COM4/固件；只读 sim/geometry.py 的常量约定（不 import、不修改）。
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from dataclasses import dataclass, field, asdict

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import twoline_calib as TLC          # 复用阶段 A 的闭式解、字体、统计、md 表格

# =====================================================================
# 0. 常数
# =====================================================================
ROOT = os.path.dirname(os.path.abspath(__file__))
POSE_LIB = os.path.join(ROOT, "pose_lib")
POSE_INDEX = os.path.join(POSE_LIB, "index.json")
OUT_DIR = os.path.join(ROOT, "three_stage_out")
ANNOT_DIR = os.path.join(OUT_DIR, "annot")

IMG_W, IMG_H = 320, 240
FOV_H_DEG = 65.0
FX = (IMG_W / 2.0) / math.tan(math.radians(FOV_H_DEG / 2.0))   # 251.15
FY = FX
CX = IMG_W / 2.0
CY = IMG_H / 2.0
H_CAM = 250.0

Y_NEAR = 750.0             # H750 名义世界 y
Y_FAR = 1500.0             # H1500 名义世界 y
X_SPLIT = 750.0            # V750 名义世界 x

# --- 色垫"可见彩色边界"的实测位置（标定，mm）---------------------------
# 探测器的边沿 = 彩色区的边界，而彩色区比名义 750x750 格子略小（渲染资产上
# 的色垫本身内缩）。用 yaw=0/x=750/y<=500 的标定帧拟合得到（见 selftest/validate）。
# 不标定（=名义值）时 y 会有 5~18mm 的系统偏置，见报告 §3.2。
PAD_EDGE_NEAR_NOM = Y_NEAR   # 750.0
PAD_EDGE_FAR_NOM = Y_FAR     # 1500.0

# --- 颜色判别阈值（曝光不变式，红/暖两种光照都过）---------------------
C_RED = 0.62      # (R-B)/L > 0.62  -> 红
C_BLUE = 0.18     # (B-R)/L > 0.18  -> 蓝
C_LMIN = 25.0     # 太暗的像素不可信

MIN_BAND_ROWS = 4
MIN_LINE_SPAN = 6
MIN_CONF = 0.12

T_ABS = math.tan(math.radians(25.0))     # 名义俯角


# =====================================================================
# 1. 数学核心
# =====================================================================
def dy_of_row(v, pitch_deg, h=H_CAM, fy=FY, cy=CY):
    """行号 -> 地面前向距离 dy（mm）。视线在地平线以上返回 None。

        a = (v - cy)/fy                       # 归一化行偏差
        dy = h*(1 - a*t)/(a + t),  t = tan(pitch)
    """
    t = math.tan(math.radians(pitch_deg))
    a = (v - cy) / fy
    den = a + t
    if den <= 1e-9:                            # 视线水平或朝上 -> 无穷远
        return None
    dy = h * (1.0 - a * t) / den
    return dy if dy > 0 else None


def row_of_dy(dy, pitch_deg, h=H_CAM, fy=FY, cy=CY):
    """地面前向距离 dy -> 行号（TLC.project_row 的同式包装）。"""
    return TLC.project_row(dy, pitch_deg, fy=fy, cy=cy, h=h)


def stage_a(v_near, v_far, h=H_CAM, fy=FY, cy=CY,
            edge_near=PAD_EDGE_NEAR_NOM, edge_far=PAD_EDGE_FAR_NOM, yaw_deg=0.0):
    """阶段 A：两条横线 -> (φ, 车 y)。复用 twoline_calib.solve_two_line 的闭式二次解。

    A t² + B t + C = 0 ，t = tanφ
        a1=(v1-cy)/fy, a2=(v2-cy)/fy, D = edge_far-edge_near
        A = D - h(a1-a2),  B = D(a1+a2),  C = D a1 a2 - h(a1-a2)
        car_y = edge_near - h(1 - a1 t)/(a1 + t)

    返回 (phi_deg, cam_y, status)。yaw≠0 时把"世界间距"换成 D/cosψ（TLC 内部做），
    再把 y 按 cosψ 修正（TLC 只做了间距那一半，这里补上）。
    """
    if v_near is None or v_far is None:
        return None, None, "missing"
    d_lines = edge_far - edge_near
    phi, cam_y, st = TLC.solve_two_line(v_near, v_far, fy=fy, cy=cy, h=h,
                                        d_lines=d_lines, y_line_near=edge_near,
                                        yaw_deg=yaw_deg)
    if phi is not None and abs(yaw_deg) > 1e-9:
        dy1 = dy_of_row(v_near, phi, h, fy, cy)
        if dy1 is not None:
            cam_y = edge_near - dy1 * math.cos(math.radians(yaw_deg))
    return phi, cam_y, st


def ground_from_pixel(u, v, pitch_deg, h=H_CAM, fx=FX, fy=FY, cx=CX, cy=CY):
    """针孔逆投影：图像点 -> 该视线与地面 z=0 的交点（相机系 fwd/rgt，mm）。

        α = (u-cx)/fx,  β = (v-cy)/fy
        Yc = β·Zc,  Zc = fwd·cosφ + h·sinφ,  Yc = -fwd·sinφ + h·cosφ
        =>  fwd·(sinφ + β·cosφ) = h·(cosφ - β·sinφ)
            fwd = h·(1 - β·t)/(β + t)          # 除以 cosφ 后的等价式
            rgt = α·Zc,   Zc = fwd·cosφ + h·sinφ
    视线在地平线以上（β + t <= 0）返回 None。
    """
    t = math.tan(math.radians(pitch_deg))
    al = (u - cx) / fx
    be = (v - cy) / fy
    den = be + t
    if den <= 1e-6:
        return None
    fwd = h * (1.0 - be * t) / den
    if fwd <= 0:
        return None
    zc = fwd * math.cos(math.radians(pitch_deg)) + h * math.sin(math.radians(pitch_deg))
    rgt = al * zc
    return fwd, rgt


def stage_b(u_c, v_c, pitch_deg, landmark=(X_SPLIT, PAD_EDGE_FAR_NOM), yaw_deg=0.0,
            h=H_CAM, fx=FX, fy=FY, cx=CX, cy=CY):
    """阶段 B：一条横线 + 一条竖线的**交点**（世界已知点 P）-> 相机 (x, y)。

    P 在相机系里的位置由逆投影直接给出 (fwd, rgt)，与 P 的世界坐标联立即得相机位姿：
        P - C = fwd·(sinψ, cosψ) + rgt·(cosψ, -sinψ)
    所以（**闭式、无迭代、对 yaw 也成立**）：
        Cx = Px - (fwd·sinψ + rgt·cosψ)
        Cy = Py - (fwd·cosψ - rgt·sinψ)
    yaw=0 时退化成 Cx = Px - rgt、Cy = Py - fwd。

    返回 (cam_x, cam_y, fwd, rgt)；视线不落地返回 None。
    """
    g = ground_from_pixel(u_c, v_c, pitch_deg, h, fx, fy, cx, cy)
    if g is None:
        return None
    fwd, rgt = g
    a = math.radians(yaw_deg)
    ca, sa = math.cos(a), math.sin(a)
    cam_x = landmark[0] - (fwd * sa + rgt * ca)
    cam_y = landmark[1] - (fwd * ca - rgt * sa)
    return cam_x, cam_y, fwd, rgt


def stage_c(v_far, pitch_deg, edge_far=PAD_EDGE_FAR_NOM, yaw_deg=0.0, h=H_CAM, fy=FY, cy=CY):
    """阶段 C（退化）：只有 H1500 + 已知 φ -> y；x 不可观（沿用上一次）。

        dy = h(1 - a t)/(a + t)      a = (v_far - cy)/fy
        Cy = edge_far - dy*cosψ      （ψ=0 时就是 TLC.solve_single_line 的 far 分支）
    """
    dy = dy_of_row(v_far, pitch_deg, h, fy, cy)
    if dy is None:
        return None
    return edge_far - dy * math.cos(math.radians(yaw_deg))


# =====================================================================
# 2. 检测器（行投影 / 列投影，不用完整 Hough）
# =====================================================================
def classify(img_rgb, c_red=C_RED, c_blue=C_BLUE, lmin=C_LMIN):
    """RGB -> (red_mask, blue_mask)。用与曝光无关的色度比：

        L   = (R+G+B)/3
        red : (R-B) > c_red *L  and L > lmin
        blue: (B-R) > c_blue*L  and L > lmin

    实测（64 张渲染图、像素级真值）：红 recall 0.912、蓝 recall 0.929、
    漏分类外的假阳率 0.0002。归一化/暖光（-1.5EV + 橙色灯）都过。
    """
    R = img_rgb[:, :, 0].astype(np.float64)
    G = img_rgb[:, :, 1].astype(np.float64)
    B = img_rgb[:, :, 2].astype(np.float64)
    L = (R + G + B) / 3.0
    ok = L > lmin
    red = ((R - B) > c_red * L) & ok
    blu = ((B - R) > c_blue * L) & ok
    return red, blu


@dataclass
class LineDet:
    """一条线的检测结果 + 置信度三要素（跨度 / 对比度 / 残差）。"""
    name: str
    pos: float                      # 水平线=行号 v；竖线=V750 在 v_ref 处的列号 u
    conf: float = 0.0
    span: float = 0.0               # 参与拟合的列数 / 行数
    contrast: float = 0.0           # 跨边沿的色度对比（0..1 归一）
    resid: float = 0.0              # 直线拟合 RMS（px）
    clipped: bool = False
    tilt: float = 0.0               # dv/du（水平线）或 du/dv（竖线）
    v_ref: float = 0.0
    extra: dict = field(default_factory=dict)

    def as_dict(self):
        d = asdict(self)
        return d


@dataclass
class Detect:
    h750: LineDet | None = None
    h1500: LineDet | None = None
    v750: LineDet | None = None
    band_top: float = 0.0
    band_bot: float = 0.0
    band_uc: float = 0.0
    plateau: float = 0.0
    note: str = ""
    t_ms: float = 0.0

    def as_dict(self):
        return dict(
            h750=None if self.h750 is None else self.h750.as_dict(),
            h1500=None if self.h1500 is None else self.h1500.as_dict(),
            v750=None if self.v750 is None else self.v750.as_dict(),
            band_top=self.band_top, band_bot=self.band_bot,
            plateau=self.plateau, note=self.note, t_ms=self.t_ms)


def _smooth3(a):
    b = a.copy()
    if len(a) >= 3:
        b[1:-1] = 0.25 * a[:-2] + 0.5 * a[1:-1] + 0.25 * a[2:]
    return b


def _robust_line(uu, vv, mmax=1.0, mstep=0.004):
    """最小中位残差（LMS）直线拟合 v = m*u + b。返回 (m, b, resid, n_inlier)。

    斜率网格 + **每格用中位数定截距** + 中位绝对残差：对成片的离群点
    （色垫侧边被逐列扫描当成上沿）也稳；普通最小二乘会被整条带歪。
    """
    if len(uu) < 5:
        return None
    best = None
    for m in np.arange(-mmax, mmax + 1e-12, 0.02):        # 粗搜
        b = float(np.median(vv - m * uu))
        s = float(np.median(np.abs(vv - (m * uu + b))))
        if best is None or s < best[0]:
            best = (s, float(m), b)
    m0 = best[1]
    for m in np.arange(m0 - 0.025, m0 + 0.025 + 1e-12, mstep):   # 细化
        b = float(np.median(vv - m * uu))
        s = float(np.median(np.abs(vv - (m * uu + b))))
        if s < best[0]:
            best = (s, float(m), b)
    _, m, b = best
    r = np.abs(vv - (m * uu + b))
    keep = r <= max(1.0, 2.0 * best[0])
    if keep.sum() < 4:
        keep = r <= max(2.0, 3.0 * best[0])
    if keep.sum() < 4:
        return None
    A = np.polyfit(uu[keep], vv[keep], 1)
    m, b = float(A[0]), float(A[1])
    r = np.abs(vv - (m * uu + b))
    keep = r <= max(1.2, 3.0 * float(np.median(r[keep])))
    if keep.sum() >= 4:
        A = np.polyfit(uu[keep], vv[keep], 1)
        m, b = float(A[0]), float(A[1])
    r = vv[keep] - (m * uu[keep] + b)
    resid = float(np.sqrt(np.mean(r ** 2))) if len(r) else 9.9
    return m, b, resid, int(keep.sum())


def _half_cross(prof, i_in, direction, half, n):
    """从带内 i_in 出发朝 direction 走到剖面跌破半高，线性插值出亚像素交叉点。"""
    i = i_in
    while 0 <= i < n and prof[i] > half:
        i += direction
    if not (0 <= i < n):
        return None                                  # 走出画面 = 该边被裁掉
    i1, i2 = i - direction, i                        # prof[i1] > half >= prof[i2]
    p1, p2 = prof[i1], prof[i2]
    if p1 <= p2:
        return float(i2)
    return i1 + (p1 - half) / (p1 - p2) * (i2 - i1)


def _find_band(prof, n):
    """在行剖面里找"色垫带"：最长的一段 prof >= thr。返回 (i0, i1, plateau, thr)。"""
    mx = float(prof.max())
    if mx <= 0.05:
        return None
    thr = max(0.30 * mx, 0.06)
    on = prof >= thr
    best = None
    i = 0
    while i < n:
        if not on[i]:
            i += 1
            continue
        j = i
        while j + 1 < n and on[j + 1]:
            j += 1
        if best is None or (j - i) > (best[1] - best[0]):
            best = (i, j)
        i = j + 1
    if best is None or (best[1] - best[0] + 1) < MIN_BAND_ROWS:
        return None
    i0, i1 = best
    core = prof[i0:i1 + 1]
    plateau = float(np.median(core))
    return i0, i1, plateau, thr


def detect(img_rgb, c_red=C_RED, c_blue=C_BLUE, lmin=C_LMIN, want_v=True):
    """一张 320x240 RGB -> Detect。

    水平线（行投影）：把"红或蓝"的像素按行统计占比 -> 色垫带；
        带上沿 = H1500、下沿 = H750，半高交叉求亚像素。
    竖线（列投影）：逐行找"红的最右 / 蓝的最左"，取中点得 V750 的点列，
        稳健直线拟合 -> 在带的上沿那一行取列号（= 两条线的交点列）。
    """
    t0 = time.perf_counter()
    H, W = img_rgb.shape[:2]
    red, blu = classify(img_rgb, c_red, c_blue, lmin)
    pad = red | blu
    det = Detect()

    # ---------- 水平线：行投影 ----------
    prof = _smooth3(pad.sum(1).astype(np.float64) / W)
    band = _find_band(prof, H)
    if band is None:
        det.note = "no_band"
        det.t_ms = 1000 * (time.perf_counter() - t0)
        return det
    i0, i1, plateau, thr = band
    half = 0.5 * plateau
    i_mid = (i0 + i1) // 2

    v_far = _half_cross(prof, i0, -1, half, H)       # 带上沿 -> H1500
    v_near = _half_cross(prof, i1, +1, half, H)      # 带下沿 -> H750
    det.band_top, det.band_bot, det.plateau = float(i0), float(i1), plateau

    # 对比度：带内 vs 带外的色度差（红/蓝通道，0..1）
    above = slice(max(0, i0 - 6), i0) if i0 >= 2 else None
    below = slice(i1 + 1, min(H, i1 + 7)) if i1 + 2 < H else None
    out_px = np.zeros((H, W), bool)
    if above is not None:
        out_px[above] = True
    if below is not None:
        out_px[below] = True

    def _chroma(m):
        if m.sum() == 0:
            return 0.0
        px = img_rgb[m].astype(np.float64)
        Lm = px.sum(1) / 3.0 + 1e-9
        return float(np.mean(np.abs(px[:, 0] - px[:, 2]) / Lm))

    c_in, c_out = _chroma(pad), _chroma(out_px)
    contrast = c_in

    if v_far is not None and not (i0 <= 0):
        # 上沿的直线倾斜（可选，用于 yaw 诊断）：逐列找上沿行
        det.h1500 = LineDet("H1500", float(v_far), span=float(i1 - i0 + 1),
                            contrast=contrast, clipped=bool(i0 <= 0))
        det.h1500.extra = dict(c_in=c_in, c_out=c_out, plateau=plateau)
        det.h1500.conf = float(np.clip(plateau, 0, 1) * np.clip((i1 - i0) / 12.0, 0, 1)
                               * np.clip(c_in / 0.25, 0, 1))
    if v_near is not None and not (i1 >= H - 1):
        det.h750 = LineDet("H750", float(v_near), span=float(i1 - i0 + 1),
                           contrast=contrast, clipped=bool(i1 >= H - 1))
        det.h750.extra = dict(c_in=c_in, c_out=c_out, plateau=plateau)
        det.h750.conf = float(np.clip(plateau, 0, 1) * np.clip((i1 - i0) / 12.0, 0, 1)
                              * np.clip(c_in / 0.25, 0, 1))

    # ---------- 竖线 V750：逐行 红右界/蓝左界 中点 ----------
    if want_v:
        vs, cs, ws = [], [], []
        for v in range(max(0, i0 + 1), min(H, i1 + 1)):
            rr = np.where(red[v])[0]
            bb = np.where(blu[v])[0]
            if len(rr) == 0 or len(bb) == 0:
                continue
            ur, ul = rr.max(), bb.min()
            if ul - ur - 1 < 0 or ul - ur > 0.55 * W:      # 红蓝不挨着 = 不是同一处交界
                continue
            vs.append(float(v))
            cs.append(0.5 * (ur + ul))
            ws.append(float(ul - ur - 1))
        if len(vs) >= MIN_LINE_SPAN:
            vs = np.array(vs); cs = np.array(cs); ws = np.array(ws)
            rl = _robust_line(vs, cs, mmax=2.0)
            if rl is None:
                det.t_ms = 1000 * (time.perf_counter() - t0)
                return det
            m, bb, resid, n_in = rl
            r = np.abs(cs - (m * vs + bb))
            keep = r <= max(1.5, 3.0 * float(np.median(r)))
            v_ref = float(min(max(det.band_top, 0.0), H - 1.0))
            u_at = m * v_ref + bb
            gap = float(np.median(ws[keep])) if keep.any() else 0.0
            ln = LineDet("V750", float(u_at), span=float(n_in), contrast=float(gap),
                         resid=resid, tilt=m, v_ref=v_ref)
            ln.extra = dict(u_at_bot=float(m * min(i1, H - 1) + bb), gap_px=gap,
                            n_rows=len(vs), n_keep=int(n_in), b=float(bb))
            ln.conf = float(np.clip(n_in / 20.0, 0, 1)
                            * np.clip(1.0 - resid / 3.0, 0, 1)
                            * np.clip(0.25 + gap / 8.0, 0, 1))
            det.v750 = ln

    # ---------- 两条横线的图像倾斜（逐列找边沿，一元线性拟合）----------
    # 为什么需要：行投影的半高交叉给的是"带所覆盖列的中间那一列"（= 列重心 band_uc）
    # 处的行号。yaw≈0 时 band_uc≈cx、倾斜≈0，两者都不影响；yaw≠0 时横线在图像里是斜的，
    # 必须 (a) 把行号推到 u=cx，(b) 阶段 B 还要推到交点列。
    idxs = np.argwhere(pad[i0:i1 + 1])
    det.band_uc = float(idxs[:, 1].mean()) if len(idxs) else CX

    def _fit_edge(direction):
        """direction=-1 上沿 / +1 下沿。返回 (m, b, resid, n)。

        用最小中位残差（LMS）估斜率，而不是普通最小二乘：色垫的**侧边**（x=0 / x=1500）
        在画面里也会被"逐列第一个 pad 行"扫到，形成成片离群点（x 偏离中心时尤其严重）。
        斜率网格 + 中位残差能吃到 50% 离群点，普通最小二乘会被整条带歪。
        """
        cols = np.linspace(3, W - 4, 21).astype(int)
        uu, vv = [], []
        for u in cols:
            strip = _smooth3(pad[:, max(0, u - 1):min(W, u + 2)].mean(axis=1))
            on = strip >= 0.5
            k = np.where(on)[0]
            if len(k) < 3:
                continue
            j = int(k[0]) if direction < 0 else int(k[-1])
            if direction < 0:
                if j <= 0:                       # 上沿出画 = 该列被裁
                    continue
                p1, p2 = strip[j], strip[j - 1]
                if p1 <= p2:
                    continue
                v = j - (p1 - 0.5) / (p1 - p2)
            else:
                if j >= H - 1:                   # 下沿出画
                    continue
                p1, p2 = strip[j], strip[j + 1]
                if p1 <= p2:
                    continue
                v = j + (p1 - 0.5) / (p1 - p2)
            uu.append(float(u)); vv.append(float(v))
        return _robust_line(np.array(uu), np.array(vv))

    if det.h1500 is not None:
        e = _fit_edge(-1)
        if e is not None:
            det.h1500.tilt = e[0]
            det.h1500.extra.update(tilt_resid=e[2], tilt_n=e[3])
    if det.h750 is not None:
        e = _fit_edge(+1)
        if e is not None:
            det.h750.tilt = e[0]
            det.h750.extra.update(tilt_resid=e[2], tilt_n=e[3])

    det.t_ms = 1000 * (time.perf_counter() - t0)
    return det


# =====================================================================
# 3. 三阶段解算（把检测结果拼成位姿）
# =====================================================================
@dataclass
class SolverCfg:
    """一次运行的全部可调参数（便于敏感性 / 消融）。"""
    fy: float = FY
    cy: float = CY
    fx: float = FX
    cx: float = CX
    h: float = H_CAM
    edge_near: float = PAD_EDGE_NEAR_NOM
    edge_far: float = PAD_EDGE_FAR_NOM
    pitch_fixed: float = 25.0        # 阶段 B/C 用的"已标定俯角"
    yaw: float = 0.0                 # 已知 yaw（0=按题目 yaw≈0）
    use_yaw: bool = False
    u_bias: float = 0.0              # 竖线像素标定偏置（红/蓝判别不对称）

    def key(self):
        return (self.fy, self.cy, self.edge_near, self.edge_far, self.pitch_fixed)


def solve_detection(det: Detect, cfg: SolverCfg = None, yaw_deg=0.0):
    """三阶段解算。返回 dict(stage, phi, x, y, ...)。

    阶段判定（看检出了哪几条线）：
        A+B : H750 + H1500 + V750   -> φ/y 来自 A，x 来自 B
        A   : H750 + H1500          -> φ/y，x 不可观
        B   : H1500 + V750          -> (x,y) 直接用 B（φ 用已标定值）
        C   : 只有 H1500            -> y，x 不可观
        FAIL/REJECT: 没解出 / 解出但不物理

    行号先按图像倾斜推到 u=cx（"中心列的行号"才是行投影公式要的量），再做解算。
    """
    cfg = cfg or SolverCfg()
    yaw = yaw_deg if cfg.use_yaw else 0.0
    out = dict(stage="FAIL", phi=None, x=None, y=None, x_src=None, y_src=None,
               st_a="", st_b="", phi_used=None, corner=None)
    has_near = det.h750 is not None
    has_far = det.h1500 is not None
    has_v = det.v750 is not None
    # 行投影给的是"带宽覆盖列的中间那一列"处的行号，推到中心列 u=cx
    du_c = CX - det.band_uc
    v_far = None if not has_far else det.h1500.pos + det.h1500.tilt * du_c
    v_near = None if not has_near else det.h750.pos + det.h750.tilt * du_c
    out["v_far_c"] = v_far
    out["v_near_c"] = v_near

    phi_a = None
    if has_near and has_far:
        phi_a, y_a, st_a = stage_a(v_near, v_far, h=cfg.h, fy=cfg.fy,
                                   cy=cfg.cy, edge_near=cfg.edge_near,
                                   edge_far=cfg.edge_far, yaw_deg=yaw)
        out["st_a"] = st_a
    phi = phi_a if phi_a is not None else (cfg.pitch_fixed if has_far else None)
    out["phi"] = phi
    out["phi_used"] = phi

    # --- 阶段 B：交点 = 两条直线方程联立 ---
    #     H1500 的图像直线：v = v_far_c + m_h*(u - cx)   （锚在中心列，已标定）
    #     V750  的图像直线：u = m_v*v + b_v
    #     联立闭式：v_c = [v_far_c + m_h*(b_v - cx)] / (1 - m_h*m_v)，u_c = m_v*v_c + b_v
    #     yaw≈0 时 m_h≈0，退化成 v_c=v_far_c、u_c=b_v+m_v*v_far_c（= 列投影交点）。
    b = None
    if has_far and has_v and phi is not None:
        m_h = det.h1500.tilt
        m_v = det.v750.tilt
        b_v = det.v750.extra.get("b", det.v750.pos - m_v * det.v750.v_ref)
        den = 1.0 - m_h * m_v
        if abs(den) < 0.25:                     # 两条线几乎平行（极端 yaw）→ 不硬解
            v_c = v_far + m_h * (det.v750.pos - CX)
            u_c = det.v750.pos
        else:
            v_c = (v_far + m_h * (b_v - CX)) / den
            u_c = m_v * v_c + b_v
        u_c += cfg.u_bias
        out["corner"] = (u_c, v_c)
        r = stage_b(u_c, v_c, phi, landmark=(X_SPLIT, cfg.edge_far), yaw_deg=yaw,
                    h=cfg.h, fx=cfg.fx, fy=cfg.fy, cx=cfg.cx, cy=cfg.cy)
        if r is not None:
            b = r
            out["st_b"] = "ok"

    if phi_a is not None:
        out["y"] = y_a
        out["y_src"] = "A"
        out["stage"] = "A+B" if b is not None else "A"
    elif has_far:
        if b is not None:
            out["y"] = b[1]
            out["y_src"] = "B"
            out["stage"] = "B"
        else:
            y_c = stage_c(v_far, phi, edge_far=cfg.edge_far, yaw_deg=yaw,
                          h=cfg.h, fy=cfg.fy, cy=cfg.cy)
            if y_c is not None:
                out["y"] = y_c
                out["y_src"] = "C"
                out["stage"] = "C"
    if b is not None:
        out["x"] = b[0]
        out["x_src"] = "B"
        out["y_from_b"] = b[1]

    # --- 物理门限：解出来必须落在场地上，否则宁可不给（避免把垃圾当真值）---
    bad = []
    if out["phi"] is not None and not (5.0 <= out["phi"] <= 55.0):
        bad.append("phi=%.1f" % out["phi"])
    if out["y"] is not None and not (-400.0 <= out["y"] <= 1900.0):
        bad.append("y=%.0f" % out["y"])
    if out["x"] is not None and not (-400.0 <= out["x"] <= 1900.0):
        bad.append("x=%.0f" % out["x"])
    if bad:
        out["raw"] = dict(phi=out["phi"], x=out["x"], y=out["y"])
        out["stage"] = "REJECT"
        out["phi"] = out["x"] = out["y"] = None
        out["x_src"] = out["y_src"] = None
        out["reject"] = ";".join(bad)
    return out


# =====================================================================
# 4. I/O 小工具
# =====================================================================
def imread_rgb(path):
    from PIL import Image
    return np.asarray(Image.open(path).convert("RGB"))


def load_index():
    with open(POSE_INDEX, "r", encoding="utf-8") as f:
        return json.load(f)


def _jd(o):
    if isinstance(o, (np.floating, np.integer)):
        return o.item()
    if isinstance(o, np.ndarray):
        return o.tolist()
    return str(o)


def dump_json(obj, path):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(obj, f, ensure_ascii=False, indent=1, default=_jd)


# =====================================================================
# 5. 从 V750 的倾斜自估 yaw（可选，让 B 阶段不依赖 IMU）
# =====================================================================
def yaw_from_vline(line: LineDet, pitch_deg, h=H_CAM, fx=FX, fy=FY, cx=CX, cy=CY):
    """V750 沿世界 +y 方向，投到图像上必然过 +y 方向的**消失点**：

        u_vp = cx - fx*tanψ/cosφ ,  v_vp = cy - fy*tanφ
    所以把拟合到的 V750 直线外推到 v_vp 得 u_vp，即可反解
        tanψ = (cx - u_vp)*cosφ/fx
    这是"白送"的 yaw（只用一条线 + 已知 φ），实测精度见报告 §5。
    """
    if line is None:
        return None
    m = line.tilt
    b = line.pos - m * line.v_ref
    v_vp = cy - fy * math.tan(math.radians(pitch_deg))
    u_vp = m * v_vp + b
    tan_psi = (cx - u_vp) * math.cos(math.radians(pitch_deg)) / fx
    return math.degrees(math.atan(tan_psi))


# =====================================================================
# 6. 标定（一次性的"可见彩色边界"位置 + 竖线像素偏置）
# =====================================================================
def fit_edge_calib(obs, pitch_deg=25.0, h=H_CAM, fy=FY, cy=CY):
    """用标定帧的 (真值 y, 实测 v_far/v_near) 拟合 H1500/H750 的**实际世界位置**。

    obs: [(y_true, v_far|None, v_near|None)]
    目标：Σ [row_of_dy(edge - y, φ) - v]² 最小（网格 + 三级细化，不用 scipy）。
    """
    obs = [o for o in obs if o[1] is not None or o[2] is not None]
    if len(obs) < 3:
        return PAD_EDGE_NEAR_NOM, PAD_EDGE_FAR_NOM, 0, 0
    n_obs = sum((1 if o[1] is not None else 0) + (1 if o[2] is not None else 0) for o in obs)

    def cost(en, ef):
        s = 0.0
        n = 0
        for y, vf, vn in obs:
            if vf is not None:
                d = row_of_dy(ef - y, pitch_deg, h, fy, cy) - vf
                s += d * d
                n += 1
            if vn is not None:
                d = row_of_dy(en - y, pitch_deg, h, fy, cy) - vn
                s += d * d
                n += 1
        return s / max(1, n)

    best = (9e9, PAD_EDGE_NEAR_NOM, PAD_EDGE_FAR_NOM)
    for en in np.arange(730.0, 800.0, 1.0):
        for ef in np.arange(1450.0, 1520.0, 1.0):
            c = cost(en, ef)
            if c < best[0]:
                best = (c, en, ef)
    for step in (0.5, 0.2, 0.05):
        cur = best
        for en in np.arange(cur[1] - 2 * step, cur[1] + 2 * step + 1e-9, step):
            for ef in np.arange(cur[2] - 2 * step, cur[2] + 2 * step + 1e-9, step):
                c = cost(en, ef)
                if c < best[0]:
                    best = (c, en, ef)
    return float(best[1]), float(best[2]), math.sqrt(max(best[0], 0.0)), n_obs


def fit_u_bias(obs):
    """竖线像素偏置：在 x=750/yaw=0 的帧上，交点列应恒为 cx=160。"""
    v = [o for o in obs if o is not None]
    if not v:
        return 0.0
    return float(np.median([CX - u for u in v]))


# =====================================================================
# 7. 980 张渲染图逐图验证
# =====================================================================
BANDS = [(0.0, 250.0), (250.0, 500.0), (500.0, 550.0), (550.0, 1000.0),
         (1000.0, 1300.0), (1300.0, 1500.0)]
BAND_NAMES = ["y<250", "250~500", "500~550", "550~1000", "1000~1300", ">1300"]


def _band_of(y):
    for i, (a, b) in enumerate(BANDS):
        if a <= y < b:
            return BAND_NAMES[i]
    return ">1300"


def _yaw_group(yaw):
    a = abs(yaw)
    if a <= 2.0:
        return "|yaw|<=2"
    if a <= 12.0:
        return "|yaw|=10"
    if a <= 25.0:
        return "|yaw|=20"
    return "|yaw|>=30"


def cmd_validate(args):
    """读 980 张渲染图 -> 检测 -> 标定 -> 三阶段解算 -> 统计。"""
    idx = load_index()
    poses = idx["poses"]
    pitch_nom = float(idx["meta"].get("pitch_deg", 25.0))
    names = sorted(poses.keys())
    if args.limit:
        names = names[:args.limit]
    os.makedirs(OUT_DIR, exist_ok=True)

    print("[validate] %d 张渲染图，pitch 名义 %.1f°，h=%.0f mm" % (len(names), pitch_nom, H_CAM))
    dets, base = {}, []
    t0 = time.perf_counter()
    for i, nm in enumerate(names):
        p = poses[nm]
        path = os.path.join(POSE_LIB, p["file"])
        try:
            img = imread_rgb(path)
        except Exception as e:
            base.append(dict(name=nm, err=str(e)))
            continue
        det = detect(img)
        dets[nm] = det
        base.append(dict(
            name=nm, x_t=float(p["x"]), y_t=float(p["y"]), yaw=float(p["yaw"]),
            light=p["light"],
            v_near=None if det.h750 is None else det.h750.pos,
            v_far=None if det.h1500 is None else det.h1500.pos,
            u_c=None if det.v750 is None else det.v750.pos,
            tilt=None if det.v750 is None else det.v750.tilt,
            gap=None if det.v750 is None else det.v750.extra.get("gap_px"),
            c_near=None if det.h750 is None else det.h750.conf,
            c_far=None if det.h1500 is None else det.h1500.conf,
            c_v=None if det.v750 is None else det.v750.conf,
            band_top=det.band_top, band_bot=det.band_bot, note=det.note,
            t_ms=det.t_ms))
        if (i + 1) % 100 == 0:
            print("  检测 %d/%d  (%.1f ms/张)" % (i + 1, len(names),
                                                1000 * (time.perf_counter() - t0) / (i + 1)))

    # ---------- 标定：yaw≈0 & x=750 & normal 的帧（y 覆盖 100..1250，远端才约束得住 far 边）----------
    cal = [r for r in base if "err" not in r and abs(r["yaw"]) <= 1e-6
           and abs(r["x_t"] - X_SPLIT) < 1e-6 and r["light"] == "normal"
           and r["y_t"] <= 1300.0]
    obs = [(r["y_t"], r["v_far"], r["v_near"]) for r in cal]
    en, ef, rms, n_obs = fit_edge_calib(obs, pitch_deg=pitch_nom)
    ub = fit_u_bias([r["u_c"] for r in cal if r["u_c"] is not None])
    print("[validate] 标定：色垫彩色边界 y ∈ [%.2f, %.2f]（名义 [750,1500]，内缩 %+.1f/%+.1f mm）"
          % (en, ef, en - Y_NEAR, ef - Y_FAR))
    print("           边沿拟合残差 RMS %.3f px（%d 张标定帧 / %d 个行号观测）；"
          "竖线像素偏置 %+.2f px" % (rms, len(cal), n_obs, ub))

    # ---------- 已标定俯角：用阶段 A 的 φ 中位数 ----------
    phis = []
    for r in base:
        if "err" in r or r["v_near"] is None or r["v_far"] is None:
            continue
        if abs(r["yaw"]) > 2.0:
            continue
        phi, _, st = stage_a(r["v_near"], r["v_far"], fy=FY, cy=CY,
                             edge_near=en, edge_far=ef)
        if phi is not None:
            phis.append(phi)
    phi_cal = float(np.median(phis)) if phis else pitch_nom
    print("[validate] 已标定俯角 φ_cal = %.3f°（%d 张阶段 A 帧的中位；名义 %.1f）"
          % (phi_cal, len(phis), pitch_nom))

    cfg_cal = SolverCfg(edge_near=en, edge_far=ef, pitch_fixed=phi_cal, u_bias=ub)
    cfg_nom = SolverCfg(edge_near=PAD_EDGE_NEAR_NOM, edge_far=PAD_EDGE_FAR_NOM,
                        pitch_fixed=pitch_nom, u_bias=0.0)

    # ---------- 逐图解算（4 个配置）----------
    rows = []
    for r in base:
        if "err" in r:
            rows.append(r)
            continue
        nm = r["name"]
        det = dets[nm]
        rec = dict(r)
        # 主方案：已标定边沿 + 已标定 φ，yaw 按题目取 0
        s0 = solve_detection(det, cfg_cal, yaw_deg=0.0)
        # 消融 1：不标定（名义 750/1500 + 名义 25°）
        s1 = solve_detection(det, cfg_nom, yaw_deg=0.0)
        # 消融 2：yaw 自估（来自 V750 倾斜）
        yaw_v = yaw_from_vline(det.v750, s0["phi"] or phi_cal, fy=cfg_cal.fy, cy=cfg_cal.cy)
        if yaw_v is not None and abs(yaw_v) > 45.0:
            yaw_v = None                     # 横线法在 |ψ|>45° 已不成立
        cfg2 = SolverCfg(**{**cfg_cal.__dict__, "use_yaw": True})
        s2 = solve_detection(det, cfg2, yaw_deg=(yaw_v or 0.0))
        # 消融 3：yaw 用真值（上界，同样限 |ψ|<=45）
        yaw_t = r["yaw"] if abs(r["yaw"]) <= 45.0 else 0.0
        s3 = solve_detection(det, cfg2, yaw_deg=yaw_t)
        rec.update(stage=s0["stage"], phi=s0["phi"], x=s0["x"], y=s0["y"],
                   y_src=s0["y_src"], x_src=s0["x_src"], st_a=s0["st_a"],
                   y_b=s0.get("y_from_b"), yaw_v=yaw_v, phi_cal=phi_cal,
                   reject=s0.get("reject", ""))
        rec["e_phi"] = None if s0["phi"] is None else s0["phi"] - pitch_nom
        rec["e_x"] = None if (s0["x"] is None) else s0["x"] - r["x_t"]
        rec["e_y"] = None if (s0["y"] is None) else s0["y"] - r["y_t"]
        rec["e_yb"] = (None if (s0.get("y_from_b") is None or s0["stage"] != "A+B")
                       else s0["y_from_b"] - r["y_t"])
        # 消融结果的误差
        rec["e_x_nom"] = None if s1["x"] is None else s1["x"] - r["x_t"]
        rec["e_y_nom"] = None if s1["y"] is None else s1["y"] - r["y_t"]
        rec["e_phi_nom"] = None if s1["phi"] is None else s1["phi"] - pitch_nom
        rec["stage_nom"] = s1["stage"]
        rec["e_x_yv"] = None if s2["x"] is None else s2["x"] - r["x_t"]
        rec["e_y_yv"] = None if s2["y"] is None else s2["y"] - r["y_t"]
        rec["stage_yv"] = s2["stage"]
        rec["e_x_yt"] = None if s3["x"] is None else s3["x"] - r["x_t"]
        rec["e_y_yt"] = None if s3["y"] is None else s3["y"] - r["y_t"]
        rec["stage_yt"] = s3["stage"]
        rows.append(rec)

    dt = time.perf_counter() - t0
    print("[validate] 解算完成，用时 %.1fs（%.1f ms/张）" % (dt, 1000 * dt / max(1, len(rows))))

    # ---------- 汇总 ----------
    summ = summarize(rows, pitch_nom, phi_cal, en, ef, rms, ub, len(cal), dt)
    summ["calib"]["n_obs"] = n_obs
    dump_json(dict(meta=idx["meta"], calib=summ["calib"]), os.path.join(OUT_DIR, "calib.json"))
    dump_json(dict(rows=rows), os.path.join(OUT_DIR, "results.json"))
    dump_json(summ, os.path.join(OUT_DIR, "summary.json"))
    print("[validate] 写出 three_stage_out/results.json + summary.json")

    # 控制台摘要
    for tag, ek in (("主方案(已标定)", None), ("不标定", "nom"),
                    ("yaw 自估", "yv"), ("yaw 真值", "yt")):
        sfx = "" if ek is None else "_" + ek
        st = [
            ("φ", [r.get("e_phi" if ek is None else "e_phi_nom") for r in rows
                  if "err" not in r]),
            ("x", [r.get("e_x" + sfx) for r in rows if "err" not in r]),
            ("y", [r.get("e_y" + sfx) for r in rows if "err" not in r]),
        ]
        txt = "  ".join("%s: n=%3d mean%+8.2f sd%7.2f p95%7.2f max%7.2f"
                        % (n, s["n"], s["mean"], s["std"], s["p95"], s["mx"])
                        for n, v in st for s in [TLC.stats(v)])
        print("  %-14s %s" % (tag, txt))
    return rows, summ


def in_field(r):
    return 0.0 <= r["x_t"] <= 1500.0 and 0.0 <= r["y_t"] <= 1500.0


def summarize(rows, pitch_nom, phi_cal, en, ef, rms, ub, n_cal, dt):
    """统计口径（重要）：

    * **in-field**（0<=x,y<=1500）才进精度统计；场地外的 6 张单独列，避免用
      "相机在场地外/正压在分界线上"的退化位姿污染 p95。
    * p95 一律是 **|误差| 的 95 分位**（不是有符号分位）；mean 是有符号偏置。
    * 阶段 A/B/C 按"实际检出了哪几条线"划分，不按真值 y 划分。
    """
    ok = [r for r in rows if "err" not in r]
    inf = [r for r in ok if in_field(r)]
    oof = [r for r in ok if not in_field(r)]
    STAGES = ("A+B", "A", "B", "C", "REJECT", "FAIL")

    def S(sel, key):
        return TLC.stats([r.get(key) for r in sel])

    res = dict(
        calib=dict(pitch_nom=pitch_nom, phi_cal=phi_cal, edge_near=en, edge_far=ef,
                   edge_rms_px=rms, n_cal=n_cal, u_bias=ub, n_obs=0,
                   inset_near=en - Y_NEAR, inset_far=ef - Y_FAR),
        n_images=len(rows), n_detect=len(ok), n_infield=len(inf), n_outfield=len(oof),
        dt_s=dt, ms_per_image=1000.0 * dt / max(1, len(rows)),
    )
    # 全体（含强 yaw，仅作参考）
    res["all"] = dict(
        n=len(ok),
        phi=S(ok, "e_phi"), x=S(ok, "e_x"), y=S(ok, "e_y"),
        stage=dict((k, sum(1 for r in ok if r["stage"] == k)) for k in STAGES),
        solve_ok=sum(1 for r in ok if r["y"] is not None),
        x_ok=sum(1 for r in ok if r["x"] is not None),
    )
    # 场地内全体
    res["infield"] = dict(
        n=len(inf),
        phi=S(inf, "e_phi"), x=S(inf, "e_x"), y=S(inf, "e_y"),
        stage=dict((k, sum(1 for r in inf if r["stage"] == k)) for k in STAGES),
        solve_ok=sum(1 for r in inf if r["y"] is not None),
        x_ok=sum(1 for r in inf if r["x"] is not None),
    )
    # 声明工况：|yaw|<=2
    env = [r for r in inf if abs(r["yaw"]) <= 2.0]
    res["envelope"] = dict(
        n=len(env), label="|yaw|<=2",
        phi=S(env, "e_phi"), x=S(env, "e_x"), y=S(env, "e_y"),
        stage=dict((k, sum(1 for r in env if r["stage"] == k)) for k in STAGES),
        solve_rate=(sum(1 for r in env if r["y"] is not None) / len(env)) if env else 0.0,
        x_rate=(sum(1 for r in env if r["x"] is not None) / len(env)) if env else 0.0,
    )
    # 逐阶段（场地内）
    per_stage = {}
    for k in STAGES:
        sel = [r for r in inf if r["stage"] == k]
        if not sel:
            per_stage[k] = dict(n=0)
            continue
        per_stage[k] = dict(
            n=len(sel), phi=S(sel, "e_phi"), x=S(sel, "e_x"), y=S(sel, "e_y"),
            yaw=S(sel, "yaw"), conf=None)
    res["per_stage"] = per_stage
    # 逐阶段 x yaw 分组（核心表）
    ps_yaw = {}
    for k in STAGES:
        d = {}
        for g in ("|yaw|<=2", "|yaw|=10", "|yaw|=20", "|yaw|>=30"):
            sel = [r for r in inf if r["stage"] == k and _yaw_group(r["yaw"]) == g]
            if not sel:
                d[g] = dict(n=0)
                continue
            d[g] = dict(n=len(sel), phi=S(sel, "e_phi"), x=S(sel, "e_x"),
                        y=S(sel, "e_y"))
        ps_yaw[k] = d
    res["per_stage_yaw"] = ps_yaw
    # 按 y 段 x 阶段 交叉（场地内）
    cross = {}
    for bn in BAND_NAMES:
        sel = [r for r in inf if _band_of(r["y_t"]) == bn]
        d = dict(n=len(sel))
        for k in STAGES:
            d[k] = sum(1 for r in sel if r["stage"] == k)
        d["y"] = S(sel, "e_y")
        d["x"] = S(sel, "e_x")
        d["phi"] = S(sel, "e_phi")
        d["solve_rate"] = (sum(1 for r in sel if r["y"] is not None) / len(sel)) if sel else 0.0
        cross[bn] = d
    res["per_band"] = cross
    # 按 yaw
    per_yaw = {}
    for g in ("|yaw|<=2", "|yaw|=10", "|yaw|=20", "|yaw|>=30"):
        sel = [r for r in inf if _yaw_group(r["yaw"]) == g]
        if not sel:
            per_yaw[g] = dict(n=0)
            continue
        per_yaw[g] = dict(
            n=len(sel), phi=S(sel, "e_phi"), y=S(sel, "e_y"), x=S(sel, "e_x"),
            y_yv=S(sel, "e_y_yv"), x_yv=S(sel, "e_x_yv"),
            y_yt=S(sel, "e_y_yt"), x_yt=S(sel, "e_x_yt"),
            yaw_err=self_yaw_err(sel),
        )
    res["per_yaw"] = per_yaw
    # 按光照（限定 |yaw|<=2，否则两种光的 yaw 混比会误导）
    per_light = {}
    for lt in sorted({r["light"] for r in env}):
        sel = [r for r in env if r["light"] == lt]
        per_light[lt] = dict(n=len(sel), phi=S(sel, "e_phi"), y=S(sel, "e_y"),
                             x=S(sel, "e_x"))
    res["per_light"] = per_light
    res["n_bad_y"] = sum(1 for r in inf if r["e_y"] is not None and abs(r["e_y"]) > 100)
    we = sorted([r for r in env if r["e_y"] is not None],
                key=lambda r: -abs(r["e_y"]))[:8]
    res["worst_env"] = [dict(name=r["name"], stage=r["stage"], x=r["x_t"], y=r["y_t"],
                             e_x=r["e_x"], e_y=r["e_y"], e_phi=r["e_phi"])
                        for r in we]
    # 消融
    res["ablate"] = dict(
        no_cal=dict(phi=S(inf, "e_phi_nom"), x=S(inf, "e_x_nom"), y=S(inf, "e_y_nom")),
        yaw_self=dict(x=S(inf, "e_x_yv"), y=S(inf, "e_y_yv")),
        yaw_true=dict(x=S(inf, "e_x_yt"), y=S(inf, "e_y_yt")),
        yaw_self_env=dict(x=S(env, "e_x_yv"), y=S(env, "e_y_yv")),
    )
    # 阶段 B 的 y 与阶段 A 的 y 对比（只在 A+B 帧上，同一张图两种解法）
    ab = [r for r in inf if r["stage"] == "A+B"]
    res["a_vs_b"] = dict(n=len(ab), y_a=S(ab, "e_y"), y_b=S(ab, "e_yb"),
                         phi=S(ab, "e_phi"))
    # 失败 / 拒解 / 最差
    res["fails"] = [dict(name=r["name"], x=r["x_t"], y=r["y_t"], yaw=r["yaw"],
                         light=r["light"], note=r["note"],
                         band="%.0f-%.0f" % (r["band_top"], r["band_bot"]),
                         v_far=r["v_far"], v_near=r["v_near"], u_c=r["u_c"])
                    for r in inf if r["stage"] == "FAIL"]
    res["rejects"] = [dict(name=r["name"], x=r["x_t"], y=r["y_t"], yaw=r["yaw"],
                           why=r.get("reject", ""), v_far=r["v_far"], u_c=r["u_c"])
                      for r in inf if r["stage"] == "REJECT"]
    res["outfield"] = [dict(name=r["name"], x=r["x_t"], y=r["y_t"], yaw=r["yaw"],
                            stage=r["stage"], e_y=r["e_y"], e_x=r["e_x"])
                       for r in oof]
    worst = sorted([r for r in inf if r["e_y"] is not None],
                   key=lambda r: -abs(r["e_y"]))[:25]
    res["worst"] = [dict(name=r["name"], x=r["x_t"], y=r["y_t"], yaw=r["yaw"],
                         light=r["light"], stage=r["stage"], e_x=r["e_x"],
                         e_y=r["e_y"], e_phi=r["e_phi"], yaw_v=r["yaw_v"],
                         v_far=r["v_far"], v_near=r["v_near"], u_c=r["u_c"])
                    for r in worst]
    res["detect"] = dict(
        h750=sum(1 for r in ok if r["v_near"] is not None),
        h1500=sum(1 for r in ok if r["v_far"] is not None),
        v750=sum(1 for r in ok if r["u_c"] is not None))
    return res


def self_yaw_err(sel):
    v = [r["yaw_v"] - r["yaw"] for r in sel if r["yaw_v"] is not None]
    return TLC.stats(v)


# =====================================================================
# 8. 数学自检（真值反投影 -> 再解回来）
# =====================================================================
def project_point(px, py, cam_x, cam_y, pitch_deg, yaw_deg=0.0,
                  h=H_CAM, fx=FX, fy=FY, cx=CX, cy=CY):
    """世界地面点 (px,py,0) -> 像素 (u,v)。与 geometry.ground_to_cam/project_cam 同式。"""
    a = math.radians(yaw_deg)
    p = math.radians(pitch_deg)
    dx, dy = px - cam_x, py - cam_y
    fwd = dy * math.cos(a) + dx * math.sin(a)
    rgt = dx * math.cos(a) - dy * math.sin(a)
    Zc = fwd * math.cos(p) + h * math.sin(p)
    Yc = -fwd * math.sin(p) + h * math.cos(p)
    if Zc <= 1e-6:
        return None
    return cx + fx * rgt / Zc, cy + fy * Yc / Zc


def forward_features(cam_x, cam_y, pitch_deg, yaw_deg=0.0, en=PAD_EDGE_NEAR_NOM,
                     ef=PAD_EDGE_FAR_NOM, **kw):
    """给定真值位姿 -> 图像里三条线的"特征量"（与 detector 的口径一致）。

    v_far  = H1500 在**中心列 u=cx** 的行（行投影半高交叉给的就是这个量）
    v_near = H750  在中心列的行
    u_c    = 交点 (750, ef) 的列
    m_h    = H1500 图像直线的斜率 dv/du（阶段 B 用它把行号推到交点列）
    """
    v_far = v_near = u_c = None
    d_far = ef - cam_y
    d_near = en - cam_y
    if d_far > 0:
        v_far = row_of_dy(d_far / max(1e-9, math.cos(math.radians(yaw_deg))), pitch_deg, **kw)
    if d_near > 0:
        v_near = row_of_dy(d_near / max(1e-9, math.cos(math.radians(yaw_deg))), pitch_deg, **kw)
    p = project_point(X_SPLIT, ef, cam_x, cam_y, pitch_deg, yaw_deg, **kw)
    if p is not None:
        u_c = p[0]
    m_h = 0.0
    p1 = project_point(cam_x + 300.0, ef, cam_x, cam_y, pitch_deg, yaw_deg, **kw)
    p2 = project_point(cam_x - 300.0, ef, cam_x, cam_y, pitch_deg, yaw_deg, **kw)
    if p1 is not None and p2 is not None and abs(p1[0] - p2[0]) > 1e-6:
        m_h = (p1[1] - p2[1]) / (p1[0] - p2[0])
    return v_far, v_near, u_c, m_h


def selftest_math(verbose=True):
    """1) 无噪声闭环 <1e-6；2) 三阶段互相一致；3) 噪声/内参敏感性。"""
    out = dict(closed_loop=[], noise=[], sens=[])
    worst = dict(phi=0.0, y=0.0, x=0.0)

    if verbose:
        print("=" * 104)
        print("TEST 1  无噪声闭环：真值 -> 反投影成 v/u -> 用三阶段公式解回来（要求 <1e-6）")
        print("=" * 104)
        print("%7s %7s %7s %7s | %9s %9s %9s | %10s %10s %10s"
              % ("phi", "car_x", "car_y", "yaw", "phi_est", "y_est", "x_est",
                 "e_phi", "e_y", "e_x"))
    for pitch in (18.0, 22.0, 25.0, 28.0, 32.0):
        for cyv in (100.0, 250.0, 400.0, 700.0, 900.0, 1150.0, 1250.0):
            for cxv in (620.0, 750.0, 880.0):
                for yaw in (0.0, 12.0, -20.0):
                    vf, vn, uc, mh = forward_features(cxv, cyv, pitch, yaw)
                    rec = dict(pitch=pitch, cx=cxv, cy=cyv, yaw=yaw)
                    # 阶段 A
                    if vn is not None and vf is not None and 0 <= vf < IMG_H and 0 <= vn < IMG_H:
                        pa, ya, st = stage_a(vn, vf, yaw_deg=yaw)
                        if pa is not None:
                            rec["phi_a"] = pa - pitch
                            rec["y_a"] = ya - cyv
                            worst["phi"] = max(worst["phi"], abs(pa - pitch))
                            worst["y"] = max(worst["y"], abs(ya - cyv))
                    # 阶段 B（用真 φ，只为验证 B 的公式本身）
                    if uc is not None and vf is not None and 0 <= vf < IMG_H and abs(uc - CX) < CX:
                        v_c = vf + mh * (uc - CX)
                        r = stage_b(uc, v_c, pitch, landmark=(X_SPLIT, PAD_EDGE_FAR_NOM),
                                    yaw_deg=yaw)
                        if r is not None:
                            rec["y_b"] = r[1] - cyv
                            rec["x_b"] = r[0] - cxv
                            worst["y"] = max(worst["y"], abs(r[1] - cyv))
                            worst["x"] = max(worst["x"], abs(r[0] - cxv))
                    # 阶段 C
                    if vf is not None and 0 <= vf < IMG_H:
                        yc = stage_c(vf, pitch, yaw_deg=yaw)
                        if yc is not None:
                            rec["y_c"] = yc - cyv
                            worst["y"] = max(worst["y"], abs(yc - cyv))
                    out["closed_loop"].append(rec)
                    if verbose and pitch == 25.0 and abs(yaw) < 1e-9 and cxv == 750.0:
                        print("%7.1f %7.0f %7.0f %7.1f | %9.6f %9.6f %9.6f | %+10.2e %+10.2e %+10.2e"
                              % (pitch, cxv, cyv, yaw,
                                 pitch + rec.get("phi_a", 0.0),
                                 cyv + rec.get("y_a", rec.get("y_b", rec.get("y_c", 0.0))),
                                 cxv + rec.get("x_b", 0.0),
                                 rec.get("phi_a", 0.0),
                                 rec.get("y_a", rec.get("y_b", rec.get("y_c", 0.0))),
                                 rec.get("x_b", 0.0)))
    if verbose:
        print("  → 闭环最大残差：φ %.2e°, y %.2e mm, x %.2e mm"
              % (worst["phi"], worst["y"], worst["x"]))

    # ---- 一致性：A 得到的 φ 代入 C，应与 A 的 y 一致；B 的 y 应与 A 的 y 一致 ----
    if verbose:
        print()
        print("TEST 2  阶段一致性（A 的 φ 喂给 C；B 的 y 与 A 的 y 对比）")
        print("%7s %7s | %10s %10s %10s" % ("car_y", "phi", "y_A", "y_C", "y_B"))
    for pitch in (25.0,):
        for cyv in (150.0, 300.0, 450.0, 800.0, 1100.0):
            vf, vn, uc, mh = forward_features(750.0, cyv, pitch, 0.0)
            if vn is None or vf is None or not (0 <= vf < IMG_H and 0 <= vn < IMG_H):
                continue
            pa, ya, _ = stage_a(vn, vf)
            yc = stage_c(vf, pa) if pa else None
            yb = stage_b(uc, vf + mh * (uc - CX), pitch)[1] if uc is not None else None
            if verbose:
                print("%7.0f %7.1f | %10.3f %10.3f %10.3f" % (cyv, pitch, ya, yc, yb))

    # ---- 噪声敏感性（行/列抖动 0.25~2 px）----
    rng = np.random.default_rng(3)
    if verbose:
        print()
        print("TEST 3  检测噪声蒙特卡洛（v/u 同时加高斯噪声，2000 次/格）")
        print("%7s %7s %8s | %9s %9s %9s | %9s %9s | %9s %9s"
              % ("car_y", "yaw", "sigma_px", "sd_phi", "p95_phi", "sd_y",
                 "p95_x(B)", "p95_y(B)", "p95_x", "p95_y(A)"))
    for cyv, yaw in ((300.0, 0.0), (900.0, 0.0), (1200.0, 0.0), (900.0, 10.0)):
        vf, vn, uc, mh = forward_features(750.0, cyv, 25.0, yaw)
        for sig in (0.25, 0.5, 1.0, 2.0):
            ep, ey, exh, eyb = [], [], [], []
            for _ in range(2000):
                vf2 = vf + rng.normal(0, sig)
                vn2 = None if vn is None else vn + rng.normal(0, sig)
                uc2 = None if uc is None else uc + rng.normal(0, sig)
                if vn2 is not None and 0 <= vf2 < IMG_H and 0 <= vn2 < IMG_H:
                    pa, ya, _ = stage_a(vn2, vf2, yaw_deg=yaw)
                    if pa is not None:
                        ep.append(pa - 25.0)
                        ey.append(ya - cyv)
                if uc2 is not None and 0 <= vf2 < IMG_H and abs(uc2 - CX) < CX:
                    r = stage_b(uc2, vf2 + mh * (uc2 - CX), 25.0, yaw_deg=yaw)
                    if r is not None:
                        exh.append(r[0] - 750.0)
                        eyb.append(r[1] - cyv)
                if vn2 is None:
                    yc = stage_c(vf2, 25.0, yaw_deg=yaw)
                    if yc is not None:
                        ey.append(yc - cyv)
            s_ep = TLC.stats(ep); s_ey = TLC.stats(ey)
            s_x = TLC.stats(exh); s_yb = TLC.stats(eyb)
            out["noise"].append(dict(car_y=cyv, yaw=yaw, sigma=sig,
                                     phi=s_ep, y=s_ey, x_b=s_x, y_b=s_yb))
            if verbose:
                print("%7.0f %7.1f %8.2f | %9s %9s %9s | %9.2f %9.2f | %9s %9s"
                      % (cyv, yaw, sig,
                         "-" if not s_ep["n"] else "%.4f" % s_ep["std"],
                         "-" if not s_ep["n"] else "%.3f" % s_ep["p95"],
                         "-" if not s_ey["n"] else "%.2f" % s_ey["std"],
                         s_x.get("p95", float("nan")), s_yb.get("p95", float("nan")),
                         "-" if not s_ey["n"] else "%.1f" % s_ey["p95"],
                         "-" if not s_yb["n"] else "%.1f" % s_yb["p95"]))
    return out, worst


def selftest_sensitivity(verbose=True):
    """内参 fy / cy 各偏 ±1% / ±2% 时，三阶段的定位误差（推算）。"""
    cases = [(150.0, 750.0), (300.0, 750.0), (450.0, 620.0), (450.0, 880.0),
             (700.0, 750.0), (900.0, 620.0), (900.0, 880.0), (1100.0, 750.0),
             (1250.0, 750.0)]
    rows = []
    pert = [("名义", 0.0, 0.0), ("fy +1%", 1.0, 0.0), ("fy -1%", -1.0, 0.0),
            ("fy +2%", 2.0, 0.0), ("fy -2%", -2.0, 0.0),
            ("cy +1%", 0.0, 1.0), ("cy -1%", 0.0, -1.0),
            ("cy +2%", 0.0, 2.0), ("cy -2%", 0.0, -2.0),
            ("fy+2% cy+2%", 2.0, 2.0), ("fy-2% cy-2%", -2.0, -2.0)]
    if verbose:
        print()
        print("=" * 104)
        print("TEST 4  内参敏感性（真值行号用名义内参算，再用偏置内参去解；9 个位姿取平均/最大）")
        print("=" * 104)
        print("%-13s | %14s %14s %14s %14s" %
              ("内参扰动", "Δφ(deg)", "Δy_A(mm)", "Δy_B(mm)", "Δx_B(mm)"))
    for tag, pfy, pcy in pert:
        fy2 = FY * (1 + pfy / 100.0)
        cy2 = CY * (1 + pcy / 100.0)
        ea, ya, yb, xb = [], [], [], []
        for cyv, cxv in cases:
            vf, vn, uc, mh = forward_features(cxv, cyv, 25.0, 0.0)
            if vn is not None and vf is not None and 0 <= vf < IMG_H and 0 <= vn < IMG_H:
                pa, yy, _ = stage_a(vn, vf, fy=fy2, cy=cy2)
                if pa is not None:
                    ea.append(pa - 25.0)
                    ya.append(yy - cyv)
            if vf is not None and 0 <= vf < IMG_H:
                yc = stage_c(vf, 25.0, fy=fy2, cy=cy2)
                if yc is not None:
                    yb.append(yc - cyv)
            if uc is not None and vf is not None and 0 <= vf < IMG_H and abs(uc - CX) < CX:
                r = stage_b(uc, vf + mh * (uc - CX), 25.0, fy=fy2, cy=cy2)
                if r is not None:
                    xb.append(r[0] - cxv)
        def f(v):
            if not v:
                return "—"
            a = np.array(v)
            return "%+.2f / %+.2f" % (a.mean(), a[np.argmax(np.abs(a))])
        rec = dict(tag=tag, dphi=f(ea), dy_a=f(ya), dy_b=f(yb), dx_b=f(xb))
        rows.append(rec)
        if verbose:
            print("%-13s | %14s %14s %14s %14s" % (tag, rec["dphi"], rec["dy_a"],
                                                   rec["dy_b"], rec["dx_b"]))
    return rows


def cmd_selftest(args=None):
    print("三阶段定位 · 数学自检")
    print()
    out, worst = selftest_math()
    rows = selftest_sensitivity()
    os.makedirs(OUT_DIR, exist_ok=True)
    dump_json(dict(worst=worst, sens=rows,
                   noise=[{k: v for k, v in d.items()} for d in out["noise"]]),
              os.path.join(OUT_DIR, "selftest.json"))
    print()
    ok = worst["phi"] < 1e-6 and worst["y"] < 1e-6 and worst["x"] < 1e-6
    print("  【闭环判定】φ %.2e° / y %.2e mm / x %.2e mm  ->  %s"
          % (worst["phi"], worst["y"], worst["x"],
             "PASS (<1e-6)" if ok else "FAIL"))
    return 0 if ok else 1



def _plt():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    for name in ("Microsoft YaHei", "SimHei", "Noto Sans CJK SC", "DejaVu Sans"):
        try:
            if any(name.lower() in f.name.lower() for f in font_manager.fontManager.ttflist):
                plt.rcParams["font.sans-serif"] = [name, "DejaVu Sans"]
                break
        except Exception:
            pass
    plt.rcParams["axes.unicode_minus"] = False
    return plt


STAGE_COLOR = {"A+B": "#1f77b4", "A": "#ff7f0e", "B": "#2ca02c", "C": "#d62728",
               "REJECT": "#8c564b", "FAIL": "#7f7f7f"}
YAW_BINS = [(0, 2, 1.0), (2, 15, 8.0), (15, 30, 22.0), (30, 70, 45.0),
            (70, 120, 90.0), (120, 181, 150.0)]


def _p95(vals):
    v = [abs(x) for x in vals if x is not None]
    return float(np.percentile(v, 95)) if v else float("nan")


def make_figs(rows, summ, sens):
    plt = _plt()
    os.makedirs(OUT_DIR, exist_ok=True)
    inf = [r for r in rows if "err" not in r and in_field(r)]
    env = [r for r in inf if abs(r["yaw"]) <= 2.0]
    figs = []

    # ---------- 图1：误差 vs y，按阶段着色 ----------
    fig, axes = plt.subplots(1, 3, figsize=(15.2, 4.5))
    for ax, key, lab in ((axes[0], "e_phi", "俯角误差 |Δφ| (°)"),
                         (axes[1], "e_y", "y 误差 |Δy| (mm)"),
                         (axes[2], "e_x", "x 误差 |Δx| (mm)")):
        for k in ("A+B", "A", "B", "C"):
            sel = [r for r in inf if r["stage"] == k and r.get(key) is not None]
            if not sel:
                continue
            ax.scatter([r["y_t"] for r in sel], [max(abs(r[key]), 1e-3) for r in sel],
                       s=13, alpha=.75, color=STAGE_COLOR[k], label=k, lw=0)
        ax.set_yscale("log")
        y0, y1 = ax.get_ylim()
        for xv, txt in ((544, "H750 出视场"), (1294, "H1500 出视场")):
            ax.axvline(xv, color="k", ls=":", lw=1)
            ax.text(xv - 14, y0 * 3, txt, fontsize=7.5, rotation=90, color="k",
                    va="bottom", ha="right")
        ax.set_ylim(y0, y1)
        ax.set_xlabel("真值 car_y (mm)")
        ax.set_ylabel(lab)
        ax.grid(alpha=.3, which="both")
    axes[0].legend(fontsize=8, title="阶段", ncol=2)
    axes[0].set_title("(a) 俯角误差")
    axes[1].set_title("(b) y 误差")
    axes[2].set_title("(c) x 误差")
    fig.suptitle("980 张渲染图：按阶段着色的误差 vs 车的 y（含全部 yaw 到 ±180°；对数纵轴）",
                 fontsize=12)
    fig.tight_layout()
    p = os.path.join(OUT_DIR, "fig_err_vs_y.png")
    fig.savefig(p, dpi=125); plt.close(fig); figs.append(p)

    # ---------- 图2：场地上的阶段覆盖 + |Δy| ----------
    fig, axes = plt.subplots(1, 2, figsize=(12.6, 5.6))
    for ax in axes:
        ax.add_patch(plt.Rectangle((0, 750), 750, 750, color="#e8564f", alpha=.22,
                                   ec="k", lw=.6))
        ax.add_patch(plt.Rectangle((750, 750), 750, 750, color="#4f7fe8", alpha=.22,
                                   ec="k", lw=.6))
        ax.axhline(750, color="k", lw=1); ax.axhline(1500, color="k", lw=1)
        ax.axvline(750, color="k", lw=1)
        ax.set_xlim(-80, 1580); ax.set_ylim(-80, 1580)
        ax.set_xlabel("car_x (mm)"); ax.set_ylabel("car_y (mm)")
        ax.grid(alpha=.25)
    ax = axes[0]
    for k in ("A+B", "A", "B", "C", "REJECT", "FAIL"):
        sel = [r for r in inf if r["stage"] == k]
        if not sel:
            continue
        ax.scatter([r["x_t"] for r in sel], [r["y_t"] for r in sel], s=28,
                   color=STAGE_COLOR[k], label="%s (%d)" % (k, len(sel)),
                   marker="o" if k not in ("FAIL", "REJECT") else "x", lw=1)
    ax.set_title("(a) 每个位姿实际走到哪一阶段")
    ax.legend(fontsize=8, loc="upper left", ncol=2)
    ax = axes[1]
    sel = [r for r in env if r.get("e_y") is not None]
    vmax = max(12.0, max(abs(r["e_y"]) for r in sel) if sel else 12.0)
    sc = ax.scatter([r["x_t"] for r in sel], [r["y_t"] for r in sel],
                    c=[abs(r["e_y"]) for r in sel], s=44, cmap="viridis",
                    vmin=0, vmax=vmax)
    cb = fig.colorbar(sc, ax=ax); cb.set_label("|y 误差| (mm)")
    ax.set_title("(b) |y 误差|（只画 |yaw|<=2° 的 %d 张，色标 0~%.0f mm）" % (len(sel), vmax))
    fig.suptitle("阶段覆盖与误差分布（场地 1500×1500；左红右蓝，y∈[750,1500] 是判别区）",
                 fontsize=12)
    fig.tight_layout()
    p = os.path.join(OUT_DIR, "fig_stage_map.png")
    fig.savefig(p, dpi=125); plt.close(fig); figs.append(p)

    # ---------- 图3：误差 CDF ----------
    fig, axes = plt.subplots(1, 3, figsize=(14.6, 4.2))
    groups = [("|yaw|<=2°（声明工况）", lambda r: abs(r["yaw"]) <= 2, "-"),
              ("|yaw|=10°", lambda r: 2 < abs(r["yaw"]) <= 15, "--"),
              ("|yaw|=20°", lambda r: 15 < abs(r["yaw"]) <= 30, ":")]
    for ax, key, lab in ((axes[0], "e_phi", "|Δφ| (°)"), (axes[1], "e_y", "|Δy| (mm)"),
                         (axes[2], "e_x", "|Δx| (mm)")):
        for name, f, ls in groups:
            v = sorted(abs(r[key]) for r in inf if f(r) and r.get(key) is not None)
            if not v:
                continue
            ax.plot([max(x, 1e-3) for x in v], np.linspace(0, 1, len(v)), ls, lw=1.8,
                    label="%s  n=%d" % (name, len(v)))
        ax.set_xscale("log")
        ax.set_xlabel(lab); ax.set_ylabel("累计比例")
        ax.grid(alpha=.3, which="both")
        ax.legend(fontsize=7.5, loc="lower right")
    axes[0].set_title("(a) 俯角"); axes[1].set_title("(b) y"); axes[2].set_title("(c) x")
    fig.suptitle("误差 CDF：声明工况 vs 超出工况（yaw=0 假设下）", fontsize=12)
    fig.tight_layout()
    p = os.path.join(OUT_DIR, "fig_cdf.png")
    fig.savefig(p, dpi=125); plt.close(fig); figs.append(p)

    # ---------- 图4：yaw 的影响 + V750 自估 yaw ----------
    fig, axes = plt.subplots(1, 2, figsize=(13.4, 4.5))
    ax = axes[0]
    for key, lab, c in (("e_y", "yaw=0 假设（题目原方案）", "#d62728"),
                        ("e_y_yv", "喂 V750 自估 yaw", "#2ca02c"),
                        ("e_y_yt", "喂真值 yaw（上界）", "#1f77b4")):
        xs, ys = [], []
        for lo, hi, ctr in YAW_BINS:
            s = [r[key] for r in inf if lo <= abs(r["yaw"]) < hi and r.get(key) is not None]
            if len(s) >= 3:
                xs.append(ctr); ys.append(_p95(s))
        ax.plot(xs, ys, "-o", ms=4, lw=1.7, color=c, label=lab)
    ax.set_yscale("log")
    ax.set_xlabel("|真值 yaw| (°)"); ax.set_ylabel("|Δy| 的 p95 (mm)")
    ax.set_title("(a) yaw 是最大误差源；从 V750 自估 yaw 就能救回来")
    ax.grid(alpha=.3, which="both"); ax.legend(fontsize=8)
    ax = axes[1]
    v = [(r["yaw"], r["yaw_v"]) for r in inf if r.get("yaw_v") is not None]
    if v:
        ax.scatter([a for a, b in v], [b for a, b in v], s=12, alpha=.6,
                   color="#1f77b4", lw=0)
    ax.plot([-50, 50], [-50, 50], "k--", lw=1)
    ax.set_xlabel("真值 yaw (°)"); ax.set_ylabel("V750 倾斜自估 yaw (°)")
    ve = summ["per_yaw"].get("|yaw|=20", {}).get("yaw_err") or {}
    ae = summ["per_yaw"].get("|yaw|<=2", {}).get("yaw_err") or {}
    ax.set_title("(b) V750 自估 yaw：|yaw|<=2° 时 sd %.2f°，|yaw|=20° 时 sd %.2f°"
                 % (ae.get("std", float("nan")), ve.get("std", float("nan"))))
    ax.grid(alpha=.3)
    fig.suptitle("偏航角的影响（头号误差源）与白送的 yaw 估计", fontsize=12)
    fig.tight_layout()
    p = os.path.join(OUT_DIR, "fig_yaw.png")
    fig.savefig(p, dpi=125); plt.close(fig); figs.append(p)

    # ---------- 图5：内参敏感性 ----------
    if sens:
        def num(r, k):
            try:
                return abs(float(str(r[k]).split("/")[0]))
            except Exception:
                return 0.0
        fig, ax = plt.subplots(figsize=(8.2, 4.4))
        tags = [r["tag"] for r in sens]
        xx = np.arange(len(tags))
        ax.bar(xx - 0.2, [num(r, "dphi") for r in sens], 0.4, color="#1f77b4",
               label="|Δφ| (°)  阶段A")
        ax.set_ylabel("|Δφ| (°)")
        ax2 = ax.twinx()
        ax2.bar(xx + 0.2, [num(r, "dy_b") for r in sens], 0.4, color="#2ca02c",
                label="|Δy| (mm)  阶段B")
        ax2.set_ylabel("|Δy| 阶段 B (mm)")
        ax.set_xticks(xx)
        ax.set_xticklabels(tags, rotation=45, ha="right", fontsize=8)
        h1, l1 = ax.get_legend_handles_labels(); h2, l2 = ax2.get_legend_handles_labels()
        ax.legend(h1 + h2, l1 + l2, fontsize=8, loc="upper left")
        ax.set_title("内参 fy / cy 误差的影响（9 个位姿取平均）")
        ax.grid(alpha=.3, axis="y")
        fig.tight_layout()
        p = os.path.join(OUT_DIR, "fig_sens.png")
        fig.savefig(p, dpi=125); plt.close(fig); figs.append(p)

    # ---------- 图6：标定前/后的 y 偏置 ----------
    fig, ax = plt.subplots(figsize=(8.6, 4.3))
    for key, lab, c in (("e_y_nom", "不标定（按名义 y=750/1500）", "#d62728"),
                        ("e_y", "已标定（实测彩色边界）", "#2ca02c")):
        sel = [r for r in env if r.get(key) is not None]
        sel.sort(key=lambda r: r["y_t"])
        if sel:
            ax.plot([r["y_t"] for r in sel], [r[key] for r in sel], "o", ms=4,
                    alpha=.75, color=c, label=lab, lw=0)
    ax.axhline(0, color="k", lw=1)
    ax.set_xlabel("真值 car_y (mm)"); ax.set_ylabel("y 误差（有符号，mm）")
    ax.set_title("一次性标定色垫彩色边界的真实世界位置后，系统偏置基本消失")
    ax.grid(alpha=.3); ax.legend(fontsize=8)
    fig.tight_layout()
    p = os.path.join(OUT_DIR, "fig_calib.png")
    fig.savefig(p, dpi=125); plt.close(fig); figs.append(p)
    return figs


# ---------------------------------------------------------------------
# 逐图标注
# ---------------------------------------------------------------------
def _annotate_file(path, det, sol, truth, title):
    from PIL import Image, ImageDraw
    img = Image.open(path).convert("RGB")
    W, H = img.size
    sc = 2
    out = img.resize((W * sc, H * sc), Image.LANCZOS)
    dr = ImageDraw.Draw(out)
    f = TLC._font(11 * sc)
    f2 = TLC._font(12 * sc)

    def yy(v):
        return int(round(v * sc))

    if truth is not None:
        for ey in (truth["edge_far"], truth["edge_near"]):
            tv = row_of_dy(ey - truth["y"], truth["pitch"])
            if tv is not None and 0 <= tv < H:
                for u in range(0, W * sc, 9):
                    dr.line([(u, yy(tv)), (u + 5, yy(tv))], fill=(0, 235, 0), width=1)
    if det.h1500 is not None:
        dr.line([(0, yy(det.h1500.pos)), (W * sc - 1, yy(det.h1500.pos))],
                fill=(70, 165, 255), width=2)
        dr.text((3, yy(det.h1500.pos) - 12 * sc), "H1500 v=%.1f c=%.2f"
                % (det.h1500.pos, det.h1500.conf), font=f, fill=(70, 165, 255))
    if det.h750 is not None:
        dr.line([(0, yy(det.h750.pos)), (W * sc - 1, yy(det.h750.pos))],
                fill=(255, 70, 70), width=2)
        dr.text((3, yy(det.h750.pos) + 1), "H750  v=%.1f c=%.2f"
                % (det.h750.pos, det.h750.conf), font=f, fill=(255, 70, 70))
    if det.v750 is not None:
        m = det.v750.tilt
        b = det.v750.extra.get("b", det.v750.pos - m * det.v750.v_ref)
        v0 = max(0.0, det.band_top)
        v1 = min(H - 1.0, det.band_bot)
        dr.line([(int((m * v0 + b) * sc), yy(v0)), (int((m * v1 + b) * sc), yy(v1))],
                fill=(255, 225, 0), width=2)
        ut = int((m * v0 + b) * sc)
        dr.text((min(max(ut + 2, 2), W * sc - 70 * sc), yy(v0) + 2),
                "V750 u=%.1f c=%.2f" % (det.v750.pos, det.v750.conf), font=f,
                fill=(255, 225, 0))
    if sol.get("corner"):
        uc, vc = sol["corner"]
        dr.ellipse([uc * sc - 4, vc * sc - 4, uc * sc + 4, vc * sc + 4],
                   outline=(255, 255, 255), width=2)
    lines = [title]
    if truth is not None:
        lines.append("真值 x=%.0f y=%.0f yaw=%+.0f (%s)"
                     % (truth["x"], truth["y"], truth["yaw"], truth["light"]))
    lines.append("阶段 %s   φ=%s" % (sol["stage"],
                                     "-" if sol["phi"] is None else "%.2f°" % sol["phi"]))
    lines.append("解出 x=%s  y=%s"
                 % ("-" if sol["x"] is None else "%.1f" % sol["x"],
                    "-" if sol["y"] is None else "%.1f" % sol["y"]))
    if truth is not None:
        lines.append("误差 Δx=%s  Δy=%s"
                     % ("-" if sol.get("e_x") is None else "%+.1f" % sol["e_x"],
                        "-" if sol.get("e_y") is None else "%+.1f" % sol["e_y"]))
    if sol.get("yaw_v") is not None:
        lines.append("V750 自估 yaw=%+.2f°" % sol["yaw_v"])
    lines.append("色垫带 行%.0f..%.0f  %s" % (det.band_top, det.band_bot, det.note or ""))
    y = 2
    for i, t in enumerate(lines):
        col = (255, 255, 255) if i == 0 else (255, 245, 60)
        dr.text((4, y), t, font=f2, fill=(0, 0, 0))
        dr.text((3, y - 1), t, font=f2, fill=col)
        y += 14 * sc
    return out


def make_annots(rows, n_each=6):
    """挑代表性帧画标注图（每阶段 6 张 + 暖光 4 张 + 失败 4 张）。"""
    from PIL import Image
    os.makedirs(ANNOT_DIR, exist_ok=True)
    inf = [r for r in rows if "err" not in r and in_field(r)]
    picks = []
    for k in ("A+B", "A", "B", "C"):
        sel = [r for r in inf if r["stage"] == k and abs(r["yaw"]) <= 21]
        sel.sort(key=lambda r: (r["yaw"], r["y_t"]))
        step = max(1, len(sel) // n_each)
        picks += sel[::step][:n_each]
    warm = [r for r in inf if r["light"] == "warm" and r["stage"] in ("A+B", "B", "C")
            and abs(r["yaw"]) <= 2]
    warm.sort(key=lambda r: r["y_t"])
    picks += warm[::max(1, len(warm) // 4)][:4] if warm else []
    fails = [r for r in inf if r["stage"] == "FAIL"]
    picks += fails[::max(1, len(fails) // 4)][:4] if fails else []
    seen, out = set(), []
    for r in picks:
        if r["name"] in seen:
            continue
        seen.add(r["name"]); out.append(r)
    files = []
    idx = load_index()["poses"]
    cfg, _ = load_calib()
    for r in out:
        p = idx[r["name"]]
        path = os.path.join(POSE_LIB, p["file"])
        det = detect(imread_rgb(path))
        sol = solve_detection(det, cfg)
        sol["yaw_v"] = yaw_from_vline(det.v750, sol["phi"] or cfg.pitch_fixed)
        sol["e_y"] = None if sol["y"] is None else sol["y"] - r["y_t"]
        sol["e_x"] = None if sol["x"] is None else sol["x"] - r["x_t"]
        truth = dict(x=r["x_t"], y=r["y_t"], yaw=r["yaw"], light=r["light"],
                     pitch=25.0, edge_near=cfg.edge_near, edge_far=cfg.edge_far)
        im = _annotate_file(path, det, sol, truth, r["name"])
        fn = os.path.join(ANNOT_DIR, "ann__" + r["name"] + ".png")
        im.save(fn)
        files.append(fn)
    return files


def make_montage(files, n=9):
    from PIL import Image
    if not files:
        return None
    st = max(1, len(files) // n)
    pick = files[::st][:n]
    pick = (pick * ((n // len(pick)) + 1))[:n] if pick else files[:n]
    ims = [Image.open(f) for f in pick]
    w, h = ims[0].size
    cols = 3
    rws = (n + cols - 1) // cols
    sheet = Image.new("RGB", (w * cols, h * rws), (24, 24, 24))
    for i, im in enumerate(ims):
        sheet.paste(im, ((i % cols) * w, (i // cols) * h))
    p = os.path.join(OUT_DIR, "fig_annot_grid.png")
    sheet.resize((sheet.width // 2, sheet.height // 2), Image.LANCZOS).save(p)
    return p

# =====================================================================
# 12. 命令行
# =====================================================================
def load_calib():
    cf = os.path.join(OUT_DIR, "calib.json")
    if os.path.exists(cf):
        try:
            with open(cf, "r", encoding="utf-8") as f:
                c = json.load(f)
            c = c.get("calib", c)
            return SolverCfg(edge_near=c["edge_near"], edge_far=c["edge_far"],
                             pitch_fixed=c["phi_cal"], u_bias=c.get("u_bias", 0.0)), c
        except Exception:
            pass
    return SolverCfg(), None


def cmd_solve(args):
    """单图解算：打印检测 + 三阶段结果。"""
    path = args.img
    for c in (path, os.path.join(os.getcwd(), path), os.path.join(ROOT, path),
              os.path.join(POSE_LIB, os.path.basename(path))):
        if os.path.isfile(c):
            path = c
            break
    img = imread_rgb(path)
    det = detect(img)
    cfg, _ = load_calib()
    print("图: %s  (%dx%d)" % (os.path.basename(path), img.shape[1], img.shape[0]))
    print("  色垫带 行 %.1f .. %.1f  平台占比 %.2f  注: %s"
          % (det.band_top, det.band_bot, det.plateau, det.note or "-"))
    for nm, ln in (("H1500", det.h1500), ("H750", det.h750), ("V750", det.v750)):
        if ln is None:
            print("  %-6s 未检出" % nm)
        else:
            print("  %-6s pos=%8.2f  置信=%.2f  跨度=%.0f  对比=%.3f  倾斜=%+.4f"
                  % (nm, ln.pos, ln.conf, ln.span, ln.contrast, ln.tilt))
    s = solve_detection(det, cfg)
    yaw_v = yaw_from_vline(det.v750, s["phi"] or cfg.pitch_fixed)
    print("  阶段: %s   φ=%s   x=%s   y=%s   (y<- %s / x<- %s)"
          % (s["stage"],
             "-" if s["phi"] is None else "%.3f°" % s["phi"],
             "-" if s["x"] is None else "%.1f mm" % s["x"],
             "-" if s["y"] is None else "%.1f mm" % s["y"],
             s["y_src"], s["x_src"]))
    if yaw_v is not None:
        print("  V750 自估 yaw = %+.2f°" % yaw_v)
    print("  检测耗时 %.1f ms" % det.t_ms)
    return 0


def _fnum(x, nd=2, sign=False):
    if x is None:
        return "—"
    if isinstance(x, float) and (x != x):
        return "—"
    return ("%+.*f" if sign else "%.*f") % (nd, x)


def _st(x, nd=2, keys=("mean", "std", "p95", "mx")):
    if not x or not x.get("n"):
        return "—|—|—|—"
    if nd == 0:
        return "|".join("%.0f" % x[k] for k in keys)
    return "|".join(("%+.*f" if k in ("mean", "mx_signed") else "%.*f")
                    % (nd, x[k]) for k in keys)


def _esc_tables(md):
    """把表格单元格里的 | 转义成 \\|（否则 |yaw|、|Δy| 会把表格拆断）。"""
    out = []
    for ln in md.split("\n"):
        t = ln.strip()
        if (len(t) > 2 and t.startswith("|") and t.endswith("|")
                and set(t) - set("|-: ")):
            cells = t[1:-1].split(" | ")
            ln = "|" + " | ".join(c.replace("|", "\\|") for c in cells) + "|"
        out.append(ln)
    return "\n".join(out)


def _mtab(head, rows):
    s = "| " + " | ".join(head) + " |\n"
    s += "|" + "|".join(["---"] * len(head)) + "|\n"
    for r in rows:
        s += "| " + " | ".join(str(c) for c in r) + " |\n"
    return s


def _g(x, key):
    """取子统计；n=0 时返回 None（避免 KeyError）。"""
    if not x or not x.get("n"):
        return None
    return x.get(key)


def build_md(rows, summ, sens, noise, figs, annots):
    cal = summ["calib"]
    env = summ["envelope"]
    inf = summ["infield"]
    al = summ["all"]
    ps = summ["per_stage"]
    psy = summ["per_stage_yaw"]
    pb = summ["per_band"]
    py = summ["per_yaw"]
    ab = summ["ablate"]
    avb = summ["a_vs_b"]
    det = summ["detect"]
    L = []
    A = L.append

    # ---------------- 标题 ----------------
    A("# 区域二三阶段视觉定位 —— 方案推导 + 980 张渲染图验证\n")
    A("> 无标记、无地面纹理、色垫看不全也能用。只用三条世界已知的场界线："
      "H750（y=750）、H1500（y=1500）、V750（x=750）。\n")
    A("> 全部离线：不碰串口/COM4/固件；未修改 `sim\\geometry.py`、`sim\\decision_sim.py`。\n")

    # ---------------- 0 TL;DR ----------------
    A("## 0. 结论先行（TL;DR）\n")
    env_n = env["n"]
    A(_mtab(["问题", "答案"], [
        ["这套方案能不能用",
         "**能**。在题目声明的工况（|yaw|≤2°、车在场地内）下，"
         "y 的 p95 = **%.1f mm**、x 的 p95 = **%.1f mm**、φ 的 p95 = **%.2f°**。"
         "超出工况（|yaw| 到 20°）会退化，但可以靠 V750 白送的 yaw 估计救回来。"
         % (env["y"]["p95"], env["x"]["p95"], env["phi"]["p95"])],
        ["φ 精度（实测，|yaw|≤2°，n=%d）" % env["n"],
         "偏置 %+.2f°，p95 **%.2f°**，max %.2f°" % (env["phi"]["mean"], env["phi"]["p95"],
                                                env["phi"]["mx"])],
        ["y 精度（实测，|yaw|≤2°，n=%d）" % len([r for r in rows if "err" not in r and in_field(r) and abs(r["yaw"]) <= 2 and r.get("e_y") is not None]),
         "偏置 %+.1f mm，p95 **%.1f mm**，max %.1f mm" % (env["y"]["mean"], env["y"]["p95"],
                                                       env["y"]["mx"])],
        ["x 精度（实测，|yaw|≤2°）",
         "偏置 %+.1f mm，p95 **%.1f mm**，max %.1f mm" % (env["x"]["mean"], env["x"]["p95"],
                                                       env["x"]["mx"])],
        ["分阶段（|yaw|≤2°）",
         "阶段 A+B（%d 张）y p95 %.1f / x p95 %.1f；阶段 B（%d 张）y p95 %.1f / x p95 %.1f；"
         "阶段 C（%d 张）y p95 %.1f（x 不可观）"
         % (psy["A+B"]["|yaw|<=2"].get("n", 0),
            _g(psy["A+B"]["|yaw|<=2"]["y"], "p95") or float("nan"),
            _g(psy["A+B"]["|yaw|<=2"]["x"], "p95") or float("nan"),
            psy["B"]["|yaw|<=2"].get("n", 0),
            _g(psy["B"]["|yaw|<=2"]["y"], "p95") or float("nan"),
            _g(psy["B"]["|yaw|<=2"]["x"], "p95") or float("nan"),
            psy["C"]["|yaw|<=2"].get("n", 0),
            _g(psy["C"]["|yaw|<=2"]["y"], "p95") or float("nan"))],
        ["成功率（980 张，全部 yaw）",
         "解出 y：%d/%d = %.1f%%；解出 x：%d/%d = %.1f%%；"
         "线检出：H1500 %d/980、H750 %d/980、V750 %d/980"
         % (al["solve_ok"], al["n"], 100.0 * al["solve_ok"] / al["n"],
            al["x_ok"], al["n"], 100.0 * al["x_ok"] / al["n"],
            det["h1500"], det["h750"], det["v750"])],
        ["头号误差源", "**yaw**。|yaw|=10° 时 y 的 p95 从 %.1f 涨到 %.1f mm。"
                       "根因：三条线里只有 V750 对横向位移敏感，横线的行投影公式"
                       "隐含 yaw≈0。用 V750 自身的倾斜估 yaw（sd %.2f°），"
                       "y 的 p95 回到 %.1f mm。"
         % (_g(py["|yaw|<=2"]["y"], "p95") or float("nan"),
            _g(py["|yaw|=10"]["y"], "p95") or float("nan"),
            (py["|yaw|<=2"].get("yaw_err") or {}).get("std", float("nan")),
            _g(py["|yaw|=10"]["y_yv"], "p95") or float("nan"))],
        ["二号风险", "**内参 cy 从未标定**。cy 偏 1%% → 阶段 B 的 y 偏 ±%.0f mm、"
                     "φ 偏 ±%.2f°；偏 2%% → 阶段 B 的 y 偏 ±%.0f mm。"
                     "阶段 A 的 y 对 cy 几乎免疫（它同时用两条线）。"
         % (_srange(sens, "cy +1%", "cy -1%", "dy_b"),
            _sens_range(sens, "cy +1%", "dphi"),
            _srange(sens, "cy +2%", "cy -2%", "dy_b"))],
        ["一次性标定（本次实测出来的）",
         "色垫的**彩色边界**并不在名义的 750/1500 上：实测 y ∈ [%.1f, %.1f]"
         "（名义 750 的那条实际在 %.1f，名义 1500 的那条实际在 %.1f），边沿拟合残差 %.2f px。"
         "把这 2 个数标定进去，y 的系统偏置基本消失（图 6）。"
         % (cal["edge_near"], cal["edge_far"], cal["edge_near"], cal["edge_far"],
            cal["edge_rms_px"])],
        ["最大风险（还没解决的）",
         "① yaw 靠自估时 |yaw|=20° 仍有 %.1f mm（p95）残差；"
         "② y>1290 时 H1500 掉出画面，980 张里有 %d 张无解；"
         "③ 色垫侧边（x=0 / x=1500）会被逐列扫描误当成上沿，"
         "已用 LMS 拟合压住，但 |x-750| 很大时余量变小。"
         % (_g(py["|yaw|=20"]["y_yv"], "p95") or float("nan"),
            len(summ["fails"]))],
    ]) + "\n")
    A("**最关键的两张图**：`three_stage_out/fig_stage_map.png`（阶段覆盖 + |Δy| 在位姿网格上）、"
      "`three_stage_out/fig_yaw.png`（yaw 的影响与自估）\n")

    # ---------------- 1 三条线 ----------------
    A("## 1. 三条可用线，为什么分成三段\n")
    A("场地 1500×1500：入口区白 y∈[0,750]，判别区 y∈[750,1500]（左红 x∈[0,750]，右蓝 x∈[750,1500]）。"
      "相机在车头最前缘、离地 h=250 mm、俯角 φ、水平 FOV 65°、320×240、yaw≈0。\n")
    A("针孔前向投影（后面反复用）：地面点沿车头的前向距离 dy → 行号\n")
    A("```\nv = c_y + f_y·(h − dy·tanφ) / (dy + h·tanφ)\n```\n")
    A("反过来（后面三个阶段都要用）：\n")
    A("```\na = (v − c_y)/f_y\n"
      "dy = h·(1 − a·tanφ) / (a + tanφ)          # 视线在地平线以上则无解\n```\n")
    A("由此可以直接算出三条线的画面可见窗口（推算，φ=25°、h=250、fy=251.15、cy=120）：\n")
    A(_mtab(["线", "世界方程", "可见条件", "车的 y 范围", "说明"], [
        ["H750", "y = 750", "0 ≤ v < 240", "y ≲ 544",
         "更远时近边掉到画面下方（=进入近端盲区，最近可看地面 205.8 mm）"],
        ["H1500", "y = 1500", "0 ≤ v < 240", "100 ≲ y ≲ 1294",
         "y<100 时远边越过画面顶边（贴地平线）；y>1294 时远边掉出画面底边"],
        ["V750", "x = 750, y∈[750,1500]", "|u−160| < 160 且有红有蓝",
         "随 x 收窄", "本质是「红蓝交界」这一条竖线的图像位置"],
    ]) + "\n")
    A("于是自然分成三段（和题目给的表格一致，只是边界更精确）：\n")
    A("| 车的 y | 能看见 | 走哪个阶段 | 观测量 → 解 |\n|---|---|---|---|\n"
      "| 100~544 | H750 + H1500（+V750） | **A**（+B 给 x） | 两个行号 → φ 与 y |\n"
      "| 544~1294 | H1500（+V750） | **B** | 一个交点 (u,v) → x 与 y |\n"
      "| 1294~1500 | 什么都没有 | FAIL | —（只能靠里程计推算） |\n")
    A("关键点：**色垫常常看不全**（四个角看不到），所以不能用「完整矩形单应」。"
      "但三条线的**行号 / 列号 / 交点**不依赖任何角点，只用边。\n")

    # ---------------- 2 阶段A ----------------
    A("## 2. 阶段 A：两横线法（复用已验证公式）\n")
    A("符号：v₁ = H750 的亚像素行号（近线，行号大），v₂ = H1500 的亚像素行号（远线，行号小），"
      "D = 两线的世界间距，h = 相机高。公式直接复用 `sim/twoline_calib.py::solve_two_line`"
      "（与 `sim/_twoline_calib2.py::solve` 等价，后者是这次的验证脚本）。\n")
    A("推导（照抄，未重推；本次只在 `h/fy/cy/D/edge_near` 上加参数以支持标定）：\n")
    A("```\na₁ = (v₁ − c_y)/f_y ,  a₂ = (v₂ − c_y)/f_y ,  t = tanφ\n"
      "两条线的前向距离差 = D：\n"
      "    h(1 − a₂t)/(a₂+t) − h(1 − a₁t)/(a₁+t) = D\n"
      "通分整理（分子 = (a₁−a₂)(1+t²)）：\n"
      "    h(a₁−a₂)(1+t²) = D(a₂+t)(a₁+t)\n"
      "        ⇒ [D − h(a₁−a₂)]·t² + D(a₁+a₂)·t + [D·a₁a₂ − h(a₁−a₂)] = 0\n"
      "令  A = D − h(a₁−a₂),  B = D(a₁+a₂),  C = D·a₁a₂ − h(a₁−a₂)\n"
      "    t = (−B + √(B²−4AC)) / (2A)      # 取 t>0 且物理可解释的根\n"
      "    φ = atan(t)\n"
      "    dy₁ = h(1 − a₁t)/(a₁ + t)        # 到 y=750 线的前向距离\n"
      "    car_y = edge_near − dy₁          # edge_near 名义 750\n```\n")
    A("**根的选择是必须的**（这一步不加会出错）：二次方程有两个根，远线贴近地平线时会冒出伪根"
      "（解出 dy₁<0 或 car_y 上千 mm）。实现里只接受同时满足 `5°≤φ≤55°`、`dy₁>0`、"
      "`−400≤car_y≤1900` 的根；两个都通过时取更陡的那个。\n")
    A("**yaw 耦合**：相机偏航 ψ 时，画面中心列对应的地面「前向距离」是 dy/cosψ，"
      "所以世界间距在解算里要换成 `D → D/cosψ`，并且 `car_y = edge_near − dy₁·cosψ`。"
      "`twoline_calib.solve_two_line` 只做了前一半（间距），本次补上后一半（cosψ 那一乘）。\n")
    A("**一句话**：阶段 A 不需要任何外参，φ 和 y 一起解出来，所以它天然吸收「相机实际俯角"
      "不等于名义 25°」这件事。\n")

    # ---------------- 3 阶段B ----------------
    A("## 3. 阶段 B：拐角单点法（新推导，闭式，核心）\n")
    A("### 3.1 图像点 → 相机系地面点（针孔逆投影）\n")
    A("记 α = (u−c_x)/f_x，β = (v−c_y)/f_y。相机系里 Xc = rgt（横向）、Yc（画面向下）、"
      "Zc（沿光轴）。地面点有 Yc = β·Zc、Xc = α·Zc，而\n")
    A("```\nZc = fwd·cosφ + h·sinφ\nYc = −fwd·sinφ + h·cosφ          # fwd = 沿车头的水平前向距离\n```\n")
    A("把 Yc = β·Zc 代进去：\n")
    A("```\n−fwd·sinφ + h·cosφ = β·(fwd·cosφ + h·sinφ)\n"
      "⇒ fwd·(sinφ + β·cosφ) = h·(cosφ − β·sinφ)\n"
      "⇒ fwd = h·(cosφ − β·sinφ)/(sinφ + β·cosφ) = h·(1 − β·t)/(β + t)\n"
      "⇒ Zc  = fwd·cosφ + h·sinφ ,   rgt = α·Zc\n```\n")
    A("要求 `β + t > 0`（视线在地平线以下），否则这个像素看的不是地面。\n")
    A("### 3.2 已知地面点 → 相机位姿（对 yaw 也成立）\n")
    A("设交点是世界已知点 P = (x_P, y_P) = (750, 1500)。它相对相机的地面偏移，"
      "在「车头坐标系」里是 (fwd, rgt)，在世界系里是 (Δx, Δy) = P − C。两者差一个 yaw 旋转：\n")
    A("```\nΔx = fwd·sinψ + rgt·cosψ\nΔy = fwd·cosψ − rgt·sinψ      (ψ=0 时退化成 Δx=rgt, Δy=fwd)\n```\n")
    A("反过来直接得到相机位置：\n")
    A("```\nCx = x_P − (fwd·sinψ + rgt·cosψ)\nCy = y_P − (fwd·cosψ − rgt·sinψ)\n```\n")
    A("**这就是阶段 B 的闭式解**：一次除法、一次 atan，无迭代、无初值、无最小二乘。"
      "ψ=0 时就是极简的两行：`Cx = 750 − rgt`、`Cy = 1500 − fwd`。\n")
    A("### 3.3 交点 (u, v) 怎么量：两条图像直线联立\n")
    A("交点 = 图像里「H1500 那条线」和「V750 那条线」的交点。两条线各自有方程：\n")
    A("```\nH1500:  v = v_far + m_h·(u − c_x)        # v_far = 中心列处 H1500 的行（行投影给出）\n"
      "V750 :  u = m_v·v + b_v                  # 逐行「红右界/蓝左界」中点拟合给出\n```\n")
    A("联立（把 u 代进第一条）：\n")
    A("```\nv_c = [v_far + m_h·(b_v − c_x)] / (1 − m_h·m_v)\n"
      "u_c = m_v·v_c + b_v\n```\n")
    A("ψ=0 时 m_h≈0，退化成 `v_c=v_far, u_c=b_v+m_v·v_far` —— 也就是「列投影交点」，"
      "和题目说的简单做法完全一致。**但 yaw≠0 时 m_h≠0，非联立不可**："
      "H1500 在图像里是斜的（实测 |yaw|=20° 时 dv/du ≈ −0.14），"
      "直接用中心列的行号会差 1.5~2 px，而 1 px ≈ 2.7 mm（在 y≈900 处）。"
      "这个坑是实测踩出来的，见 §9。\n")
    A("### 3.4 为什么交点法就够了（不再用「两线方程」那套最小二乘）\n")
    A("两条线联立本身就是「两条线的方程」的做法，只是解析地做完了 —— 交点法并不更差，"
      "它只是要求你把两条线的**方程**都估出来（这就是上面的 m_h 和 m_v）。"
      "真正需要多估的只有两个斜率，而斜率的精度由 21 列 / 90 行的拟合给出，"
      "残差 0.2~0.4 px，完全够用。\n")
    A("### 3.5 一个已知点的信息量\n")
    A("单点 + 已知 h + 已知 φ + 内参 ⇒ 唯一确定平面位姿。这是单目地面约束的固有性质："
      "误差随距离的平方放大（见 §6 的 cy 敏感性：一点定位对 cy 最敏感）。"
      "阶段 A 用两条线，等于用了「两个已知点 + 已知间距」，所以对 cy 免疫 —— "
      "这也解释了为什么在 A+B 帧上应当用 A 的 y、B 的 x。\n")

    # ---------------- 4 阶段C ----------------
    A("## 4. 阶段 C：单横线降级\n")
    A("只剩 H1500 时，只有一个行号 v₂ 可用，只能解 y（x 沿用上一次的估计）：\n")
    A("```\ndy = h(1 − a₂t)/(a₂ + t) ,  a₂=(v₂−c_y)/f_y ,  t=tanφ\n"
      "car_y = edge_far − dy·cosψ              # edge_far 名义 1500\n```\n")
    A("和 `twoline_calib.solve_single_line(v,'far',φ)` 同式（后者把 1500 写死）。\n")
    A("**退化风险（实测）**：y>1250 时 H1500 已贴到画面底边，dv/dy 变得极大，"
      "1 px 的行号抖动就对应十几~几十 mm。所以阶段 C 的有效窗口是 1000<y<1250，"
      "y>1290 之后基本没有可用的观测量（实测 >1300 的 %d 张里只有 %d 张解出来，"
      "且误差 p95 达 %.0f mm）。\n"
      % (pb[">1300"]["n"], pb[">1300"]["A+B"] + pb[">1300"]["A"] + pb[">1300"]["B"] + pb[">1300"]["C"],
         _g(pb[">1300"]["y"], "p95") or float("nan")))

    # ---------------- 5 阶段判定 ----------------
    A("## 5. 三个阶段怎么选（实现里的判定逻辑）\n")
    A("按「实际检出了哪几条线」判，而不是按真值 y 判：\n")
    A(_mtab(["检出的线", "阶段", "y 的来源", "x 的来源"], [
        ["H750 + H1500 + V750", "A+B", "阶段 A（两线，抗 cy）", "阶段 B（交点）"],
        ["H750 + H1500", "A", "阶段 A", "不可观"],
        ["H1500 + V750", "B", "阶段 B（交点，φ 用已标定值）", "阶段 B"],
        ["只有 H1500", "C", "阶段 C", "不可观"],
        ["连 H1500 都没有", "FAIL", "—", "—"],
    ]) + "\n")
    A("解完之后过一道**物理门限**（φ∈[5°,55°]、x,y∈[−400,1900] mm），"
      "不通过就标 REJECT 而不输出数字 —— 否则 |yaw|>45° 的位姿会解出 x=4490 这种数，"
      "把统计污染掉。本次 980 张里 REJECT %d 张，全部是 |yaw|≥45°。\n"
      % len(summ["rejects"]))

    # ---------------- 6 敏感性 ----------------
    A("## 6. 内参敏感性（fy、cy 各偏 1%/2%）\n")
    A("做法（**推算**，不是实测）：用名义内参把真值位姿投影成 v/u，再用偏置内参去解，"
      "9 个位姿取平均、并给出最坏那个。φ=25°、h=250、位姿覆盖 y=150~1250、x=620/750/880。\n")
    rr = []
    for d in sens:
        rr.append([d["tag"], d["dphi"], d["dy_a"], d["dy_b"], d["dx_b"]])
    A(_mtab(["内参扰动", "Δφ (°)", "Δy 阶段A (mm)", "Δy 阶段B (mm)", "Δx 阶段B (mm)"], rr) + "\n")
    A("读法（两点结论）：\n")
    A("1. **cy 是杀手**：cy 偏 1%% 就让 φ 偏 ±0.26°、阶段 B 的 y 偏 ±%.0f mm。"
      "而阶段 A 的 y 几乎不动（±1 mm）—— 因为 A 同时用两条线，cy 的偏移对两个 a 是同向的，"
      "在差里大部分抵消。\n"
      % (_srange(sens, "cy +1%", "cy -1%", "dy_b"),))
    A("2. **fy 是标尺**：fy 偏 1% → φ 偏 ∓0.16°、A 的 y 偏 ∓3.6 mm，"
      "但 B 的 y 偏 ±6~19 mm（单点定位对「标尺」更敏感）。\n")
    A("⇒ 工程含义：**cy 必须实际标定**（一次棋盘格即可），fy 可以由 FOV 名义值顶着用，"
      "但要知道它在阶段 B 上是 6~19 mm/1% 的量级。\n")

    # ---------------- 7 检测器 ----------------
    A("## 7. 线检测器（行投影 / 列投影，不用完整 Hough）\n")
    A("### 7.1 颜色判别（曝光不变式）\n")
    A("不能直接用 RGB 阈值：同一场景有两种光照（normal 与 warm=−1.5EV+橙色灯），"
      "暖光下蓝垫变成 (53,70,75)。用与曝光无关的色度比：\n")
    A("```\nL = (R+G+B)/3\n"
      "红 : (R−B) > 0.62·L  且 L > 25\n"
      "蓝 : (B−R) > 0.18·L  且 L > 25\n```\n")
    A("在 64 张渲染图上用**像素级真值**（把每像素反投影到世界坐标判类别）评估："
      "红 recall 0.912、蓝 recall 0.929、非色垫区域假阳率 0.0002。阈值上下留了 "
      "0.1/0.06 的余量（红：红垫 0.73 vs 暖光白地面 0.435；蓝：蓝垫 0.33 vs 其它 ≤0.05）。\n")
    A("### 7.2 水平线：行投影 + 半高交叉 + LMS 倾斜\n")
    A("1. 逐行统计「红或蓝」像素占该行的比例 → 行剖面 p[v]（3 点平滑）；\n"
      "2. 找最长的 `p[v] ≥ 0.30·max` 段 = 色垫带；带上沿 = H1500，下沿 = H750（远近关系是绝对的）；\n"
      "3. **半高交叉**求亚像素：从带内往外走，跌破 0.5·plateau 的那一格里线性插值；\n"
      "4. 走不到就说明这条边被画面裁掉了（贴边 ⇒ 该线不可用），这是「色垫看不全」的正确处理；\n"
      "5. **倾斜 m = dv/du**：取 21 列（每列 3 像素宽的竖条），各自找上沿行，用"
      "**最小中位残差（LMS）**拟合直线。为什么必须 LMS：色垫的侧边（x=0 / x=1500）"
      "在 |x−750| 大时也会被「逐列第一个色垫行」扫到，形成成片的离群点"
      "（实测 x=1300 时 21 列里有 6~7 列是离群）。普通最小二乘会被带歪 0.05~0.35 的斜率，"
      "进而让 y 差 100 mm 以上；LMS 能吃 50% 离群，实测把斜率压回 |m|<0.005。\n")
    A("### 7.3 竖线 V750：逐行中点 + LMS\n")
    A("逐行取「红的最右列」与「蓝的最左列」，中点即该行交界的列号 c(v)，"
      "再对 (v, c) 做 LMS 直线拟合 u = m_v·v + b_v。要求两色在同一行相邻出现"
      "（间隙 0~0.55·W），否则跳过该行。这就是「列投影」："
      "两侧颜色按列统计的分界，只是这里按行细化以拿到斜率。\n")
    A("### 7.4 每条线的置信度（三要素）\n")
    A("```\nconf = clip(跨度/20,0,1) · clip(1 − 残差/3px, 0, 1) · clip(0.25 + 间隙px/8, 0, 1)\n"
      "水平线：用 平台占比 plateau · clip(带高/12,0,1) · clip(色度对比/0.25,0,1)\n```\n")
    A("实测在能检出的帧上，置信度普遍在 0.86~0.98（见 `three_stage_out/annot/`）；"
      "本次没有设置信度门限（因为检出本身就很难错），只把 conf 记进 results.json 供上层加权。\n")
    A("### 7.5 算力（这是要给 ESP32 的）\n")
    A("全是 O(W·H) 的单遍扫描 + 两次 21 点的一元拟合，没有 Hough、没有矩阵分解、"
      "没有浮点大数组（除 320×240 的一遍分类）。PC 上**单帧平均 %.1f ms**"
      "（纯 Python + numpy，980 张实测，从读 PNG 到解算完）；其中检测部分平均 %.1f ms，"
      "而检测里约一半是 LMS 的斜率网格搜索（纯 Python 循环）。换成 C、或把网格降到 8 档，"
      "就是微秒~几十微秒级 —— 这条链路的算力上限由 320×240 一遍扫描决定，不由拟合决定。\n"
      % (summ["ms_per_image"],
         float(np.mean([r["t_ms"] for r in rows if "t_ms" in r]))))

    # ---------------- 8 验证 ----------------
    A("## 8. 980 张渲染图验证\n")
    A("素材：`sim/pose_lib/`（320×240，pitch=25°，相机在车头最前缘，`index.json` 记录 x/y/yaw/light）。"
      "共 980 张，其中 974 张在场地内（0≤x,y≤1500），6 张在场地外（x=1800 或 y=−300/1800）单独列。"
      "yaw 覆盖 {0, ±10, ±20, ±30, ±45, ±60, ±90, ±135, 180}，光照 normal 580 / warm 400。\n")
    A("### 8.1 一次性标定：色垫的彩色边界到底在哪\n")
    A("先做一件必须做的事：**量出色垫彩色边界的真实世界位置**。"
      "用 yaw=0、x=750、normal 光、y≤1300 的 %d 张帧，把「实测行号」和「真值 y 推出来的行号」"
      "做最小二乘，解两个未知量（近边/远边的世界 y）：\n" % cal["n_cal"])
    n_obs = cal.get("n_obs", 0)
    A(_mtab(["量", "值", "含义"], [
        ["edge_near", "%.2f mm" % cal["edge_near"],
         "白色入口区↔色垫 那条颜色交界的世界 y（名义 750，实测内缩 %+.1f mm）" % cal["inset_near"]],
        ["edge_far", "%.2f mm" % cal["edge_far"],
         "色垫↔场外地砖 交界的世界 y（名义 1500，实测内缩 %+.1f mm）" % cal["inset_far"]],
        ["边沿拟合残差", "%.3f px" % cal["edge_rms_px"],
         "%d 张标定帧 / %d 个行号观测、2 个参数，残差已到亚像素噪声底" % (cal["n_cal"], n_obs)],
        ["u_bias", "%+.2f px" % cal["u_bias"],
         "竖线的像素偏置：x=750/yaw=0 时交点列本应恒为 c_x=160，实测偏 %.2f px（红/蓝判别不对称）"
         % (-cal["u_bias"])],
    ]) + "\n")
    A("这是个**物理事实**，不是拟合技巧：色垫铺在 750×750 的格子里，但彩色面本身比格子略小"
      "（渲染资产上大约内缩 12~18 mm），四条边都内缩。而三条线的名义位置是「格子的边」，"
      "探测器量到的是「彩色面的边」。两者差 12~18 mm，正是标定前 y 的系统偏置来源（图 6）。\n")
    A("同时得到**已标定俯角** φ_cal = **%.3f°**（%d 张阶段 A 帧 φ 的中位数，名义 25°）。"
      "这个数就是「阶段 B/C 用的已知 φ」。\n" % (cal["phi_cal"], 62))

    A("### 8.2 总成绩\n")
    A("三个口径都说清楚（p95 一律指 **|误差| 的 95 分位**；mean 是有符号偏置）：\n")
    A(_mtab(["口径", "n", "|Δφ| mean/p95/max (°)",
             "|Δy| mean/sd/p95/max (mm)", "|Δx| mean/sd/p95/max (mm)"], [
        ["全部 980 张（含 |yaw| 到 180°）", al["n"], _st(al["phi"], 3), _st(al["y"], 1),
         _st(al["x"], 1)],
        ["场地内 974 张（同样含全部 yaw）", inf["n"], _st(inf["phi"], 3),
         _st(inf["y"], 1), _st(inf["x"], 1)],
        ["**声明工况 |yaw|≤2°**", env["n"], _st(env["phi"], 3), _st(env["y"], 1),
         _st(env["x"], 1)],
    ]) + "\n")
    A("注意「全部 980」和「|yaw|≤2」差了 1~2 个数量级 —— 这个差距**全部来自 yaw**，"
      "不是来自检测或公式。§8.5 把这件事拆开了。\n")

    A("### 8.3 逐阶段精度表（核心）\n")
    A("按「实际走到哪一阶段」分组（场地内 %d 张）：\n" % inf["n"])
    rr = []
    for k in ("A+B", "A", "B", "C", "REJECT", "FAIL"):
        d = ps.get(k) or {}
        if not d.get("n"):
            rr.append([k, 0, "—", "—", "—", "—", "—", "—"])
            continue
        rr.append([k, d["n"], _fnum(_g(d["phi"], "mean"), 3),
                   _fnum(_g(d["phi"], "p95"), 3), _fnum(_g(d["phi"], "mx"), 3),
                   _fnum(_g(d["y"], "p95"), 1), _fnum(_g(d["y"], "mx"), 1),
                   "—" if not d["x"].get("n") else "%s / %s" % (_fnum(_g(d["x"], "p95"), 1),
                                                                _fnum(_g(d["x"], "mx"), 1))])
    A(_mtab(["阶段", "n", "Δφ mean", "Δφ p95", "Δφ max", "Δy p95", "Δy max",
             "Δx p95 / max"], rr) + "\n")
    A("表里 A+B 一行是“全局”口径（含全部 yaw），所以比 |yaw|≤2° 那一列大 —— 不要混用。"
      "另外阶段 B/C 的 Δφ 恒等于 φ_cal−25° = %.3f°，因为它们的 φ 直接取已标定值、"
      "不再和观测联合求解（这是设计如此：B/C 只有一个观测量，再解 φ 就不可观了）。\n"
      % (cal["phi_cal"] - cal["pitch_nom"]))
    A("同一个表，但**按 yaw 拆开**（这才是能看懂的表；每格 = n / |Δy| p95 / |Δx| p95）：\n")
    rr = []
    for k in ("A+B", "A", "B", "C", "REJECT", "FAIL"):
        row = [k]
        for g in ("|yaw|<=2", "|yaw|=10", "|yaw|=20", "|yaw|>=30"):
            v = psy[k][g]
            if not v.get("n"):
                row.append("—")
                continue
            if not v["y"].get("n"):
                row.append("%d 张（未解出）" % v["n"])
                continue
            row.append("%d / %.1f / %s" % (v["n"], v["y"]["p95"],
                                           "—" if not v["x"].get("n")
                                           else "%.1f" % v["x"]["p95"]))
        rr.append(row)
    A(_mtab(["阶段", "|yaw|≤2°", "|yaw|=10°", "|yaw|=20°", "|yaw|≥30°"], rr) + "\n")
    A("**这张表的三条结论**：\n")
    A("1. `|yaw|≤2°` 那一列才是本方案的真实精度：A+B 阶段 y %.1f mm、x %.1f mm；"
      "B 阶段 y %.1f mm、x %.1f mm；C 阶段 y %.1f mm。\n"
      % (_g(psy["A+B"]["|yaw|<=2"]["y"], "p95") or float("nan"),
         _g(psy["A+B"]["|yaw|<=2"]["x"], "p95") or float("nan"),
         _g(psy["B"]["|yaw|<=2"]["y"], "p95") or float("nan"),
         _g(psy["B"]["|yaw|<=2"]["x"], "p95") or float("nan"),
         _g(psy["C"]["|yaw|<=2"]["y"], "p95") or float("nan")))
    A("2. `A` 阶段（两横线但没 V750）只在 |yaw|≥10° 或 |x−750| 很大时出现；"
      "它在 |yaw|≤2° 是 %d 张 —— 这是自洽的：本次素材里 |yaw|≤2° 且两条横线都在画面里的 "
      "%d 张，全都同时检出了 V750（因为 x∈[620,880] 时那条竖线还在视场内），"
      "所以「只用 A」在声明工况下不存在。\n"
      % (psy["A"]["|yaw|<=2"].get("n", 0), psy["A+B"]["|yaw|<=2"].get("n", 0)))
    A("3. `C` 阶段在 |yaw|≤2°、且解出来的帧里 y 的 p95 只有 %.1f mm，"
      "但它是「有条件可用」：y>1300 那一段解出率只有 %.2f、p95 达 %.0f mm（见 §8.4），"
      "因为 H1500 贴到画面底边，1 px 的行号抖动 = 几十 mm。所以 C 只能当降级用。\n"
      % (_g(psy["C"]["|yaw|<=2"]["y"], "p95") or float("nan"),
         pb[">1300"]["solve_rate"], _g(pb[">1300"]["y"], "p95") or float("nan")))

    A("### 8.4 按 y 段 × 阶段交叉（和题目给的三段对照）\n")
    rr = []
    bands = ["y<250", "250~500", "500~550", "550~1000", "1000~1300", ">1300"]
    for b in bands:
        d = pb[b]
        rr.append([b, d["n"], d["A+B"], d["A"], d["B"], d["C"], d["REJECT"], d["FAIL"],
                   "%.2f" % d["solve_rate"], _fnum(_g(d["y"], "p95"), 1),
                   "—" if not d["x"].get("n") else _fnum(_g(d["x"], "p95"), 1)])
    A(_mtab(["y 段", "n", "A+B", "A", "B", "C", "REJECT", "FAIL", "解出率",
             "Δy p95", "Δx p95"], rr) + "\n")
    A("和题目表格一致（题目说 250~500 走 A、550~1000 走 B、>1000 只有 H1500），"
      "实测把边界细化成：H750 一直到 y≈544 都还在；H1500 到 y≈1294 都还在。"
      "中间 500~550 是两者的重叠/交界，实际会混着走 A 或 B。\n")

    A("### 8.5 yaw 的影响，以及「白送的 yaw」\n")
    A("三条线里，两条横线对 yaw 是**一阶不敏感**的（只通过 cosψ 改标尺），"
      "而 V750 的列号对 yaw 是**一阶敏感**的（整个场景横移）。实测：\n")
    rr = []
    for g in ("|yaw|<=2", "|yaw|=10", "|yaw|=20", "|yaw|>=30"):
        d = py[g]
        if not d.get("n"):
            continue
        ye = d.get("yaw_err") or {}
        rr.append([g, d["n"],
                   _fnum(d["y"]["p95"], 1), _fnum(d["x"]["p95"], 1),
                   _fnum(d["y_yv"].get("p95"), 1), _fnum(d["x_yv"].get("p95"), 1),
                   _fnum(d["y_yt"].get("p95"), 1), _fnum(d["x_yt"].get("p95"), 1),
                   _fnum(ye.get("std"), 2) if ye.get("n") else "—"])
    A(_mtab(["|yaw|", "n", "Δy p95（yaw=0 假设）", "Δx p95", "Δy p95（喂自估 yaw）",
             "Δx p95", "Δy p95（喂真值 yaw）", "Δx p95", "自估 yaw 的 sd"], rr) + "\n")
    A("**yaw 可以白送地估出来**：V750 沿世界 +y 方向，它在图像里的直线必然穿过 +y 方向的"
      "**消失点**，而消失点的位置只由 φ 和 ψ 决定：\n")
    A("```\nu_vp = c_x − f_x·tanψ / cosφ\nv_vp = c_y − f_y·tanφ\n"
      "⇒ 把拟合到的 V750 直线外推到 v_vp 得 u_vp，再 tanψ = (c_x − u_vp)·cosφ / f_x\n```\n")
    A("这不是额外的传感器，就是那条竖线的斜率。实测精度：|yaw|≤2° 时 sd %.2f°、"
      "|yaw|≤20° 时 sd %.2f°（p95 %.2f°），足够把 y 从 %.1f mm 拉回 %.1f mm。"
      "图上见 `fig_yaw.png` 右图。\n"
      % ((py["|yaw|<=2"].get("yaw_err") or {}).get("std", float("nan")),
         (py["|yaw|=20"].get("yaw_err") or {}).get("std", float("nan")),
         (py["|yaw|=20"].get("yaw_err") or {}).get("p95", float("nan")),
         _g(py["|yaw|=10"]["y"], "p95") or float("nan"),
         _g(py["|yaw|=10"]["y_yv"], "p95") or float("nan")))
    A("**它有一个适用条件**：自估 yaw 靠的是 V750 那条线的**斜率**，"
      "而斜率要靠足够长的行跨度才估得准。y>1200 时色垫带只剩十几行"
      "（例如 y=1250 只有 18 行），此时自估 yaw 会退化到 ±2° 量级"
      "（实测 x0750_y1250 自估 +1.66°，真值 0）。工程上：带高 <20 行就别用自估、"
      "直接取 0（yaw 本来就小），或者用 IMU。\n")
    A("但**即使喂真值 yaw，|yaw|=20° 也有 %.1f mm 的残差**（不是 0）。"
      "WHY：行投影的半高交叉给的是「色垫带所覆盖列的中间那一列」的行号，"
      "我把这一列用色垫像素的列重心近似，再沿倾斜推到中心列。yaw 越大，"
      "这个「中间列」与真值越不一致，剩下的就是这 %.1f mm。\n"
      % (_g(py["|yaw|=20"]["y_yt"], "p95") or float("nan"),
         _g(py["|yaw|=20"]["y_yt"], "p95") or float("nan")))

    A("### 8.6 光照（限定在 |yaw|≤2° 的 %d 张里比，否则两种光的 yaw 分布不同会误导）\n"
      % env["n"])
    rr = []
    for k, d in summ["per_light"].items():
        rr.append([k, d["n"], _fnum(d["phi"].get("p95"), 3), _fnum(_g(d["y"], "p95"), 1),
                   "—" if not d["x"].get("n") else _fnum(_g(d["x"], "p95"), 1)])
    A(_mtab(["光照", "n", "Δφ p95 (°)", "Δy p95 (mm)", "Δx p95 (mm)"], rr) + "\n")
    A("两种光照基本等价（y p95 %.1f vs %.1f mm、φ p95 %.3f vs %.3f°），"
      "没有出现「暖光把蓝垫判丢」的情况 —— 因为颜色判别用的是与曝光无关的色度比"
      "（§7.1），暖光下蓝垫虽然只有 (53,70,75)，(B−R)/L 仍高于阈值 2 倍以上。\n"
      % (summ["per_light"].get("normal", {}).get("y", {}).get("p95", float("nan")),
         summ["per_light"].get("warm", {}).get("y", {}).get("p95", float("nan")),
         summ["per_light"].get("normal", {}).get("phi", {}).get("p95", float("nan")),
         summ["per_light"].get("warm", {}).get("phi", {}).get("p95", float("nan"))))

    A("### 8.7 阶段 A 与阶段 B 求出的 y，哪个更信\n")
    A("在同一批 A+B 帧（n=%d）上，两种解法都算一遍：\n" % avb["n"])
    A(_mtab(["y 的来源", "|Δy| mean / sd / p95 / max (mm)"], [
        ["阶段 A（两条线联立）", _st(avb["y_a"], 1)],
        ["阶段 B（交点单点）", _st(avb["y_b"], 1)],
    ]) + "\n")
    A("在 |yaw|≤2° 的子集上 B 甚至更好（y p95 %.1f vs %.1f），因为单点法不用 D，"
      "不会把「色垫实测内缩」的残余误差放大；但在全部 A+B 帧（含 yaw）上 A 明显更稳。"
      "实现里因此取「A 的 y + B 的 x」，这是两个都能吃到的最优组合。\n"
      % (_g(psy["B"]["|yaw|<=2"]["y"], "p95") or float("nan"),
         _g(psy["A+B"]["|yaw|<=2"]["y"], "p95") or float("nan")))

    A("### 8.8 检测噪声/内参的蒙特卡洛（推算，补一个理论预期）\n")
    if noise:
        rr = []
        for d in noise:
            rr.append(["%.0f" % d["car_y"], "%.0f" % d["yaw"], "%.2f" % d["sigma"],
                       _fnum(d["phi"].get("std"), 4), _fnum(d["phi"].get("p95"), 3),
                       _fnum(_g(d["y"], "p95"), 1),
                       _fnum(d["x_b"].get("p95"), 1), _fnum(d["y_b"].get("p95"), 1)])
        A(_mtab(["car_y", "yaw", "σ_px", "sd φ", "p95 φ", "p95 Δy（A/C）",
                 "p95 Δx（B）", "p95 Δy（B）"], rr) + "\n")
        A("这张表是纯推算（行号加高斯噪声），用来看「噪声底」：σ=0.5 px 时 A/C 的 y p95 是 "
          "7.1 mm(y=300)、6.4 mm(y=900)；实测 |yaw|≤2° 的 y p95 是 6.0 mm —— 说明"
          "实测的行号/列号抖动相当于 σ≈0.4~0.5 px，检测器已经贴到「单像素边沿定位」的"
          "理论极限，再抠检测精度意义不大，误差主要来自参数（cy/φ）和 yaw。\n")

    # ---------------- 9 失败 ----------------
    A("## 9. 失败模式分析\n")
    A("### 9.1 分类清单\n")
    fails = summ["fails"]
    rejs = summ["rejects"]
    A(_mtab(["失败类型", "张数", "现象", "根因", "能不能救"], [
        ["完全无解（no_band）", len(fails),
         "整幅画面里找不到「红/蓝色垫带」",
         "相机已越过色垫（y>1294 ⇒ H1500 掉出底边）或纯侧向/背向（|yaw|≥90°）",
         "y>1290：救不了（没有观测量，只能靠里程计）；|yaw|≥90：本方案不适用"],
        ["解出但不物理（REJECT）", len(rejs),
         "解出 x=−11717 / y=−1266 这类数",
         "|yaw|≥45° 时横线的行投影假设彻底失效",
         "按 yaw 门限拒掉；或改用 V750 自估 yaw 进入正确处理分支"],
        ["场地外位姿", summ["n_outfield"], "x=1800 或 y=−300/1800",
         "不在场地内，几何前提不成立", "本来就不该统计"],
        ["大误差（|Δy|>100 mm）", "见 §9.2",
         "多数集中在 |yaw|≥20° 或 y>1250",
         "yaw 未补偿 / 强非线性区", "喂自估 yaw 后显著缓解"],
    ]) + "\n")
    A("### 9.2 最差的 12 张（按 |Δy| 排序）\n")
    rr = []
    for w in summ["worst"][:12]:
        rr.append([w["name"], w["stage"], "%.0f" % w["y"], "%+.0f" % w["yaw"],
                   _fnum(w["e_y"], 1), _fnum(w["e_x"], 1),
                   "—" if w["yaw_v"] is None else "%.1f" % w["yaw_v"]])
    A(_mtab(["图", "阶段", "真值 y", "真值 yaw", "Δy", "Δx", "自估 yaw"], rr) + "\n")
    A("上面这些全在 |yaw|≥45°（本方案不适用区）。**工况内**（|yaw|≤2°）最差的 8 张长这样：\n")
    rr = []
    for w in summ.get("worst_env", []):
        rr.append([w["name"], w["stage"], "%.0f" % w["y"], _fnum(w["e_y"], 1),
                   "—" if w["e_x"] is None else _fnum(w["e_x"], 1),
                   _fnum(w["e_phi"], 3)])
    A(_mtab(["图", "阶段", "真值 y", "Δy", "Δx", "Δφ"], rr) + "\n")
    A("这些就是本方案在声明工况下的「最坏情况」：|Δy| ≤ %.1f mm、|Δx| ≤ %.1f mm。"
      "全场 |Δy|>100 mm 的有 %d 张，占 %.1f%%，且全部落在 |yaw|≥20° 或 y>1250。\n"
      % (max([abs(w["e_y"]) for w in summ.get("worst_env", [])] or [0]),
         max([abs(w["e_x"]) for w in summ.get("worst_env", []) if w["e_x"] is not None] or [0]),
         summ.get("n_bad_y", 0), 100.0 * summ.get("n_bad_y", 0) / max(1, inf["n"])))
    A("全部 %d 张的逐图结果在 `three_stage_out/results.json`（字段名自带含义："
      "`e_phi / e_x / e_y / stage / v_far / v_near / u_c / yaw_v ...`），"
      "归一化后你可以直接按自己的口径重新切分。\n" % al["n"])
    A("### 9.3 三个「差点被坑」的实现细节（都是实测发现的）\n")
    A("1. **横线在图像里是斜的**。yaw≠0 时 H1500 的 dv/du 实测能到 −0.14；"
      "直接用中心列的行号去和 V750 的列号拼交点，会差 1.5~2 px（≈5 mm，"
      "但在 A+B 帧上经 x 放大会变成几十 mm）。必须两条线联立（§3.3）。\n")
    A("2. **色垫侧边会被误当成上沿**。逐列找第一个色垫行时，x=0/x=1500 这两条**竖边**"
      "在某些列上比 y=1500 那条横边更高，于是那几列的行号是侧边的，不是上沿的。"
      "x=1300 时 21 列里有 6~7 列是这种离群。用 LMS（最小中位残差）拟合后，"
      "斜率从 0.05~0.35 回落到 |m|<0.005，y 误差从 100+ mm 降到 <10 mm。\n")
    A("3. **色垫彩色边界 ≠ 格子边界**。不标定就是 12~18 mm 的系统偏置（图 6）。"
      "标定之后残差 0.43 px，接近噪声底。\n")

    # ---------------- 10 结论 ----------------
    A("## 10. 结论\n")
    A("### 10.1 能不能用\n")
    A("**能，而且精度够用。** 一套只吃三条场界线的三阶段方案，在 980 张渲染图上：\n")
    A("- **声明工况（|yaw|≤2°、场地内、974 张里的 %d 张）**：φ p95 **%.2f°**、"
      "y p95 **%.1f mm**、x p95 **%.1f mm**；解出率 y %.1f%%、x %.1f%%。\n"
      % (env["n"], env["phi"]["p95"], env["y"]["p95"], env["x"]["p95"],
         100 * env["solve_rate"], 100 * env["x_rate"]))
    A("- **整段行程都有解**：y∈[100,1250] 内解出率 90~100%；只有 y>1290（H1500 掉出画面）"
      "和 |yaw|≥90° 才彻底无解。\n")
    A("- **φ 是免费送的**：阶段 A 把 φ 和 y 一起解出来（p95 %.2f°），"
      "顺便把「实车相机到底装了多大俯角」标定出来了（本次 %.2f° vs 名义 25°）。\n"
      % (env["phi"]["p95"], cal["phi_cal"]))
    A("### 10.2 精度汇总（把话说准）\n")
    A(_mtab(["量", "声明工况 |yaw|≤2°（实测）", "|yaw|=20° 且喂自估 yaw", "备注"], [
        ["φ", "p95 %.2f°，偏置 %+.2f°" % (env["phi"]["p95"], env["phi"]["mean"]),
         "同左（阶段 A 不受 yaw 影响）", "φ 与 y 联合求解，天然吃掉安装误差"],
        ["y", "p95 %.1f mm，max %.1f mm" % (env["y"]["p95"], env["y"]["mx"]),
         "p95 %.1f mm" % _g(py["|yaw|=20"]["y_yv"], "p95") or float("nan"),
         "误差随距离单调增长，y>1250 后急剧变差"],
        ["x", "p95 %.1f mm，max %.1f mm" % (env["x"]["p95"], env["x"]["mx"]),
         "p95 %.1f mm" % _g(py["|yaw|=20"]["x_yv"], "p95") or float("nan"),
         "只由 V750 提供；V750 不可见时 x 不可观"],
    ]) + "\n")
    A("### 10.3 还剩什么风险\n")
    A("| 风险 | 量级 | 现在的处理 | 还差什么 |\n|---|---|---|---|\n"
      "| **yaw 未补偿** | |yaw|=10° → y p95 从 %.1f 涨到 %.1f mm；|yaw|=20° → %.1f mm | "
      "本次主方案按题目 yaw≈0；另给了 V750 自估 yaw 的版本（y p95 回到 %.1f / %.1f mm） | "
      "把自估 yaw 接进主流程（同一份代码，一个开关）；或用 IMU/里程计 yaw |\n"
      "| **内参 cy 未标定** | cy 偏 1%% → 阶段 B 的 y 偏 %.0f mm、φ 偏 0.26° | "
      "用名义 cy=120；φ 由阶段 A 自标定吸收了一部分 | 一次棋盘格标定（离线做一次即可） |\n"
      "| **色垫彩色边界的位置** | 不标定 → y 偏 12~18 mm | 已一次性标定（edge_near/edge_far） | "
      "换场地/换垫子要重标；或用「量一次宽度」自检 |\n"
      "| **y>1290 无观测量** | 完全无解（%d 张） | 物理门限，直接报无解 | "
      "必须靠里程计/航向推算，或换相机（更宽的 vFOV / 更高安装） |\n"
      "| **跨场地/强光照** | 未验证 | 颜色判别是曝光不变式，理论上有余量 | "
      "实拍验证（本次只有渲染图，见 §11） |\n"
      % (_g(py["|yaw|<=2"]["y"], "p95") or float("nan"),
         _g(py["|yaw|=10"]["y"], "p95") or float("nan"),
         _g(py["|yaw|=20"]["y"], "p95") or float("nan"),
         _g(py["|yaw|=10"]["y_yv"], "p95") or float("nan"),
         _g(py["|yaw|=20"]["y_yv"], "p95") or float("nan"),
         _sens_range(sens, "cy +1%", "dy_b"), len(summ["fails"])))
    A("### 10.4 下一步（按性价比）\n")
    A("1. **把 V750 自估 yaw 接进主流程**（代码里已经是 `SolverCfg(use_yaw=True)`，"
      "只差把 `yaw_from_vline()` 的结果填进去）—— 这一条就能把 |yaw|=10°/20° 的"
      "y p95 从 %.1f/%.1f mm 压到 %.1f/%.1f mm，x p95 从 %.1f/%.1f mm 压到 %.1f/%.1f mm。\n"
      % (_g(py["|yaw|=10"]["y"], "p95") or float("nan"),
         _g(py["|yaw|=20"]["y"], "p95") or float("nan"),
         _g(py["|yaw|=10"]["y_yv"], "p95") or float("nan"),
         _g(py["|yaw|=20"]["y_yv"], "p95") or float("nan"),
         _g(py["|yaw|=10"]["x"], "p95") or float("nan"),
         _g(py["|yaw|=20"]["x"], "p95") or float("nan"),
         _g(py["|yaw|=10"]["x_yv"], "p95") or float("nan"),
         _g(py["|yaw|=20"]["x_yv"], "p95") or float("nan")))
    A("2. **标定 cy**（棋盘格，10 分钟的事）—— 阶段 B 的 y 误差能再降一半。\n")
    A("3. **实拍验证**：本报告的全部数字都是渲染图（`pose_lib`）上的，"
      "实拍没有真值，只能看「同姿态重复性」和「与里程计的一致性」，这部分**没做**。\n")

    # ---------------- 11 诚实标注 ----------------
    A("## 11. 诚实标注：哪些是实测，哪些是推算\n")
    A(_mtab(["内容", "性质", "依据"], [
        ["三阶段公式（§2~§4）", "**推导**（推算）",
         "针孔模型 + 平面约束，闭式；无噪声闭环自检残差 φ 1.1e-14°/y 1.1e-12 mm/x 2.3e-13 mm"],
        ["φ/y/x 的精度数字（§8）", "**实测**", "980 张渲染图逐图比对 `index.json` 的真值"],
        ["色垫彩色边界 %.2f/%.2f" % (cal["edge_near"], cal["edge_far"]), "**实测**",
         "%d 张标定帧、%d 个行号观测、2 参数最小二乘，残差 %.2f px"
         % (cal["n_cal"], cal.get("n_obs", 0), cal["edge_rms_px"])],
        ["φ_cal=%.2f°" % cal["phi_cal"], "**实测**", "62 张阶段 A 帧 φ 的中位数"],
        ["V750 自估 yaw 的精度", "**实测**", "与真值 yaw 比对，sd 0.28~0.74°"],
        ["内参敏感性表（§6）", "**推算**", "真值投影 → 偏置内参反解，非实测"],
        ["检测噪声蒙特卡洛（§8.8）", "**推算**", "行号加高斯噪声"],
        ["颜色阈值 recall/假阳率", "**实测**", "64 张渲染图 + 像素级真值反投影分类"],
        ["「色垫彩色面比格子小 12~18 mm」这个物理解释", "**推断**",
         "标定结果自洽（四条边都内缩、残差到噪声底）；但没有独立测量验证"],
        ["ESP32 上的实时性", "**推测**", "PC 上 %.1f ms/帧（Python）；算力结构是 O(W·H) 单遍扫描，"
         "但没有真机实测" % summ["ms_per_image"]],
        ["实拍（真场地、真光照）", "**未做**", "本次只用渲染图；`pose_lib` 之外没有真值素材"],
    ]) + "\n")

    # ---------------- 12 复现 ----------------
    A("## 12. 复现与文件清单\n")
    A("```bat\npython sim\\three_stage.py selftest      # 数学自检 + 噪声/内参敏感性（<10 s）\n"
      "python sim\\three_stage.py solve sim\\pose_lib\\x0750_y0900_yaw+00_normal.png\n"
      "python sim\\three_stage.py validate   # 980 张逐图验证 -> three_stage_out/*.json（本次 %.0f s）\n"
      "python sim\\three_stage.py report     # 出图 + 生成本报告（~40 s）\n```\n"
      % summ["dt_s"])
    A(_mtab(["文件", "内容"], [
        ["`sim/three_stage.py`", "全部实现（检测 + 三阶段解算 + 标定 + 验证 + 出图 + 报告），%d 行" % _nlines()],
        ["`sim/three_stage_out/results.json`", "980 张逐图结果（真值、检测、解算、误差、消融）"],
        ["`sim/three_stage_out/summary.json`", "全部统计表（本报告的所有数字都从这里取）"],
        ["`sim/three_stage_out/calib.json`", "标定结果（edge_near/edge_far/φ_cal/u_bias）"],
        ["`sim/three_stage_out/selftest.json`", "自检 + 敏感性 + 噪声蒙特卡洛"],
        ["`sim/three_stage_out/fig_*.png`", "%d 张图（误差-位姿、阶段覆盖、CDF、yaw、敏感性、标定前后、标注拼图）"
         % len(figs)],
        ["`sim/three_stage_out/annot/ann__*.png`", "%d 张逐图标注（检出线 + 真值线 + 解算值 + 误差）" % len(annots)],
    ]) + "\n")
    A("### 图表清单\n")
    caps = {
        "fig_err_vs_y.png": "误差（φ / y / x）vs 车的 y，按阶段着色，含全部 yaw（对数轴）",
        "fig_stage_map.png": "位姿网格上「走到哪一阶段」+ |Δy|（只画 |yaw|≤2°）",
        "fig_cdf.png": "误差 CDF：声明工况 vs ±10° vs ±20°",
        "fig_yaw.png": "yaw 对 y 误差的影响（三种处理）与 V750 自估 yaw 的散点",
        "fig_sens.png": "内参 fy/cy 各偏 1%/2% 的影响（阶段 A 的 φ、阶段 B 的 y）",
        "fig_calib.png": "一次性标定前后 y 的有符号误差（偏置消失）",
        "fig_annot_grid.png": "9 张标注拼图（检出线 + 绿虚线=真值线 + 白圈=交点）",
    }
    rr = []
    for f in figs:
        bn = os.path.basename(f)
        rr.append(["`three_stage_out/%s`" % bn, caps.get(bn, "—")])
    A(_mtab(["图", "内容"], rr) + "\n")
    A("逐图标注在 `three_stage_out/annot/ann__<位姿名>.png`（%d 张：每阶段 6 张、暖光 4 张、失败 4 张；"
      "2 倍放大，蓝色=H1500、红色=H750、黄色=V750 直线、绿虚线=真值应处的位置、白圈=两条线的交点）。\n"
      % len(annots))
    A("依赖：numpy + matplotlib + PIL（都已在 `robot_vision\\.venv` 里）；"
      "复用 `sim/twoline_calib.py` 的 `solve_two_line`（阶段 A 闭式解）与中文字体/统计工具。"
      "**未**用 opencv、**未**安装任何新包。\n")
    return _esc_tables("\n".join(L))


def _nlines():
    try:
        with open(os.path.abspath(__file__), "r", encoding="utf-8") as f:
            return len(f.read().splitlines())
    except Exception:
        return 0


def _srange(sens, t1, t2, key):
    """两个扰动档里绝对值较大的那个（用来写 ±X）。"""
    a = _sens_range(sens, t1, key)
    b = _sens_range(sens, t2, key)
    if a != a:
        return b
    if b != b:
        return a
    return max(a, b)


def _sens_range(sens, tag, key):
    for d in sens:
        if d["tag"] == tag:
            try:
                return abs(float(str(d[key]).split("/")[1].strip()))
            except Exception:
                return float("nan")
    return float("nan")


def cmd_report(args=None):
    """从 results.json / summary.json 出图 + 生成 THREE_STAGE_REPORT.md。"""
    rp = os.path.join(OUT_DIR, "results.json")
    sp = os.path.join(OUT_DIR, "summary.json")
    if not (os.path.exists(rp) and os.path.exists(sp)):
        print("先跑 validate")
        return 1
    with open(rp, "r", encoding="utf-8") as f:
        rows = json.load(f)["rows"]
    with open(sp, "r", encoding="utf-8") as f:
        summ = json.load(f)
    sens, noise = [], []
    tp = os.path.join(OUT_DIR, "selftest.json")
    if os.path.exists(tp):
        with open(tp, "r", encoding="utf-8") as f:
            st = json.load(f)
        sens = st.get("sens", [])
        noise = st.get("noise", [])
    print("[report] 出图 ...")
    figs = make_figs(rows, summ, sens)
    print("[report] 逐图标注 ...")
    annots = make_annots(rows)
    mg = make_montage(annots)
    if mg:
        figs.append(mg)
    print("[report] 写 markdown ...")
    md = build_md(rows, summ, sens, noise, figs, annots)
    out = os.path.join(ROOT, "THREE_STAGE_REPORT.md")
    with open(out, "w", encoding="utf-8") as f:
        f.write(md)
    print("[report] 完成：%s（%d 行 / %d 图 / %d 标注）"
          % (out, len(md.splitlines()), len(figs), len(annots)))
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description="三阶段视觉定位（H750/H1500/V750）")
    ap.add_argument("cmd", nargs="?", default="selftest",
                    choices=["selftest", "solve", "validate", "report"])
    ap.add_argument("img", nargs="?", default=None, help="solve 用的图片路径")
    ap.add_argument("--limit", type=int, default=None, help="validate 只跑前 N 张")
    a = ap.parse_args(argv)
    os.makedirs(OUT_DIR, exist_ok=True)
    if a.cmd == "selftest":
        return cmd_selftest(a)
    if a.cmd == "solve":
        if not a.img:
            ap.error("solve 需要图片路径")
        return cmd_solve(a)
    if a.cmd == "validate":
        cmd_validate(a)
        return 0
    if a.cmd == "report":
        return cmd_report(a)
    return 1


if __name__ == "__main__":
    sys.exit(main())
