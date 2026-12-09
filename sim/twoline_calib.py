# -*- coding: utf-8 -*-
"""两横线自标定（俯角 pitch + 车位置 car_y）—— 完整可落地实现 + CLI

世界模型（与 sim/geometry.py 完全一致，只读不修改）
--------------------------------------------------
* 场地 1500 x 1500 mm，x 向右，y 向车头前方，z 向上。
* 色垫（红区 / 蓝区）恰好铺满 y ∈ [750, 1500]：
    RED_RECT  = (0,   750, 750,  1500)
    BLUE_RECT = (750, 750, 1500, 1500)
* 因此有两条"世界已知的横线"：
    L1: y = 750   —— 近线，下方是白色入口区（亮、无彩），上方是色垫（有彩）
    L2: y = 1500  —— 远线，下方是色垫（有彩），上方是场外地砖（暗、无彩）
* 相机：车头最前缘、离地 h=250mm、俯角 pitch（>0 向下）、水平 FOV 65°。

两条线在图像里的两条行号 v1（对应 y=750）与 v2（对应 y=1500），代入闭环
的二次方程即可反解 tan(pitch) 与 car_y —— 见 solve_two_line()。

检测思路（320x240 上不要用完整 Hough）
--------------------------------------
主通道（band/chroma）：
    灰度 + 饱和度（max(R,G,B)-min(R,G,B)）的行投影，先在中央列窗口里找
    "有彩色的一条带" = 色垫带；带的下沿 = y=750 线，带的上沿 = y=1500 线。
    半高交叉线性插值做到亚像素；分竖条拟合 v=a+b*u 得到倾斜、取 u=W/2 处的行。
辅通道（dark/tape）：
    行投影的"暗度"（255-gray）上的局部极小 = 深色胶带线；用来校验/兜底。
判别（两条线长得一样，靠两侧颜色统计区分）：
    L1 线下方 = 白色入口区  -> 亮度高、饱和度低
    L2 线上方 = 场外地砖    -> 亮度低、饱和度低
    判据见 classify_sides()。

命令行
------
    python twoline_calib.py selftest           # 无损/噪声自检（复现已验证数学）
    python twoline_calib.py props              # 前向投影 / 可视窗口
    python twoline_calib.py sensitivity        # 内参误差影响表
    python twoline_calib.py renders            # B：渲染图集验证
    python twoline_calib.py photos             # C：真实照片验证
    python twoline_calib.py all                # 以上全部（不含 all 自身）

纯离线模块：不碰串口/固件；只用 numpy + opencv-python + PIL。
"""

from __future__ import annotations

import argparse
import glob
import json
import math
import os
import sys
import time
from dataclasses import dataclass, field, asdict

import numpy as np

# ---------------------------------------------------------------------------
# 0. 常数 / 路径
# ---------------------------------------------------------------------------
ROOT = os.path.dirname(os.path.abspath(__file__))          # ...\sim
RV_ROOT = os.path.dirname(ROOT)                             # ...\robot_vision

POSE_LIB = os.path.join(ROOT, "pose_lib")
POSE_INDEX = os.path.join(POSE_LIB, "index.json")
OUT_DIR = os.path.join(ROOT, "twoline_check")
CACHE_DIR = os.path.join(ROOT, "_twoline_out")

PHOTO_DIRS = [
    os.path.join(RV_ROOT, "runs", "shots", "决策训练素材"),
    os.path.join(RV_ROOT, "runs", "shots"),
    os.path.join(RV_ROOT, "runs", "ref"),
]

# 世界几何
Y_LINE_NEAR = 750.0        # L1
Y_LINE_FAR = 1500.0        # L2
D_LINES = Y_LINE_FAR - Y_LINE_NEAR      # 750 mm
H_CAM = 250.0              # mm

# 内参名义值（从未标定过 —— 本方案的已知风险，见 sensitivity）
IMG_W, IMG_H = 320, 240
FOV_H_DEG = 65.0
FY_NOM = (IMG_W / 2.0) / math.tan(math.radians(FOV_H_DEG / 2.0))   # 251.15
CY_NOM = IMG_H / 2.0                                               # 120.0
CX_NOM = IMG_W / 2.0

# 检测器默认参数
COL_LO, COL_HI = 0.22, 0.78        # 中央列窗口（避开左右杂物 / 让线近似水平）
ROI_TOP_FRAC = 0.04                # 不做检测的顶部行比例
SAT_FLOOR = 12.0                   # 饱和度带阈值下限（0..255）
BAND_REL = 0.34                    # 相对峰值阈值
MIN_BAND_ROWS = 6                  # 色垫带最少行数
MIN_SEP, MAX_SEP = 18, 150         # 两线行距合理范围（px, 240 行基准）


# ---------------------------------------------------------------------------
# 1. 数学核心：前向投影 + 两线反解
# ---------------------------------------------------------------------------
def project_row(dy_mm: float, pitch_deg: float, fy: float = FY_NOM,
                cy: float = CY_NOM, h: float = H_CAM) -> float | None:
    """世界点到相机水平前向距离 dy(mm) -> 图像行号 v（像素, 0=上边）。

    推导：地面点 (dy, 0) 在相机系下
        Zc = dy*cos(p) + h*sin(p)
        Yc = -dy*sin(p) + h*cos(p)
    归一化 v = cy + fy*Yc/Zc = cy + fy*(h - dy*tan p)/(dy + h*tan p)
    """
    t = math.tan(math.radians(pitch_deg))
    z = dy_mm + h * t
    if abs(z) < 1e-9:
        return None
    return fy * (h - dy_mm * t) / z + cy


def solve_two_line(v1: float, v2: float, fy: float = FY_NOM, cy: float = CY_NOM,
                   h: float = H_CAM, d_lines: float = D_LINES,
                   y_line_near: float = Y_LINE_NEAR,
                   yaw_deg: float = 0.0) -> tuple[float | None, float | None, str]:
    """由两条已知横线的行号 v1(y=750, 大行号) 与 v2(y=1500, 小行号) 反解。

        a1 = (v1-cy)/fy ;  a2 = (v2-cy)/fy
        A = D - h(a1-a2)
        B = D(a1+a2)
        C = D*a1*a2 - h(a1-a2)
        A t^2 + B t + C = 0  -> t = tan(phi)（取正根）
        car_y = 750 - h(1 - a1 t)/(a1 + t)

    返回 (pitch_deg, car_y_mm, status)。status ∈ {'ok','degenerate','noroot','out_of_range'}
    """
    if v1 is None or v2 is None:
        return None, None, "missing"
    if v1 <= v2:                        # 行号必须"近线在下"
        return None, None, "order"
    # yaw 耦合：相机偏航 psi 时，图像中心列对应的地面"前向距离"是 dy/cos(psi)，
    # 于是两条线的世界间距在"前向距离"尺度上变成 D/cos(psi)。
    if abs(yaw_deg) > 1e-9:
        d_lines = d_lines / math.cos(math.radians(yaw_deg))
    a1 = (v1 - cy) / fy
    a2 = (v2 - cy) / fy
    A = d_lines - h * (a1 - a2)
    B = d_lines * (a1 + a2)
    C = d_lines * a1 * a2 - h * (a1 - a2)
    if abs(A) < 1e-12:
        return None, None, "degenerate"
    disc = B * B - 4.0 * A * C
    if disc < 0:
        return None, None, "noroot"
    sq = math.sqrt(disc)
    roots = [(-B + sq) / (2 * A), (-B - sq) / (2 * A)]
    pos = [t for t in roots if t > 1.0e-4]
    if not pos:
        return None, None, "noroot"
    # 根的物理筛选：近线必须在相机前方（dy1>0）、车必须在场地附近（car_y 合理）。
    # 远线贴近地平线时会冒出第二个伪根（解出 dy1<0 / car_y 上千 mm），必须剔掉。
    cands = []
    for cand in pos:
        phi = math.degrees(math.atan(cand))
        if not (2.0 <= phi <= 60.0):
            continue
        den = a1 + cand
        if abs(den) < 1e-9:
            continue
        dy1 = h * (1.0 - a1 * cand) / den
        cyv = y_line_near - dy1
        if dy1 <= 0.0:                      # 近线跑到相机后面 -> 非物理
            continue
        if not (-600.0 <= cyv <= 1700.0):   # 场地 0..1500，留点余量
            continue
        cands.append((cand, phi, cyv))
    if not cands:
        return None, None, "noroot_physical"
    # 若仍有两个物理根（理论上只在极退化时），取更陡的那个（真实俯角 > 伪根）。
    cands.sort(key=lambda x: -x[0])
    t, phi, car_y = cands[0]
    st = "ok" if len(cands) == 1 else "ambiguous"
    return phi, car_y, st


def solve_single_line(v: float, which: str, pitch_deg: float,
                      fy: float = FY_NOM, cy: float = CY_NOM,
                      h: float = H_CAM) -> float:
    """降级：只看到一条线 + 已知/沿用上一帧的 pitch，反推 car_y。

    which='near'(y=750) : car_y = 750  - h(1-a t)/(a+t)
    which='far' (y=1500): car_y = 1500 - h(1-a t)/(a+t)
    """
    a = (v - cy) / fy
    t = math.tan(math.radians(pitch_deg))
    return (Y_LINE_NEAR if which == "near" else Y_LINE_FAR) - h * (1.0 - a * t) / (a + t)


def row_of_pitch_distance(pitch_deg: float, car_y: float,
                          fy: float = FY_NOM, cy: float = CY_NOM, h: float = H_CAM):
    """给定真值 (pitch, car_y)，返回两条线的理论行号 (v1, v2) —— 用于真值对照。"""
    v1 = project_row(Y_LINE_NEAR - car_y, pitch_deg, fy, cy, h)
    v2 = project_row(Y_LINE_FAR - car_y, pitch_deg, fy, cy, h)
    return v1, v2


# ---------------------------------------------------------------------------
# 2. 检测器
# ---------------------------------------------------------------------------
@dataclass
class Detection:
    ok: bool = False
    mode: str = "none"            # 'two' | 'one' | 'none'
    v1: float | None = None       # y=750 行号（亚像素）
    v2: float | None = None       # y=1500 行号（亚像素）
    v1_frac: float | None = None  # 归一化 0..1（H=240 基准）
    v2_frac: float | None = None
    band_top: float | None = None
    band_bot: float | None = None
    sat_in: float = 0.0
    sat_abv: float = 0.0
    sat_bel: float = 0.0
    gray_in: float = 0.0
    gray_abv: float = 0.0
    gray_bel: float = 0.0
    orient_ok: bool = True
    tilt_deg: float = 0.0          # 两线的图像倾斜（roll 迹象）
    conf: float = 0.0
    tape1: float | None = None     # 暗带通道在 v1 附近的响应
    tape2: float | None = None
    tape_run1: float = 0.0         # 近线胶带可见宽度（px，用于诊断/修正）
    tape_run2: float = 0.0
    n_strips: int = 0
    strip_rows: list = field(default_factory=list)   # [(u, v1, v2)]
    note: str = ""

    def as_dict(self):
        d = asdict(self)
        return d


def imread_u(path: str, flags=None):
    """cv2.imread 不支持非 ASCII 路径 -> 手工 imdecode。"""
    import cv2
    if flags is None:
        flags = cv2.IMREAD_COLOR
    a = np.fromfile(path, dtype=np.uint8)
    if a.size == 0:
        return None
    return cv2.imdecode(a, flags)


def imwrite_u(path: str, img) -> bool:
    import cv2
    ok, buf = cv2.imencode(os.path.splitext(path)[1], img)
    if not ok:
        return False
    buf.tofile(path)
    return True


def _tape_run(dark_prof: np.ndarray, v_edge: float, direction: int, max_run: int = 18) -> float:
    """从色垫彩色边界向外量"深色胶带"连续段的长度（px）。

    色垫的彩色只到胶带内沿，胶带中心才是世界线 -> 需要补 half_run。
    direction=+1: 向下（近线 y=750）; -1: 向上（远线 y=1500）。
    """
    H = dark_prof.shape[0]
    c = int(round(v_edge))
    step = direction
    # 参考：胶带外侧再远处的暗度（背景）
    far = []
    for k in range(4, 10):
        p = c + step * (k + max_run // 2)
        if 0 <= p < H:
            far.append(dark_prof[p])
    if not far:
        return 0.0
    bg = float(np.median(far))
    # 胶带峰值
    seg = []
    for k in range(1, max_run + 1):
        p = c + step * k
        if not (0 <= p < H):
            break
        seg.append(dark_prof[p])
    if not seg:
        return 0.0
    peak = float(np.max(seg))
    if peak - bg < 3.0:              # 没有可见胶带（真实照片常见）
        return 0.0
    thr = bg + 0.5 * (peak - bg)
    n = 0
    for k in range(1, max_run + 1):
        p = c + step * k
        if not (0 <= p < H) or dark_prof[p] < thr:
            break
        n += 1
    return float(n)


def _profiles(img_bgr, x0, x1):
    """灰度 / 饱和度（max-min）/ 暗度的行投影，返回 (gray, sat, dark) float32 (H,)。"""
    sub = img_bgr[:, x0:x1].astype(np.int16)
    b, g, r = sub[:, :, 0], sub[:, :, 1], sub[:, :, 2]
    mx = np.maximum(np.maximum(b, g), r)
    mn = np.minimum(np.minimum(b, g), r)
    sat = (mx - mn).astype(np.float32).mean(axis=1)
    gray = (0.114 * b + 0.587 * g + 0.299 * r).astype(np.float32).mean(axis=1)
    dark = 255.0 - gray
    return gray, sat, dark


def _smooth(a: np.ndarray, k=3) -> np.ndarray:
    if k <= 1:
        return a
    ker = np.ones(k, dtype=np.float32) / k
    return np.convolve(a, ker, mode="same")


def _find_band(sat: np.ndarray, roi_top: int):
    """在饱和度行投影上找"色垫带" = 最长的连续高饱和段。返回 (top, bot) 行号。"""
    H = sat.shape[0]
    smax = float(np.percentile(sat[roi_top:], 97)) if H > roi_top else float(sat.max())
    if smax < SAT_FLOOR:
        return None, smax
    thr = max(SAT_FLOOR, BAND_REL * smax)
    mask = sat >= thr
    mask[:roi_top] = False
    # 最长连续段（允许 1 行空洞）
    best = (0, -1, 0)
    i = 0
    while i < H:
        if mask[i]:
            j = i
            gap = 0
            k = i
            while k < H:
                if mask[k]:
                    j = k
                    gap = 0
                else:
                    gap += 1
                    if gap > 1:
                        break
                k += 1
            if (j - i + 1) > (best[1] - best[0] + 1):
                best = (i, j, j - i + 1)
            i = k + 1
        else:
            i += 1
    a, b = best[0], best[1]
    if b - a + 1 < MIN_BAND_ROWS:
        return None, smax
    # 略微收缩 1 行避免半透明过渡行污染平台值
    a2, b2 = a, b
    return (a2, b2), smax


def _half_cross(prof: np.ndarray, inside_from: int, outside_from: int,
                direction: int) -> float | None:
    """半高交叉亚像素边界。

    prof           : 一维剖面
    inside_from    : 平台内侧起始行（带内）
    outside_from   : 平台外侧起始行（带外）
    direction      : -1 = 向上找边界（带的上沿）; +1 = 向下找（带的下沿）
    """
    H = prof.shape[0]
    vi = np.clip(inside_from + direction * np.arange(1, 4), 0, H - 1)
    vo = np.clip(outside_from + (-direction) * np.arange(0, 4), 0, H - 1)
    vin = float(np.median(prof[vi]))
    vout = float(np.median(prof[vo]))
    if abs(vin - vout) < 1e-6:
        return None
    half = 0.5 * (vin + vout)
    hi_is_big = vin > vout
    # 从 inside 往 outside 逐行扫，找跨过 half 的位置
    p_prev = inside_from
    for step in range(1, 14):
        p = inside_from + direction * step
        if p < 0 or p >= H:
            return None
        a, b = prof[p_prev], prof[p]
        crossed = (a >= half > b) if hi_is_big else (a <= half < b)
        if crossed and abs(b - a) > 1e-6:
            frac = (half - a) / (b - a)
            return p_prev + direction * frac
        p_prev = p
    return None


def _tape_response(dark_prof: np.ndarray, v: float, win: int = 5) -> float:
    """暗带通道在 v 附近的支持度：邻域内 (局部暗度 - 两侧暗度) 的最大正值。"""
    H = dark_prof.shape[0]
    c = int(round(v))
    lo, hi = max(1, c - win), min(H - 2, c + win)
    if hi <= lo:
        return 0.0
    best = 0.0
    for k in range(lo, hi + 1):
        side = 0.5 * (dark_prof[k - 1] + dark_prof[k + 1]) if True else 0.0
        d = dark_prof[k] - 0.5 * (dark_prof[max(0, k - 4)] + dark_prof[min(H - 1, k + 4)])
        best = max(best, d)
    return float(best)


def classify_sides(gray_abv, gray_bel, sat_abv, sat_bel, sat_in,
                   min_gray_margin=6.0, min_sat_margin=6.0,
                   room_abv=99, room_bel=99):
    """两侧颜色统计判据 —— 决定哪条边是 y=750、哪条是 y=1500。

    世界事实：
      L1(y=750) 下方 = 白色入口区：亮度高（比场外地砖亮）、无彩
      L2(y=1500) 上方 = 场外地砖：亮度低、无彩
    判据（可解释、可打印）：
      S1: gray_bel > gray_abv + 6      -> 下方更亮 => 下沿=L1（正立）
      S2: sat_in  > sat_bel + 6 且 sat_in > sat_abv + 6 -> 带内有彩（色垫带成立）
    room_* : 该侧可用行数；太窄（<6 行）时该条判据不可验证，不算失败。
    返回 (orient_ok, score, flags)
    """
    flags = []
    ok = True
    if room_bel >= 6:
        if not (gray_bel > gray_abv + min_gray_margin):
            ok = False
            flags.append("bright_inverted")
    else:
        flags.append("bel_unverifiable")
    if room_abv < 6:
        flags.append("abv_unverifiable")
    if room_bel >= 6 and not (sat_in > sat_bel + min_sat_margin):
        ok = False
        flags.append("sat_below_not_low")
    if room_abv >= 6 and not (sat_in > sat_abv + min_sat_margin):
        ok = False
        flags.append("sat_above_not_low")
    score = (gray_bel - gray_abv) + (sat_in - sat_bel) + (sat_in - sat_abv)
    return ok, score, flags


def detect_lines(img_bgr, fy=FY_NOM, cy=CY_NOM, n_strips=5, verbose=False,
                 tape_fix=False):
    """检测两条横线。输入 BGR 任意分辨率，内部按 240 行归一化。

    返回 Detection。行号统一返回**原始分辨率**的行号，同时给归一化行号。
    """
    import cv2
    H, W = img_bgr.shape[:2]
    if (W, H) != (IMG_W, IMG_H):
        img_bgr = cv2.resize(img_bgr, (IMG_W, IMG_H), interpolation=cv2.INTER_AREA)
    H, W = img_bgr.shape[:2]
    det = Detection()

    x0, x1 = int(W * COL_LO), int(W * COL_HI)
    gray, sat, dark = _profiles(img_bgr, x0, x1)
    roi_top = int(H * ROI_TOP_FRAC)
    sat_s = _smooth(sat, 3)
    gray_s = _smooth(gray, 3)

    band, smax = _find_band(sat_s, roi_top)
    if band is None:
        det.mode = "none"
        det.note = "no_chroma_band(smax=%.1f)" % smax
        det.conf = 0.0
        # 仍尝试纯暗带通道的单线结论
        return _detect_tape_only(img_bgr, det, dark, gray_s, fy, cy)

    rt, rb = band

    # ---- 边界情形：色垫带贴到画幅边缘 => 那条线不在画面里（无法验证是"线"还是画框）----
    margin = max(10, int(round(0.045 * H)))
    touch_top = rt <= margin
    touch_bot = rb >= H - 1 - margin

    # ---- 亚像素边界（饱和度半高交叉）----
    v2 = None if touch_top else _half_cross(sat_s, rt + 2, max(0, rt - 3), -1)
    v1 = None if touch_bot else _half_cross(sat_s, rb - 2, min(H - 1, rb + 3), +1)
    if v2 is None and not touch_top:
        v2 = float(rt) - 0.5
    if v1 is None and not touch_bot:
        v1 = float(rb) + 0.5

    # ---- 分竖条：拟合倾斜并取图像中心列处的行号（yaw 引起的斜线）----
    strip_rows = []
    if n_strips >= 3 and not (touch_top or touch_bot):
        edges = np.linspace(int(W * COL_LO), int(W * COL_HI), n_strips + 1).astype(int)
        for i in range(n_strips):
            a, b = edges[i], edges[i + 1]
            if b - a < 8:
                continue
            s2 = _smooth(_profiles(img_bgr, a, b)[1], 3)
            r = int(round((a + b) * 0.5))
            t2 = _half_cross(s2, rt + 2, max(0, rt - 3), -1)
            b2 = _half_cross(s2, rb - 2, min(H - 1, rb + 3), +1)
            if t2 is not None and b2 is not None:
                strip_rows.append(((a + b) * 0.5, t2, b2))
    if len(strip_rows) >= 3:
        us = np.array([p[0] for p in strip_rows], float)
        t2 = np.array([p[1] for p in strip_rows], float)
        b2 = np.array([p[2] for p in strip_rows], float)
        # 鲁棒：先最小二乘，去掉 >2px 残差再拟一次
        for arr, name in ((t2, "v2"), (b2, "v1")):
            pass
        def _robust_fit(us, vs):
            A = np.stack([np.ones_like(us), us], axis=1)
            w = np.ones_like(us)
            for _ in range(3):
                Aw = A * w[:, None]
                coef, *_ = np.linalg.lstsq(Aw, vs * w, rcond=None)
                res = vs - A @ coef
                s = np.median(np.abs(res)) + 1e-6
                w = 1.0 / (1.0 + (res / (3.0 * s)) ** 2)
            return coef, res
        c2, r2 = _robust_fit(us, t2)
        c1, r1 = _robust_fit(us, b2)
        uc = W / 2.0
        v2_fit = c2[0] + c2[1] * uc
        v1_fit = c1[0] + c1[1] * uc
        # 只在竖条确实一致时才采用（残差 MAD < 1.5px）
        if np.median(np.abs(r2)) < 1.5 and np.median(np.abs(r1)) < 1.5:
            v2, v1 = v2_fit, v1_fit
            det.strip_rows = [(float(u), float(a), float(b)) for u, a, b in strip_rows]
            det.n_strips = len(strip_rows)
            det.tilt_deg = math.degrees(math.atan(0.5 * (c1[1] + c2[1])))
    if not det.strip_rows:
        det.strip_rows = [(float(W / 2),
                           None if v2 is None else float(v2),
                           None if v1 is None else float(v1))]

    # ---- 胶带可见宽度：先量出来，用于（a）把两侧取样推到胶带之外（b）可选的中心修正 ----
    run1 = _tape_run(dark, v1, +1) if v1 is not None else 0.0
    run2 = _tape_run(dark, v2, -1) if v2 is not None else 0.0

    # ---- 两侧颜色统计（中位数，且从胶带外侧开始，避开胶带本身）----
    def _side(v, direction, skip, n=6, m=8):
        rows = np.clip(v + direction * (skip + np.arange(n, n + m)), 0, H - 1).astype(int)
        return float(np.median(gray_s[rows])), float(np.median(sat_s[rows]))

    rows_in = np.clip(np.arange(int(rt) + 3, int(rb) - 2), 0, H - 1).astype(int)
    sat_in = float(sat_s[rows_in].mean()) if rows_in.size else 0.0
    gray_in = float(gray_s[rows_in].mean()) if rows_in.size else 0.0

    if v1 is not None and v2 is not None:
        room_bel = H - 1 - v1
        room_abv = v2
        gray_bel, sat_bel = _side(v1, +1, int(max(3, run1 + 1)))
        gray_abv, sat_abv = _side(v2, -1, int(max(3, run2 + 1)))
        orient_ok, score, flags = classify_sides(gray_abv, gray_bel, sat_abv, sat_bel, sat_in,
                                                 room_abv=room_abv, room_bel=room_bel)
    else:
        # 单线：只能验证有彩/无彩，定向不可验
        orient_ok = False
        flags = ["single_line"]
        ref_v = None
        if v1 is not None:
            flags.append("far_line_out_of_frame")
            ref_v = v1
        elif v2 is not None:
            flags.append("near_line_out_of_frame")
            ref_v = v2
        else:
            flags.append("no_line")
        if ref_v is None:
            gray_bel = sat_bel = gray_abv = sat_abv = 0.0
        else:
            gray_bel, sat_bel = _side(ref_v, +1, 3)
            gray_abv, sat_abv = _side(ref_v, -1, 3)

    # ---- 可选：胶带中心修正（色垫彩色止于胶带内缘，世界线在胶带中心）----
    if tape_fix:
        if v1 is not None:
            v1 = v1 + 0.5 * run1
        if v2 is not None:
            v2 = v2 - 0.5 * run2

    det.v1 = v1
    det.v2 = v2
    det.v1_frac = None if v1 is None else v1 / H
    det.v2_frac = None if v2 is None else v2 / H
    det.band_top = float(rt)
    det.band_bot = float(rb)
    det.sat_in, det.sat_abv, det.sat_bel = sat_in, sat_abv, sat_bel
    det.gray_in, det.gray_abv, det.gray_bel = gray_in, gray_abv, gray_bel
    det.orient_ok = orient_ok
    det.tape1 = None if v1 is None else _tape_response(dark, v1)
    det.tape2 = None if v2 is None else _tape_response(dark, v2)
    det.tape_run1, det.tape_run2 = run1, run2
    det.note = ";".join(flags)
    if touch_top and touch_bot:
        det.mode = "none"
        det.conf = 0.0
        det.note = (det.note + ";band_fills_frame").strip(";")
        det.ok = False
        det.raw_scale = H / float(IMG_H)
        return det
    if touch_top or touch_bot:
        det.mode = "one"
        det.conf = 0.45
        det.ok = False
        det.raw_scale = H / float(IMG_H)
        return det

    det.mode = "two"
    # 置信度：带对比 + 两侧判据 + 竖条一致 + 行距合理
    sep = v1 - v2
    c_band = min(1.0, (sat_in - max(sat_abv, sat_bel)) / 40.0)
    c_side = min(1.0, max(0.0, (gray_bel - gray_abv) / 40.0))
    c_geo = 1.0 if MIN_SEP <= sep <= MAX_SEP else 0.35
    c_strip = 1.0 if det.n_strips >= 3 else 0.6
    det.conf = float(max(0.0, min(1.0, 0.45 * c_band + 0.2 * c_side + 0.2 * c_geo + 0.15 * c_strip)))
    det.ok = bool(orient_ok and sep >= MIN_SEP - 6 and sat_in > max(sat_abv, sat_bel) + 4)
    if not orient_ok:
        det.note = det.note or "orient"
    # 原始分辨率行号
    det.raw_scale = H / float(IMG_H)
    if verbose:
        print("[detect] band=[%d,%d] v1=%.2f v2=%.2f sep=%.1f conf=%.2f %s"
              % (rt, rb, v1, v2, sep, det.conf, det.note))
    return det


def _detect_tape_only(img_bgr, det, dark, gray_s, fy, cy):
    """没有彩色带时的兜底：只用暗带通道找 2 条线，再用两侧亮度判据定向。"""
    import cv2
    H, W = img_bgr.shape[:2]
    d = _smooth(dark, 3)
    roi_top = int(H * ROI_TOP_FRAC)
    # 局部极大暗度
    cands = []
    for v in range(roi_top + 2, H - 2):
        if d[v] >= d[v - 2] and d[v] >= d[v + 2] and d[v] > d[max(0, v - 8)] + 3.0:
            cands.append((float(d[v]), v))
    cands.sort(reverse=True)
    cands = cands[:8]
    if len(cands) < 2:
        det.note = (det.note + ";tape<2").strip(";")
        return det
    best = None
    for i in range(len(cands)):
        for j in range(len(cands)):
            v2, v1 = cands[i][1], cands[j][1]
            sep = v1 - v2
            if not (MIN_SEP <= sep <= MAX_SEP):
                continue
            sc = cands[i][0] + cands[j][0] + 0.3 * ((-abs(sep - 70)) + 70) / 10.0
            if best is None or sc > best[0]:
                best = (sc, v1, v2)
    if best is None:
        det.note = (det.note + ";tape_no_pair").strip(";")
        return det
    _, v1, v2 = best
    sub = img_bgr[roi_top:]
    det.mode = "one"
    det.v1, det.v2 = float(v1), float(v2)
    det.v1_frac, det.v2_frac = v1 / H, v2 / H
    det.conf = 0.25
    det.orient_ok = False
    det.note = (det.note + ";tape_only").strip(";")
    det.n_strips = 0
    det.strip_rows = [(W / 2.0, det.v2, det.v1)]
    return det


# ---------------------------------------------------------------------------
# 3. 可视化（PIL 写中文）
# ---------------------------------------------------------------------------
_FONT_CACHE = {}


def _font(size=13):
    from PIL import ImageFont
    if size in _FONT_CACHE:
        return _FONT_CACHE[size]
    fp = r"C:\Windows\Fonts\msyh.ttc"
    try:
        f = ImageFont.truetype(fp, size)
    except Exception:
        f = ImageFont.load_default()
    _FONT_CACHE[size] = f
    return f


def annotate(img_bgr, det: Detection, truth=None, solved=None, title=""):
    """把检测结果画到图上。truth=(pitch,car_y) 为真值（仅渲染图有）。

    返回 PIL.Image（RGB）。
    """
    from PIL import Image, ImageDraw
    H, W = img_bgr.shape[:2]
    scale = 2 if W <= 400 else 1
    out = Image.fromarray(img_bgr[:, :, ::-1]).resize((W * scale, H * scale), Image.LANCZOS)
    dr = ImageDraw.Draw(out)
    f12, f14 = _font(12 * scale), _font(14 * scale)
    Hc = H * scale

    def yy(v):
        return int(round(v * scale))

    if det.mode in ("two", "one") and det.v1 is not None:
        if det.v2 is not None:
            # 色垫带填充
            dr.rectangle([0, yy(det.v2), W * scale - 1, yy(det.v1)], outline=(255, 200, 0),
                         width=1)
        col1 = (255, 60, 60) if det.v1 is not None else (150, 150, 150)
        if truth is not None:
            tv1, tv2 = row_of_pitch_distance(truth[0], truth[1])
            if tv1 is not None and 0 <= tv1 < H:
                dr.line([(0, yy(tv1)), (W * scale - 1, yy(tv1))], fill=(0, 255, 0), width=1)
            if tv2 is not None and 0 <= tv2 < H:
                dr.line([(0, yy(tv2)), (W * scale - 1, yy(tv2))], fill=(0, 255, 0), width=1)
        if det.v1 is not None:
            dr.line([(0, yy(det.v1)), (W * scale - 1, yy(det.v1))], fill=(255, 40, 40), width=2)
            dr.text((3 * scale, yy(det.v1) + 1), "v1=%.2f  y=750" % det.v1, font=f12,
                    fill=(255, 40, 40))
        if det.v2 is not None:
            dr.line([(0, yy(det.v2)), (W * scale - 1, yy(det.v2))], fill=(60, 160, 255), width=2)
            dr.text((3 * scale, max(0, yy(det.v2) - 15 * scale)),
                    "v2=%.2f  y=1500" % det.v2, font=f12, fill=(60, 160, 255))

    lines = []
    if title:
        lines.append(title)
    if solved is not None:
        phi, cyv, st = solved
        if phi is None:
            lines.append("解算: 失败(%s)" % st)
        else:
            lines.append("解算 phi=%.2f deg  car_y=%.0f mm" % (phi, cyv))
    if truth is not None:
        lines.append("真值 phi=%.1f deg  car_y=%.0f mm" % truth)
    if det.v1 is not None and det.v2 is not None:
        lines.append("行距 %.1f px  倾角 %.2f deg  置信 %.2f" % (det.v1 - det.v2, det.tilt_deg, det.conf))
    lines.append("sat: in %.0f / abv %.0f / bel %.0f" % (det.sat_in, det.sat_abv, det.sat_bel))
    lines.append("gray: in %.0f / abv %.0f / bel %.0f" % (det.gray_in, det.gray_abv, det.gray_bel))
    if det.note:
        lines.append("note: " + det.note)
    y = 2
    for i, t in enumerate(lines):
        col = (255, 255, 0) if i else (255, 255, 255)
        dr.text((3 * scale, y), t, font=f12, fill=(0, 0, 0))
        dr.text((2 * scale, y - 1), t, font=f12, fill=col)
        y += 14 * scale
    return out


# ---------------------------------------------------------------------------
# 4. 内参误差影响（表）
# ---------------------------------------------------------------------------
def sensitivity_table(pitch_true=25.0, car_y_true=300.0):
    """内参偏 1%/2%/FOV=60/70 时解出的 phi / car_y 偏多少。

    真值行号由真内参投影得到（fy0=251.15, cy0=120），再用错误内参去解。
    """
    v1, v2 = row_of_pitch_distance(pitch_true, car_y_true)
    rows = []

    def run(tag, fy, cy):
        phi, cyv, st = solve_two_line(v1, v2, fy=fy, cy=cy)
        if phi is None:
            rows.append((tag, fy, cy, None, None, st))
        else:
            rows.append((tag, fy, cy, phi - pitch_true, cyv - car_y_true, st))

    run("名义 65° (基准)", FY_NOM, CY_NOM)
    for pct in (1.0, 2.0, 5.0, -1.0, -2.0, -5.0):
        run("fy %+d%%" % pct, FY_NOM * (1 + pct / 100.0), CY_NOM)
    for pct in (1.0, 2.0, 5.0, -1.0, -2.0, -5.0):
        run("cy %+d%%" % pct, FY_NOM, CY_NOM * (1 + pct / 100.0))
    for fov in (60.0, 70.0, 55.0, 75.0):
        fy = (IMG_W / 2.0) / math.tan(math.radians(fov / 2.0))
        run("FOV=%.0f° (fy=%.1f)" % (fov, fy), fy, CY_NOM)
    # 组合最坏
    for pct in (2.0, -2.0):
        run("fy%+d%% & cy%+d%%" % (pct, pct), FY_NOM * (1 + pct / 100.0), CY_NOM * (1 + pct / 100.0))
    return rows, (v1, v2)


def pitch_sweep_table():
    """不同真实 pitch / car_y 下两条线的行号、行距、是否都在画面内。"""
    rows = []
    for pitch in (15.0, 20.0, 25.0, 30.0, 35.0, 40.0):
        for car_y in (100.0, 150.0, 200.0, 300.0, 400.0, 500.0, 600.0, 800.0):
            v1, v2 = row_of_pitch_distance(pitch, car_y)
            ok1 = v1 is not None and 0 <= v1 < IMG_H
            ok2 = v2 is not None and 0 <= v2 < IMG_H
            rows.append((pitch, car_y, v1, v2, (v1 - v2) if (ok1 and ok2) else None,
                         ok1, ok2))
    return rows


def noise_mc(pitch=25.0, car_y=300.0, sigmas=(0.5, 1.0, 2.0), trials=4000, seed=7):
    """蒙特卡洛：行号加高斯噪声后的 pitch / car_y 误差（复现已验证结论）。"""
    rng = np.random.default_rng(seed)
    v1, v2 = row_of_pitch_distance(pitch, car_y)
    out = []
    for sig in sigmas:
        ep, ey = [], []
        for _ in range(trials):
            phi, cyv, st = solve_two_line(v1 + rng.normal(0, sig), v2 + rng.normal(0, sig))
            if phi is not None:
                ep.append(abs(phi - pitch))
                ey.append(abs(cyv - car_y))
        ep.sort()
        ey.sort()
        out.append(dict(sigma=sig, n=len(ep),
                        p_mean=float(np.mean(ep)) if ep else None,
                        p_p95=float(ep[int(0.95 * len(ep))]) if ep else None,
                        p_max=float(ep[-1]) if ep else None,
                        y_mean=float(np.mean(ey)) if ey else None,
                        y_p95=float(ey[int(0.95 * len(ey))]) if ey else None,
                        y_max=float(ey[-1]) if ey else None))
    return out


# ---------------------------------------------------------------------------
# 5. B：渲染图集验证
# ---------------------------------------------------------------------------
def load_index():
    with open(POSE_INDEX, "r", encoding="utf-8") as f:
        return json.load(f)


def select_renders(y_lo=150.0, y_hi=500.0, yaw_abs=10.0, light="normal"):
    idx = load_index()
    poses = idx["poses"]
    sel = []
    for k, v in poses.items():
        if not (y_lo <= v["y"] <= y_hi):
            continue
        if abs(v["yaw"]) > yaw_abs + 1e-9:
            continue
        if light and v["light"] != light:
            continue
        sel.append(v)
    sel.sort(key=lambda d: (d["y"], d["yaw"], d["x"]))
    return sel, idx


def run_renders(limit=None, n_strips=5):
    import cv2
    os.makedirs(OUT_DIR, exist_ok=True)
    os.makedirs(CACHE_DIR, exist_ok=True)
    sel, idx = select_renders()
    pitch_true = float(idx["meta"]["pitch_deg"])
    if limit:
        sel = sel[:limit]
    rows = []
    t0 = time.perf_counter()
    for i, p in enumerate(sel):
        path = os.path.join(POSE_LIB, p["file"])
        img = imread_u(path)
        if img is None:
            rows.append(dict(file=p["file"], err="read"))
            continue
        det = detect_lines(img, n_strips=n_strips)
        phi = cyv = None
        st = "nodet"
        if det.v1 is not None and det.v2 is not None:
            phi, cyv, st = solve_two_line(det.v1, det.v2)
        truth = (pitch_true, float(p["y"]))
        solved = (phi, cyv, st)
        out = annotate(img, det, truth=truth, solved=solved,
                       title=p["file"].replace("_normal.png", ""))
        imwrite_u(os.path.join(OUT_DIR, "render__" + p["file"].replace(".png", "") + "__det.png"),
                  np.array(out)[:, :, ::-1])
        ok = (phi is not None and det.ok)
        # 行号真值
        tv1, tv2 = row_of_pitch_distance(pitch_true, float(p["y"]))
        rows.append(dict(
            file=p["file"], x=p["x"], y=p["y"], yaw=p["yaw"], light=p["light"],
            v1=det.v1, v2=det.v2, tv1=tv1, tv2=tv2,
            dv1=(None if det.v1 is None or tv1 is None else det.v1 - tv1),
            dv2=(None if det.v2 is None or tv2 is None else det.v2 - tv2),
            phi=phi, car_y=cyv, status=st, det_ok=det.ok, mode=det.mode,
            conf=det.conf, tilt=det.tilt_deg, note=det.note,
            ok=ok,
            e_phi=(None if phi is None else phi - pitch_true),
            e_y=(None if cyv is None else cyv - float(p["y"])),
            sat_in=det.sat_in, sat_abv=det.sat_abv, sat_bel=det.sat_bel,
            gray_in=det.gray_in, gray_abv=det.gray_abv, gray_bel=det.gray_bel,
        ))
        if (i + 1) % 20 == 0:
            print("  renders %d/%d" % (i + 1, len(sel)))
    dt = time.perf_counter() - t0
    return rows, dt, pitch_true


def stats(vals):
    v = [x for x in vals if x is not None]
    if not v:
        return dict(n=0)
    a = np.array(v, dtype=float)
    return dict(n=len(a), mean=float(a.mean()), std=float(a.std(ddof=1)) if len(a) > 1 else 0.0,
                med=float(np.median(a)),
                p95=float(np.percentile(np.abs(a), 95)), mx=float(np.max(np.abs(a))),
                mn=float(np.min(a)), mx_signed=float(np.max(a)))


# ---------------------------------------------------------------------------
# 6. C：真实照片验证
# ---------------------------------------------------------------------------
def list_photos():
    out = []
    for d in PHOTO_DIRS:
        if not os.path.isdir(d):
            continue
        for f in sorted(glob.glob(os.path.join(d, "*.jpg"))):
            b = os.path.basename(f)
            if b.startswith("_"):        # _montage_all / _check_variants 等合图跳过
                continue
            out.append(f)
    return out


def run_photos(n_strips=5, skip_known_ghosts=True):
    import cv2
    os.makedirs(OUT_DIR, exist_ok=True)
    os.makedirs(CACHE_DIR, exist_ok=True)
    photos = list_photos()
    rows = []
    t0 = time.perf_counter()
    for i, path in enumerate(photos):
        img = imread_u(path)
        if img is None:
            rows.append(dict(file=path, err="read"))
            continue
        H0, W0 = img.shape[:2]
        det = detect_lines(img, n_strips=n_strips)
        phi = cyv = None
        st = "nodet"
        if det.v1 is not None and det.v2 is not None:
            phi, cyv, st = solve_two_line(det.v1, det.v2)
        b = os.path.basename(path)
        out = annotate(img, det, truth=None, solved=(phi, cyv, st),
                       title="%s  %dx%d" % (b, W0, H0))
        tag = ("decision__" if "决策训练素材" in path else
               ("shots__" if os.sep + "shots" + os.sep in path else "ref__"))
        imwrite_u(os.path.join(OUT_DIR, "photo__" + tag + b.replace(".jpg", "") + "__det.png"),
                  np.array(out)[:, :, ::-1])
        rows.append(dict(file=path, name=b, w=W0, h=H0, v1=det.v1, v2=det.v2,
                         phi=phi, car_y=cyv, status=st, det_ok=det.ok, mode=det.mode,
                         conf=det.conf, tilt=det.tilt_deg, note=det.note,
                         sat_in=det.sat_in, sat_abv=det.sat_abv, sat_bel=det.sat_bel,
                         gray_in=det.gray_in, gray_abv=det.gray_abv, gray_bel=det.gray_bel))
        print("  %-46s mode=%-4s v1=%s v2=%s phi=%s y=%s %s"
              % (b, det.mode,
                 "-" if det.v1 is None else "%.1f" % det.v1,
                 "-" if det.v2 is None else "%.1f" % det.v2,
                 "-" if phi is None else "%.2f" % phi,
                 "-" if cyv is None else "%.0f" % cyv, det.note))
    return rows, time.perf_counter() - t0


# ---------------------------------------------------------------------------
# 7. 报告用的 markdown 片段
# ---------------------------------------------------------------------------
def md_table(headers, rows):
    s = "| " + " | ".join(headers) + " |\n"
    s += "|" + "|".join(["---"] * len(headers)) + "|\n"
    for r in rows:
        s += "| " + " | ".join("" if c is None else str(c) for c in r) + " |\n"
    return s


# ---------------------------------------------------------------------------
# 8. CLI
# ---------------------------------------------------------------------------
def cmd_selftest():
    print("=" * 100)
    print("TEST 1  无噪声精确恢复（渲染图真值 pitch=25°，扫 car_y 与 pitch）")
    print("=" * 100)
    print("%7s %7s %8s %8s | %9s %9s | %9s %9s" %
          ("pitch", "car_y", "v1", "v2", "phi_est", "car_y_est", "e_phi", "e_y"))
    worst = 0.0
    n = 0
    for pitch in (15.0, 20.0, 25.0, 30.0, 35.0):
        for cy in (150.0, 200.0, 250.0, 300.0, 350.0, 400.0, 450.0, 500.0):
            v1, v2 = row_of_pitch_distance(pitch, cy)
            if v1 is None or v2 is None or not (0 <= v1 < IMG_H) or not (0 <= v2 < IMG_H):
                continue
            phi, cvy, st = solve_two_line(v1, v2)
            n += 1
            if phi is None:
                print("%7.1f %7.0f %8.2f %8.2f | FAIL %s" % (pitch, cy, v1, v2, st))
                continue
            ep, ey = phi - pitch, cvy - cy
            worst = max(worst, abs(ep))
            print("%7.1f %7.0f %8.2f %8.2f | %9.4f %9.1f | %+9.2e %+9.2e"
                  % (pitch, cy, v1, v2, phi, cvy, ep, ey))
    print("  样本 %d，最大 |e_phi| = %.2e deg" % (n, worst))

    print()
    print("=" * 100)
    print("TEST 2  线检测噪声蒙特卡洛（pitch=25°, car_y=300°）")
    print("=" * 100)
    mc = noise_mc(trials=3000)
    print("%8s %6s %10s %10s %10s %10s %10s" %
          ("sigma_px", "n", "e_phi均值", "e_phi_p95", "e_phi_max", "e_y均值", "e_y_p95"))
    for d in mc:
        print("%8.1f %6d %10.3f %10.3f %10.3f %10.1f %10.1f"
              % (d["sigma"], d["n"], d["p_mean"], d["p_p95"], d["p_max"], d["y_mean"], d["y_p95"]))

    print()
    print("=" * 100)
    print("TEST 3  单线降级（已知 pitch=25°，只看一条线反推 car_y）")
    print("=" * 100)
    for pitch in (25.0,):
        for cy in (200.0, 300.0, 400.0, 500.0):
            v1, v2 = row_of_pitch_distance(pitch, cy)
            y1 = solve_single_line(v1, "near", pitch)
            y2 = solve_single_line(v2, "far", pitch)
            print("  car_y=%5.0f  v1=%6.2f -> near 线反推 y=%7.2f (e=%+6.2f) | "
                  "v2=%6.2f -> far 线反推 y=%7.2f (e=%+6.2f)"
                  % (cy, v1, y1, y1 - cy, v2, y2, y2 - cy))
    return 0


def cmd_props():
    print("=" * 100)
    print("前向投影 + 可视窗口（h=250, D=750, fim=251.15, cy=120, img 320x240）")
    print("=" * 100)
    rows = pitch_sweep_table()
    print("%7s %7s | %8s %8s %8s | %s" %
          ("pitch", "car_y", "v1(y750)", "v2(y1500)", "行距px", "状态"))
    for pitch, cy, v1, v2, sep, ok1, ok2 in rows:
        tag = "两条都在" if (ok1 and ok2) else ("缺 y1500" if not ok2 else "缺 y750")
        print("%7.1f %7.0f | %8s %8s %8s | %s"
              % (pitch, cy,
                 "-" if v1 is None else "%.1f" % v1,
                 "-" if v2 is None else "%.1f" % v2,
                 "-" if sep is None else "%.1f" % sep, tag))
    return 0


def cmd_sensitivity():
    rows, (v1, v2) = sensitivity_table()
    print("真值 pitch=25.0°, car_y=300mm -> 理论行号 v1=%.3f, v2=%.3f (行距 %.2f px)"
          % (v1, v2, v1 - v2))
    print("%-26s %10s %8s | %12s %12s %s" %
          ("内参扰动", "fy", "cy", "e_phi(deg)", "e_car_y(mm)", "status"))
    for tag, fy, cy, ep, ey, st in rows:
        print("%-26s %10.2f %8.2f | %12s %12s %s"
              % (tag, fy, cy,
                 "-" if ep is None else "%+.3f" % ep,
                 "-" if ey is None else "%+.1f" % ey, st))
    return 0


def cmd_renders(limit=None, save_json=True):
    rows, dt, pitch_true = run_renders(limit=limit)
    n = len(rows)
    nok = sum(1 for r in rows if r.get("ok"))
    print("\n渲染图：%d 张，双线检出并解算成功 %d 张 (%.1f%%)，用时 %.2fs (%.1f ms/张)"
          % (n, nok, 100.0 * nok / max(n, 1), dt, 1000 * dt / max(n, 1)))
    if nok:
        print("pitch 误差: %s" % stats([r["e_phi"] for r in rows]))
        print("car_y 误差: %s" % stats([r["e_y"] for r in rows]))
    if save_json:
        os.makedirs(CACHE_DIR, exist_ok=True)
        with open(os.path.join(CACHE_DIR, "renders.json"), "w", encoding="utf-8") as f:
            json.dump(dict(rows=rows, dt=dt, pitch_true=pitch_true), f,
                      ensure_ascii=False, indent=1, default=float)
    return rows, dt, pitch_true


def cmd_photos(save_json=True):
    rows, dt = run_photos()
    ok = [r for r in rows if r.get("phi") is not None]
    print("\n真实照片：%d 张，解出 %d 张 (%.1f%%)，用时 %.2fs" %
          (len(rows), len(ok), 100.0 * len(ok) / max(len(rows), 1), dt))
    if ok:
        ph = np.array([r["phi"] for r in ok])
        yy = np.array([r["car_y"] for r in ok])
        print("phi: mean %.2f  std %.2f  min %.2f  max %.2f" %
              (ph.mean(), ph.std(ddof=1) if len(ph) > 1 else 0, ph.min(), ph.max()))
        print("car_y: mean %.0f  std %.0f  min %.0f  max %.0f" %
              (yy.mean(), yy.std(ddof=1) if len(yy) > 1 else 0, yy.min(), yy.max()))
    if save_json:
        os.makedirs(CACHE_DIR, exist_ok=True)
        with open(os.path.join(CACHE_DIR, "photos.json"), "w", encoding="utf-8") as f:
            json.dump(dict(rows=rows, dt=dt), f, ensure_ascii=False, indent=1, default=float)
    return rows, dt


def main(argv=None):
    ap = argparse.ArgumentParser(description="两横线自标定 pitch + car_y")
    ap.add_argument("cmd", nargs="?", default="selftest",
                    choices=["selftest", "props", "sensitivity", "renders", "photos", "all"])
    ap.add_argument("--limit", type=int, default=None)
    a = ap.parse_args(argv)
    if a.cmd == "selftest":
        return cmd_selftest()
    if a.cmd == "props":
        return cmd_props()
    if a.cmd == "sensitivity":
        return cmd_sensitivity()
    if a.cmd == "renders":
        cmd_renders(limit=a.limit)
        return 0
    if a.cmd == "photos":
        cmd_photos()
        return 0
    if a.cmd == "all":
        cmd_selftest()
        print()
        cmd_props()
        print()
        cmd_sensitivity()
        print()
        cmd_renders(limit=a.limit)
        print()
        cmd_photos()
        return 0
    return 1


if __name__ == "__main__":
    sys.exit(main())
