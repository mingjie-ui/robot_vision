# -*- coding: utf-8 -*-
"""区域二 · 三拍决策的可视化仿真（双面板动画）

画面布局（1280×720，见 viz_report.md）
    ┌───────────────────────┬──────────────────────┐
    │ 左上 俯视场地 640×720 │ 右上 相机第一人称    │
    │  1.5×1.5 m、车、轨迹   │  640×480（320×240 ×2）│
    │  视野扇形、起点框      │  解析投影 + 检测框   │
    ├───────────────────────┴──────────────────────┤
    │ 右下 HUD 640×240：阶段/e/Δθ/yest/btm/area/结果│
    └──────────────────────────────────────────────┘

三件事必须说清楚
----------------
1. **第一人称是解析投影**：把地面色垫的四边形做"相机后方 3D 裁剪 + 画面矩形 2D裁剪"
   后填色。**没有纹理、没有光照、没有模型渲染**。它只能回答"几何上蓝区在画面哪一块、
   框多大、bottom 行到没到 0.95"，**不能回答"真模型认不认得出"**。
2. 状态机与检测全部来自 `decision_sim.py`（本文件只在外面套记录器，不改核心逻辑）。
3. 数字口径与 `report.md` 完全一致：fx=251.15、k=0.9556、btm/area/e 的定义不变。

本文件对 `geometry.py` / `decision_sim.py` **只 import 不修改**：
记录用的是 `DM.Plant` 子类 + 对 `DM.simulate_detection` / `DM.measure` 的薄包装，
运行结束后原样还原（见 `_uninstall_hooks`）。

用法
----
    python viz.py             # 自检 + 渲染一张测试帧 _viz_selftest.png
"""

from __future__ import annotations

import math
import os
import sys
from dataclasses import dataclass, field, replace

import numpy as np
import cv2
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import geometry as G
import decision_sim as DM
from geometry import Pose, Camera, BLUE_RECT, RED_RECT, IMG_W, IMG_H

# =====================================================================
# 0. 画面常量
# =====================================================================
W_TOTAL, H_TOTAL = 1280, 720
PANEL_LEFT = (0, 0, 640, 720)         # 俯视
PANEL_FPV = (640, 0, 640, 480)        # 第一人称（320×240 ×2）
PANEL_HUD = (640, 480, 640, 240)      # HUD
FPS = 15

# 俯视面板里的场地映射
TD_X0, TD_Y0, TD_W, TD_H = 8, 36, 624, 624
TD_S = TD_W / G.FIELD_W               # px / mm = 0.416
TD_LEGEND_Y = 664

# ---- 颜色（RGB 写，画的时候转 BGR）----
C_OUT = (26, 28, 33)          # 场地外的地面
C_FIELD = (214, 214, 208)     # 白区
C_ENTRY = (198, 198, 189)     # 入口区（浅灰）
C_RED = (190, 78, 75)
C_BLUE = (76, 126, 188)
C_SKY = (34, 38, 46)

TD_ENTRY = (234, 234, 229)
TD_RED = (237, 141, 141)
TD_BLUE = (126, 174, 226)
TD_LINE = (30, 32, 36)

C_HEAD = (255, 176, 64)       # 车头朝向射线
C_BEAR = (214, 92, 200)       # → 蓝区中心 连线
C_FOV = (255, 214, 96)        # 视野扇形
C_TRAJ = (40, 210, 120)       # 轨迹
C_TXT = (238, 238, 240)
C_DIM = (150, 152, 160)
C_OK = (76, 205, 130)
C_BAD = (240, 96, 96)
C_WARN = (255, 190, 70)
C_CYAN = (110, 220, 235)


def B(c):
    """RGB → BGR（cv2 用）。"""
    return (int(c[2]), int(c[1]), int(c[0]))


# =====================================================================
# 1. 字体 / 中英文案
# =====================================================================
_FONT_FILES = [
    r"C:\Windows\Fonts\msyh.ttc",       # 微软雅黑
    r"C:\Windows\Fonts\msyhbd.ttc",
    r"C:\Windows\Fonts\simhei.ttf",     # 黑体
    r"C:\Windows\Fonts\Deng.ttf",       # 等线
    r"C:\Windows\Fonts\simsun.ttc",     # 宋体
]
_FONT_BOLD_FILES = [
    r"C:\Windows\Fonts\msyhbd.ttc",
    r"C:\Windows\Fonts\simhei.ttf",
    r"C:\Windows\Fonts\msyh.ttc",
]
_FONTS: dict = {}
_CJK_PATH: str | None = None


def _try_font(path: str) -> bool:
    """能加载并且能画出汉字（非空白）才算数。"""
    try:
        f = ImageFont.truetype(path, 20)
    except Exception:
        return False
    try:
        bb = f.getbbox("蓝区入口")
        if bb is None or (bb[2] - bb[0]) <= 2:
            return False
        im = Image.new("L", (80, 32), 0)
        ImageDraw.Draw(im).text((2, 2), "蓝区", font=f, fill=255)
        return bool(np.asarray(im).max() > 0)
    except Exception:
        return False


def find_cjk_font() -> str | None:
    """优先硬编码系统字体；再退到 matplotlib.font_manager 找 YaHei/SimHei。"""
    global _CJK_PATH
    if _CJK_PATH is not None:
        return _CJK_PATH or None
    for p in _FONT_FILES:
        if os.path.exists(p) and _try_font(p):
            _CJK_PATH = p
            return p
    try:                                   # 兜底：问 matplotlib
        from matplotlib import font_manager
        for name in ("Microsoft YaHei", "SimHei", "Noto Sans CJK SC", "Source Han Sans SC"):
            try:
                fp = font_manager.findfont(font_manager.FontProperties(family=name),
                                           fallback_to_default=False)
            except Exception:
                continue
            if os.path.exists(fp) and _try_font(fp):
                _CJK_PATH = fp
                return fp
    except Exception:
        pass
    _CJK_PATH = ""
    return None


def _bold_path() -> str | None:
    for p in _FONT_BOLD_FILES:
        if os.path.exists(p) and _try_font(p):
            return p
    return find_cjk_font()


def font(size: int, bold: bool = False):
    key = (size, bold)
    f = _FONTS.get(key)
    if f is not None:
        return f
    path = (_bold_path() if bold else find_cjk_font())
    try:
        if path:
            f = ImageFont.truetype(path, size)
        else:
            f = ImageFont.load_default(size=size)
    except Exception:
        f = ImageFont.load_default()
    _FONTS[key] = f
    return f


_GLYPH: dict = {}


def glyph_ok(ch: str) -> bool:
    """这个字在这套字体里画得出来吗（用来决定 √/×/→ 要不要退化）。"""
    if ch in _GLYPH:
        return _GLYPH[ch]
    ok = False
    try:
        f = font(24)
        im = Image.new("L", (40, 40), 0)
        ImageDraw.Draw(im).text((4, 2), ch, font=f, fill=255)
        a = np.asarray(im)
        im2 = Image.new("L", (40, 40), 0)
        ImageDraw.Draw(im2).text((4, 2), "\ue000", font=f, fill=255)   # 私用区=必然缺字
        b = np.asarray(im2)
        ok = bool(a.max() > 0) and (a.shape != b.shape or not np.array_equal(a, b))
    except Exception:
        ok = False
    _GLYPH[ch] = ok
    return ok


CJK = find_cjk_font() is not None
TICK = "√" if glyph_ok("√") else "OK"
CROSS = "×" if glyph_ok("×") else "X"
ARROW = "→" if glyph_ok("→") else "->"
DEG = "°" if glyph_ok("°") else " deg"
PM = "±" if glyph_ok("±") else "+-"

# key -> (中文, English)
TXT = {
    "title_td": ("俯视场地 1500×1500 mm", "TOP VIEW 1500x1500 mm"),
    "title_fpv": ("相机第一人称（解析投影）", "CAMERA VIEW (analytic)"),
    "blue": ("蓝区", "BLUE"),
    "red": ("红区", "RED"),
    "entry": ("入口区", "ENTRY"),
    "startbox": ("起始框", "START BOX"),
    "car": ("车", "CAR"),
    "fov": ("相机视野", "FOV"),
    "nearblind": ("近端盲区", "NEAR BLIND"),
    "horizon": ("地平线", "HORIZON"),
    "far_edge": ("蓝区远边 y=1500", "FAR EDGE y=1500"),
    "split": ("入口/判别分界 y=750", "SPLIT y=750"),
    "r5line": ("R5 线 y=770", "R5 LINE y=770"),
    "center": ("画面中心", "CENTER"),
    "heading": ("车头射线", "HEADING"),
    "bearing": ("→蓝区中心", "->BLUE CENTER"),
    "true_angle": ("真实夹角", "TRUE ANGLE"),
    "cam": ("相机", "CAM"),
    "disc": ("解析投影：无纹理/无光照/无模型，只验几何", "analytic projection: geometry only"),
    "disc2": ("检测框=按可见性解析生成，不是真模型输出", "boxes are analytic, not a real model"),
    "phase_hold": ("起始静止", "HOLD"),
    "phase_infer": ("静止推理", "INFERENCE"),
    "phase_turn": ("原地转向", "TURNING"),
    "phase_drive": ("直行", "DRIVING"),
    "phase_verify": ("停车复核", "VERIFY"),
    "phase_end": ("结束", "END"),
    "shots": ("拍照", "SHOT"),
    "cum": ("累计转角", "CUM TURN"),
    "tuse": ("用时", "TIME"),
    "this_shot": ("本张", "THIS"),
    "decision": ("决策", "DECIDE"),
    "entrycheck": ("进区判据", "ENTER CHK"),
    "motion": ("动作实测", "ACTUAL"),
    "result": ("结果", "RESULT"),
    "not_yet": ("推理中，尚未判定", "inferring, no decision yet"),
    "no_blue": ("未见蓝区", "BLUE NOT FOUND"),
    "no_red": ("未见红区", "RED NOT FOUND"),
    "align": ("对准", "ALIGNED"),
    "not_align": ("未对准", "NOT ALIGNED"),
    "success": ("成功（进区并停稳）", "SUCCESS"),
    "failed": ("失败", "FAILED"),
    "r5ok": ("R5 成立（车身投影>50% 在蓝区）", "R5 OK (car >50% on blue)"),
    "r5no": ("R5 不成立（车身没压进蓝区）", "R5 NOT MET"),
    "e_arrow": ("e", "e"),
    "turn_left": ("左转", "turn LEFT"),
    "turn_right": ("右转", "turn RIGHT"),
    "go": ("前进", "DRIVE"),
    "dist": ("距离", "dist"),
    "dur": ("时长", "dur"),
    "yest": ("yest", "yest"),
    "btm": ("btm", "btm"),
    "area": ("area", "area"),
    "top": ("top", "top"),
    "conf": ("置信", "conf"),
    "det_ok": ("检出", "DET"),
    "det_no": ("未检出", "NO DET"),
    "reason_enter_ok": ("进区判据成立", "enter criterion met"),
    "reason_shot_limit": ("拍照张数用完（8 张上限）", "shot limit (8)"),
    "reason_blind_limit": ("盲转次数用完（≤2 次）", "blind-turn limit (2)"),
    "reason_red_limit": ("见红修正次数用完", "red-fix limit"),
    "reason_cum_limit": ("累计转角超 ±180°", "cum turning limit"),
    "reason_timeout": ("总时长超 60 s", "timeout 60 s"),
    "reason_yest_invalid": ("yest 无效（不盲走）", "yest invalid"),
    "reason_verify_not_enter": ("复核未进区", "verify failed"),
    "reason_fw_verify": ("符号反，永远不前进", "sign bug"),
    "actual": ("实", "act"),
    "actual_turn": ("实转", "actual"),
    "actual_drive": ("实走", "actual"),
    "enter_ok_short": ("进区成立", "ENTER OK"),
    "not_enter": ("未进区", "NOT IN"),
    "verdict": ("判定", "verdict"),
    "car_xy": ("车", "car"),
    "outside": ("场地外 y>1500", "OUTSIDE y>1500"),
    "target": ("目标", "TARGET"),
    "distract": ("干扰", "DISTRACT"),
    "cmd": ("指令", "cmd"),
    "last_move": ("上一动作", "LAST"),
    "last_cmd_turn": ("指令", "cmd"),
    "last_cmd_drive": ("指令", "cmd"),
    "miss": ("差", "err"),
    "realtime": ("实时几何", "live"),
    "fpv_note": ("深灰=场地外地面  浅灰=入口区  红/蓝=色垫", "dark=outside  grey=entry  red/blue=pads"),
    "ok": ("成功", "OK"),
    "bad": ("失败", "FAIL"),
    "blind": ("盲转", "blind"),
}


def T(key: str) -> str:
    zh, en = TXT.get(key, (key, key))
    return zh if CJK else en


# =====================================================================
# 2. 文字绘制（PIL 一层，alpha 合成到 cv2 图上）
# =====================================================================
class Painter:
    """把一帧里所有中文/数字攒起来，最后一次用 PIL 画 + 一次 alpha 合成。

    这样每帧只用一次 PIL 分配，比"一个字一张小图贴上去"省事，也不用给每个
    数字组合做缓存。
    """

    def __init__(self, w: int, h: int):
        self.w, self.h = w, h
        self.img = Image.new("RGBA", (w, h), (0, 0, 0, 0))
        self.d = ImageDraw.Draw(self.img)
        self.bb = None          # 脏矩形

    def _grow(self, x0, y0, x1, y1):
        x0 = max(0, int(x0)); y0 = max(0, int(y0))
        x1 = min(self.w, int(x1) + 1); y1 = min(self.h, int(y1) + 1)
        if x1 <= x0 or y1 <= y0:
            return
        if self.bb is None:
            self.bb = [x0, y0, x1, y1]
        else:
            self.bb[0] = min(self.bb[0], x0); self.bb[1] = min(self.bb[1], y0)
            self.bb[2] = max(self.bb[2], x1); self.bb[3] = max(self.bb[3], y1)

    def text(self, x, y, s, size=15, color=C_TXT, bg=None, pad=3, bold=False,
             anchor="la", alpha=255, shadow=True):
        if not s:
            return
        f = font(size, bold)
        try:
            x0, y0, x1, y1 = self.d.textbbox((x, y), s, font=f, anchor=anchor)
        except Exception:
            return
        if bg is not None:
            bgc = tuple(bg) + (int(200 * alpha / 255),) if len(bg) == 3 else tuple(bg)
            self.d.rounded_rectangle([x0 - pad, y0 - pad + 1, x1 + pad, y1 + pad - 1],
                                     radius=3, fill=bgc)
        if shadow:
            self.d.text((x + 1, y + 1), s, font=f, fill=(0, 0, 0, int(150 * alpha / 255)),
                        anchor=anchor)
        self.d.text((x, y), s, font=f, fill=tuple(color) + (alpha,), anchor=anchor)
        self._grow(x0 - pad - 1, y0 - pad - 1, x1 + pad + 1, y1 + pad + 1)

    def line(self, p0, p1, color, width=1, alpha=255):
        self.d.line([tuple(p0), tuple(p1)], fill=tuple(color) + (alpha,), width=width)
        self._grow(min(p0[0], p1[0]), min(p0[1], p1[1]), max(p0[0], p1[0]), max(p0[1], p1[1]))

    def rect(self, p0, p1, color, width=1, alpha=255):
        self.d.rectangle([p0[0], p0[1], p1[0], p1[1]], outline=tuple(color) + (alpha,),
                         width=width)
        self._grow(p0[0], p0[1], p1[0], p1[1])

    def flush(self, dst_bgr: np.ndarray):
        """把攒下的字合成到 dst（BGR uint8，原地改）。"""
        if self.bb is None:
            return
        x0, y0, x1, y1 = self.bb
        sub = np.asarray(self.img)[y0:y1, x0:x1]          # RGBA
        a = sub[..., 3:4].astype(np.float32) / 255.0
        if not a.any():
            return
        rgb = sub[..., 2::-1].astype(np.float32)          # RGB→BGR
        roi = dst_bgr[y0:y1, x0:x1].astype(np.float32)
        dst_bgr[y0:y1, x0:x1] = (rgb * a + roi * (1.0 - a)).astype(np.uint8)


def draw_text(img, x, y, s, size=15, color=C_TXT, **kw):
    """一次性往已有图上写字（少量字时用，避免开 Painter）。"""
    h, w = img.shape[:2]
    p = Painter(w, h)
    p.text(x, y, s, size=size, color=color, **kw)
    p.flush(img)


def text_w(s: str, size: int = 15, bold: bool = False) -> int:
    """字符串像素宽（排版用；中文按实际字宽算，不按字符数）。"""
    try:
        bb = font(size, bold).getbbox(s)
        return int(bb[2] - bb[0])
    except Exception:
        return 8 * len(s)


def project_points(pose: Pose, cam: Camera, pts):
    """地面点 → 像素；返回 (uv[N,2], valid[N])。valid=False 表示在相机后方。"""
    P3 = G.ground_to_cam(pose, cam, pts)
    ok = P3[:, 2] > 30.0
    uv = np.zeros((len(P3), 2), float)
    if ok.any():
        uv[ok] = G.project_cam(cam, P3[ok])
    return uv, ok


# =====================================================================
# 3. 几何小工具（全部用 geometry.py 的既有函数，只做"薄封装"）
# =====================================================================
def rect_poly2d(pose: Pose, rect, cam: Camera):
    """地面矩形 → 画面里的可见多边形（3D 近平面裁剪 + 2D 画面裁剪）。

    与 geometry.pad_view() 内部走的是同一串函数（ground_to_cam → clip_z →
    project_cam → clip_rect），只是这里要"多边形"而不是"外接框"，用来填色。
    """
    P3 = G.ground_to_cam(pose, cam, G.pad_quad(rect))
    if float(P3[:, 2].max()) < 2.0:
        return None
    P3c = G.clip_z([tuple(p) for p in P3], zmin=2.0)
    if len(P3c) < 3:
        return None
    P2 = G.project_cam(cam, np.array(P3c, dtype=float))
    poly = G.clip_rect([tuple(p) for p in P2], cam.img_w, cam.img_h)
    if len(poly) < 3 or G.poly_area(poly) <= 1e-9:
        return None
    return np.array(poly, dtype=float)


def seg_visible(pose: Pose, cam: Camera, p0, p1):
    """地面线段 → 画面里的可见线段（用于画场地边线）。"""
    P3 = G.ground_to_cam(pose, cam, [p0, p1])
    if float(P3[:, 2].max()) < 2.0:
        return None
    P3c = G.clip_z([tuple(P3[0]), tuple(P3[1])], zmin=2.0)
    if len(P3c) < 2:
        return None
    P2 = G.project_cam(cam, np.array(P3c, dtype=float))
    poly = G.clip_rect([tuple(p) for p in P2], cam.img_w, cam.img_h)
    if len(poly) < 2:
        return None
    return np.array(poly, dtype=float)


def pixel_ground(pose: Pose, cam: Camera, u: float, v: float, dmax: float = 6.0e4):
    """画面像素 → 该视线与地面的交点（地面坐标 mm）。视线在地平线以上返回 dmax 处的点。

    与 geometry.distance_of_row() 同源：u=W/2 时 f 就等于 distance_of_row(cam, v/H)。
    """
    a = (v - cam.img_h / 2.0) / cam.fy
    th = math.degrees(math.atan(a)) + cam.pitch_deg
    if th <= 0.05:
        f = dmax
    else:
        f = min(cam.h / math.tan(math.radians(th)), dmax)
    r = f * (u - cam.img_w / 2.0) / cam.fx
    cx, cy = pose.cam_xy
    a2 = math.radians(pose.yaw_deg)
    hx, hy = math.sin(a2), math.cos(a2)          # 车头
    rx, ry = math.cos(a2), -math.sin(a2)         # 右侧（与 ground_to_cam 的 rgt 一致）
    return (cx + f * hx + r * rx, cy + f * hy + r * ry)


def fov_ground_poly(pose: Pose, cam: Camera):
    """画面四角 → 地面四点（相机在场地上的可见范围）。用 clip_rect 裁到场地内。"""
    W, H = cam.img_w, cam.img_h
    pts = [pixel_ground(pose, cam, u, v) for (u, v) in ((0, H), (W, H), (W, 0), (0, 0))]
    poly = G.clip_rect([(float(p[0]), float(p[1])) for p in pts], G.FIELD_W, G.FIELD_H)
    return np.array(poly, dtype=float) if len(poly) >= 3 else None


def horizon_row(cam: Camera) -> float:
    """地平线在画面里的行（像素，可能 <0 或 >H）。"""
    return cam.img_h / 2.0 + cam.fy * math.tan(math.radians(-cam.pitch_deg))


def wrap180(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


# =====================================================================
# 4. 记录器：跑一轮，把每一张照片 / 每一次动作都记下来
# =====================================================================
@dataclass
class Move:
    """一次动作（原地转 / 直行），时长由 Plant 提供。"""
    kind: str            # 'turn' | 'drive'
    cmd: float           # 指令量（deg 或 mm）
    dt: float            # 实际占用时长 s
    p0: Pose = None
    p1: Pose = None

    @property
    def achieved(self) -> float:
        if self.kind == "turn":
            return self.p1.yaw_deg - self.p0.yaw_deg
        return math.hypot(self.p1.x - self.p0.x, self.p1.y - self.p0.y)


@dataclass
class Shot:
    """一张照片 + 它引发的决策。"""
    idx: int
    t_snap: float
    pose: Pose
    dets: list
    m: object                    # DM.Meas
    t_decide: float = 0.0
    action: str = "-"            # TURN/DRIVE/REDFIX/BLINDFIX/ENTER/VERIFY/FAIL
    dtheta: float = 0.0
    dist_mm: float | None = None
    dur_ms: float | None = None
    move: Move | None = None
    note: str = ""

    @property
    def e(self) -> float:
        return self.m.e


@dataclass
class Seg:
    """时间轴上的一段（位姿在这段内线性插值）。"""
    t0: float
    t1: float
    p0: Pose
    p1: Pose
    kind: str              # hold/infer/turn/drive/verify/end
    move: Move | None = None
    shot_idx: int = -1

    @property
    def dur(self) -> float:
        return self.t1 - self.t0

    def pose_at(self, t: float) -> Pose:
        if self.kind == "turn":
            u = 0.0 if self.dur <= 1e-9 else min(1.0, max(0.0, (t - self.t0) / self.dur))
            dy = wrap180(self.p1.yaw_deg - self.p0.yaw_deg)
            return Pose(self.p0.x, self.p0.y, self.p0.yaw_deg + dy * u)
        if self.kind == "drive":
            u = 0.0 if self.dur <= 1e-9 else min(1.0, max(0.0, (t - self.t0) / self.dur))
            return Pose(self.p0.x + (self.p1.x - self.p0.x) * u,
                        self.p0.y + (self.p1.y - self.p0.y) * u,
                        self.p0.yaw_deg)
        return self.p0


_HOOKS: dict = {}


def _install_hooks():
    """把 DM 里的 Plant / simulate_detection / measure 换成记录版（薄包装，不改逻辑）。"""
    if _HOOKS.get("on"):
        return
    _HOOKS["orig_plant"] = DM.Plant
    _HOOKS["orig_sd"] = DM.simulate_detection
    _HOOKS["orig_me"] = DM.measure
    _HOOKS["box"] = {}

    class _RecPlant(DM.Plant):
        def __init__(self, pose, p):
            super().__init__(pose, p)
            self.moves = []
            _HOOKS["box"]["plant"] = self

        def turn(self, cmd_deg, rng):
            p0 = self.pose
            dt = super().turn(cmd_deg, rng)
            self.moves.append(Move("turn", cmd_deg, dt, p0, self.pose))
            return dt

        def drive(self, dist_mm, rng):
            p0 = self.pose
            dt = super().drive(dist_mm, rng)
            self.moves.append(Move("drive", dist_mm, dt, p0, self.pose))
            return dt

    _sd, _me = _HOOKS["orig_sd"], _HOOKS["orig_me"]

    def sd(pose, p, rng):
        out = _sd(pose, p, rng)
        _HOOKS["box"].setdefault("snaps", []).append((pose, out))
        return out

    def me(dets, p):
        m = _me(dets, p)
        _HOOKS["box"].setdefault("meas", []).append(m)
        return m

    DM.Plant = _RecPlant
    DM.simulate_detection = sd
    DM.measure = me
    _HOOKS["on"] = True


def _uninstall_hooks():
    if not _HOOKS.get("on"):
        return
    DM.Plant = _HOOKS["orig_plant"]
    DM.simulate_detection = _HOOKS["orig_sd"]
    DM.measure = _HOOKS["orig_me"]
    _HOOKS["on"] = False


@dataclass
class Trace:
    """一轮完整仿真：事件 + 时间轴 + 结果。"""
    params: object
    cam_true: Camera
    cam_est: Camera
    pose0: Pose
    result: object
    shots: list
    moves: list
    segs: list
    path: list
    poly: list = field(default_factory=list)     # [(t,x,y)] 稠密轨迹
    name: str = ""

    # ---------------- 查询 ----------------
    @property
    def t_end(self) -> float:
        return float(self.result.t_s)

    @property
    def final_pose(self) -> Pose:
        x, y, yaw = self.result.final
        return Pose(x, y, yaw)

    def seg_at(self, t: float) -> Seg:
        """t 落在哪一段。边界取"后一段"（判定时刻 t=t_decide 就应显示动作）。"""
        t = min(max(t, 0.0), self.t_end)
        for s in self.segs:
            if s.t0 - 1e-9 <= t < s.t1 - 1e-9:
                return s
        return self.segs[-1]

    def pose_at(self, t: float) -> Pose:
        return self.seg_at(t).pose_at(t)

    def shot_state_at(self, t: float):
        """返回 (最近一张已判定的 shot 或 None, 正在进行推理的 shot 或 None)。"""
        deciding = None
        for s in self.shots:
            if s.t_snap - 1e-9 <= t < s.t_decide - 1e-9:
                deciding = s
        decided = None
        for s in self.shots:
            if t >= s.t_decide - 1e-9:
                decided = s
        return decided, deciding

    def shot_by_t(self, t: float):
        """(snap, decide) 区间包含 t 的那张照片。"""
        for s in self.shots:
            if s.t_snap - 1e-9 <= t <= s.t_decide + 1e-9:
                return s
        return None

    def poly_until(self, t: float):
        pts = [(x, y) for (tt, x, y) in self.poly if tt <= t]
        p = self.pose_at(t)
        if not pts or abs(pts[-1][0] - p.x) > 1e-6 or abs(pts[-1][1] - p.y) > 1e-6:
            pts.append((p.x, p.y))
        return pts

    @property
    def r5_frac(self) -> float:
        return float(G.r5_overlap(self.final_pose))


MOTION_TAG = {"TURN": "turn", "DRIVE": "drive", "REDFIX": "turn", "BLINDFIX": "turn"}


def run_trace(pose0: Pose, params: DM.SimParams, seed: int = 0, name: str = "") -> Trace:
    """跑一轮并记录全过程（用 decision_sim.run_episode，不改它一行）。"""
    _install_hooks()
    try:
        _HOOKS["box"] = {}
        rng = np.random.default_rng(seed)
        res = DM.run_episode(pose0, params, rng, record=True)
        box = _HOOKS["box"]
        plant = box.get("plant")
        moves = list(plant.moves) if plant else []
        snaps = box.get("snaps", [])
        meas = box.get("meas", [])
    finally:
        _uninstall_hooks()

    # ---- 照片：快门时刻 + 判定时刻 = 快门 + infer_s ----
    shots = []
    for i, ((pose, dets), m) in enumerate(zip(snaps, meas)):
        t_snap = None
        for (tt, x, y, yaw, tag) in res.path:
            if tag == "SHOT%d" % (i + 1):
                t_snap = tt
                break
        if t_snap is None:
            t_snap = 0.22 + i * 5.22
        shots.append(Shot(i + 1, float(t_snap), pose, dets, m,
                          t_decide=float(t_snap) + params.infer_ms / 1000.0))

    # ---- 时间轴 ----
    segs: list[Seg] = []
    t_cur, pose_cur = 0.0, pose0
    mi = 0
    for (tt, x, y, yaw, tag) in res.path[1:]:
        p = Pose(x, y, yaw)
        if tag.startswith("SHOT"):
            segs.append(Seg(t_cur, tt, pose_cur, pose_cur, "hold"))
        elif tag in MOTION_TAG:
            mv = moves[mi] if mi < len(moves) else None
            mi += 1
            t0 = tt - (mv.dt if mv else 0.0)
            t0 = max(t0, t_cur)
            if t0 > t_cur + 1e-9:
                segs.append(Seg(t_cur, t0, pose_cur, pose_cur, "hold"))
            segs.append(Seg(t0, tt, (mv.p0 if mv else pose_cur), (mv.p1 if mv else p),
                            (mv.kind if mv else MOTION_TAG[tag]), mv))
        elif tag == "VERIFYNG":
            segs.append(Seg(t_cur, tt, pose_cur, pose_cur, "verify"))
        t_cur, pose_cur = tt, p
    segs.append(Seg(t_cur, max(t_cur, res.t_s), pose_cur, pose_cur, "end"))

    # 修掉零长/倒挂
    clean = []
    for s in segs:
        if s.t1 < s.t0:
            s.t1 = s.t0
        if s.dur < 1e-9 and clean and clean[-1].kind == s.kind == "hold":
            continue
        clean.append(s)
    segs = clean

    # 标出 infer 段（= 从快门开始、持续时间接近 infer_ms 的静止段）并挂上 shot 号
    snap_t = {round(s.t_snap, 6): s.idx for s in shots}
    for s in segs:
        if s.kind in ("hold", "end"):
            k = round(s.t0, 6)
            if k in snap_t and s.dur > 0.5:
                s.kind = "infer"
                s.shot_idx = snap_t[k]
    # infer 段如果比"推理 5 s"更长，多出来的就是判定后的复核/停稳 → 拆成 verify
    split: list[Seg] = []
    for s in segs:
        if s.kind == "infer" and s.shot_idx > 0:
            sh = shots[s.shot_idx - 1]
            if s.t1 > sh.t_decide + 1e-6:
                split.append(Seg(s.t0, sh.t_decide, s.p0, s.p0, "infer", shot_idx=s.shot_idx))
                split.append(Seg(sh.t_decide, s.t1, s.p1, s.p1, "verify"))
                continue
        split.append(s)
    segs = split

    # 动作段挂上"是哪张照片的决策"（动作起点 = 该照片的判定时刻）
    dec_t = {round(s.t_decide, 6): s.idx for s in shots}
    for s in segs:
        if s.kind in ("turn", "drive"):
            k = round(s.t0, 6)
            if k in dec_t:
                s.shot_idx = dec_t[k]

    # 末尾补一个零长 end 段：保证 t=t_end 时"阶段"显示"结束"而不是"推理 0.0s"
    if segs and segs[-1].kind != "end":
        pf = segs[-1].p1
        segs.append(Seg(res.t_s, res.t_s, pf, pf, "end"))

    # ---- 每张照片的决策内容（用与固件同一条式子重算，纯记录用）----
    for i, s in enumerate(shots):
        # 找出这张照片之后紧跟的动作
        nxt = None
        for (tt, x, y, yaw, tag) in res.path:
            if tt > s.t_decide + 1e-9 and tag in MOTION_TAG:
                nxt = tag
                break
        m = s.m
        p = params
        if m.has_blue:
            s.dtheta = m.e * p.gain
        s.action = _classify_action(s, shots, res, moves, params, nxt)

        # 填指令量 / 时长
        for mv in moves:
            if abs(mv.p0.yaw_deg - s.pose.yaw_deg) < 1e-9 and abs(mv.p0.x - s.pose.x) < 1e-9:
                s.move = mv
                break
        if s.action in ("TURN", "REDFIX", "BLINDFIX") and s.move is not None:
            s.dur_ms = s.move.dt * 1000.0
        if s.action == "DRIVE" and s.move is not None:
            s.dist_mm = s.move.cmd
            s.dur_ms = s.move.dt * 1000.0
        if s.action in ("TURN", "REDFIX", "BLINDFIX") and m.has_blue:
            s.dist_mm = None

    # ---- 稠密轨迹（给俯视图画线用）----
    poly = []
    for s in segs:
        n = max(2, int(s.dur / 0.02) + 1)
        for k in range(n):
            tt = s.t0 + s.dur * k / (n - 1)
            pp = s.pose_at(tt)
            poly.append((tt, pp.x, pp.y))
    poly.sort(key=lambda q: q[0])

    cam_true = Camera(params.h_true, params.pitch_true)
    cam_est = Camera(params.h_est, params.pitch_est)
    return Trace(params=params, cam_true=cam_true, cam_est=cam_est, pose0=pose0,
                 result=res, shots=shots, moves=moves, segs=segs, path=res.path,
                 poly=poly, name=name)


def _classify_action(s: Shot, shots, res, moves, params, nxt_tag) -> str:
    """这张照片导致了什么（用路径事件反推，而不是猜）。

    先看"后面紧跟的动作"——最后一张照片也可能触发一次前进然后撞上 8 张上限，
    那时它导致的动作是 DRIVE 而不是"失败"（失败是**跑完**才知道的）。
    """
    if nxt_tag == "DRIVE":
        return "DRIVE"
    if nxt_tag == "TURN":
        return "TURN"
    if nxt_tag == "REDFIX":
        return "REDFIX"
    if nxt_tag == "BLINDFIX":
        return "BLINDFIX"
    if s is shots[-1]:
        return "ENTER" if res.reason in ("enter_ok", "at_target") else "FAIL"
    return "RETRY"


def reason_text(res, params) -> str:
    r = res.reason
    if r == "enter_ok":
        return "判定成功：进区判据成立"
    return T("reason_" + r) if ("reason_" + r) in TXT else r


# =====================================================================
# 5. 帧时间表（把 5 s 推理压缩成几帧，运动段按实时）
# =====================================================================
def frame_times(tr: Trace, fps: int = FPS, n_infer: int = 8, n_hold: int = 2,
                n_verify: int = 4, n_end: int = 26):
    """返回 [(sim_t, 该帧属于哪一段)]。运动段实时，静止段压缩。"""
    out = []
    for s in tr.segs:
        if s.kind in ("turn", "drive"):
            n = max(2, int(round(s.dur * fps)))
            for k in range(n):
                out.append((s.t0 + s.dur * k / (n - 1), s))
        elif s.kind == "infer":
            for k in range(n_infer):
                out.append((s.t0 + s.dur * k / max(1, n_infer - 1), s))
        elif s.kind == "verify":
            for k in range(n_verify):
                out.append((s.t0 + s.dur * k / max(1, n_verify - 1), s))
        elif s.kind == "end":
            for k in range(n_end):
                out.append((s.t1, s))
        else:                                   # hold
            for k in range(n_hold):
                out.append((s.t0 + s.dur * k / max(1, n_hold - 1), s))
    return out


# =====================================================================
# 6. 俯视图
# =====================================================================
def _td_px(x, y):
    return (TD_X0 + x * TD_S, TD_Y0 + (G.FIELD_H - y) * TD_S)


def _td_pts(pts):
    return np.array([_td_px(x, y) for (x, y) in pts], dtype=np.float32)


def dashed_line(img, p0, p1, color, th=1, dash=6, gap=4, alpha=None):
    p0 = np.array(p0, float)
    p1 = np.array(p1, float)
    d = p1 - p0
    L = float(np.linalg.norm(d))
    if L < 1e-9:
        return
    u = d / L
    k = 0
    while k * (dash + gap) < L:
        a = p0 + u * (k * (dash + gap))
        b = a + u * dash
        if np.linalg.norm(b - p0) > L:
            b = p1
        cv2.line(img, (int(round(a[0])), int(round(a[1]))),
                 (int(round(b[0])), int(round(b[1]))), color, th, cv2.LINE_AA)
        k += 1


def dashed_rect(img, x0, y0, x1, y1, color, th=1, dash=6, gap=4):
    dashed_line(img, (x0, y0), (x1, y0), color, th, dash, gap)
    dashed_line(img, (x1, y0), (x1, y1), color, th, dash, gap)
    dashed_line(img, (x1, y1), (x0, y1), color, th, dash, gap)
    dashed_line(img, (x0, y1), (x0, y0), color, th, dash, gap)


def _fill_poly(img, pts, color_bgr, alpha):
    if pts is None or len(pts) < 3:
        return
    ov = img.copy()
    cv2.fillPoly(ov, [np.round(pts).astype(np.int32)], color_bgr)
    cv2.addWeighted(ov, alpha, img, 1.0 - alpha, 0, img)


def render_topdown(tr: Trace, t: float, ss: int = 2) -> np.ndarray:
    """俯视场地 640×720。ss=2 超采样后缩小，线更干净。"""
    w, h = PANEL_LEFT[2], PANEL_LEFT[3]
    S = TD_S * ss
    ox, oy = TD_X0 * ss, TD_Y0 * ss

    def P(x, y):
        return (ox + x * S, oy + (G.FIELD_H - y) * S)

    def PP(pts):
        return np.array([P(x, y) for (x, y) in pts], dtype=np.float32)

    img = np.zeros((h * ss, w * ss, 3), np.uint8)
    img[:] = B((18, 20, 25))

    # ---- 场地底 ----
    field = PP([(0, 0), (G.FIELD_W, 0), (G.FIELD_W, G.FIELD_H), (0, G.FIELD_H)])
    cv2.fillPoly(img, [np.round(field).astype(np.int32)], B(TD_ENTRY))
    # 判别区（y>750）稍亮，示意"垫子底"
    cv2.fillPoly(img, [np.round(PP([(0, G.PAD_Y0), (G.FIELD_W, G.PAD_Y0),
                                    (G.FIELD_W, G.FIELD_H), (0, G.FIELD_H)])).astype(np.int32)],
                 B((236, 236, 232)))
    # 红/蓝垫
    cv2.fillPoly(img, [np.round(PP(G.pad_quad(RED_RECT))).astype(np.int32)], B(TD_RED))
    cv2.fillPoly(img, [np.round(PP(G.pad_quad(BLUE_RECT))).astype(np.int32)], B(TD_BLUE))

    pose = tr.pose_at(t)
    cam = tr.cam_true

    # ---- 相机视野扇形（地面可见范围）----
    fov = fov_ground_poly(pose, cam)
    if fov is not None:
        _fill_poly(img, PP([tuple(q) for q in fov]), B(C_FOV), 0.22)
        slim = max(1, ss)
        cv2.polylines(img, [np.round(PP([tuple(q) for q in fov])).astype(np.int32)],
                      True, B((228, 176, 60)), slim, cv2.LINE_AA)

    # ---- 网格 / 线 ----
    for y in (750, 1000, 1250):
        cv2.line(img, tuple(np.round(P(0, y)).astype(int)),
                 tuple(np.round(P(G.FIELD_W, y)).astype(int)), B((205, 205, 200)), 1)
    for x in (250, 500, 1000, 1250):
        cv2.line(img, tuple(np.round(P(x, 0)).astype(int)),
                 tuple(np.round(P(x, G.FIELD_H)).astype(int)), B((205, 205, 200)), 1)

    # 分界线 y=750、x=750
    cv2.line(img, tuple(np.round(P(0, G.PAD_Y0)).astype(int)),
             tuple(np.round(P(G.FIELD_W, G.PAD_Y0)).astype(int)), B((90, 92, 96)), max(1, ss))
    cv2.line(img, tuple(np.round(P(G.SPLIT_X, G.PAD_Y0)).astype(int)),
             tuple(np.round(P(G.SPLIT_X, G.FIELD_H)).astype(int)), B((90, 92, 96)), max(1, ss))
    # R5 线 y=770
    dashed_line(img, P(0, G.R5_MIN_Y), P(G.FIELD_W, G.R5_MIN_Y), B((120, 120, 126)),
                max(1, ss // 2), 8 * ss, 6 * ss)

    # 起始框（虚线）
    x0, y0, x1, y1 = G.START_BOX
    dashed_rect(img, *P(x0, y1), *P(x1, y0), B((130, 132, 138)), max(1, ss), 7 * ss, 5 * ss)

    # 场地边框
    cv2.rectangle(img, tuple(np.round(P(0, G.FIELD_H)).astype(int)),
                  tuple(np.round(P(G.FIELD_W, 0)).astype(int)), B((25, 26, 30)), 2 * ss)

    # ---- 轨迹 ----
    pl = tr.poly_until(t)
    if len(pl) >= 2:
        cv2.polylines(img, [np.round(PP(pl)).astype(np.int32)], False, B(C_TRAJ), 2 * ss,
                      cv2.LINE_AA)
    # 拍照点
    for s in tr.shots:
        if s.t_snap > t + 1e-9:
            continue
        c = tuple(np.round(P(s.pose.x, s.pose.y)).astype(int))
        cv2.circle(img, c, 4 * ss, (255, 255, 255), -1, cv2.LINE_AA)
        cv2.circle(img, c, 4 * ss, B((20, 20, 20)), max(1, ss // 2), cv2.LINE_AA)

    # ---- 车 ----
    quad = PP(G.car_quad(pose))
    cv2.fillPoly(img, [np.round(quad).astype(np.int32)], B((28, 30, 38)))
    cv2.polylines(img, [np.round(quad).astype(np.int32)], True, B((255, 255, 255)),
                  2 * ss, cv2.LINE_AA)
    # 相机位置（车头前沿）
    cx, cy = pose.cam_xy
    cv2.circle(img, tuple(np.round(P(cx, cy)).astype(int)), 3 * ss, B((255, 240, 120)), -1,
               cv2.LINE_AA)

    # ---- 车头射线 / 到蓝区中心连线 / 夹角 ----
    hx, hy = pose.heading
    ray_len = 620.0
    p_head = (pose.x + hx * ray_len, pose.y + hy * ray_len)
    cv2.line(img, tuple(np.round(P(pose.x, pose.y)).astype(int)),
             tuple(np.round(P(*p_head)).astype(int)), B(C_HEAD), 2 * ss, cv2.LINE_AA)
    bcx = 0.5 * (BLUE_RECT[0] + BLUE_RECT[2])
    bcy = 0.5 * (BLUE_RECT[1] + BLUE_RECT[3])
    dashed_line(img, P(pose.x, pose.y), P(bcx, bcy), B(C_BEAR), max(1, ss), 7 * ss, 5 * ss)
    cv2.drawMarker(img, tuple(np.round(P(bcx, bcy)).astype(int)), B(C_BEAR),
                   cv2.MARKER_CROSS, 10 * ss, max(1, ss), cv2.LINE_AA)

    # 夹角弧 + 数字
    bearing = math.degrees(math.atan2(bcx - pose.x, bcy - pose.y))
    d_ang = wrap180(bearing - pose.yaw_deg)
    r_arc = 150.0
    if abs(d_ang) > 1.0:
        angs = [pose.yaw_deg + d_ang * k / 24.0 for k in range(25)]
        arc = [(pose.x + r_arc * math.sin(math.radians(a)),
                pose.y + r_arc * math.cos(math.radians(a))) for a in angs]
        cv2.polylines(img, [np.round(PP(arc)).astype(np.int32)], False,
                      B((235, 70, 70) if abs(d_ang) > 12 else C_OK), 2 * ss, cv2.LINE_AA)

    # ---- 缩小到面板尺寸 ----
    img = cv2.resize(img, (w, h), interpolation=cv2.INTER_AREA)

    # ---- 文字层 ----
    p = Painter(w, h)
    p.text(10, 8, T("title_td"), size=17, color=C_TXT, bold=True)
    p.text(w - 10, 10, "t=%.1f s" % t, size=15, color=C_CYAN, anchor="ra")

    # 区域名
    p.text(*_td_px(200, 1400), T("red"), size=16, color=(140, 30, 30), bold=True)
    p.text(*_td_px(1265, 1400), T("blue"), size=16, color=(20, 60, 130), bold=True)
    p.text(*_td_px(40, 60), T("entry"), size=15, color=(95, 95, 95))
    p.text(*_td_px(600, 100), T("startbox"), size=14, color=(110, 110, 115))
    p.text(*_td_px(G.FIELD_W - 8, G.R5_MIN_Y + 26), T("r5line"), size=12,
           color=(105, 105, 110), anchor="ra")

    # 车附近：夹角数字
    mx, my = _td_px(pose.x, pose.y)
    lab = "%s %.1f%s" % (T("true_angle"), d_ang, DEG)
    col = C_BAD if abs(d_ang) > 12 else C_OK
    bx = min(max(mx + 16, 6), w - 150)
    by = min(max(my + 10, 40), h - 34)
    p.text(bx, by, lab, size=14, color=col, bg=(20, 20, 26), bold=True)

    # 底部图例 / 读数
    y = TD_LEGEND_Y
    items = [(C_HEAD, T("heading")), (C_BEAR, T("bearing")), (C_FOV, T("fov")),
             (C_TRAJ, "traj")]
    x = 8
    for c, name in items:
        wlab = text_w(name, 13)
        cv2.line(img, (x, y + 9), (x + 20, y + 9), B(c), 3, cv2.LINE_AA)
        p.text(x + 25, y, name, size=13, color=C_DIM)
        x += 25 + wlab + 16
    p.text(8, y + 22, "%s (%.0f, %.0f)  yaw %+.1f%s   %s %+.1f%s   夹角 %+.1f%s" % (
        T("car_xy"), pose.x, pose.y, wrap180(pose.yaw_deg), DEG,
        T("bearing"), wrap180(bearing), DEG, d_ang, DEG),
        size=13, color=C_TXT)
    p.text(8, y + 40, "%s  |  %s" % (T("disc"), tr.name), size=12, color=(120, 122, 130))
    p.flush(img)
    return img


# =====================================================================
# 7. 第一人称（解析投影）
# =====================================================================
def render_fpv_raw(pose: Pose, cam: Camera) -> np.ndarray:
    """320×240 纯几何画面：地面 / 入口区 / 红蓝垫 / 场地边线 / 地平线。"""
    img = np.zeros((cam.img_h, cam.img_w, 3), np.uint8)
    img[:] = B(C_OUT)

    # 地平线以下先铺"场地外的地面"
    hz = horizon_row(cam)
    y_top = int(max(0, round(hz)))
    if y_top < cam.img_h:
        cv2.rectangle(img, (0, y_top), (cam.img_w - 1, cam.img_h - 1), B((44, 47, 54)), -1)

    layers = [
        ((0.0, 0.0, G.FIELD_W, G.FIELD_H), C_FIELD, 1.0),
        ((0.0, 0.0, G.FIELD_W, G.PAD_Y0), C_ENTRY, 0.55),
        (RED_RECT, C_RED, 0.62),
        (BLUE_RECT, C_BLUE, 0.62),
    ]
    for rect, col, alpha in layers:
        poly = rect_poly2d(pose, rect, cam)
        if poly is None:
            continue
        if alpha >= 1.0:
            cv2.fillPoly(img, [np.round(poly).astype(np.int32)], B(col))
        else:
            ov = img.copy()
            cv2.fillPoly(ov, [np.round(poly).astype(np.int32)], B(col))
            cv2.addWeighted(ov, alpha, img, 1.0 - alpha, 0, img)

    # 场地边线 + 分界线
    E = G.FIELD_W
    lines = [((0, 0), (E, 0)), ((E, 0), (E, E)), ((E, E), (0, E)), ((0, E), (0, 0)),
             ((0, G.PAD_Y0), (E, G.PAD_Y0)), ((G.SPLIT_X, G.PAD_Y0), (G.SPLIT_X, E))]
    for (a, b) in lines:
        seg = seg_visible(pose, cam, a, b)
        if seg is not None and len(seg) >= 2:
            cv2.polylines(img, [np.round(seg).astype(np.int32)], False, B((70, 72, 80)), 1,
                          cv2.LINE_AA)
    # 色垫近边加粗（btm 判据看的就是这条边）
    for rect in (BLUE_RECT, RED_RECT):
        seg = seg_visible(pose, cam, (rect[0], rect[1]), (rect[2], rect[1]))
        if seg is not None and len(seg) >= 2:
            cv2.polylines(img, [np.round(seg).astype(np.int32)], False, B((60, 60, 66)), 2,
                          cv2.LINE_AA)
    return img


def detect_of(pv, params) -> tuple[bool, float]:
    """按固件口径判"检不检得到"（几何侧，不含漏检随机）。返回 (可见, conf)。"""
    if pv is None:
        return False, 0.0
    if pv.vis_frac < params.det_min_frac:
        return False, 0.0
    if pv.w_px < params.det_min_px or pv.h_px < params.det_min_px:
        return False, 0.0
    return True, float(DM.conf_of_vis(pv.vis_frac, params))


def render_fpv(tr: Trace, t: float) -> np.ndarray:
    """640×480：320×240 几何图 ×2（最近邻，保留"相机像素"手感）+ 640 级标注。"""
    pose = tr.pose_at(t)
    cam = tr.cam_true
    small = render_fpv_raw(pose, cam)
    img = cv2.resize(small, (cam.img_w * 2, cam.img_h * 2), interpolation=cv2.INTER_NEAREST)
    SX = 2                                     # 小图 → 大图的倍数
    W, H = img.shape[1], img.shape[0]
    X0 = 30                                    # 左边留给 v 刻度条

    # ---- 视野外的地面：标一下（这段是 y>1500 的场地外，不是黑屏）----
    uv, ok = project_points(pose, cam, [(G.FIELD_W / 2.0, 2400.0)])
    if ok[0] and 0 <= uv[0][0] <= cam.img_w and 0 <= uv[0][1] <= cam.img_h:
        lx, ly = uv[0][0] * SX, uv[0][1] * SX

    # ---- 检测框（几何口径；推理段里用该张照片记录的框，和 HUD 数字一致）----
    shot = tr.shot_by_t(t)
    rec = {d.cls: d for d in shot.dets} if shot is not None else {}
    boxes = []
    for name, rect in (("blue", BLUE_RECT), ("red", RED_RECT)):
        pv = G.pad_view(pose, rect, cam, name)
        if pv is not None and name in rec:
            boxes.append((name, rec[name].bbox, rec[name].conf, pv.vis_frac, False))
        elif pv is not None:
            okd, conf = detect_of(pv, tr.params)
            dim = not okd and pv.vis_frac >= tr.params.det_min_frac
            boxes.append((name, pv.bbox, conf, pv.vis_frac, dim))

    for bx in boxes:
        name, bb, conf, vis, dim = bx
        col = B(C_CYAN) if name == "blue" else B((242, 156, 96))
        x0, y0, x1, y1 = [int(round(q * SX)) for q in bb]
        if dim:
            dashed_rect(img, x0, y0, x1, y1, B((170, 172, 178)), 1, 5, 4)
        else:
            cv2.rectangle(img, (x0, y0), (x1, y1), col, 2, cv2.LINE_AA)

    # ---- 色垫名字贴在可见区域左上角（"蓝区在画面哪一块"一眼可见）----
    tags_pad = []
    for name, rect in (("blue", BLUE_RECT), ("red", RED_RECT)):
        poly = rect_poly2d(pose, rect, cam)
        if poly is None:
            continue
        if G.poly_area([tuple(q) for q in poly]) < 0.02 * cam.img_w * cam.img_h:
            continue
        tx = max(X0 + 4, int(poly[:, 0].min() * SX) + 4)
        ty = max(26, int(poly[:, 1].min() * SX) + 24)
        tags_pad.append((name, tx, ty))

    # ---- e 箭头 + 中心十字 ----
    pv_blue = G.pad_view(pose, BLUE_RECT, cam, "blue")
    cx_img = cam.img_w / 2.0 * SX
    cy_img = cam.img_h / 2.0 * SX
    cv2.line(img, (int(cx_img) - 16, int(cy_img)), (int(cx_img) + 16, int(cy_img)),
             B((255, 255, 255)), 1, cv2.LINE_AA)
    cv2.line(img, (int(cx_img), int(cy_img) - 16), (int(cx_img), int(cy_img) + 16),
             B((255, 255, 255)), 1, cv2.LINE_AA)
    e_now, has_blue_now = 0.0, False
    arrow_row = None
    if pv_blue is not None:
        has_blue_now = True
        e_now = float(pv_blue.e)
        cx_b = pv_blue.cx * SX
        cy_b = 0.5 * (pv_blue.bbox[1] + pv_blue.bbox[3])
        arrow_row = float(np.clip(cy_b * SX, 60, H - 56))
        cv2.arrowedLine(img, (int(cx_img), int(arrow_row)), (int(cx_b), int(arrow_row)),
                        B((255, 176, 64)), 2, cv2.LINE_AA, tipLength=0.05)

    # ---- btm=0.95 判据线 & 地平线 ----
    y95 = int(round(0.95 * cam.img_h * SX))
    dashed_line(img, (X0, y95), (W, y95), B((255, 118, 118)), 1, 8, 6)
    hz = horizon_row(cam) * SX
    if 10 <= hz <= H - 10:
        dashed_line(img, (X0, hz), (W, hz), B((150, 200, 255)), 1, 10, 8)

    # ---- 文字层 ----
    p = Painter(W, H)
    p.text(8, 5, T("title_fpv"), size=15, color=C_TXT, bold=True)
    p.text(W - 8, 7, "320x240 x2", size=12, color=C_DIM, anchor="ra")

    # 左侧 v 刻度条（对应 report 的 top/btm 口径）
    p.text(2, 5, "v", size=12, color=(130, 140, 155), bold=True)
    for v in (0.25, 0.50, 0.75, 0.95):
        yy = int(v * cam.img_h * SX)
        p.text(2, yy - 6, "%.2f" % v, size=10,
               color=(255, 140, 140) if v >= 0.95 else (150, 162, 178), bg=(16, 18, 22))

    # 场地外 / 地平线
    if ok[0] and 0 <= uv[0][1] <= cam.img_h:
        p.text(max(X0, int(lx)), max(20, int(ly) - 8), T("outside"), size=12,
               color=(150, 156, 168), bg=(24, 26, 32))
    if 10 <= hz <= H - 14:
        p.text(W - 8, hz + 2, T("horizon"), size=11, color=(150, 200, 255),
               bg=(20, 20, 24), anchor="ra")
    p.text(X0 + 2, y95 - 16, "btm=0.95", size=12, color=(255, 140, 140), bg=(20, 20, 24))

    # 色垫名字（大字，压在色块左上角）
    for name, tx, ty in tags_pad:
        p.text(tx, ty, "%s %s" % (T(name), "(%s)" % (T("target") if name == "blue"
                                                    else T("distract"))),
               size=17, color=(255, 255, 255) if name == "blue" else (74, 34, 34),
               bg=None, anchor="la", bold=True, shadow=True)

    # 检测框标签
    for bx in boxes:
        name, bb, conf, vis, dim = bx
        col = C_CYAN if name == "blue" else (242, 156, 96)
        tag = "%s %.2f" % (T(name), conf) + ((" " + T("det_no")) if dim else "")
        x0, y0, x1, y1 = [int(round(q * SX)) for q in bb]
        yy = int(np.clip(y0 - 19, 24, H - 24))
        p.text(max(X0, x0 + 1), yy, tag, size=12,
               color=col if not dim else (180, 180, 185), bg=(14, 16, 20))
        if name == "blue" and not dim:
            p.text(max(X0, x0 + 1), int(np.clip(y1 - 17, 24, H - 22)),
                   "%s %.3f  %s %.3f" % (T("btm"), bb[3] / cam.img_h, T("area"),
                                         (bb[2] - bb[0]) * (bb[3] - bb[1]) / (cam.img_w * cam.img_h)),
                   size=11, color=(220, 235, 255), bg=(14, 16, 20))

    # e 读数（贴在箭头中点下方，避开色垫名字）
    if arrow_row is not None:
        mid = 0.5 * (cx_img + pv_blue.cx * SX)
        p.text(int(mid), int(arrow_row) + 6,
               "e = %+.3f%s" % (e_now, "" if shot is not None else " " + T("realtime")),
               size=16, color=(255, 176, 64), bg=(14, 16, 20), bold=True, anchor="ma")
    if not has_blue_now:
        p.text(W // 2, H // 2 - 4, T("no_blue"), size=20, color=(235, 235, 235),
               bg=(46, 24, 24), anchor="ma", bold=True)
        if not any(b[0] == "red" for b in boxes):
            p.text(W // 2, H // 2 + 26, T("no_red"), size=15, color=(220, 190, 190),
                   bg=(46, 24, 24), anchor="ma")
        p.text(W // 2, H // 2 + 58, T("fpv_note"), size=13, color=(175, 180, 190),
               bg=(26, 28, 34), anchor="ma")

    dth = e_now * tr.params.gain
    if has_blue_now:
        side = T("turn_right") if dth > 0 else T("turn_left")
        p.text(W - 8, H - 36,
               "%s %+.1f%s   (e x gain %.0f)" % (side, dth, DEG, tr.params.gain),
               size=14, color=(255, 210, 120), bg=(20, 20, 24), anchor="ra")
    p.text(X0 + 2, H - 16, T("disc2"), size=11, color=(150, 152, 160))
    p.text(W - 8, H - 16, "%s %.0f mm" % (T("nearblind"), G.near_blind_mm(cam)),
           size=11, color=(150, 152, 160), anchor="ra")
    p.flush(img)
    return img


# =====================================================================
# 8. HUD
# =====================================================================
def _phase_name(seg: Seg, t: float) -> tuple[str, tuple]:
    k = seg.kind
    if k == "infer":
        left = max(0.0, seg.t1 - t)
        return "%s %.1f s" % (T("phase_infer"), left), C_WARN
    if k == "turn":
        return T("phase_turn"), (255, 210, 120)
    if k == "drive":
        return T("phase_drive"), (140, 220, 250)
    if k == "verify":
        return T("phase_verify"), C_WARN
    if k == "end":
        left = seg.t1 - t
        if left > 0.2:                       # 判定成立后那 2 s 停稳
            return "%s %.1f s" % (T("phase_verify"), left), C_WARN
        return T("phase_end"), C_DIM
    return T("phase_hold"), C_DIM


def _yes(cond, txt, val=None, thr=None, fmt="%.3f"):
    mark = TICK if cond else CROSS
    return ("%s %s %s" % (txt, (fmt % val) if val is not None else "", mark),
            C_OK if cond else C_BAD)


def render_hud(tr: Trace, t: float, t_video: float = 0.0) -> np.ndarray:
    """640×240 信息带：每个关键节点的数字都摆出来。"""
    w, h = PANEL_HUD[2], PANEL_HUD[3]
    img = Image.new("RGB", (w, h), (16, 18, 23))
    d = ImageDraw.Draw(img)

    # 背景条 + 分隔线
    d.rectangle([0, 0, w, 30], fill=(30, 34, 44))
    for yy in (30, 56, 84, 112, 140, 168, 196):
        d.line([(6, yy), (w - 6, yy)], fill=(44, 48, 58), width=1)

    seg = tr.seg_at(t)
    decided, deciding = tr.shot_state_at(t)
    ph_txt, ph_col = _phase_name(seg, t)

    P = Painter(w, h)
    # ---------- 第 0 行：阶段 / 张数 / 累计 / 用时 ----------
    p = tr.params
    P.text(10, 5, ph_txt, size=19, color=ph_col, bold=True)
    n_sh = max(0, len([s for s in tr.shots if s.t_snap <= t + 1e-9]))
    P.text(268, 7, "%s %d/%d" % (T("shots"), n_sh, p.max_shots), size=16, color=C_TXT)
    cum = 0.0
    for s in tr.shots:
        if s.t_decide <= t + 1e-9 and s.action in ("TURN", "REDFIX", "BLINDFIX") \
                and s.move is not None:
            cum += s.move.cmd
    P.text(390, 7, "%s %+.1f%s" % (T("cum"), cum, DEG), size=16, color=C_TXT)
    P.text(542, 7, "%s %.1f s" % (T("tuse"), t), size=16, color=C_CYAN)

    # ---------- 第 1 行：本张测量 ----------
    cur = deciding if deciding is not None else decided
    if cur is not None:
        m = cur.m
        tag = "#%d" % cur.idx
        if deciding is not None and decided is None:
            tag += " " + T("not_yet")
        P.text(10, 34, "%s %s" % (T("this_shot"), tag), size=15, color=C_DIM)
        col = C_TXT if m.has_blue else C_BAD
        # 字段按实测字宽顺序排，绝不叠字
        x = 112
        if m.has_blue:
            fields = [("e=%+.3f" % m.e, col),
                      ("dθ=%+.1f%s" % (m.e * p.gain, DEG), col),
                      ("yest=%.0f" % m.yest, C_TXT),
                      ("btm=%.3f" % m.btm, C_TXT),
                      ("area=%.3f" % m.area, C_TXT),
                      ("top=%.3f" % m.top, C_DIM)]
        else:
            nd = [x.cls for x in cur.dets]
            fields = [("e=%+.3f" % m.e, col),
                      ("dθ=%+.1f%s" % (m.e * p.gain, DEG), col),
                      (T("no_blue"), C_BAD),
                      ("dets=%s" % (",".join(nd) if nd else "-"), C_DIM)]
        for txt, c in fields:
            P.text(x, 34, txt, size=15, color=c)
            x += text_w(txt, 15) + 12
    else:
        P.text(10, 34, "%s —" % T("this_shot"), size=15, color=C_DIM)

    # ---------- 第 2 行：决策 ----------
    if decided is not None:
        s = decided
        m = s.m
        a = s.action
        if a == "DRIVE":
            txt = "%s %s %.0f mm  %s %.0f ms" % (
                T("go"), T("dist"), s.dist_mm or 0.0, T("dur"), s.dur_ms or 0.0)
            col = (140, 220, 250)
        elif a in ("TURN", "REDFIX", "BLINDFIX"):
            side = T("turn_right") if s.dtheta > 0 else T("turn_left")
            amt = s.dtheta
            if a == "REDFIX":
                side, amt, txt_a = T("turn_right"), p.red_fix_deg, "RED"
                txt = "%s %s %.1f%s  %s %.0f ms" % (
                    side, txt_a, amt, DEG, T("dur"), s.dur_ms or 0.0)
            elif a == "BLINDFIX":
                txt = "%s %.0f%s (blind)  %s %.0f ms" % (
                    T("turn_left"), p.blind_fix_deg, DEG, T("dur"), s.dur_ms or 0.0)
            else:
                txt = "%s %+.1f%s  %s %.0f ms" % (side, abs(amt), DEG, T("dur"),
                                                  s.dur_ms or 0.0)
            col = (255, 210, 120)
        elif a == "ENTER":
            txt = "%s: %s" % (T("success"), reason_text(tr.result, p))
            col = C_OK
        elif a == "FAIL":
            txt = "%s: %s" % (T("failed"), reason_text(tr.result, p))
            col = C_BAD
        else:
            txt = a
            col = C_TXT
        P.text(10, 62, "%s: %s" % (T("decision"), txt), size=16, color=col, bold=True)
    else:
        P.text(10, 62, "%s: %s" % (T("decision"), T("not_yet")), size=15, color=C_DIM)

    # ---------- 第 3 行：进区判据三个数 vs 阈值 ----------
    if cur is not None and cur.m.has_blue:
        m = cur.m
        x = 10
        for txt, c in (
            _yes(m.btm >= p.enter_btm_min, "btm", m.btm, p.enter_btm_min),
            _yes(m.area >= p.enter_area_min, "area", m.area, p.enter_area_min),
            _yes(abs(m.e) <= p.enter_e_max, "|e|", abs(m.e), p.enter_e_max),
        ):
            P.text(x, 90, txt, size=15, color=c)
            x += 128
        ok = DM.enter_ok(tr.shots[cur.idx - 1].m, p)
        P.text(400, 90, "%s %s %s" % (T("entrycheck"), ARROW,
                                      T("enter_ok_short") if ok else T("not_enter")),
               size=15, color=C_OK if ok else C_BAD, bold=True)
        P.text(560, 90, "e_max=%.2f" % p.enter_e_max, size=13, color=C_DIM)
    elif cur is not None:
        P.text(10, 90, "%s: %s" % (T("entrycheck"), T("no_blue")), size=15, color=C_BAD)
    else:
        P.text(10, 90, "%s: —" % T("entrycheck"), size=15, color=C_DIM)

    # ---------- 第 4 行：动作实测（指令 vs 实际，进行中给实时进度）----------
    mv = seg.move
    pn = tr.pose_at(t)
    if mv is not None:
        if mv.kind == "turn":
            cur = wrap180(pn.yaw_deg - mv.p0.yaw_deg)
            tag = ("%s: %s %+.1f%s  " + T("actual_turn") + " %+.1f%s  (%.2f/%.2f s)") % (
                T("motion"), T("cmd"), mv.cmd, DEG, cur, DEG, t - seg.t0, mv.dt)
        else:
            cur = math.hypot(pn.x - mv.p0.x, pn.y - mv.p0.y)
            tag = ("%s: %s %.0f mm  " + T("actual_drive") + " %.0f mm  (%.2f/%.2f s)") % (
                T("motion"), T("dist"), mv.cmd, cur, t - seg.t0, mv.dt)
        P.text(10, 118, tag, size=15, color=C_TXT)
        P.text(560, 118, "(%+.0f,%+.0f)" % (pn.x - 750, pn.y - 250), size=13, color=C_DIM)
    else:
        done_mv = None
        for s2 in tr.segs:
            if s2.move is not None and s2.t1 <= t + 1e-9:
                done_mv = s2.move
        if done_mv is not None:
            err = done_mv.cmd - done_mv.achieved
            if done_mv.kind == "turn":
                txt = "%s: %s %+.1f%s  %s %+.1f%s  %s%+.1f%s  (%.2f s)" % (
                    T("last_move"), T("last_cmd_turn"), done_mv.cmd, DEG,
                    T("actual_turn"), done_mv.achieved, DEG, T("miss"), err, DEG, done_mv.dt)
            else:
                txt = "%s: %s %.0f mm  %s %.0f mm  %s %+.0f mm  (%.2f s)" % (
                    T("last_move"), T("last_cmd_drive"), done_mv.cmd,
                    T("actual_drive"), done_mv.achieved, T("miss"), err, done_mv.dt)
            P.text(10, 118, txt, size=15,
                   color=C_BAD if abs(err) > max(2.0, 0.05 * abs(done_mv.cmd)) else C_TXT)
        else:
            P.text(10, 118, "yaw %+.1f%s   align<=%.0f%s   gain=%.0f%s/e   ytarget=%.0f" % (
                wrap180(pn.yaw_deg), DEG, p.align_deg, DEG, p.gain, DEG, p.ytarget),
                size=14, color=C_DIM)

    # ---------- 第 5 行：结果 ----------
    done = t >= tr.t_end - 1e-9
    vtag = ("video %.1fs  %dfps" % (t_video, FPS)) if t_video >= 0 else "keyframe"
    if done:
        ok = bool(tr.result.success)
        col = C_OK if ok else C_BAD
        P.text(10, 146, "%s: %s  %s  %s=%d  %s=%.1f s  R5=%.0f%%" % (
            T("result"), T("success") if ok else T("failed"),
            reason_text(tr.result, p), T("shots"), tr.result.shots,
            T("tuse"), tr.result.t_s, tr.r5_frac * 100),
            size=16, color=col, bold=True)
        P.text(10, 172, "%s" % (T("r5ok") if tr.r5_frac > 0.5 else T("r5no")),
               size=14, color=C_OK if tr.r5_frac > 0.5 else C_BAD)
        P.text(10, 196,
               "%s=%s  h=%.0f  pitch=%.0f%s  mmps=%.0f  degps=%.0f  %s" % (
                   T("verdict"), "success" if ok else "fail", p.h_true, p.pitch_true, DEG,
                   p.mmps_true, p.degps_true, vtag),
               size=12, color=(120, 124, 134))
    else:
        P.text(10, 146, "%s: —" % T("result"), size=15, color=C_DIM)
        P.text(10, 172, "%s  |  %s %.0f  %s %.2f  align %s %.0f%s" % (
            tr.name, "ytarget", p.ytarget, "infer", p.infer_ms / 1000.0,
            "≤", p.align_deg, DEG), size=13, color=(120, 124, 134))
        P.text(10, 196, ("video %.1f s  /  " % t_video if t_video >= 0 else "")
               + "sim %.1f s   (推理段压缩显示)" % t, size=12, color=(120, 124, 134))

    # 直接合成到 PIL 图上（HUD 不透明，一次转换就够）
    if P.bb is not None:
        x0, y0, x1, y1 = P.bb
        sub = np.asarray(P.img)[y0:y1, x0:x1]
        a = sub[..., 3:4].astype(np.float32) / 255.0
        base = np.asarray(img).copy()
        rgb = sub[..., :3].astype(np.float32)
        roi = base[y0:y1, x0:x1].astype(np.float32)
        base[y0:y1, x0:x1] = (rgb * a + roi * (1.0 - a)).astype(np.uint8)
        img = Image.fromarray(base)
    return cv2.cvtColor(np.asarray(img), cv2.COLOR_RGB2BGR)


# =====================================================================
# 9. 合成一帧
# =====================================================================
def compose_frame(tr: Trace, t: float, t_video: float = 0.0) -> np.ndarray:
    canvas = np.zeros((H_TOTAL, W_TOTAL, 3), np.uint8)
    canvas[:] = (18, 20, 25)
    canvas[0:H_TOTAL, 0:640] = render_topdown(tr, t)
    canvas[0:480, 640:1280] = render_fpv(tr, t)
    canvas[480:720, 640:1280] = render_hud(tr, t, t_video)
    cv2.line(canvas, (640, 0), (640, H_TOTAL), (58, 60, 70), 1)
    cv2.line(canvas, (640, 480), (W_TOTAL, 480), (58, 60, 70), 1)
    return canvas


# =====================================================================
# 10. 视频输出（mp4v；不可用则退 PNG 序列 + GIF）
# =====================================================================
class VideoSink:
    """MP4 优先；编码器不可用时落 PNG 序列 + GIF。"""

    def __init__(self, path_mp4: str, fps: int = FPS, size=(W_TOTAL, H_TOTAL)):
        self.path = path_mp4
        self.fps = fps
        self.size = size
        self.mode = "mp4"
        self.n = 0
        self.kind = "mp4v"
        self._vw = cv2.VideoWriter(path_mp4, cv2.VideoWriter_fourcc(*"mp4v"), fps, size)
        if not self._vw.isOpened():
            self._vw.release()
            self.mode = "png"
            stem = os.path.splitext(path_mp4)[0]
            self.dir = stem + "_frames"
            os.makedirs(self.dir, exist_ok=True)
            self._files = []
        self.frames = []

    def write(self, frame: np.ndarray):
        if frame.shape[1] != self.size[0] or frame.shape[0] != self.size[1]:
            frame = cv2.resize(frame, self.size)
        if self.mode == "mp4":
            self._vw.write(frame)
        else:
            fn = os.path.join(self.dir, "f%05d.png" % self.n)
            cv2.imwrite(fn, frame)
            self._files.append(fn)
        self.n += 1

    def close(self) -> dict:
        info = dict(mode=self.mode, n_frames=self.n, fps=self.fps,
                    duration_s=self.n / float(self.fps), path=self.path)
        if self.mode == "mp4":
            self._vw.release()
            info["size_bytes"] = os.path.getsize(self.path) if os.path.exists(self.path) else 0
            if info["size_bytes"] == 0:
                info["mode"] = "failed"
        else:
            self._vw.release()
            gif = os.path.splitext(self.path)[0] + ".gif"
            try:
                fr = [Image.open(f).convert("RGB").resize((640, 360), Image.LANCZOS)
                      for f in self._files]
                fr[0].save(gif, save_all=True, append_images=fr[1:],
                           duration=int(1000 / self.fps), loop=0, optimize=True)
                info["gif"] = gif
                info["gif_bytes"] = os.path.getsize(gif)
            except Exception as e:
                info["gif_error"] = str(e)
        return info


def render_video(tr: Trace, out_mp4: str, fps: int = FPS, verbose: bool = True) -> dict:
    times = frame_times(tr, fps=fps)
    sink = VideoSink(out_mp4, fps=fps)
    nfr = len(times)
    for i, (t, _seg) in enumerate(times):
        sink.write(compose_frame(tr, t, t_video=i / float(fps)))
        if verbose and (i % 40 == 0 or i == nfr - 1):
            sys.stdout.write("\r    frame %d/%d  (t=%.1f s)   " % (i + 1, nfr, t))
            sys.stdout.flush()
    info = sink.close()
    if verbose:
        print("\r    -> %s  %d 帧  %.1f s  %.1f KB" % (
            os.path.basename(out_mp4), info["n_frames"], info["duration_s"],
            info.get("size_bytes", info.get("gif_bytes", 0)) / 1024.0))
    info["frame_times"] = [t for t, _ in times]
    return info


# =====================================================================
# 11. 关键帧
# =====================================================================
def pick_keyframes(tr: Trace) -> list:
    """6 个关键节点：起点 / 转向中 / 对准后 / 前进中 / 进区判定 / 成功或失败。

    通用兜底版（某些场景里"对准/前进"根本没发生过，会退化）。
    要精确控制请用 resolve_kf() 传规格。
    """
    kf = [("起点", 0.0)]
    turns = [s for s in tr.segs if s.kind == "turn"]
    drives = [s for s in tr.segs if s.kind == "drive"]
    aligned = None
    for s in tr.shots:
        if s.action == "DRIVE":
            aligned = s
            break
    entry = None
    for s in tr.shots:
        if s.action == "ENTER":
            entry = s
            break

    if turns:
        kf.append(("转向中", 0.5 * (turns[0].t0 + turns[0].t1)))
    else:
        kf.append(("转向中(无)", 0.0))
    if aligned is not None:
        kf.append(("对准后", aligned.t_decide))
    elif turns:
        kf.append(("仍未对准", turns[-1].t1))
    else:
        kf.append(("对准后(无)", 0.0))
    if drives:
        kf.append(("前进中", 0.5 * (drives[0].t0 + drives[0].t1)))
    else:
        kf.append(("前进中(未前进)", tr.t_end if not turns else turns[-1].t1))
    if entry is not None:
        kf.append(("进区判定", entry.t_decide))
    else:
        last = tr.shots[-1]
        kf.append(("失败判定", last.t_decide))
    kf.append(("成功" if tr.result.success else "失败", tr.t_end))
    return kf


def _resolve_spec(tr: Trace, spec: str) -> float:
    """把 "turn2:mid" / "drive1:mid" / "infer3:mid" / "decide2" / "end" 解析成时刻。"""
    spec = spec.strip()
    if spec in ("0", "start"):
        return 0.0
    if spec == "end":
        return tr.t_end
    where = "mid"
    if ":" in spec:
        spec, where = spec.split(":", 1)
    name, num = spec, ""
    i = 0
    while i < len(spec) and not spec[i].isdigit():
        i += 1
    name, num = spec[:i], spec[i:]
    idx = int(num) if num else 1
    if name == "decide":
        k = min(max(idx, 1), len(tr.shots)) - 1
        return tr.shots[k].t_decide
    kinds = {"turn": "turn", "drive": "drive", "infer": "infer"}
    if name in kinds:
        segs = [s for s in tr.segs if s.kind == kinds[name]]
        if not segs:
            return tr.t_end
        s = segs[min(max(idx, 1), len(segs)) - 1]
        return s.t1 if where == "end" else s.t0 + 0.5 * s.dur
    return tr.t_end


def resolve_kf(tr: Trace, specs: list) -> list:
    """specs = [{"label","slug","spec"}, ...] → [{"label","slug","t"}, ...]"""
    out = []
    for s in specs:
        t = float(np.clip(_resolve_spec(tr, s["spec"]), 0.0, tr.t_end))
        out.append(dict(label=s["label"], slug=s["slug"], t=t))
    return out


def keyframe_captions(tr: Trace, kfd: list | None = None) -> list:
    """每个关键帧下面的"数字行"（拼图里用，横排缩小后仍能读）。"""
    caps = []
    kf = [(k["label"], k["t"]) for k in kfd] if kfd else pick_keyframes(tr)
    for i, (lab, t) in enumerate(kf):
        seg = tr.seg_at(t)
        dec, ing = tr.shot_state_at(t)
        p = tr.pose_at(t)
        bits = ["t=%.2f s" % t]
        s = dec if dec is not None else ing
        if s is None and lab == "起点":
            s = tr.shots[0]
        if s is not None:
            bits.append("#%d" % s.idx)
            bits.append("e=%+.3f" % s.m.e)
            if s.m.has_blue:
                bits.append("btm=%.3f" % s.m.btm)
            if s.action == "DRIVE":
                bits.append("决策=前进 %.0fmm" % (s.dist_mm or 0.0))
            elif s.action == "TURN":
                bits.append("决策=转 %+.1f%s" % (s.dtheta, DEG))
            elif s.action in ("REDFIX", "BLINDFIX"):
                cmd = s.move.cmd if s.move is not None else 0.0
                bits.append("决策=%s %+.0f%s" % (
                    T("blind") if s.action == "BLINDFIX" else T("turn_right"), cmd, DEG))
            elif s.action == "ENTER":
                bits.append("决策=" + T("enter_ok_short"))
            elif s.action == "FAIL":
                bits.append("决策=" + T("bad"))
        mv = seg.move if seg.kind in ("turn", "drive") else None
        if mv is not None:
            if mv.kind == "turn":
                cur = wrap180(p.yaw_deg - mv.p0.yaw_deg)
                tot = wrap180(mv.p1.yaw_deg - mv.p0.yaw_deg)
                bits.append("转 %+.1f/%+.1f%s" % (cur, tot, DEG))
            else:
                cur = math.hypot(p.x - mv.p0.x, p.y - mv.p0.y)
                bits.append("走 %.0f/%.0fmm" % (cur, mv.achieved))
        if i == len(kf) - 1:
            bits.append("%d 张 %.1fs %s" % (tr.result.shots, tr.result.t_s,
                                            T("ok") if tr.result.success else T("bad")))
            bits.append("R5 %.0f%%" % (tr.r5_frac * 100))
        caps.append("  ".join([x for x in bits if x]))
    return caps


KF_SLUG = {"起点": "start", "转向中": "turn", "转向中(无)": "no_turn", "对准后": "aligned",
           "对准后(无)": "no_aligned", "仍未对准": "still_off", "前进中": "drive",
           "前进中(未前进)": "no_drive", "进区判定": "enter", "失败判定": "fail_decide",
           "成功": "success", "失败": "fail"}


def save_keyframes(tr: Trace, out_dir: str, prefix: str, kfd: list | None = None,
                   verbose: bool = True) -> list:
    """存 6 张全分辨率关键帧 PNG。kfd 由 resolve_kf() 给出，None 则用通用兜底。"""
    if kfd is None:
        kf = [(lab, t) for lab, t in pick_keyframes(tr)]
        slugs = [KF_SLUG.get(lab, "kf%d" % (i + 1)) for i, (lab, t) in enumerate(kf)]
    else:
        kf = [(k["label"], k["t"]) for k in kfd]
        slugs = [k.get("slug", "kf%d" % (i + 1)) for i, k in enumerate(kfd)]
    caps = keyframe_captions(tr, kfd)
    out = []
    for i, (lab, t) in enumerate(kf):
        img = compose_frame(tr, t, t_video=-1.0)
        slug = slugs[i]
        fn = os.path.join(out_dir, "%s_kf%d_%s.png" % (prefix, i + 1, slug))
        cv2.imwrite(fn, img)
        out.append(dict(label=lab, t=t, path=fn, slug=slug, sub=caps[i]))
        if verbose:
            print("    kf%d %-12s t=%6.2f s -> %s" % (i + 1, lab, t, os.path.basename(fn)))
    return out


def contact_sheet(kf: list, out_png: str, scale: float = 0.5) -> dict:
    """6 张关键帧横排 + 每格标题/数字（标题按拼图尺寸重画，缩小后仍能读）。"""
    cols = len(kf)
    cw, ch = int(W_TOTAL * scale), int(H_TOTAL * scale)
    pad, cap = 6, 54
    W = cols * (cw + pad) + pad
    H = ch + cap + 2 * pad
    sheet = np.zeros((H, W, 3), np.uint8)
    sheet[:] = (14, 16, 20)
    for i, k in enumerate(kf):
        im = cv2.imread(k["path"])
        if im is None:
            continue
        im = cv2.resize(im, (cw, ch), interpolation=cv2.INTER_AREA)
        x = pad + i * (cw + pad)
        y = pad + cap
        sheet[y:y + ch, x:x + cw] = im
        cv2.rectangle(sheet, (x - 1, y - 1), (x + cw, y + ch), (70, 74, 86), 1)
        P = Painter(W, H)
        P.text(x, pad - 2, "%d. %s" % (i + 1, k["label"]), size=19, color=(255, 255, 255),
               bold=True)
        P.text(x, pad + 22, k.get("sub", "t = %.1f s" % k["t"]), size=14, color=(150, 200, 230))
        P.flush(sheet)
    cv2.imwrite(out_png, sheet)
    return dict(path=out_png, w=W, h=H, cols=cols)


# =====================================================================
# 12. 自检
# =====================================================================
def selftest(verbose: bool = True) -> bool:
    ok = True

    def chk(name, cond, extra=""):
        nonlocal ok
        ok = ok and bool(cond)
        if verbose:
            print("  [%s] %s %s" % ("OK" if cond else "FAIL", name, extra))

    cam = Camera(250.0, 25.0)
    # ① 像素→地面 与 geometry.distance_of_row 同源
    errs = []
    for v in (200, 160, 120, 60):
        p = pixel_ground(Pose(750, 250, 0.0), cam, cam.img_w / 2.0, v)
        d = math.hypot(p[0] - 750, p[1] - 270.0)
        errs.append(abs(d - G.distance_of_row(cam, v / cam.img_h)))
    chk("pixel_ground 与 distance_of_row 一致", max(errs) < 1e-6, "max_err=%.2e" % max(errs))

    # ② 地平线行 与 far_visible 的几何关系
    hz = horizon_row(cam)
    chk("地平线在画面内(pitch25)", hz > -1 and hz < 5, "row=%.2f px" % hz)

    # ③ 视野多边形面积 = 地面可见范围（近似检查：近端边在 d_near 处）
    fov = fov_ground_poly(Pose(750, 250, 0.0), cam)
    chk("视野多边形裁到场地内", fov is not None and len(fov) >= 3,
        "n=%d" % (0 if fov is None else len(fov)))
    if fov is not None:
        p = Pose(750, 250, 0.0)
        cx, cy = p.cam_xy
        hx, hy = p.heading
        # 近端边垂直于车头、位于"相机前方 d_near"处 → 用前向投影量，不是欧氏距离
        dmin = min(q[0] * hx + q[1] * hy for q in fov) - (cx * hx + cy * hy)
        chk("视野近边≈近端盲区", abs(dmin - G.near_blind_mm(cam)) < 1.0,
            "%.2f vs %.1f mm" % (dmin, G.near_blind_mm(cam)))

    # ④ rect_poly2d 的 bbox 与 pad_view 一致（同一串函数，必须逐值相同）
    pv = G.pad_view(Pose(750, 250, 0.0), BLUE_RECT, cam, "blue")
    poly = rect_poly2d(Pose(750, 250, 0.0), BLUE_RECT, cam)
    bb = (float(poly[:, 0].min()), float(poly[:, 1].min()),
          float(poly[:, 0].max()), float(poly[:, 1].max()))
    dmax = max(abs(a - b) for a, b in zip(bb, pv.bbox))
    chk("rect_poly2d 的 bbox == pad_view.bbox", dmax < 1e-9, "max_diff=%.2e" % dmax)
    chk("起点蓝区 top=0.249（对上 report 表）", abs(pv.top - 0.2486) < 2e-3, "%.4f" % pv.top)

    # ⑤ 字体
    chk("中文字体", CJK, os.path.basename(find_cjk_font() or "-"))
    chk("箭头/对号字形", glyph_ok("→") and glyph_ok("√"), "%s %s" % (ARROW, TICK))

    # ⑥ 追踪器：跑一轮 normal，检查时间轴自洽
    p = replace(DM.SimParams(), pitch_true=25.0, pitch_est=25.0, ytarget=900.0, align_deg=11.0)
    tr = run_trace(Pose(750, 250, 0.0), p, seed=1, name="selftest")
    chk("trace 段首尾相接", all(abs(tr.segs[i].t1 - tr.segs[i + 1].t0) < 1e-6
                                for i in range(len(tr.segs) - 1)))
    chk("trace 覆盖 [0, t_end]", abs(tr.segs[0].t0) < 1e-9 and abs(tr.segs[-1].t1 - tr.t_end) < 1e-6,
        "t_end=%.2f" % tr.t_end)
    chk("照片数 == result.shots", len(tr.shots) == tr.result.shots,
        "%d vs %d" % (len(tr.shots), tr.result.shots))
    chk("决策时刻 = 快门 + 5 s", all(abs(s.t_decide - s.t_snap - 5.0) < 1e-6 for s in tr.shots))
    chk("动作都已挂到照片上", all(any(s.move is m for s in tr.shots) for m in tr.moves),
        "%d moves" % len(tr.moves))

    # ⑦ 帧 + 两种渲染都不崩
    for t in (0.0, tr.t_end * 0.5, tr.t_end):
        f = compose_frame(tr, t)
        chk("compose@%.1fs 尺寸" % t, f.shape == (H_TOTAL, W_TOTAL, 3), str(f.shape))
    return ok


# =====================================================================
# 13. main（只做自检 + 一张测试帧）
# =====================================================================
if __name__ == "__main__":
    print("=" * 66)
    print("viz.py 自检")
    print("=" * 66)
    allok = selftest()
    p = replace(DM.SimParams(), pitch_true=25.0, pitch_est=25.0, ytarget=900.0, align_deg=11.0)
    tr = run_trace(Pose(750, 250, 0.0), p, seed=1, name="demo_normal")
    for lab, t in pick_keyframes(tr):
        print("   kf %-10s t=%6.2f" % (lab, t))
    img = compose_frame(tr, 0.0)
    out = os.path.join(HERE, "_viz_frame_t0.png")
    cv2.imwrite(out, img)
    print("测试帧 ->", out)
    print("自检结果：", "全部通过" if allok else "有失败项")
