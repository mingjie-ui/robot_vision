# -*- coding: utf-8 -*-
"""区域二 · 纯几何仿真器 —— 针孔投影 / 可见性 / 近端盲区 / 定位反演

用途
----
1) 给"三拍"（拍→静止推理→动作→再拍）方案做**几何可行性扫描**：
   相机安装高度 h、光轴俯角 pitch 取多少，蓝区才既能"远看得到"又"近看得清"；
2) 给决策仿真 decision_sim.py 提供**解析检测**：按真实位姿把红/蓝垫投成检测框
   （bbox / e / top / btm / area），不跑真模型。

约定（与固件 esp32\\zone2_nav\\zone2_nav.ino 完全同构）
------------------------------------------------------
* 场地：x 向右 0..1500，y 向前 0..1500（入口边 y=0，车头初始朝 +y），z 向上。
* 车：38(宽) × 40(长) × 40(高)。相机装在**车头前沿**（距车心 +20 mm）、车体纵向中线，
  离地 h，光轴相对水平**下倾** pitch（pitch>0 = 向下看）。
* 画面 320×240，水平 FOV 65° → fx = (W/2)/tan(32.5°) = 251.15 px，方像素 fy = fx。
  固件里的 k = (h_img/w_img)·2·tan(FOV/2) = H/fy = 0.9556（vFOV≈51.1°）。
* 归一化行 v∈[0,1]：v = 0.5 + (Yc/Zc)/k —— 与固件 simDets()/estYFromTop() 同一条式子。

本文件全部是**推算**：几何是确定的（针孔模型 + 场地尺寸），不含任何模型实测。
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

# =====================================================================
# 0. 场地 / 车 / 相机 常数（单位 mm、deg）
# =====================================================================
FIELD_W = 1500.0
FIELD_H = 1500.0
SPLIT_Y = 750.0          # 入口区(y<750, 白) / 判别区(y>750) 分界
SPLIT_X = 750.0          # 左红(x<750) / 右蓝(x>750) 分界
PAD_Y0, PAD_Y1 = 750.0, 1500.0
RED_RECT = (0.0, PAD_Y0, 750.0, PAD_Y1)      # (x0, y0, x1, y1)
BLUE_RECT = (750.0, PAD_Y0, 1500.0, PAD_Y1)

START_BOX = (575.0, 75.0, 925.0, 425.0)      # 350×350，横向居中，(x0,y0,x1,y1)
START_CX = 0.5 * (START_BOX[0] + START_BOX[2])   # 750
START_CY = 0.5 * (START_BOX[1] + START_BOX[3])   # 250

CAR_L, CAR_W, CAR_H = 40.0, 38.0, 40.0       # 长(沿车头) / 宽 / 高
CAM_OFFSET = CAR_L / 2.0                     # 相机在车头前沿 → 距车心 20 mm

FOV_H_DEG = 65.0
IMG_W, IMG_H = 320, 240


# =====================================================================
# 1. 位姿 / 相机
# =====================================================================
@dataclass(frozen=True)
class Pose:
    """车体位姿：车体中心 (x, y)，车头相对 +y 的偏航角 yaw_deg（右正）。"""
    x: float
    y: float
    yaw_deg: float = 0.0

    @property
    def cam_xy(self) -> tuple[float, float]:
        """相机地面投影（装在车头前沿）。"""
        a = math.radians(self.yaw_deg)
        return (self.x + CAM_OFFSET * math.sin(a), self.y + CAM_OFFSET * math.cos(a))

    @property
    def heading(self) -> tuple[float, float]:
        a = math.radians(self.yaw_deg)
        return (math.sin(a), math.cos(a))


@dataclass(frozen=True)
class Camera:
    """针孔相机：离地 h、光轴俯角 pitch（>0 向下）、水平 FOV fov_h。"""
    h: float
    pitch_deg: float
    fov_h_deg: float = FOV_H_DEG
    img_w: int = IMG_W
    img_h: int = IMG_H

    @property
    def fx(self) -> float:
        return (self.img_w / 2.0) / math.tan(math.radians(self.fov_h_deg / 2.0))

    @property
    def fy(self) -> float:
        return self.fx                      # 方像素

    @property
    def k(self) -> float:
        """固件里的 k = (img_h/img_w)·2·tan(FOV/2) = img_h/fy。"""
        return self.img_h / self.fy

    @property
    def vfov_deg(self) -> float:
        """垂直 FOV（由方像素 + 宽高比推出）。"""
        return 2.0 * math.degrees(math.atan(self.k / 2.0))

    @property
    def half_fov_h(self) -> float:
        return self.fov_h_deg / 2.0


# =====================================================================
# 2. 投影（真实针孔）
# =====================================================================
def _cam_pos(pose: Pose) -> tuple[float, float]:
    return pose.cam_xy


def ground_to_cam(pose: Pose, cam: Camera, pts) -> np.ndarray:
    """地面点 (x,y,0) → 相机坐标 (Xc, Yc, Zc)。

    Zc = 沿光轴深度，Yc = 画面"向下"方向，Xc = 画面"向右"。
    与固件的 fwd/right 分解 + pitch 旋转完全一致。
    """
    p = np.asarray(pts, dtype=float).reshape(-1, 2)
    cx, cy = _cam_pos(pose)
    a = math.radians(pose.yaw_deg)
    ca, sa = math.cos(a), math.sin(a)
    dx = p[:, 0] - cx
    dy = p[:, 1] - cy
    fwd = dy * ca + dx * sa            # 沿车头
    rgt = dx * ca - dy * sa            # 横向（右正）
    pr = math.radians(cam.pitch_deg)
    cp, sp = math.cos(pr), math.sin(pr)
    Zc = fwd * cp + cam.h * sp
    Yc = -fwd * sp + cam.h * cp
    return np.stack([rgt, Yc, Zc], axis=1)


def project_cam(cam: Camera, P3: np.ndarray) -> np.ndarray:
    """相机坐标 → 像素坐标 (u, v)。要求 Zc>0。"""
    P3 = np.asarray(P3, dtype=float).reshape(-1, 3)
    u = cam.img_w / 2.0 + cam.fx * P3[:, 0] / P3[:, 2]
    v = cam.img_h / 2.0 + cam.fy * P3[:, 1] / P3[:, 2]
    return np.stack([u, v], axis=1)


def row_of_distance(cam: Camera, dist_mm: float) -> float:
    """地面正前方 dist_mm 处的点在画面里的归一化行 v（0=上边，1=下边）。

    与固件 top = 0.5 + tan(θ_far - pitch)/k 同式；dist<=0（相机脚下）返回 >1。
    """
    if dist_mm <= 1e-6:
        return 9.99
    th = math.degrees(math.atan2(cam.h, dist_mm))     # 该点的视线俯角
    return 0.5 + math.tan(math.radians(th - cam.pitch_deg)) / cam.k


def distance_of_row(cam: Camera, v_norm: float) -> float:
    """归一化行 v → 地面正前方距离（mm）；视线越过水平线则 inf。"""
    a = (v_norm - 0.5) * cam.k
    theta = math.degrees(math.atan(a)) + cam.pitch_deg
    if theta <= 0.05:
        return math.inf
    if theta >= 89.95:
        return 0.0
    return cam.h / math.tan(math.radians(theta))


def est_y_from_row(cam: Camera, top_ratio: float, edge_y: float = PAD_Y1) -> float:
    """固件 estYFromTop() 的推广：把色垫某条**已知物理边**所在行反推成"相机在场地上的 y"。

    y_est = edge_y - h/tan(atan((ratio-0.5)·k) + pitch)
    * edge_y = 1500（远边）+ ratio=top  → 固件原式；
    * edge_y =  750（近边）+ ratio=btm  → 用"近边"反推（对俯角误差敏感度低 ~5 倍，见报告）。
    视线越过地平线（俯角<=0.05°）→ 返回 -1e6（固件判"无效，不盲走"）。
    """
    u = (top_ratio - 0.5) * cam.k
    theta = math.degrees(math.atan(u)) + cam.pitch_deg
    if theta <= 0.05:
        return -1.0e6
    return edge_y - cam.h / math.tan(math.radians(theta))


# =====================================================================
# 3. 多边形裁剪（3D 深度裁剪 + 2D 画面裁剪），Sutherland–Hodgman
# =====================================================================
def _clip_generic(poly, inside, inter):
    out = []
    n = len(poly)
    for i in range(n):
        A, B = poly[i], poly[(i + 1) % n]
        ia, ib = inside(A), inside(B)
        if ia:
            out.append(A)
        if ia != ib:
            out.append(inter(A, B))
    return out


def clip_z(poly3, zmin: float = 2.0):
    """裁掉相机后方（Zc < zmin）的部分。zmin 取 2 mm 避免除零。"""
    if not poly3:
        return []

    def inside(P):
        return P[2] >= zmin

    def inter(A, B):
        t = (zmin - A[2]) / (B[2] - A[2])
        return (A[0] + t * (B[0] - A[0]), A[1] + t * (B[1] - A[1]), zmin)

    return _clip_generic(poly3, inside, inter)


def clip_rect(poly2, w: float, h: float):
    """裁到画面矩形 [0,w]×[0,h]。"""
    p = list(poly2)
    # keep_low=True → 保留 P[axis] >= lim；False → 保留 P[axis] <= lim
    for axis, lim, keep_low in ((0, 0.0, True), (0, w, False), (1, 0.0, True), (1, h, False)):
        if not p:
            return []

        def inside(P, axis=axis, lim=lim, keep_low=keep_low):
            return P[axis] >= lim if keep_low else P[axis] <= lim

        def inter(A, B, axis=axis, lim=lim):
            t = (lim - A[axis]) / (B[axis] - A[axis])
            return (A[0] + t * (B[0] - A[0]), A[1] + t * (B[1] - A[1]))

        p = _clip_generic(p, inside, inter)
    return p


def poly_area(poly) -> float:
    if len(poly) < 3:
        return 0.0
    s = 0.0
    for i in range(len(poly)):
        x0, y0 = poly[i][0], poly[i][1]
        x1, y1 = poly[(i + 1) % len(poly)][0], poly[(i + 1) % len(poly)][1]
        s += x0 * y1 - x1 * y0
    return abs(s) * 0.5


# =====================================================================
# 4. 一个色垫在画面里的可见性
# =====================================================================
@dataclass
class PadView:
    """一个色垫投到画面后的全部可测量量（与固件 Det 解码口径一致）。"""
    name: str
    vis_frac: float        # 真实可见像素占比（多边形面积 / 画面面积），被画面边界裁过
    area_bbox: float       # 检测框面积 / 画面面积 —— 固件里的 area
    bbox: tuple            # (x0, y0, x1, y1) 像素
    top: float             # bbox 顶边归一化行
    btm: float             # bbox 底边归一化行
    cx: float              # bbox 中心列
    e: float               # 横向偏差 (cx-W/2)/(W/2)
    clipped_top: bool      # 顶边是否被画面裁掉（→ 远边已出视场）
    clipped_btm: bool      # 底边是否被画面裁掉（→ 近边已在脚下）
    clipped_l: bool
    clipped_r: bool

    @property
    def w_px(self) -> float:
        return self.bbox[2] - self.bbox[0]

    @property
    def h_px(self) -> float:
        return self.bbox[3] - self.bbox[1]


def pad_quad(rect) -> list:
    x0, y0, x1, y1 = rect
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def pad_view(pose: Pose, rect, cam: Camera, name: str = "pad",
             zmin: float = 2.0) -> PadView | None:
    """把一个地面矩形色垫投到画面：真实的 3D 裁剪 + 2D 裁剪 + 多边形面积。"""
    P3 = ground_to_cam(pose, cam, pad_quad(rect))
    if float(P3[:, 2].max()) < zmin:          # 整块都在相机后方
        return None
    P3c = clip_z([tuple(p) for p in P3], zmin=zmin)
    if len(P3c) < 3:
        return None
    P2 = project_cam(cam, np.array(P3c, dtype=float))
    P2 = [tuple(p) for p in P2]
    clipped = clip_rect(P2, cam.img_w, cam.img_h)
    if len(clipped) < 3:
        return None
    a = poly_area(clipped)
    if a <= 1e-9:
        return None
    us = [p[0] for p in clipped]
    vs = [p[1] for p in clipped]
    x0, x1 = min(us), max(us)
    y0, y1 = min(vs), max(vs)
    eps = 1e-6
    return PadView(
        name=name,
        vis_frac=a / float(cam.img_w * cam.img_h),
        area_bbox=((x1 - x0) * (y1 - y0)) / float(cam.img_w * cam.img_h),
        bbox=(x0, y0, x1, y1),
        top=y0 / cam.img_h,
        btm=y1 / cam.img_h,
        cx=0.5 * (x0 + x1),
        e=(0.5 * (x0 + x1) - cam.img_w / 2.0) / (cam.img_w / 2.0),
        clipped_top=(y0 <= eps),
        clipped_btm=(y1 >= cam.img_h - eps),
        clipped_l=(x0 <= eps),
        clipped_r=(x1 >= cam.img_w - eps),
    )


# =====================================================================
# 5. 可见地面范围（近端盲区 / 远端极限）
# =====================================================================
def near_blind_mm(cam: Camera) -> float:
    """近端盲区：画面最下一行能看到的**最近地面距离**（距相机地面投影，mm）。

    d_near = h / tan(pitch + vFOV/2)；若 pitch+vFOV/2 >= 90°，脚下方可见 → 0。
    """
    beta = cam.vfov_deg / 2.0
    th = cam.pitch_deg + beta
    if th >= 89.95:
        return 0.0
    return cam.h / math.tan(math.radians(th))


def far_visible_mm(cam: Camera) -> float:
    """远端可视：画面最上一行对应的最远地面距离；地平线在画面内则 inf。"""
    beta = cam.vfov_deg / 2.0
    th = cam.pitch_deg - beta
    if th <= 0.05:
        return math.inf
    return cam.h / math.tan(math.radians(th))


def near_resolution_mm_per_px(cam: Camera) -> float:
    """画面最下一行处，1 像素对应多少 mm（地面距离的变化量）。越小越能判准近端边界。"""
    d1 = distance_of_row(cam, 1.0)
    d0 = distance_of_row(cam, 1.0 - 1.0 / cam.img_h)
    return abs(d1 - d0)


# =====================================================================
# 6. 车身俯视投影（R5 判据用）
# =====================================================================
def car_quad(pose: Pose, L: float = CAR_L, W: float = CAR_W) -> list:
    """车体俯视 38×40 矩形（随 yaw 旋转）的四个角点。"""
    a = math.radians(pose.yaw_deg)
    ca, sa = math.cos(a), math.sin(a)
    pts = []
    for dy, dx in ((L / 2, -W / 2), (L / 2, W / 2), (-L / 2, W / 2), (-L / 2, -W / 2)):
        # 沿车头偏移 dy、沿右侧偏移 dx
        pts.append((pose.x + dy * sa + dx * ca, pose.y + dy * ca - dx * sa))
    return pts


def r5_overlap(pose: Pose, rect=BLUE_RECT) -> float:
    """车身俯视投影落在蓝区内的比例（规则 R5 要 >0.5）。"""
    quad = car_quad(pose)
    a0 = poly_area(quad)
    if a0 <= 1e-9:
        return 0.0
    return _intersect_area(quad, rect) / a0


def _intersect_area(poly, rect) -> float:
    x0, y0, x1, y1 = rect
    p = list(poly)
    for axis, lim, keep_low in ((0, x0, True), (0, x1, False), (1, y0, True), (1, y1, False)):
        def inside(P, axis=axis, lim=lim, keep_low=keep_low):
            return P[axis] >= lim if keep_low else P[axis] <= lim

        def inter(A, B, axis=axis, lim=lim):
            t = (lim - A[axis]) / (B[axis] - A[axis])
            return (A[0] + t * (B[0] - A[0]), A[1] + t * (B[1] - A[1]))

        p = _clip_generic(p, inside, inter)
    return poly_area(p)


# =====================================================================
# 7. 几何扫描：h × pitch 网格
# =====================================================================
HS = (200.0, 225.0, 250.0, 275.0, 300.0)
PITCHES = (15.0, 18.0, 20.0, 22.0, 25.0, 28.0, 30.0, 32.0, 35.0, 38.0)

# 起点位姿：车在起始框中心，车头 +y
POSE_START = Pose(START_CX, START_CY, 0.0)
# 进区位姿："车头越过 y=750" → 车心 y=730（相机正好压在 y=750 线上），横向对准蓝区中心
POSE_ENTRY = Pose(0.5 * (BLUE_RECT[0] + BLUE_RECT[2]), SPLIT_Y - CAM_OFFSET, 0.0)

DET_MIN_FRAC = 0.02      # 可见像素占比低于这个 → 当"看不见"（解析检测的漏检判据）
DET_MIN_PX = 10.0        # 检测框任一边小于这个像素 → 当"看不见"
# R5 要求"车身俯视投影 >50% 在蓝区内"：车长 40、车心过 y=770 才成立
R5_MIN_Y = 770.0


def entry_ok(pv_blue: PadView | None, e_max: float = 0.30) -> bool:
    """固件的进区判据：btm>=0.95 且 area>=0.18 且 |e|<=0.30。"""
    if pv_blue is None:
        return False
    return pv_blue.btm >= 0.95 and pv_blue.area_bbox >= 0.18 and abs(pv_blue.e) <= e_max


def entry_window(cam: Camera, x: float = None, lo: float = 400.0, hi: float = 1500.0,
                 step: float = 5.0):
    """沿蓝区中线直行时，进区判据成立的**连续 y 区间**（车心 y）。"""
    if x is None:
        x = 0.5 * (BLUE_RECT[0] + BLUE_RECT[2])
    ys, ok = [], []
    y = lo
    while y <= hi + 1e-9:
        pv = pad_view(Pose(x, y, 0.0), BLUE_RECT, cam, "blue")
        ys.append(y)
        ok.append(entry_ok(pv))
        y += step
    # 取包含 y=850（想停的位置）的那一段；没有就取最长的一段
    best = None
    cur = []
    for yy, o in zip(ys, ok):
        if o:
            cur.append(yy)
        else:
            if len(cur) >= 2:
                best = cur if best is None or len(cur) > len(best) else best
            cur = []
    if len(cur) >= 2:
        best = cur if best is None or len(cur) > len(best) else best
    if not best:
        return None
    return (best[0], best[-1])


def geom_case(h: float, pitch: float) -> dict:
    """一个 (h, pitch) 组合的全部几何指标。"""
    cam = Camera(h, pitch)
    d_near = near_blind_mm(cam)
    d_far = far_visible_mm(cam)

    # --- 起点：能看到什么 ---
    pv_b = pad_view(POSE_START, BLUE_RECT, cam, "blue")
    pv_r = pad_view(POSE_START, RED_RECT, cam, "red")
    dist_1500 = PAD_Y1 - POSE_START.cam_xy[1]        # 起点相机 → 蓝区远边(y=1500)
    dist_750 = PAD_Y0 - POSE_START.cam_xy[1]         # 起点相机 → 蓝区近边(y=750)
    row_far = row_of_distance(cam, dist_1500)
    row_near = row_of_distance(cam, dist_750)
    yest = est_y_from_row(cam, pv_b.top) if pv_b else -1.0e6

    # --- 进区瞬间 ---
    pv_e = pad_view(POSE_ENTRY, BLUE_RECT, cam, "blue")
    win = entry_window(cam)

    # --- 俯角误差灵敏度：设定俯角偏 ±0.5° 时 yest 变多少（mm/deg）---
    #     机制：yest = edge - h/tan(θ_视线)，θ 依赖 pitch → dy/dθ = h/sin²θ
    if pv_b is not None:
        yp = est_y_from_row(Camera(h, pitch + 0.5), pv_b.top, PAD_Y1)
        ym = est_y_from_row(Camera(h, pitch - 0.5), pv_b.top, PAD_Y1)
        dy_far = abs(yp - ym)
        yp2 = est_y_from_row(Camera(h, pitch + 0.5), pv_b.btm, PAD_Y0)
        ym2 = est_y_from_row(Camera(h, pitch - 0.5), pv_b.btm, PAD_Y0)
        dy_near = abs(yp2 - ym2)
    else:
        dy_far = dy_near = float("nan")

    return dict(
        h=h, pitch=pitch,
        dy_per_deg_far=dy_far, dy_per_deg_near=dy_near,
        d_near=d_near, d_far=d_far,
        row_far=row_far, row_near=row_near,
        far_in_frame=(row_far >= 0.0 and row_far <= 1.0),
        start_vis=(pv_b.vis_frac if pv_b else 0.0),
        start_area=(pv_b.area_bbox if pv_b else 0.0),
        start_top=(pv_b.top if pv_b else 0.0),
        start_btm=(pv_b.btm if pv_b else 0.0),
        start_e=(pv_b.e if pv_b else 0.0),
        start_red_vis=(pv_r.vis_frac if pv_r else 0.0),
        yest_start=yest,
        yest_err=(yest - POSE_START.cam_xy[1]) if yest > -1e5 else float("nan"),
        entry_vis=(pv_e.vis_frac if pv_e else 0.0),
        entry_area=(pv_e.area_bbox if pv_e else 0.0),
        entry_btm=(pv_e.btm if pv_e else 0.0),
        entry_e=(pv_e.e if pv_e else 9.9),
        entry_ok=entry_ok(pv_e),
        entry_win=win,
        mm_per_px=near_resolution_mm_per_px(cam),
        det_ok=(pv_b is not None and pv_b.vis_frac >= DET_MIN_FRAC
                and pv_b.w_px >= DET_MIN_PX and pv_b.h_px >= DET_MIN_PX),
    )


def _fmt(v, nd=0):
    if v is None:
        return "—"
    if isinstance(v, float):
        if math.isinf(v):
            return "∞"
        return f"{v:.{nd}f}"
    return str(v)


def sweep(verbose: bool = True):
    rows = [geom_case(h, p) for h in HS for p in PITCHES]
    if verbose:
        hdr = (" h   pitch  d_near  d_far   far_in 起%  起top 起btm 进%  进btm 进ok  "
               "进区窗(mm)      mm/px  dy/d°(远边) dy/d°(近边)")
        print(hdr)
        print("-" * len(hdr))
        for r in rows:
            win = r["entry_win"]
            wtxt = f"{win[0]:.0f}~{win[1]:.0f}" if win else "—"
            print(f"{r['h']:4.0f} {r['pitch']:5.1f} {r['d_near']:7.0f} "
                  f"{_fmt(r['d_far']):>7} {('Y' if r['far_in_frame'] else 'n'):>5}  "
                  f"{r['start_vis']*100:4.1f} {r['start_top']:6.3f} {r['start_btm']:5.3f} "
                  f"{r['entry_area']*100:4.1f} {r['entry_btm']:5.3f} "
                  f"{('Y' if r['entry_ok'] else 'n'):>4}  {wtxt:<14} {r['mm_per_px']:5.2f}"
                  f" {r['dy_per_deg_far']:9.0f} {r['dy_per_deg_near']:10.0f}")
    return rows


# =====================================================================
# 8. 出图（pitch 为横轴）
# =====================================================================
def _setup_cjk():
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


def plot_sweep(rows: list, path: str, rec_lo: float = 22.0, rec_hi: float = 30.0,
               h_ref: float = 250.0):
    plt = _setup_cjk()
    fig, axes = plt.subplots(2, 2, figsize=(13.6, 9.2))
    hs = sorted({r["h"] for r in rows})
    cmap = plt.get_cmap("viridis")
    colors = {h: cmap(0.08 + 0.8 * i / max(1, len(hs) - 1)) for i, h in enumerate(hs)}
    far_start = PAD_Y1 - POSE_START.cam_xy[1]     # 起点相机 → 蓝区远边 1230
    near_start = PAD_Y0 - POSE_START.cam_xy[1]    # 起点相机 → 蓝区近边 480

    # ---- (a) 可见地面距离带 ----
    ax = axes[0][0]
    ax.axhspan(near_start, far_start, color="#a9c8e8", alpha=.35, zorder=0)
    ax.text(36.2, 900, "起点处\n蓝区占的\n地面区间", fontsize=7.5, ha="right", color="#123f6d")
    for h in hs:
        rr = sorted([r for r in rows if r["h"] == h], key=lambda r: r["pitch"])
        ps = [r["pitch"] for r in rr]
        dn = [r["d_near"] for r in rr]
        df = [min(r["d_far"], 3200.0) for r in rr]
        ax.plot(ps, dn, "-o", ms=3, lw=1.6, color=colors[h], label=f"h={h:.0f} 近端盲区")
        ax.plot(ps, df, "--", lw=1.2, color=colors[h], alpha=.75)
    ax.set_yscale("log")
    ax.set_ylim(80, 3600)
    ax.axhline(near_start, color="#123f6d", ls=":", lw=1)
    ax.axhline(far_start, color="#123f6d", ls=":", lw=1)
    ax.text(15.2, near_start * 1.06, "蓝区近边 480", fontsize=7, color="#123f6d")
    ax.text(15.2, far_start * 1.06, "蓝区远边 1230", fontsize=7, color="#123f6d")
    ax.axvspan(rec_lo, rec_hi, color="#2ca02c", alpha=.10, zorder=0)
    ax.set_xlabel("俯角 pitch (°)")
    ax.set_ylabel("距相机的地面距离 (mm，对数轴)")
    ax.set_title("(a) 可见距离带：实线=近端盲区，虚线=最远可视（封顶 3200=地平线在画面内）")
    ax.grid(alpha=.3, which="both")
    ax.legend(fontsize=7, ncol=2)
    ax.set_xlim(14, 39)

    # ---- (b) 起点画面占比 + 顶边行 ----
    ax = axes[0][1]
    ax2 = ax.twinx()
    for h in hs:
        rr = sorted([r for r in rows if r["h"] == h], key=lambda r: r["pitch"])
        ps = [r["pitch"] for r in rr]
        ax.plot(ps, [r["start_vis"] * 100 for r in rr], "-o", ms=3, lw=1.6, color=colors[h],
                label=f"h={h:.0f}")
        ax2.plot(ps, [r["start_top"] for r in rr], ":", lw=1.0, color=colors[h], alpha=.7)
    ax.axhline(DET_MIN_FRAC * 100, color="r", ls="--", lw=1)
    ax.text(30.0, 3.0, "解析检测漏检线 2%", fontsize=7, color="r")
    ax.axvspan(rec_lo, rec_hi, color="#2ca02c", alpha=.10)
    ax.set_xlabel("俯角 pitch (°)")
    ax.set_ylabel("蓝区占画面比例 (%)  ← 实线")
    ax2.set_ylabel("蓝区上边行 (0=顶, 1=底)  ← 点线")
    ax2.axhline(0.0, color="k", lw=.8)
    ax.set_ylim(0, 22)
    ax.set_title("(b) 起点画面占比（实线）与上边行（点线）；点线贴 0 = 远边已出视场")
    ax.grid(alpha=.3)
    ax.set_xlim(14, 39)
    ax.legend(fontsize=7, loc="upper right", title="实线 h=")

    # ---- (c) 进区面积 + 进区窗宽度 ----
    ax = axes[1][0]
    ax2 = ax.twinx()
    for h in hs:
        rr = sorted([r for r in rows if r["h"] == h], key=lambda r: r["pitch"])
        ps = [r["pitch"] for r in rr]
        ax.plot(ps, [r["entry_area"] * 100 for r in rr], "-o", ms=3, lw=1.6, color=colors[h],
                label=f"h={h:.0f}")
        w = [max(0.0, r["entry_win"][1] - R5_MIN_Y) if r["entry_win"] else 0.0 for r in rr]
        ax2.plot(ps, w, "--", lw=1.1, color=colors[h], alpha=.7)
    ax.axhline(18.0, color="r", ls="--", lw=1)
    ax.text(15.2, 21, "进区面积下限 0.18", fontsize=7, color="r")
    ax.axvspan(rec_lo, rec_hi, color="#2ca02c", alpha=.10)
    ax.set_xlabel("俯角 pitch (°)")
    ax.set_ylabel("车头越过 y=750 时蓝区面积 (%)  ← 实线")
    ax2.set_ylabel("进区窗在 R5 区内的可用深度 (mm)  ← 虚线")
    ax.set_ylim(0, 100)
    ax.set_title("(c) 进区瞬间面积（全部远大于阈值）+ R5 区内还能用多深的 y 窗")
    ax.grid(alpha=.3)
    ax.set_xlim(14, 39)
    ax.legend(fontsize=7, loc="lower right", title="实线 h=")

    # ---- (d) 近端分辨率 ----
    ax = axes[1][1]
    for h in hs:
        rr = sorted([r for r in rows if r["h"] == h], key=lambda r: r["pitch"])
        ax.plot([r["pitch"] for r in rr], [r["mm_per_px"] for r in rr], "-o", ms=3, lw=1.6,
                color=colors[h], label=f"h={h:.0f}")
    ax.axvspan(rec_lo, rec_hi, color="#2ca02c", alpha=.10)
    ax.set_xlabel("俯角 pitch (°)")
    ax.set_ylabel("1 像素对应的地面 mm（越小越准）")
    ax.set_title("(d) 近端分辨率（画面最下一行）")
    ax.grid(alpha=.3)
    ax.set_xlim(14, 39)
    ax.legend(fontsize=7, title="h=")

    fig.suptitle("区域二 相机高度 × 俯角 几何扫描（320×240, HFOV 65°, 真实针孔投影；绿带=推荐俯角区间）",
                 fontsize=12.5)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def write_csv(rows: list, path: str):
    keys = ["h", "pitch", "d_near", "d_far", "far_in_frame", "start_vis", "start_area",
            "start_top", "start_btm", "start_e", "yest_start", "yest_err", "entry_vis",
            "entry_area", "entry_btm", "entry_e", "entry_ok", "mm_per_px",
            "dy_per_deg_far", "dy_per_deg_near"]
    with open(path, "w", encoding="utf-8") as f:
        f.write(",".join(keys + ["entry_win_lo", "entry_win_hi"]) + "\n")
        for r in rows:
            win = r["entry_win"]
            vals = [r[k] for k in keys] + [win[0] if win else "", win[1] if win else ""]
            f.write(",".join(("%.4f" % v) if isinstance(v, float) else str(v) for v in vals) + "\n")


if __name__ == "__main__":
    rows = sweep()
    here = __file__.rsplit("\\", 1)[0]
    plot_sweep(rows, here + "\\fig_pitch_sweep.png")
    write_csv(rows, here + "\\geometry_table.csv")
    print("\n已写 fig_pitch_sweep.png / geometry_table.csv")

