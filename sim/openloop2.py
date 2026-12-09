# -*- coding: utf-8 -*-
"""区域二 · 单拍开环(S1)/验证修正(S2)/三拍逐步(S3) 可行性仿真 —— v2

================================================================
与上一版的唯一区别（也是全部区别）：**运动模型换对了**
================================================================
上一版把车当成「边走边转的弧线」（差速圆弧），把 转向 与 位移 耦合在一起：
转偏了会同时污染位置与朝向，「补一次航向」必然要绕一个弧。
本轮改为题目给定 / 固件约定的模型：

    L / R 命令 = **原地旋转**：ω = degps · arg/100    （位置严格不变）
    F   命令  = **直行**：     v = mmps · arg/100     （朝向严格不变）
    转向与前进完全解耦；控制 = 「给百分比 + 走时长」的开环计时。

由此得到两条新物理，后面所有结论都由它推出来：
  (a) 原地旋转不产生位移 ⇒ 航向误差只通过「后续直行方向」变成位置误差，
      量级 ≈ d·sin(δφ)；反过来，「修正航向」本身不花位置精度，只花时间。
  (b) 直行不改朝向 ⇒ 横向漂移是一段**纯平移**，不再与旋转堆叠成弧线；
      旋转打滑只改朝向、不改走过的距离 —— 两个误差源在数学上正交。

================================================================
数据来源声明（诚实标注）
================================================================
* 几何：`geometry.py`（26,441 B，针孔投影 + 真实 3D/2D 裁剪 + 盲区），**import，未改一个字节**。
* 定位精度：**直接引用** `THREE_STAGE_REPORT.md` 的实测 p95 常数，不重跑 980 张渲染：
      φ 0.19° / x 3.4 mm / y 6.0 mm   （|yaw|≤2°、场地内、974 张里的 156 张）
      分阶段：A+B y p95 7.9 / B(近边 H750) 3.7 / C(仅远边 H1500) 5.9，且 **C 阶段 x 不可观**
      解出率：y 92.3%、x 74.4%；相机 y>1290 后 H1500 贴画面底边、p95 达 727 mm
      yaw 退化（实测）：|yaw|=10° → y p95 53.5（未补偿）/ 19.7（用 V750 自估 yaw）
                        |yaw|=20° → y p95 97.4（未补偿）/ 48.4（自估）；自估 yaw sd 0.34~0.74°
* 车/场地：车 380(宽)×400(长) mm、相机在**车头最前缘**、h=250、pitch=25°、HFOV 65°、320×240。
* **假设参数（无实测，报告里必须当条件性前提）**：打滑率、直行横向漂移、地面摩擦/电池的速度波动。
* 纯离线：不碰板子 / COM4 / 固件。

CLI
---
    python openloop2.py --all                  # 全量重算（约 2 分钟）
    python openloop2.py --stage grid --n 200    # 只跑某一节
    python openloop2.py --stage figs            # 只用已有 result.json 重出图
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from dataclasses import dataclass, replace

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import geometry as G          # noqa: E402  （只 import，绝不修改）

OUT_DIR = os.path.join(HERE, "openloop2_out")

# =====================================================================
# 0. 场地 / 车 / 相机
# =====================================================================
FIELD_W = FIELD_H = 1500.0
BLUE_RECT = G.BLUE_RECT                    # (750, 750, 1500, 1500)
RED_RECT = G.RED_RECT

CAR_L, CAR_W = 400.0, 380.0                # 题目给定：400(长) × 380(宽) mm
CAM_OFF = CAR_L / 2.0                      # 相机在车头最前缘 → 距车心 200 mm
CAM = G.Camera(250.0, 25.0)                # 离地 250、俯角 25、HFOV 65、320×240
START_BOX = G.START_BOX                    # (575, 75, 925, 425)
TARGET = (1125.0, 1125.0)                  # 蓝区中心 —— 足迹余量最大点
SUCCESS_THR = 0.50                         # 规则：底盘投影 >50% 在蓝区内

# =====================================================================
# 1. 引用常数（三阶段定位实测，见文件头）
# =====================================================================
P95 = dict(phi=0.19, x=3.4, y=6.0, y_B=3.7, y_C=5.9)
K95 = 1.0 / 1.6449                         # p95 → σ（高斯）

# 实测 yaw 退化曲线（THREE_STAGE_REPORT.md）：(|yaw|°, y-p95 倍率)
YAW_F_Y = {True: [(2.0, 1.00), (10.0, 3.28), (20.0, 8.07)],     # 有 V750 自估 yaw
           False: [(2.0, 1.00), (10.0, 8.92), (20.0, 16.23)]}    # 无 V750（航向未补偿）
YAW_X_P95 = [(2.0, 3.4), (10.0, 5.2), (20.0, 17.7)]              # 实测 x-p95 vs |yaw|

# 观测量可用的几何门限（geometry 可见性 + 三阶段检测器量程）
MIN_NEAR_MM = 120.0        # 近边 H750 可见长度下限
MIN_FAR_MM = 100.0         # 远边 H1500 可见长度下限
MIN_V750_MM = 250.0        # 竖线 V750 可见长度下限（x 与 yaw 的唯一来源）
CAM_Y_MAX_SOLVE = 1290.0   # 相机 y 超过它 → H1500 贴画面底边，实测基本无解

# =====================================================================
# 2. 时间模型（一拍 5 s = 推理 2.1 s + 开销）
# =====================================================================
T_SHOT = 5.0
T_SETTLE = 0.30            # 每个运动段后的静定
T_STOP = 2.0               # 规则：停稳 2 s
T_TOTAL = 60.0
SHOT_BUDGET = 12
ARG_ROT = 70.0             # 原地旋转默认百分比
LAG_NOM = 0.100            # 起步延迟名义值（s），规划时补偿

ARG_MID = 55.0             # 「全程中速」
ARG_FAST, ARG_SLOW = 75.0, 35.0
SLOW_TAIL = 150.0          # 末段慢停覆盖的最后 mm


# =====================================================================
# 3. 位姿 / 足迹 / 可观测性
# =====================================================================
def P_(x, y, yaw=0.0):
    return G.Pose(float(x), float(y), float(yaw))


def wrap180(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


def pose_for_view(car: G.Pose, cam_off: float = CAM_OFF) -> G.Pose:
    """构造一个 Pose，使其 `cam_xy`（geometry 内部写死 CAM_OFFSET=20）落在真实相机地面投影上。

    相机装在车头最前缘（距车心 200 mm），而 geometry.Pose.cam_xy 按 20 mm 算，
    故把 Pose 前移差值。**不改 geometry.py**，只在调用投影前换一个等价 Pose。
    """
    a = math.radians(car.yaw_deg)
    d = cam_off - G.CAM_OFFSET
    return G.Pose(car.x + d * math.sin(a), car.y + d * math.cos(a), car.yaw_deg)


def cam_xy(car: G.Pose) -> tuple[float, float]:
    a = math.radians(car.yaw_deg)
    return (car.x + CAM_OFF * math.sin(a), car.y + CAM_OFF * math.cos(a))


def footprint_overlap(car: G.Pose, rect=BLUE_RECT) -> float:
    """车体 380×400 俯视矩形（随 yaw 旋转）落在蓝区内的面积比例 —— 规则 R5 判据。"""
    q = G.car_quad(car, L=CAR_L, W=CAR_W)
    a0 = G.poly_area(q)
    if a0 <= 1e-9:
        return 0.0
    return G._intersect_area(q, rect) / a0


# --- 三条线的可见长度：检测器真正能测到的东西 ---
_H750 = [(x, 750.0) for x in np.arange(750.0, 1501.0, 10.0)]
_H1500 = [(x, 1500.0) for x in np.arange(750.0, 1501.0, 10.0)]
_V750 = [(750.0, y) for y in np.arange(750.0, 1501.0, 10.0)]
_ALLPTS = np.array(_H750 + _H1500 + _V750, dtype=float)
_NP = len(_H750)
_SLICE = (slice(0, _NP), slice(_NP, 2 * _NP), slice(2 * _NP, 3 * _NP))


def line_vis(car: G.Pose, cam: G.Camera = CAM) -> tuple[float, float, float]:
    """把 H750 / H1500 / V750 三条线投到画面，返回各自**落在画面内的长度(mm)**。"""
    p3 = G.ground_to_cam(pose_for_view(car), cam, _ALLPTS)
    ok = p3[:, 2] > 5.0
    if int(ok.sum()) < 3:
        return 0.0, 0.0, 0.0
    P = np.zeros((len(_ALLPTS), 2))
    P[ok] = G.project_cam(cam, p3[ok])
    inb = (ok
           & (P[:, 0] >= 0.0) & (P[:, 0] <= cam.img_w)
           & (P[:, 1] >= 0.0) & (P[:, 1] <= cam.img_h))
    out = []
    for sl in _SLICE:
        L = 0.0
        for i in range(sl.start, sl.stop - 1):
            if inb[i] and inb[i + 1]:
                L += 10.0
        out.append(L)
    return out[0], out[1], out[2]


def _interp(x, pts):
    """pts=[(x0,y0),...] 单调 x 分段线性；超出末点按末段斜率外推。"""
    if x <= pts[0][0]:
        return pts[0][1]
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        if x <= x1:
            return y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    (x0, y0), (x1, y1) = pts[-2], pts[-1]
    return y1 + (y1 - y0) * (x - x1) / (x1 - x0)


def obs_class(car: G.Pose) -> dict:
    """一次拍摄能观测到什么 —— 完全由 geometry 的可见性 + 三阶段实测口径决定。

    返回 dict(det, y_ok, x_ok, phi_ok, sy, sx, sphi, near, far, v750, lab)
    lab ∈ {FULL, Y_ONLY, X_ONLY, BLIND}
    """
    pv = G.pad_view(pose_for_view(car), BLUE_RECT, CAM, "blue")
    if (pv is None or pv.vis_frac < G.DET_MIN_FRAC
            or pv.w_px < G.DET_MIN_PX or pv.h_px < G.DET_MIN_PX):
        return dict(det=False, y_ok=False, x_ok=False, phi_ok=False,
                    sy=None, sx=None, sphi=None, near=0.0, far=0.0, v750=0.0, lab="BLIND")
    near, far, v750 = line_vis(car)
    cy = cam_xy(car)[1]
    yaw = abs(wrap180(car.yaw_deg))

    y_near = near >= MIN_NEAR_MM
    y_far = (far >= MIN_FAR_MM) and (cy <= CAM_Y_MAX_SOLVE)
    y_ok = y_near or y_far
    v_ok = v750 >= MIN_V750_MM
    x_ok = v_ok
    phi_ok = v_ok

    if y_near:
        sy = P95["y_B"] * K95
    elif y_far:
        sy = P95["y"] * K95 * _interp(yaw, YAW_F_Y[v_ok])
    else:
        sy = None
    sx = (_interp(yaw, YAW_X_P95) * K95) if x_ok else None
    if phi_ok:
        sphi = (P95["phi"] * K95) if yaw <= 2.0 else (0.34 + 0.02 * max(0.0, yaw - 2.0))
    else:
        sphi = None

    lab = ("FULL" if (x_ok and y_ok) else
           "Y_ONLY" if y_ok else
           "X_ONLY" if x_ok else "BLIND")
    return dict(det=True, y_ok=y_ok, x_ok=x_ok, phi_ok=phi_ok, sy=sy, sx=sx, sphi=sphi,
                near=near, far=far, v750=v750, lab=lab)


# =====================================================================
# 4. 一次任务的参数（真值 + 车上以为的值）
# =====================================================================
@dataclass
class Case:
    start: G.Pose
    mmps_t: float          # 真实线速度 (mm/s @ arg=100)
    mmps_a: float          # 车上以为的
    degps_t: float         # 真实角速度 (deg/s @ arg=100)
    degps_a: float         # 车上以为的
    slip: float            # 原地旋转打滑率（实际转角/指令转角）
    rho: float             # 直行横向漂移 mm / 1000mm（带符号）
    sig_f: float           # 地面摩擦/电池导致的速度波动 σ（相对值）
    lag_bias: float        # 起步延迟的系统偏差 (s)

    @property
    def k_rot(self) -> float:
        """实际转角 / 指令转角 —— **唯一可观测的旋转通道**（degps 误差与打滑不可分辨）。"""
        return self.slip * self.degps_t / self.degps_a


def new_case(rng, mmps_t, degps_t, mmps_a=None, degps_a=None,
             slip=None, rho=None, sig_f=0.10, lag_amp=0.035,
             e_mmps=None, e_degps=None, e_rot=None, rho_res=None,
             start=None, yaw0=None) -> Case:
    """抽一个 case。e_* 给定时直接用它（相对误差），否则用 mmps_a/degps_a 或滑移等原始量。"""
    if start is None:
        x = rng.uniform(START_BOX[0], START_BOX[2])
        y = rng.uniform(START_BOX[1], START_BOX[3])
        yaw = rng.uniform(-2.0, 2.0) if yaw0 is None else yaw0
        start = P_(x, y, yaw)
    if mmps_a is None:
        e = rng.uniform(-e_mmps, e_mmps) if e_mmps else 0.0
        mmps_a = mmps_t * (1.0 + e)
    if degps_a is None:
        e = rng.uniform(-e_degps, e_degps) if e_degps else 0.0
        degps_a = degps_t * (1.0 + e)
    if slip is None:
        slip = 1.0 + (rng.uniform(-e_rot, e_rot) if e_rot else 0.0)
    if rho is None:
        sgn = 1.0 if rng.random() < 0.5 else -1.0
        mag = abs(rng.normal(0.0, rho_res)) if rho_res else 0.0
        rho = sgn * mag
    return Case(start=start, mmps_t=mmps_t, mmps_a=mmps_a, degps_t=degps_t, degps_a=degps_a,
                slip=slip, rho=rho, sig_f=sig_f, lag_bias=rng.uniform(-lag_amp, lag_amp))


# =====================================================================
# 5. 运动（正确模型：原地旋转 / 直行，解耦）
# =====================================================================
def leg_rot(car: G.Pose, dth_cmd: float, c: Case) -> tuple[G.Pose, float]:
    """原地旋转：位置严格不变，实际转角 = 指令 × k_rot。"""
    t = abs(dth_cmd) / (c.degps_a * ARG_ROT / 100.0) + T_SETTLE
    return P_(car.x, car.y, car.yaw_deg + dth_cmd * c.k_rot), t


def leg_drive(car: G.Pose, d_cmd: float, arg: float, c: Case, rng) -> tuple[G.Pose, float]:
    """直行：朝向严格不变；位移沿当前朝向，横向漂移是纯平移。"""
    v_a = c.mmps_a * arg / 100.0
    T = d_cmd / v_a + LAG_NOM
    lag_err = c.lag_bias + rng.uniform(-0.015, 0.015)
    v_t = c.mmps_t * arg / 100.0 * (1.0 + rng.normal(0.0, c.sig_f))
    d_act = v_t * (T - LAG_NOM - lag_err)
    lat = c.rho * d_act / 1000.0
    a = math.radians(car.yaw_deg)
    ca, sa = math.cos(a), math.sin(a)
    return (P_(car.x + d_act * sa + lat * ca, car.y + d_act * ca - lat * sa, car.yaw_deg),
            T + T_SETTLE)


# =====================================================================
# 6. 规划 / 估计 / 拍照
# =====================================================================
def plan_to(x: float, y: float, yaw: float, target=TARGET) -> tuple[float, float]:
    """从 (x,y,yaw) 到目标所需的 原地转角 与 直行距离。"""
    dx, dy = target[0] - x, target[1] - y
    return wrap180(math.degrees(math.atan2(dx, dy)) - yaw), math.hypot(dx, dy)


def take_shot(true: G.Pose, rng) -> tuple[dict, dict]:
    """拍一张 → 解算。只有几何上可观的量才更新，其余留空由航位推算补。"""
    q = obs_class(true)
    est = dict(x=true.x, y=true.y, phi=true.yaw_deg)
    if not q["det"]:
        return est, q
    if q["x_ok"]:
        est["x"] = true.x + rng.normal(0.0, q["sx"])
    if q["y_ok"]:
        est["y"] = true.y + rng.normal(0.0, q["sy"])
    if q["phi_ok"]:
        est["phi"] = wrap180(true.yaw_deg + rng.normal(0.0, q["sphi"]))
    return est, q


def merge(dr: dict, shot: dict, q: dict) -> dict:
    """把拍摄结果并进估计：可观的就用拍的，不可观的保留航位推算。"""
    out = dict(dr)
    if q.get("det"):
        for k, key in (("x_ok", "x"), ("y_ok", "y"), ("phi_ok", "phi")):
            if q[k]:
                out[key] = shot[key]
    return out


# =====================================================================
# 7. 三种方案
# =====================================================================
def _drive(car, d_cmd, c, rng, arg_mode="mid"):
    """一段直行。arg_mode='fast' → 远段 75% + 末段 35%（两段），'mid' → 全程 55%。"""
    if arg_mode != "fast" or d_cmd < 1.0:
        return leg_drive(car, d_cmd, ARG_MID, c, rng)
    d_slow = min(SLOW_TAIL, 0.25 * d_cmd)
    d_fast = d_cmd - d_slow
    t_all = 0.0
    if d_fast > 1e-6:
        car, t1 = leg_drive(car, d_fast, ARG_FAST, c, rng)
        t_all += t1
    car, t2 = leg_drive(car, d_slow, ARG_SLOW, c, rng)
    return car, t_all + t2


def run_mission(c, rng, verify_frac=None, policy="always", target=TARGET,
                speed="mid", thr=0.90, succ_thr=SUCCESS_THR, speed_fix=True):
    """一次完整任务。

    verify_frac = None       → S1：单拍开环，走完就停
    verify_frac = f ∈ [0,1]  → S2：直行到 f·d 处补拍验证 → 至多 1 次修正
    policy: always 有量测就重瞄 / never 不修（= S1 多花一张）
    speed_fix: 修正时顺带用「已走距离/指令距离」把 mmps 在线标一次（开环里唯一能救粗标定的动作）
    """
    rec = dict(shots=0, t=0.0, classes=[], corrected=False, verify=False,
               meas_ok=False, q1=None, q2=None, k_speed=1.0, fix=False)
    true = c.start

    # --- 第一拍：起点。蓝垫完整可见（|yaw|≤2° 声明工况）---
    est, q1 = take_shot(true, rng)
    rec["shots"] += 1
    rec["t"] += T_SHOT
    rec["q1"] = q1["lab"]
    rec["classes"].append(q1["lab"])

    dth, d = plan_to(est["x"], est["y"], est["phi"], target)
    dr = dict(est)
    true, t = leg_rot(true, dth, c)
    rec["t"] += t
    dr["phi"] = wrap180(dr["phi"] + dth * c.k_rot)      # 车上按指令记账
    rec["dth1"], rec["d1"] = dth, d
    p_rot = true                                        # 转完的位置（原地转，位置不变）

    if verify_frac is None:
        true, t = _drive(true, d, c, rng, speed)
        rec["t"] += t
    else:
        f = float(np.clip(verify_frac, 0.0, 1.0))
        if f > 1e-6:
            true, t = _drive(true, f * d, c, rng, speed)
            rec["t"] += t
            dr["x"] += f * d * math.sin(math.radians(dr["phi"]))
            dr["y"] += f * d * math.cos(math.radians(dr["phi"]))
        # --- 验证拍 ---
        est2, q2 = take_shot(true, rng)
        rec["shots"] += 1
        rec["t"] += T_SHOT
        rec["q2"] = q2["lab"]
        rec["classes"].append(q2["lab"])
        rec["verify"] = True
        rec["meas_ok"] = bool(q2["x_ok"] or q2["y_ok"] or q2["phi_ok"])
        fused = merge(dr, est2, q2)
        cc = c
        rem_dth, rem_d = 0.0, (1.0 - f) * d
        if rec["meas_ok"] and policy != "never":
            # (1) 在线重标 mmps：用「实际走了多远 / 指令走了多远」
            if speed_fix and f > 1e-6 and q2["x_ok"] and q2["y_ok"] and f * d > 50.0:
                aa = math.radians(fused["phi"])
                d_meas = (fused["x"] - p_rot.x) * math.sin(aa) + (fused["y"] - p_rot.y) * math.cos(aa)
                k = d_meas / (f * d)
                if 0.15 <= k <= 6.0:
                    rec["k_speed"] = float(k)
                    rec["fix"] = True
                    cc = replace(c, mmps_a=c.mmps_a * k)
            # (2) 重瞄：原地旋转不改变位置 ⇒ 修航向不花位置精度，只花时间
            rem_dth, rem_d = plan_to(fused["x"], fused["y"], fused["phi"], target)
            rec["corrected"] = True
        if rec["corrected"] and abs(rem_dth) > 1e-9:
            true, t = leg_rot(true, rem_dth, cc)
            rec["t"] += t
        true, t = _drive(true, rem_d, cc, rng, speed)
        rec["t"] += t

    rec["t"] += T_STOP
    rec["pose"] = true
    rec["ov"] = footprint_overlap(true)
    rec["ok"] = rec["ov"] >= succ_thr
    return rec


def run_s1(c, rng, **kw):
    return run_mission(c, rng, None, **kw)


def run_s2(c, rng, f=0.15, policy="always", **kw):
    return run_mission(c, rng, f, policy=policy, **kw)


def run_s3(c, rng, f1=0.15, target=TARGET, speed="mid", succ_thr=SUCCESS_THR):
    """S3：三拍逐步 —— 拍 →(原地转)→ 拍(验航向) →(走 f1·d)→ 拍(验位置+重标速度+修正) → 走 → 停。"""
    rec = dict(shots=0, t=0.0, classes=[], corrected=False, verify=True,
               meas_ok=False, q1=None, k_speed=1.0, fix=False)
    true = c.start
    est, q1 = take_shot(true, rng)
    rec["shots"] += 1; rec["t"] += T_SHOT
    rec["q1"] = q1["lab"]; rec["classes"].append(q1["lab"])

    dth, d = plan_to(est["x"], est["y"], est["phi"], target)
    dr = dict(est)
    true, t = leg_rot(true, dth, c); rec["t"] += t
    dr["phi"] = wrap180(dr["phi"] + dth * c.k_rot)
    p_rot = true

    # --- 第 2 拍：转完仍在原地（几何上唯一的 FULL 位置）→ 修航向 ---
    est2, q2 = take_shot(true, rng)
    rec["shots"] += 1; rec["t"] += T_SHOT
    rec["q2"] = q2["lab"]; rec["classes"].append(q2["lab"])
    fused = merge(dr, est2, q2)
    if q2["phi_ok"]:
        dth2, d = plan_to(fused["x"], fused["y"], fused["phi"], target)
        if abs(dth2) > 0.2:
            true, t = leg_rot(true, dth2, c); rec["t"] += t
            fused["phi"] = wrap180(fused["phi"] + dth2 * c.k_rot)
        p_rot = true
    # --- 走一段 ---
    true, t = _drive(true, f1 * d, c, rng, speed); rec["t"] += t
    drp = dict(x=fused["x"] + f1 * d * math.sin(math.radians(fused["phi"])),
               y=fused["y"] + f1 * d * math.cos(math.radians(fused["phi"])),
               phi=fused["phi"])
    # --- 第 3 拍：位置验证 + 重标速度 + 修正 ---
    est3, q3 = take_shot(true, rng)
    rec["shots"] += 1; rec["t"] += T_SHOT
    rec["classes"].append(q3["lab"])
    rec["q3"] = q3["lab"]
    fused3 = merge(drp, est3, q3)
    rec["meas_ok"] = bool(q3["x_ok"] or q3["y_ok"] or q3["phi_ok"])
    cc = c
    if rec["meas_ok"]:
        if f1 > 1e-6 and q3["x_ok"] and q3["y_ok"] and f1 * d > 50.0:
            aa = math.radians(fused3["phi"])
            d_meas = (fused3["x"] - p_rot.x) * math.sin(aa) + (fused3["y"] - p_rot.y) * math.cos(aa)
            k = d_meas / (f1 * d)
            if 0.15 <= k <= 6.0:
                rec["k_speed"] = float(k)
                rec["fix"] = True
                cc = replace(c, mmps_a=c.mmps_a * k)
        dth3, d3 = plan_to(fused3["x"], fused3["y"], fused3["phi"], target)
        if abs(dth3) > 0.2:
            true, t = leg_rot(true, dth3, cc); rec["t"] += t
        true, t = _drive(true, d3, cc, rng, speed); rec["t"] += t
        rec["corrected"] = True
    else:
        true, t = _drive(true, (1.0 - f1) * d, cc, rng, speed); rec["t"] += t

    rec["t"] += T_STOP
    rec["pose"] = true
    rec["ov"] = footprint_overlap(true)
    rec["ok"] = rec["ov"] >= succ_thr
    return rec


# ---------------------------------------------------------------------
# 7b. 修正基元（「到位再修」的能力边界）
# ---------------------------------------------------------------------
def prim_shift(c, rng, car, dx):
    """偏左/右 Δx → 右/左转 90° → 直行 |Δx| → 转回来。"""
    if abs(dx) < 1.0:
        return car, 0.0
    s = 1.0 if dx > 0 else -1.0
    t = 0.0
    car, tt = leg_rot(car, 90.0 * s, c); t += tt
    car, tt = leg_drive(car, abs(dx), ARG_SLOW, c, rng); t += tt
    car, tt = leg_rot(car, -90.0 * s, c); t += tt
    return car, t


def prim_fwd(c, rng, car, ddy):
    """纵深不足 → 直接直行补（沿当前朝向投影到 +y）。"""
    if abs(ddy) < 1.0:
        return car, 0.0
    ca = math.cos(math.radians(car.yaw_deg))
    return leg_drive(car, ddy / ca if abs(ca) > 0.2 else ddy, ARG_SLOW, c, rng)


def prim_back(c, rng, car, ddy):
    """纵深过头 → 转 180° → 走回来 → 再转 180°（无倒车）。"""
    if abs(ddy) < 1.0:
        return car, 0.0
    t = 0.0
    car, tt = leg_rot(car, 180.0, c); t += tt
    ca = math.cos(math.radians(car.yaw_deg))
    car, tt = leg_drive(car, abs(ddy) / max(0.2, abs(ca)), ARG_SLOW, c, rng); t += tt
    car, tt = leg_rot(car, 180.0, c); t += tt
    return car, t


# =====================================================================
# 8. 蒙特卡洛外壳
# =====================================================================
def _seed(i, base=20260214):
    return (base + 7919 * i) % (2 ** 31 - 1)


def run_mc(case_fn, scheme_fn, n, seed=1):
    out = []
    for i in range(n):
        rng = np.random.default_rng(_seed(i, seed))
        c = case_fn(rng)
        rng2 = np.random.default_rng(_seed(i, seed + 9999))
        out.append(scheme_fn(c, rng2))
    return out


def rate(recs):
    return sum(1 for r in recs if r["ok"]) / len(recs) if recs else float("nan")


# =====================================================================
# 9. 各节实验
# =====================================================================
MMPS_GRID = (300.0, 400.0, 500.0, 600.0, 800.0, 1000.0, 1200.0)
DEGPS_GRID = (20.0, 30.0, 40.0, 60.0, 80.0, 100.0, 120.0)
NOM_MMPS, NOM_DEGPS = 750.0, 70.0        # 无标定时车上用的「铭牌中值」


def sec_grid(n=400, calibrated=False, e_mmps=0.10, e_rot=0.05, rho_res=20.0,
             thr=SUCCESS_THR):
    """① mmps × degps 的 S1 达标率网格。

    calibrated=False：车上用铭牌中值 (750,70) → 「完全没标定」
    calibrated=True ：车上用标定后的值，残差 ±e_mmps / ±e_rot（旋转增益整体残差）
    """
    rows = []
    for mmps in MMPS_GRID:
        for degps in DEGPS_GRID:
            if calibrated:
                def case_fn(rng, mmps=mmps, degps=degps):
                    return new_case(rng, mmps, degps, e_mmps=e_mmps,
                                    slip=1.0 + rng.uniform(-e_rot, e_rot),
                                    rho=None, rho_res=rho_res, sig_f=0.10, lag_amp=0.035)
            else:
                def case_fn(rng, mmps=mmps, degps=degps):
                    return new_case(rng, mmps, degps, mmps_a=NOM_MMPS, degps_a=NOM_DEGPS,
                                    slip=rng.uniform(0.90, 1.00), rho=None, rho_res=40.0,
                                    sig_f=0.10, lag_amp=0.035)
            rr = run_mc(case_fn, lambda c, r: run_s1(c, r, succ_thr=thr), n,
                        seed=11 if not calibrated else 12)
            rows.append(dict(mmps=mmps, degps=degps, n=len(rr), rate=rate(rr),
                             t=float(np.mean([r["t"] for r in rr]))))
    return rows


def _cells():
    """② 用的 3×3 子网格：覆盖速度范围两端与中间，要求「整个范围都 ≥95%」。"""
    return [(m, d) for m in (300.0, 600.0, 1200.0) for d in (20.0, 60.0, 120.0)]


def sec_sens(n=300, thr=SUCCESS_THR):
    """② 各误差源单因子扫描 → 「标定要多准」。"""
    def mk(kind, val):
        def case_fn(rng, mmps=(300.0, 600.0, 1200.0)[0], degps=60.0):
            pass
        return case_fn

    def one(kind, val, cell, n):
        mmps, degps = cell

        def case_fn(rng):
            kw = dict(sig_f=0.10, lag_amp=0.035)
            base = dict(mmps_a=mmps, degps_a=degps, slip=1.0, rho=0.0)
            if kind == "mmps":
                return new_case(rng, mmps, degps, slip=1.0, rho=0.0, e_mmps=val, **kw)
            if kind == "degps":
                return new_case(rng, mmps, degps, slip=1.0, rho=0.0, e_degps=val, **kw)
            if kind == "rot":
                return new_case(rng, mmps, degps, slip=1.0 + rng.uniform(-val, val),
                                rho=0.0, **kw)
            if kind == "slip":
                return new_case(rng, mmps, degps, slip=val, rho=0.0, **kw)
            if kind == "drift":
                sgn = 1.0 if rng.random() < 0.5 else -1.0
                return new_case(rng, mmps, degps, slip=1.0, rho=sgn * val, **kw)
            if kind == "lag":
                return new_case(rng, mmps, degps, slip=1.0, rho=0.0, sig_f=0.10,
                                lag_amp=val / 1000.0)
            if kind == "fluct":
                return new_case(rng, mmps, degps, slip=1.0, rho=0.0, sig_f=val, lag_amp=0.0)
            raise ValueError(kind)
        rr = run_mc(case_fn, lambda c, r: run_s1(c, r, succ_thr=thr), n, seed=21)
        return rate(rr)

    specs = [("mmps", [0.0, 0.05, 0.10, 0.15, 0.20, 0.30, 0.40]),
             ("degps", [0.0, 0.05, 0.10, 0.20, 0.30, 0.40]),
             ("rot", [0.0, 0.02, 0.05, 0.08, 0.12, 0.20]),
             ("slip", [0.85, 0.90, 0.95, 0.98, 1.00, 1.02, 1.05]),
             ("drift", [0.0, 10.0, 20.0, 35.0, 50.0, 70.0, 100.0]),
             ("lag", [0.0, 15.0, 25.0, 50.0, 80.0]),
             ("fluct", [0.0, 0.05, 0.10, 0.15, 0.20])]
    out = {}
    for kind, vals in specs:
        rows = []
        for v in vals:
            rates = [one(kind, v, cell, n) for cell in _cells()]
            rows.append(dict(val=v, rate_min=min(rates), rate_max=max(rates),
                             rate_nom=one(kind, v, (600.0, 60.0), n),
                             per_cell=list(zip([c[0] for c in _cells()],
                                               [c[1] for c in _cells()], rates))))
        out[kind] = rows
        print("      %-6s ok" % kind)
    return out


def sec_budget(n=500):
    """① 误差预算：每个源**单独**打开时的最终位置偏差 p95（横向/纵深分开）。"""
    def run(**kw):
        def case_fn(rng):
            base = dict(slip=1.0, rho=0.0, sig_f=0.0, lag_amp=0.0)
            base.update(kw)
            return new_case(rng, 600.0, 60.0, **base)
        rr = run_mc(case_fn, lambda c, r: run_s1(c, r), n, seed=31)
        ex = np.array([r["pose"].x - TARGET[0] for r in rr])
        ey = np.array([r["pose"].y - TARGET[1] for r in rr])
        return dict(rate=rate(rr), ex_p95=float(np.percentile(np.abs(ex), 95)),
                    ey_p95=float(np.percentile(np.abs(ey), 95)),
                    ex_sd=float(ex.std()), ey_sd=float(ey.std()),
                    e2_p95=float(np.percentile(np.hypot(ex, ey), 95)))
    rows = []
    rows.append(dict(name="① 线速度标定 ±10%", **run(e_mmps=0.10)))
    rows.append(dict(name="② 角速度标定 ±20%", **run(e_degps=0.20)))
    rows.append(dict(name="③ 打滑率 0.95（当 1.0 用）", **run(slip=0.95)))
    rows.append(dict(name="④ 横向漂移 20 mm/1000", **run(rho=20.0)))
    rows.append(dict(name="⑤ 起步延迟 ±50 ms", **run(lag_amp=0.050)))
    rows.append(dict(name="⑥ 速度波动 σ10%", **run(sig_f=0.10)))
    rows.append(dict(name="全部叠加（标定 ±10% / 增益±5%）",
                     **run(e_mmps=0.10, slip=0.95, rho=20.0, sig_f=0.10, lag_amp=0.035)))
    # 参照：目标余量
    rows.append(dict(name="—— 参考：达标边界距目标", rate=0.0, ex_p95=375.0, ey_p95=375.0,
                     ex_sd=0.0, ey_sd=0.0, e2_p95=530.0))
    return rows


def _verify_frac_scan(n=400, floats=(0.0, 0.05, 0.10, 0.15, 0.20, 0.30, 0.50, 0.75, 0.95, 1.0)):
    """③ 验证拍放哪儿最有用：扫 f（走完 f·d 之后补拍）。用「未标定」场景，因为只有它还需要救。"""
    out = {}
    for kind in ("uncal", "cal10"):
        rows = []
        for f in floats:
            rr = run_mc(lambda rng, k=kind: scen_case(k, rng),
                        lambda c, r: run_s2(c, r, f=f), n, seed=41)
            cor = [r for r in rr if r["corrected"]]
            vf = [r for r in rr if r["verify"]]
            rows.append(dict(f=f, n=len(rr), rate=rate(rr),
                             meas_ok=float(np.mean([1.0 if r["meas_ok"] else 0.0 for r in vf])),
                             corr_rate=float(np.mean([1.0 if r["corrected"] else 0.0 for r in rr])),
                             corr_ok=rate(cor) if len(cor) >= 20 else float("nan"),
                             n_corr=len(cor),
                             shots=float(np.mean([r["shots"] for r in rr])),
                             t=float(np.mean([r["t"] for r in rr])),
                             n_fix=sum(1 for r in rr if r["fix"]),
                             k_med=float(np.median([r["k_speed"] for r in rr if r["fix"]] or [1.0])),
                             cls2={k: sum(1 for r in rr if r.get("q2") == k)
                                   for k in ("FULL", "Y_ONLY", "X_ONLY", "BLIND")},
                             cls1={k: sum(1 for r in rr if r.get("q1") == k)
                                   for k in ("FULL", "Y_ONLY", "X_ONLY", "BLIND")}))
        out[kind] = rows
        print("    %-6s 最优 f=%.2f (%.1f%%)" % (
            kind, max(rows, key=lambda r: r["rate"])["f"],
            max(r["rate"] for r in rows) * 100))
    return out


def _best_f(scan):
    rows = scan["uncal"]
    return max(rows, key=lambda r: r["rate"])["f"]


def _draw_speed(rng):
    """真车速度未知：题目给的范围 mmps∈[300,1200]、degps∈[20,120]。"""
    return rng.uniform(300.0, 1200.0), rng.uniform(20.0, 120.0)


def scen_case(kind, rng):
    m, d = _draw_speed(rng)
    if kind == "uncal":
        return new_case(rng, m, d, mmps_a=NOM_MMPS, degps_a=NOM_DEGPS,
                        slip=rng.uniform(0.85, 1.05), rho=None, rho_res=50.0,
                        sig_f=0.10, lag_amp=0.035)
    if kind == "cal10":
        return new_case(rng, m, d, e_mmps=0.10, slip=1.0 + rng.uniform(-0.05, 0.05),
                        rho=None, rho_res=20.0, sig_f=0.10, lag_amp=0.035)
    if kind == "cal5":
        return new_case(rng, m, d, e_mmps=0.05, slip=1.0 + rng.uniform(-0.02, 0.02),
                        rho=None, rho_res=10.0, sig_f=0.08, lag_amp=0.025)
    raise ValueError(kind)


SCEN = {"uncal": "未标定（车上只存铭牌 750/70）",
        "cal10": "已标定 ±10%，旋转增益 ±5%",
        "cal5": "已标定 ±5%，旋转增益 ±2%"}


def sec_crit(n=400, f_s2=0.15, thrs=(0.50, 0.75, 0.90, 0.99)):
    """判据灵敏度：达标阈值从题目的 50% 收紧到「基本完全在内」，结论会不会翻。"""
    out = []
    for th in thrs:
        for kind in ("uncal", "cal10"):
            row = dict(thr=th, scen=SCEN[kind])
            for sch, fn in (("S1", lambda c, r, th=th: run_s1(c, r, succ_thr=th)),
                            ("S2", lambda c, r, th=th: run_s2(c, r, f=f_s2, succ_thr=th)),
                            ("S3", lambda c, r, th=th: run_s3(c, r, f1=f_s2, succ_thr=th))):
                rr = run_mc(lambda rng: scen_case(kind, rng), fn, n,
                            seed=91 + int(th * 100))
                row[sch] = rate(rr)
                row[sch + "_t"] = float(np.mean([r["t"] for r in rr]))
            out.append(row)
        print("    thr=%.2f ok" % th)
    return out


def sec_schemes(n=500, f_s2=0.15):
    """③ S1 / S2 / S3 对比（同一批 case，配对比较）。"""
    out = {}
    for sname in SCEN:
        out[sname] = {}
        for sch, fn in (
                ("S1", lambda c, r: run_s1(c, r)),
                ("S2g", lambda c, r: run_s2(c, r, f=f_s2, speed_fix=False)),   # 只重瞄
                ("S2", lambda c, r: run_s2(c, r, f=f_s2, speed_fix=True)),     # 重瞄+重标速度
                ("S2w", lambda c, r: run_s2(c, r, f=1.0, speed_fix=True)),     # 到位再验
                ("S3", lambda c, r: run_s3(c, r, f1=f_s2))):
            rr = run_mc(lambda rng, k=sname: scen_case(k, rng), fn, n, seed=51)
            vf = [r for r in rr if r["verify"]]
            cor = [r for r in rr if r["corrected"]]
            out[sname][sch] = dict(
                n=len(rr), rate=rate(rr),
                shots=float(np.mean([r["shots"] for r in rr])),
                t_mean=float(np.mean([r["t"] for r in rr])),
                t_p95=float(np.percentile([r["t"] for r in rr], 95)),
                t_max=float(np.max([r["t"] for r in rr])),
                meas_ok=(float(np.mean([1.0 if r["meas_ok"] else 0.0 for r in vf])) if vf else None),
                corr_rate=float(np.mean([1.0 if r["corrected"] else 0.0 for r in rr])),
                corr_ok=rate(cor) if len(cor) >= 20 else float("nan"),
                n_corr=len(cor),
                n_fix=sum(1 for r in rr if r["fix"]),
                k_med=float(np.median([r["k_speed"] for r in rr if r["fix"]] or [1.0])),
                t_over=float(np.mean([r["t"] > T_TOTAL for r in rr])))
        print("    %-6s " % sname + "  ".join(
            "%s %.1f%%" % (k, out[sname][k]["rate"] * 100) for k in out[sname]))
    return out


def sec_fixrate(n=800, f=0.30):
    """「修正成功率」的配对口径：同一个 case、同一串随机数，S1 与 S2 各跑一次。

    rescue   = P(S2 达标 | S1 不达标)   ← 修正成功率（该救的救回来了多少）
    backfire = P(S2 不达标 | S1 达标)   ← 帮倒忙的比例（多走一段引入的方差）
    """
    out = []
    for kind in ("uncal", "cal10"):
        for nm, fn in (("S2", lambda c, r: run_s2(c, r, f=f)),
                       ("S2g", lambda c, r: run_s2(c, r, f=f, speed_fix=False))):
            rs1 = run_mc(lambda rng, k=kind: scen_case(k, rng), lambda c, r: run_s1(c, r),
                         n, seed=151)
            rs2 = run_mc(lambda rng, k=kind: scen_case(k, rng), fn, n, seed=151)
            fail1 = [j for j in range(n) if not rs1[j]["ok"]]
            pass1 = [j for j in range(n) if rs1[j]["ok"]]
            rescue = (sum(1 for j in fail1 if rs2[j]["ok"]) / len(fail1)) if fail1 else float("nan")
            back = (sum(1 for j in pass1 if not rs2[j]["ok"]) / len(pass1)) if pass1 else float("nan")
            row = dict(scen=kind, var=nm, f=f, n=n,
                       s1=rate(rs1), s2=rate(rs2),
                       n_fail1=len(fail1), n_bad1=len(fail1),
                       n_rescued=sum(1 for j in fail1 if rs2[j]["ok"]),
                       rescue=rescue, n_pass1=len(pass1), backfire=back)
            out.append(row)
            print("    %-6s %-3s S1 %.1f%% -> S2 %.1f%% | S1 失败 %d 例, 救回 %d (%.1f%%) | 帮倒忙 %.1f%%" % (
                kind, nm, row["s1"] * 100, row["s2"] * 100, len(fail1),
                row["n_rescued"], (rescue if rescue == rescue else -1) * 100,
                (back if back == back else -1) * 100))
    return out


def sec_prims(n=400, f_shot=1.0):
    """③ 修正基元成功率 + 时间代价。「到位再修」两种知识水平：
       truth = 误差精确已知（上界）；shot = 只拿到位后再拍一张的结果。"""
    def case_fn(rng):
        return scen_case("uncal", rng)
    runs = []
    for i in range(n):
        c = case_fn(np.random.default_rng(_seed(i, 61)))
        r = run_s1(c, np.random.default_rng(_seed(i, 62)))
        q = obs_class(r["pose"]) if f_shot >= 0.999 else obs_class(P_(NOM_MMPS, 0))
        rng = np.random.default_rng(_seed(i, 63))
        ex_t, ey_t = r["pose"].x - TARGET[0], r["pose"].y - TARGET[1]
        dx_s = r["pose"].x + rng.normal(0, q["sx"]) if q["x_ok"] else None
        dy_s = r["pose"].y + rng.normal(0, q["sy"]) if q["y_ok"] else None
        runs.append(dict(c=c, r=r, q=q, ex=ex_t, ey=ey_t,
                         ex_s=(dx_s - TARGET[0]) if dx_s is not None else None,
                         ey_s=(dy_s - TARGET[1]) if dy_s is not None else None))
    out = dict(base_rate=rate([x["r"] for x in runs]),
               ex_p95=float(np.percentile(np.abs([x["ex"] for x in runs]), 95)),
               ey_p95=float(np.percentile(np.abs([x["ey"] for x in runs]), 95)),
               ex_mean=float(np.mean(np.abs([x["ex"] for x in runs]))),
               ey_mean=float(np.mean(np.abs([x["ey"] for x in runs]))),
               meas_ok=float(np.mean([1.0 if (x["q"]["x_ok"] or x["q"]["y_ok"]) else 0.0
                                      for x in runs])),
               cls={k: sum(1 for x in runs if x["q"]["lab"] == k)
                    for k in ("FULL", "Y_ONLY", "X_ONLY", "BLIND")})
    for tag in ("truth", "shot"):
        out[tag] = {}
        for prim in ("reaim", "shift", "fwd", "back"):
            nok, ts, nvalid = 0, [], 0
            for j, x in enumerate(runs):
                c, car = x["c"], x["r"]["pose"]
                if tag == "truth":
                    ex, ey, known = x["ex"], x["ey"], True
                else:
                    ex = x["ex_s"] if x["ex_s"] is not None else 0.0
                    ey = x["ey_s"] if x["ey_s"] is not None else 0.0
                    known = (x["ex_s"] is not None) or (x["ey_s"] is not None)
                t0 = 0.0
                rng = np.random.default_rng(_seed(j, 64))
                if prim == "reaim":
                    if known:
                        dth, dd = plan_to(car.x - ex, car.y - ey, car.yaw_deg)
                        car, t0 = leg_rot(car, dth, c)
                        car, tt = _drive(car, dd, c, rng); t0 += tt
                elif prim == "shift":
                    car, t0 = prim_shift(c, rng, car, -ex if known else 0.0)
                elif prim == "fwd":
                    car, t0 = prim_fwd(c, rng, car, -ey if known else 0.0)
                elif prim == "back":
                    car, t0 = prim_back(c, rng, car, -ey if known else 0.0)
                nvalid += 1
                if footprint_overlap(car) >= SUCCESS_THR:
                    nok += 1
                ts.append(t0)
            out[tag][prim] = dict(rate=nok / nvalid, t_mean=float(np.mean(ts)),
                                  t_p95=float(np.percentile(ts, 95)), n=nvalid)
    return out


def sec_speed(n=500):
    """④ 速度策略对比 + 时间预算。"""
    def case_fn(rng):
        return new_case(rng, NOM_MMPS, NOM_DEGPS, e_mmps=0.10,
                        slip=1.0 + rng.uniform(-0.10, 0.10), rho=None, rho_res=20.0,
                        sig_f=0.10, lag_amp=0.035)
    out = {}
    for tag, mode in (("mid", "mid"), ("fast", "fast")):
        rr = run_mc(case_fn, lambda c, r, m=mode: run_s1(c, r, speed=m), n, seed=71)
        out[tag] = dict(rate=rate(rr), t_mean=float(np.mean([r["t"] for r in rr])),
                        ov_mean=float(np.mean([r["ov"] for r in rr])),
                        ov_p05=float(np.percentile([r["ov"] for r in rr], 5)))
    out["budget"] = {}
    for mmps in MMPS_GRID:
        for sch, fn in (("S1", lambda c, r: run_s1(c, r)),
                        ("S2", lambda c, r: run_s2(c, r, f=0.15)),
                        ("S3", lambda c, r: run_s3(c, r, f1=0.15))):
            def cf(rng, mmps=mmps):
                return new_case(rng, mmps, 60.0, e_mmps=0.05, slip=1.0, rho=0.0,
                                sig_f=0.05, lag_amp=0.02)
            rr = run_mc(cf, fn, 120, seed=72)
            out["budget"].setdefault(str(mmps), {})[sch] = dict(
                t_mean=float(np.mean([r["t"] for r in rr])),
                t_max=float(np.max([r["t"] for r in rr])),
                shots=float(np.mean([r["shots"] for r in rr])))
    return out


def sec_postcal(n=350):
    """⑤ 实测 mmps/degps 之后的期望达标率。"""
    combos = [(300.0, 20.0), (300.0, 60.0), (500.0, 60.0), (500.0, 100.0),
              (800.0, 60.0), (800.0, 120.0), (1200.0, 120.0), (1200.0, 40.0)]
    levels = [("良 ±5% / 增益±5%", 0.05, 0.05, 10.0),
              ("中 ±10% / 增益±10%", 0.10, 0.10, 20.0),
              ("差 ±20% / 增益±20%", 0.20, 0.20, 50.0)]
    out = []
    for lname, em, er, rres in levels:
        for (mmps, degps) in combos:
            def case_fn(rng, mmps=mmps, degps=degps, em=em, er=er, rres=rres):
                return new_case(rng, mmps, degps, e_mmps=em,
                                slip=1.0 + rng.uniform(-er, er), rho=None, rho_res=rres,
                                sig_f=0.10, lag_amp=0.035)
            row = dict(level=lname, mmps=mmps, degps=degps)
            for sch, fn in (("S1", lambda c, r: run_s1(c, r)),
                            ("S2", lambda c, r: run_s2(c, r, f=0.15)),
                            ("S3", lambda c, r: run_s3(c, r, f1=0.15))):
                rr = run_mc(case_fn, fn, n, seed=81)
                row[sch] = rate(rr)
                row[sch + "_t"] = float(np.mean([r["t"] for r in rr]))
            out.append(row)
        print("    %s ok" % lname)
    return out


def sec_obsmap(nx=41, ny=41):
    """③ 补充：验证拍在场地各点能不能用（给图）。"""
    xs = np.linspace(600.0, 1450.0, nx)
    ys = np.linspace(200.0, 1400.0, ny)
    code = {"BLIND": 0, "Y_ONLY": 1, "X_ONLY": 2, "FULL": 3}
    grid = np.zeros((ny, nx), dtype=int)
    for j, y in enumerate(ys):
        for i, x in enumerate(xs):
            best = 0
            for yaw in (0.0, 23.2, 45.0, 90.0):
                q = obs_class(P_(x, y, yaw))
                if q["det"]:
                    best = max(best, code.get(q["lab"], 0))
            grid[j, i] = best
    return dict(xs=list(map(float, xs)), ys=list(map(float, ys)), grid=grid.tolist())


# =====================================================================
# 10. 出图（matplotlib 画图 + PIL/msyh.ttc 写中文图注）
# =====================================================================
def _plt():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager as fm
    msyh = r"C:\Windows\Fonts\msyh.ttc"
    if os.path.exists(msyh):
        try:
            fm.fontManager.addfont(msyh)
        except Exception:
            pass
    for name in ("Microsoft YaHei", "SimHei", "DejaVu Sans"):
        if any(name.lower() in f.name.lower() for f in fm.fontManager.ttflist):
            plt.rcParams["font.sans-serif"] = [name, "DejaVu Sans"]
            break
    plt.rcParams["axes.unicode_minus"] = False
    return plt


def add_caption(path: str, text: str):
    """用 PIL + msyh.ttc 在图片底部写中文图注（题目要求）。"""
    try:
        from PIL import Image, ImageDraw, ImageFont
        im = Image.open(path).convert("RGB")
        W, H = im.size
        px = max(14, W // 108)
        f = ImageFont.truetype(r"C:\Windows\Fonts\msyh.ttc", px)
        tmp = ImageDraw.Draw(Image.new("RGB", (W, 10)))
        lines, cur = [], ""
        for ch in text:
            if ch == "\n":
                lines.append(cur); cur = ""; continue
            if tmp.textlength(cur + ch, font=f) > W - 26:
                lines.append(cur); cur = ch
            else:
                cur += ch
        if cur:
            lines.append(cur)
        lh = int(px * 1.6)
        band = Image.new("RGB", (W, lh * len(lines) + 16), (252, 252, 250))
        d = ImageDraw.Draw(band)
        d.rectangle([0, 0, W - 1, band.size[1] - 1], outline=(198, 198, 192))
        for k, ln in enumerate(lines):
            d.text((11, 7 + k * lh), ln, font=f, fill=(38, 38, 38))
        out = Image.new("RGB", (W, H + band.size[1]), (255, 255, 255))
        out.paste(im, (0, 0)); out.paste(band, (0, H))
        out.save(path)
    except Exception as e:            # 图注失败不影响主交付
        print("  [caption skip] %s" % e)


def fig_grid(js, path):
    plt = _plt()
    fig, axs = plt.subplots(1, 3, figsize=(18.4, 5.5))
    for ax, key, title in ((axs[0], "grid_uncal", "(a) 没标定（铭牌 750/70）· 判据 >50%"),
                           (axs[1], "grid_cal", "(b) 已标定 ±10%/±5% · 判据 >50%"),
                           (axs[2], "grid_cal_s", "(c) 已标定 ±10%/±5% · 判据 ≥99%（几乎完全在内）")):
        rows = js[key]
        ms = sorted({r["mmps"] for r in rows})
        ds = sorted({r["degps"] for r in rows})
        Z = np.zeros((len(ds), len(ms)))
        for r in rows:
            Z[ds.index(r["degps"]), ms.index(r["mmps"])] = r["rate"] * 100
        im = ax.imshow(Z, origin="lower", cmap="RdYlGn", vmin=0, vmax=100, aspect="auto")
        ax.set_xticks(range(len(ms))); ax.set_xticklabels(["%.0f" % v for v in ms])
        ax.set_yticks(range(len(ds))); ax.set_yticklabels(["%.0f" % v for v in ds])
        ax.set_xlabel("真实线速度 mmps (mm/s @ arg=100)")
        ax.set_ylabel("真实角速度 degps (deg/s @ arg=100)")
        ax.set_title(title, fontsize=10.5)
        for i in range(len(ds)):
            for j in range(len(ms)):
                v = Z[i, j]
                ax.text(j, i, "%.0f" % v, ha="center", va="center", fontsize=8.2,
                        color="black" if 28 < v < 88 else "white")
        fig.colorbar(im, ax=ax, fraction=0.045, label="S1 达标率 (%)")
    fig.suptitle("S1 单拍开环：mmps × degps 达标率热力图（每格 400 次蒙特卡洛）", fontsize=13)
    fig.tight_layout()
    fig.savefig(path, dpi=125); plt.close(fig)
    add_caption(path, "判据 = 车体 380×400 足迹与蓝区交集 ≥阈值（朝向不影响判定）。(a) 车里只存铭牌中值 750/70，"
                      "即完全没标定：只有对角线附近那一小片能用 —— 这就是「速度未知」的真实风险。(b) 把 mmps 标到 ±10%、"
                      "旋转增益标到 ±5% 之后整张图变绿，因为 ±375 mm 的容差远大于此时的误差。(c) 同一个已标定的车，"
                      "只把判据从 50% 收紧到 99%（几乎必须完全在蓝区里），容差砍到 ±180 mm，热力图立刻出现结构 —— "
                      "这一格是给「裁判口径可能更严」留的余量参考，不是题目规则。")


def fig_sens(js, path):
    plt = _plt()
    S = js["sens"]
    S2 = js.get("sens_s", S)
    fig, axs = plt.subplots(2, 4, figsize=(16.4, 7.6))
    axs = axs.ravel()
    spec = [("mmps", "线速度标定误差", "mmps 误差 (±%)", 100.0),
            ("degps", "角速度标定误差", "degps 误差 (±%)", 100.0),
            ("rot", "旋转增益残差（degps×打滑 合起来）", "旋转增益残差 (±%)", 100.0),
            ("drift", "直行横向漂移", "横向漂移 (mm / 1000mm)", 1.0),
            ("lag", "起步延迟估计误差", "起步延迟误差 (±ms)", 1.0),
            ("fluct", "地面摩擦/电池 速度波动", "速度波动 σ (%)", 100.0)]
    for k, (key, ttl, xl, sc) in enumerate(spec):
        ax = axs[k]
        rows = S[key]
        xv = [r["val"] * sc for r in rows]
        rs = S2[key]
        ax.plot(xv, [r["rate_min"] * 100 for r in rows], "-s", ms=4.2, lw=1.9,
                color="#d62728", label="最差格·判据50%")
        ax.plot([r["val"] * sc for r in rs], [r["rate_min"] * 100 for r in rs], "--^",
                ms=4.0, lw=1.5, color="#7f0000", alpha=.85, label="最差格·判据99%")
        ax.plot(xv, [r["rate_nom"] * 100 for r in rows], "-o", ms=3.4, lw=1.3,
                color="#1f77b4", alpha=.85, label="名义格600/60·50%")
        ax.axhline(95, color="k", ls="--", lw=1.1)
        ax.set_xlabel(xl, fontsize=8.5)
        ax.set_ylabel("S1 达标率 (%)", fontsize=8.5)
        ax.set_title(ttl, fontsize=9.6)
        ax.grid(alpha=.3); ax.set_ylim(0, 102)
        ax.tick_params(labelsize=8)
        if k == 0:
            ax.legend(fontsize=6.8, loc="lower left")
    ax = axs[6]
    rows = S["slip"]
    rs = S2["slip"]
    ax.plot([r["val"] for r in rows], [r["rate_nom"] * 100 for r in rows], "-o", ms=3.6,
            lw=1.3, color="#1f77b4", alpha=.85)
    ax.plot([r["val"] for r in rows], [r["rate_min"] * 100 for r in rows], "-s", ms=4,
            lw=1.9, color="#d62728")
    ax.plot([r["val"] for r in rs], [r["rate_min"] * 100 for r in rs], "--^", ms=4,
            lw=1.5, color="#7f0000", alpha=.85)
    ax.axhline(95, color="k", ls="--", lw=1.1)
    ax.axvline(1.0, color="#888", ls=":", lw=1)
    ax.set_xlabel("原地旋转打滑率（实际/指令）", fontsize=8.5)
    ax.set_ylabel("S1 达标率 (%)", fontsize=8.5)
    ax.set_title("打滑率本身（不标定，直接当 1.0）", fontsize=9.6)
    ax.grid(alpha=.3); ax.set_ylim(0, 102); ax.tick_params(labelsize=8)
    axs[7].axis("off")
    axs[7].text(0.0, 0.52,
                "读法：曲线穿过 95% 虚线的横坐标\n就是该误差源的标定容差。\n\n"
                "实线/方块 = 题目判据(>50%)，\n虚线/三角 = 严格判据(≥99%)。\n\n"
                "degps 与打滑率落在**同一条通道**\nk = 打滑 × degps真/degps估，\n"
                "两者不可分辨 —— 只能一起标定。\n\n"
                "50% 判据下几乎所有源都标到很大\n才掉下来：真正能把 S1 单独打穿的\n"
                "只有「线速度」和「速度波动」这两条\n沿航向的通道。",
                fontsize=8.0, va="center", linespacing=1.62)
    fig.suptitle("② 标定要多准：单因子扫描（每测点 = 3×3 速度网格 × 300 次）", fontsize=12.5)
    fig.tight_layout()
    fig.savefig(path, dpi=125); plt.close(fig)
    add_caption(path, "单因子扫描，其余误差源固定在名义水平（速度波动 σ10%、延迟 ±35 ms、漂移 0、其余标定准确）。"
                      "红线 = 3×3 速度网格 {300,600,1200}×{20,60,120} 里的最差格，要求它 ≥95% 才算「整个速度范围都够用」；"
                      "蓝线是名义格子 600/60；深红虚线是同一批数据换用严格判据(≥99%)的结果。"
                      "曲线穿越 95% 虚线的位置即该源的标定容差 —— 两条线的距离就是「判据口径」对预算的影响。")


def fig_budget(js, path):
    plt = _plt()
    B = js["budget"]
    fig, axs = plt.subplots(1, 2, figsize=(13.6, 5.4))
    ax = axs[0]
    names = [b["name"] for b in B]
    idx = np.arange(len(names))
    ax.barh(idx - 0.2, [b["ex_p95"] for b in B], 0.4, color="#1f77b4", label="横向 |Δx| p95 (mm)")
    ax.barh(idx + 0.2, [b["ey_p95"] for b in B], 0.4, color="#ff7f0e", label="纵深 |Δy| p95 (mm)")
    for i, b in enumerate(B):
        ax.text(max(b["ex_p95"], b["ey_p95"]) + 6, i,
                "达标 %.0f%%" % (b["rate"] * 100) if b["rate"] > 0 else "边界 375 mm",
                fontsize=7.6, va="center")
    ax.set_yticks(idx); ax.set_yticklabels(names, fontsize=8.4)
    ax.invert_yaxis()
    ax.set_xlabel("最终位置偏差 p95 (mm)")
    ax.set_title("(a) 误差预算：每个源单独打开（600/60，500 次）", fontsize=10.5)
    ax.grid(alpha=.3, axis="x"); ax.legend(fontsize=8, loc="lower right")
    ax.set_xlim(0, 640)

    ax = axs[1]
    S = js.get("sens_s", js["sens"])
    order = [("mmps", "线速度 ±10%", 0.10), ("degps", "角速度 ±20%", 0.20),
             ("rot", "旋转增益 ±5%", 0.05), ("drift", "漂移 20/1000", 20.0),
             ("lag", "延迟 ±50ms", 50.0), ("fluct", "波动 σ10%", 0.10)]
    lab, vals, base = [], [], None
    for key, nm, v in order:
        rows = S[key]
        best = min(rows, key=lambda r: abs(r["val"] - v))
        lab.append(nm); vals.append(best["rate_min"] * 100)
        if key == "mmps":
            base = [r for r in rows if r["val"] == 0.0][0]["rate_min"] * 100
    ax.bar(range(len(lab)), vals, color=["#d62728" if v < (base or 95) - 1.0 else "#2ca02c"
                                        for v in vals], width=.6)
    for i, v in enumerate(vals):
        ax.text(i, v + 0.25, "%.1f" % v, ha="center", fontsize=8.2)
    if base is not None:
        ax.axhline(base, color="#0a3d91", ls="--", lw=1.2)
        ax.text(3.15, base + 0.5, "零误差基准 %.1f%%" % base, color="#0a3d91", fontsize=7.8)
    ax.set_xticks(range(len(lab))); ax.set_xticklabels(lab, fontsize=7.6)
    lo = min(vals + [base or 100]) - 4.0
    ax.set_ylim(lo, 101.5)
    ax.set_ylabel("S1 达标率（3×3 最差格, %）")
    ax.set_title("(b) 严格判据(≥99%)下：单源单独开，谁最伤", fontsize=10.5)
    ax.grid(alpha=.3, axis="y")
    fig.suptitle("① S1 误差预算：横向/纵深分开看，谁在花预算", fontsize=12.5)
    fig.tight_layout()
    fig.savefig(path, dpi=125); plt.close(fig)
    add_caption(path, "左：把最终位置误差拆成横向(Δx)与纵深(Δy)，每个误差源单独打开、其余置零，最下面一行是达标边界（目标点到"
                      "50% 等值线的距离 ±375 mm）—— 它才是真正的预算上限。右：同一批单源实验，改用严格判据(≥99%)看谁把达标率"
                      "拉下来最多（零误差基准就是速度波动自己造成的天花板）。"
                      "结论：**纵深(Δy)才是主要项**——速度波动一项就 172 mm、全部叠加 195 mm，横向只有 88 mm；"
                      "因为在题目靶位下蓝区横向有 750 mm 宽，横向容差本来就比纵深松。")


def fig_schemes(js, path):
    plt = _plt()
    sc = js["schemes"]
    vf = js["verify_frac"]
    cr = js["crit"]
    fig, axs = plt.subplots(2, 2, figsize=(15.4, 9.6))
    # ---- (a) 三场景 × 五方案 ----
    ax = axs[0][0]
    labels = ["uncal", "cal10", "cal5"]
    schn = [("S1", "单拍开环", "#1f77b4"), ("S2g", "验证·只重瞄", "#17becf"),
            ("S2", "验证·重瞄+重标速", "#2ca02c"), ("S2w", "到位再验", "#8c564b"),
            ("S3", "三拍逐步", "#d62728")]
    w = 0.16
    for k, (sch, nm, col) in enumerate(schn):
        vals = [sc[l][sch]["rate"] * 100 for l in labels]
        ax.bar(np.arange(3) + (k - 2) * w, vals, w, color=col, label=sch + " " + nm)
        for i, v in enumerate(vals):
            ax.text(i + (k - 2) * w, v - 4.0, "%.0f" % v, ha="center", va="top",
                    fontsize=6.6, rotation=90, color="w")
    ax.set_xticks(range(3))
    ax.set_xticklabels(["未标定\n(铭牌 750/70)", "标定 ±10%\n增益 ±5%", "标定 ±5%\n增益 ±2%"], fontsize=8.5)
    ax.set_ylim(0, 124); ax.set_ylabel("达标率 (%)")
    ax.set_title("(a) 三种标定水平下各方案的达标率", fontsize=10.5)
    ax.grid(alpha=.3, axis="y"); ax.legend(fontsize=6.6, ncol=2, loc="upper left")

    # ---- (b) 验证拍放哪儿 ----
    ax = axs[0][1]
    f = [r["f"] for r in vf["uncal"]]
    ax.plot(f, [r["rate"] * 100 for r in vf["uncal"]], "-o", lw=2.2, color="#d62728",
            label="S2 达标率（未标定场景）")
    ax.plot(f, [r["rate"] * 100 for r in vf["cal10"]], "-o", lw=1.4, color="#2ca02c",
            label="S2 达标率（已标定 ±10%）")
    ax.plot(f, [r["meas_ok"] * 100 for r in vf["uncal"]], "--", lw=1.6, color="#1f77b4",
            label="验证拍量测可用率")
    ax.plot(f, [r["corr_ok"] * 100 for r in vf["uncal"]], "-s", ms=3.5, lw=1.4,
            color="#ff7f0e", label="修正成功率（未标定）")
    ax.axhline(sc["uncal"]["S1"]["rate"] * 100, color="#d62728", ls=":", lw=1.3,
               label="S1 基线（未标定）")
    ax.set_xlabel("验证拍位置 = 走完 f·d 之后补拍")
    ax.set_ylabel("%")
    ax.set_title("(b) 验证拍放在哪最有用（f=0 即「转完还没走」）", fontsize=10.5)
    ax.grid(alpha=.3); ax.legend(fontsize=6.6, loc="best"); ax.set_ylim(0, 106)

    # ---- (c) 代价 ----
    ax = axs[1][0]
    for sch, nm, col in schn:
        d = sc["uncal"][sch]
        ax.scatter([d["shots"]], [d["t_mean"]], s=150, color=col, label=sch, zorder=3)
        dx, dy = {"S1": (10, 5), "S2g": (-52, 14), "S2": (13, -2), "S2w": (-52, -16),
                  "S3": (12, 5)}.get(sch, (10, 6))
        ax.annotate("%s %.0f%% · %.1fs" % (sch, d["rate"] * 100, d["t_mean"]),
                    (d["shots"], d["t_mean"]), textcoords="offset points",
                    xytext=(dx, dy), fontsize=7.4)
    ax.axhline(T_TOTAL, color="r", ls="--", lw=1.3)
    ax.text(1.02, T_TOTAL + 1.4, "总预算 60 s（恰好 = 照片预算 12 张 × 5 s，两条约束重合）",
            color="r", fontsize=7.6)
    ax.set_xlabel("平均拍数"); ax.set_ylabel("平均总耗时 (s)")
    ax.set_title("(c) 代价：拍数 vs 耗时（未标定场景）", fontsize=10.5)
    ax.grid(alpha=.3); ax.set_xlim(0.8, 4.4); ax.set_ylim(0, 68)
    ax.legend(fontsize=8, loc="center right")

    # ---- (d) 判据灵敏度 ----
    ax = axs[1][1]
    thrs = sorted({c["thr"] for c in cr})
    for kind, nm, ls in (("S1", "S1", "-o"), ("S2", "S2", "-s"), ("S3", "S3", "-^")):
        for scen, col in (("uncal", "#d62728"), ("±10", "#2ca02c")):
            rows = sorted([c for c in cr if (scen == "uncal" and "未标定" in c["scen"])
                           or (scen == "±10" and "±10" in c["scen"])], key=lambda c: c["thr"])
            if not rows:
                continue
            ax.plot([c["thr"] * 100 for c in rows], [c[kind] * 100 for c in rows], ls,
                    ms=5, lw=1.7, color=col,
                    label="%s·%s" % (nm, "未标定" if scen == "uncal" else "标定±10%"))
    ax.axvline(50, color="k", ls="--", lw=1.2)
    ax.set_xlabel("达标阈值：足迹落在蓝区内的比例下限 (%)")
    ax.set_ylabel("达标率 (%)")
    ax.set_title("(d) 判据灵敏度：把「>50%」收紧会怎样", fontsize=10.5)
    ax.grid(alpha=.3); ax.legend(fontsize=6.6, ncol=2); ax.set_ylim(0, 104)
    fig.suptitle("③ S1 / S2 / S3 对比：验证拍不是有没有用，而是放在哪儿、修什么", fontsize=13)
    fig.tight_layout()
    fig.savefig(path, dpi=125); plt.close(fig)
    add_caption(path, "S2g = 走到 f·d 处补拍 + 只重瞄（重算转角与距离）；S2 = 再加一步「用已走距离/指令距离把 mmps 在线重标」；"
                      "S2w = 走到位(=d) 再验；S3 = 起点拍 + 转完原地拍 + f·d 处拍。修正成功率 = 在确实执行了修正的子集里的达标率。"
                      "(b) 是本节核心：f≲0.2 是唯一还能 FULL 观测的窗口（近边 H750 与竖线 V750 都还在画面里），f≳0.25 之后 V750 出画，"
                      "x 与航向双双不可观，验证拍只剩纵深；f=1（到位再验）只有约四成能测到，而且恰好在成功的那一半是瞎的。"
                      "(d) 说明结论绑在「>50%」这条判据上：收紧到「基本完全在内」，容差从 ±375 mm 砍到 ±180 mm，同样的误差水平立刻掉下来。")


def fig_obs(js, path):
    plt = _plt()
    from matplotlib.colors import ListedColormap
    from matplotlib.patches import Patch
    om = js["obsmap"]
    xs = np.array(om["xs"]); ys = np.array(om["ys"]); g = np.array(om["grid"])
    fig, ax = plt.subplots(figsize=(8.8, 8.2))
    cmap = ListedColormap(["#585858", "#ffd24d", "#7fc4ff", "#2ca02c"])
    ax.imshow(g, origin="lower", extent=[xs[0], xs[-1], ys[0], ys[-1]], cmap=cmap,
              vmin=-0.5, vmax=3.5, aspect="equal", alpha=.9)
    ax.add_patch(plt.Rectangle((750, 750), 750, 750, fill=False, ec="#0a3d91", lw=2.4))
    ax.add_patch(plt.Rectangle((0, 750), 750, 750, fill=False, ec="#a01010", lw=1.1, ls="--"))
    ax.add_patch(plt.Rectangle((START_BOX[0], START_BOX[1]), 350, 350, fill=False,
                               ec="#111", lw=1.3, ls=":"))
    ax.axhline(750, color="k", lw=.9, alpha=.5)
    ax.axvline(750, color="k", lw=.9, alpha=.5)
    p0 = (750.0, 250.0)
    ax.annotate("", xy=TARGET, xytext=p0,
                arrowprops=dict(arrowstyle="->", lw=2.4, color="#0a3d91"))
    ax.plot([p0[0]], [p0[1]], "o", ms=10, mfc="w", mec="k", mew=1.7, zorder=5)
    ax.annotate("起点 (750,250)\n车头 +y，先原地转 23.2°\n（位置严格不变）", p0,
                textcoords="offset points", xytext=(16, -6), fontsize=8.2,
                arrowprops=dict(arrowstyle="->", lw=1))
    # 原地转角的小圆弧（说明"转的时候不动位置"）
    from matplotlib.patches import Arc
    ax.add_patch(Arc(p0, 170, 170, theta1=90 - 23.2, theta2=90, color="#0a3d91",
                     lw=1.6, zorder=6))
    ax.annotate("原地转 23.2°", (p0[0] - 118, p0[1] + 96), fontsize=7.8, color="#0a3d91")
    ax.plot([TARGET[0]], [TARGET[1]], "*", ms=21, color="#0a3d91", zorder=5)
    ax.annotate("目标 = 蓝区中心 (1125,1125)\n足迹余量 ±375 mm", TARGET,
                textcoords="offset points", xytext=(-72, 30), fontsize=8.4)
    ax.axhline(1290 - 200, color="#b03060", lw=1.3, ls="--")
    ax.text(608, 1290 - 200 + 14, "车心 y≈1090：相机 y>1290，H1500 贴画面底边（实测基本无解）",
            fontsize=7.2, color="#b03060")
    ax.axhline(344, color="#0a7a0a", lw=1.3, ls="--")
    ax.text(608, 344 + 12, "车心 y≈344：近边 H750 掉进近端盲区(206 mm)，此后只剩远边",
            fontsize=7.2, color="#0a7a0a")
    ax.set_xlim(575, 1470); ax.set_ylim(155, 1390)
    ax.set_xlabel("场地 x (mm)"); ax.set_ylabel("场地 y (mm)")
    ax.set_title("验证拍在哪儿看得见？（每个位置取 yaw=0/23/45/90 里最好的那个）", fontsize=11)
    ax.legend(handles=[Patch(color="#2ca02c", label="FULL：x + y + 航向 全可测"),
                       Patch(color="#7fc4ff", label="X_ONLY：仅竖线（罕见）"),
                       Patch(color="#ffd24d", label="Y_ONLY：只剩远边 H1500 → 仅纵深"),
                       Patch(color="#585858", label="BLIND：蓝垫出画 / 全在盲区，拍不到")],
              fontsize=8.2, loc="lower right", framealpha=.93)
    fig.tight_layout()
    fig.savefig(path, dpi=125); plt.close(fig)
    add_caption(path, "绿(FULL) 只存在于起点附近：车心 y≲340、且朝向别太大 —— 这时三条线（近边 H750、远边 H1500、竖线 V750）全在画面里。"
                      "一旦开进判别区，V750 竖线出画 → x 与航向永久不可观，只剩远边 H1500 的纵深可测（黄）。"
                      "走到靶心附近，多数朝向已越过 1290 的退化线（灰），实测「到位再验」只有 44% 能拿到量测。"
                      "反讽之处：靶心正中是灰的，而「走短了」的那些位置反而是绿的 —— 验证拍只在已经偏了的时候看得见，"
                      "这恰好让「在线重标速度」只在最需要的时候生效。")


def fig_speed(js, path):
    plt = _plt()
    sp = js["speed"]; pc = js["postcal"]
    fig, axs = plt.subplots(1, 3, figsize=(16.2, 5.2))
    ax = axs[0]
    ks = [("mid", "全程中速\narg=55", "#1f77b4"), ("fast", "远段快 75%\n末段慢 35%", "#2ca02c")]
    x = np.arange(2)
    v1 = [sp[k]["ov_mean"] * 100 for k, _, _ in ks]
    v2 = [sp[k]["ov_p05"] * 100 for k, _, _ in ks]
    ax.bar(x - 0.18, v1, 0.34, color=[c for _, _, c in ks], label="足迹占比 均值")
    ax.bar(x + 0.18, v2, 0.34, color=[c for _, _, c in ks], alpha=.45, label="足迹占比 p05")
    for i in range(2):
        ax.text(i - 0.18, v1[i] + 0.12, "%.1f" % v1[i], ha="center", fontsize=8)
        ax.text(i + 0.18, v2[i] + 0.12, "%.1f" % v2[i], ha="center", fontsize=8)
    ax.set_xticks(x); ax.set_xticklabels([n for _, n, _ in ks], fontsize=9)
    ax.set_ylim(min(v2) - 4, 101.6)
    ax.set_ylabel("车体足迹落在蓝区内的比例 (%)")
    ax.set_title("(a) 速度策略：达标率都 100%%，差别在余量", fontsize=10.5)
    ax.grid(alpha=.3, axis="y"); ax.legend(fontsize=7.6, loc="lower right")

    ax = axs[1]
    ms = sorted(sp["budget"].keys(), key=float)
    for sch, col in (("S1", "#1f77b4"), ("S2", "#2ca02c"), ("S3", "#d62728")):
        ax.plot([float(m) for m in ms], [sp["budget"][m][sch]["t_mean"] for m in ms],
                "-o", lw=1.9, color=col, label=sch + " 均值")
        ax.plot([float(m) for m in ms], [sp["budget"][m][sch]["t_max"] for m in ms],
                ":", lw=1.1, color=col, alpha=.75)
    ax.axhline(T_TOTAL, color="r", ls="--", lw=1.2)
    ax.text(310, T_TOTAL + 0.8, "总预算 60 s", color="r", fontsize=8)
    ax.set_xlabel("mmps (mm/s @ arg=100)"); ax.set_ylabel("总耗时 (s)")
    ax.set_title("(b) 时间预算：实线=均值，点线=最坏", fontsize=10.5)
    ax.grid(alpha=.3); ax.legend(fontsize=7.6, ncol=2)

    ax = axs[2]
    levels = sorted({r["level"] for r in pc})
    order = sorted({(r["mmps"], r["degps"]) for r in pc})
    tags = ["%.0f/%.0f" % t for t in order]
    cols = ("#2ca02c", "#1f77b4", "#d62728")
    for lv, col in zip(levels, cols):
        rows = sorted([r for r in pc if r["level"] == lv],
                      key=lambda r: (r["mmps"], r["degps"]))
        ax.plot(range(len(rows)), [r["S1"] * 100 for r in rows], "-o", ms=4, lw=1.7,
                color=col, label="S1 " + lv)
        ax.plot(range(len(rows)), [r["S2"] * 100 for r in rows], "--s", ms=3.2, lw=1.1,
                color=col, alpha=.8)
    ax.axhline(95, color="k", ls=":", lw=1.1)
    ax.set_xticks(range(len(tags))); ax.set_xticklabels(tags, fontsize=6.8, rotation=45)
    ax.set_xlabel("实测 mmps / degps")
    ax.set_ylabel("达标率 (%)")
    ax.set_title("(c) ⑤ 标定之后：实线=S1，虚线=S2", fontsize=10.5)
    ax.grid(alpha=.3); ax.legend(fontsize=6.6, loc="lower right")
    vv = [v for r in pc for v in (r["S1"], r["S2"], r["S3"])]
    ax.set_ylim(max(0.0, min(vv) * 100 - 4), 101)
    fig.suptitle("④ 速度策略 与 ⑤ 拿到实测速度之后的期望达标率", fontsize=12.5)
    fig.tight_layout()
    fig.savefig(path, dpi=125); plt.close(fig)
    add_caption(path, "开环计时控制下，arg（速度百分比）只通过「起步延迟×速度」和「速度波动相对量」影响精度，"
                      "所以快/慢两段式与全程中速几乎同分——慢停真正省下的只是末段停车过冲那一点点，而多切一段就多抽一次延迟误差。"
                      "右图：把 mmps/degps 实测到 ±5~10% 之后，S1 已经基本封顶，再上 S2 只是买保险。")


# =====================================================================
# 11. 表
# =====================================================================
def _pct(x, nd=1):
    if x is None:
        return "—"
    if isinstance(x, float) and math.isnan(x):
        return "—"
    return "%.*f%%" % (nd, x * 100)


def build_tables(js, md_path):
    L = []
    A = L.append
    A("# 区域二 · 单拍开环仿真 —— 全部数值表（openloop2.py 自动生成）\n")
    A("运动模型：**原地旋转 + 直行**（完全解耦）。判据：车体 380×400 足迹与蓝区交集 ≥50%，朝向不影响。")
    A("定位精度引用 `THREE_STAGE_REPORT.md` 实测 p95：φ 0.19° / x 3.4 mm / y 6.0 mm（|yaw|≤2°、场地内）。")
    A("生成时间 %s\n" % js.get("meta", {}).get("generated", "?"))

    A("## ① S1 达标率：mmps × degps 网格（每格 400 次，C 格 300 次）\n")
    for key, ttl in (("grid_uncal", "A) 未标定（车上用铭牌 750/70）· 判据 >50%"),
                     ("grid_cal", "B) 已标定 ±10%/±5% · 判据 >50%"),
                     ("grid_cal_s", "C) 已标定 ±10%/±5% · 判据 ≥99%（几乎完全在内，参考用）")):
        rows = js[key]
        ms = sorted({r["mmps"] for r in rows})
        ds = sorted({r["degps"] for r in rows})
        A("### " + ttl + "\n")
        A("| degps \\ mmps | " + " | ".join("%.0f" % m for m in ms) + " |")
        A("|---" * (len(ms) + 1) + "|")
        for d in ds:
            cells = ["%.1f" % ([x for x in rows if x["mmps"] == m and x["degps"] == d][0]["rate"] * 100)
                     for m in ms]
            A("| **%.0f** | " % d + " | ".join(cells) + " |")
        A("")

    A("## ① 附：误差预算（单源单独打开，600/60）\n")
    A("| 误差源 | 横向 \\|Δx\\| p95 | 纵深 \\|Δy\\| p95 | 2D p95 | 达标率 |")
    A("|---|---|---|---|---|")
    for b in js["budget"]:
        A("| %s | %.1f | %.1f | %.1f | %s |" % (b["name"], b["ex_p95"], b["ey_p95"],
                                               b["e2_p95"], _pct(b["rate"]) if b["rate"] > 0 else "—"))
    A("")

    A("## ② 标定要多准（单因子扫描；\"最差格\"= 3×3 速度网格 {300,600,1200}×{20,60,120} 里最差那个）\n")
    A("| 误差源 | 取值 | 名义格 600/60（>50%判据） | 3×3 最差格（>50%） | 3×3 最差格（≥99%） |")
    A("|---|---|---|---|---|")
    for key, lab, f in (("mmps", "线速度标定误差", lambda v: "±%.0f%%" % (v * 100)),
                        ("degps", "角速度标定误差", lambda v: "±%.0f%%" % (v * 100)),
                        ("rot", "旋转增益残差", lambda v: "±%.0f%%" % (v * 100)),
                        ("slip", "打滑率（实际/指令）", lambda v: "%.2f" % v),
                        ("drift", "横向漂移", lambda v: "%.0f mm/1000" % v),
                        ("lag", "起步延迟估计误差", lambda v: "±%.0f ms" % v),
                        ("fluct", "速度波动 σ", lambda v: "σ%.0f%%" % (v * 100))):
        ss = js.get("sens_s", {}).get(key, [])
        for i, r in enumerate(js["sens"][key]):
            A("| %s | %s | %s | %s | %s |" % (
                lab if i == 0 else "", f(r["val"]), _pct(r["rate_nom"]),
                _pct(r["rate_min"]), _pct(ss[i]["rate_min"]) if i < len(ss) else "—"))
    A("")

    A("## ③ S1 / S2 / S3 对比（同批次 case，配对比较）\n")
    A("| 场景 | 方案 | 达标率 | 平均拍数 | 修正触发率 | 修正成功率(n) | 验证拍可用率 | 耗时均值 | 耗时p95 | 超60s |")
    A("|---|---|---|---|---|---|---|---|---|---|")
    nm_sch = {"S1": "单拍开环", "S2g": "验证+只重瞄", "S2": "验证+重瞄+重标速度",
              "S2w": "到位再验", "S3": "三拍逐步"}
    for s in ("uncal", "cal10", "cal5"):
        for sch in ("S1", "S2g", "S2", "S2w", "S3"):
            d = js["schemes"][s][sch]
            A("| %s | %s %s | %s | %.2f | %s | %s (%d) | %s | %.1f s | %.1f s | %s |" % (
                SCEN[s], sch, nm_sch[sch], _pct(d["rate"]), d["shots"], _pct(d["corr_rate"]),
                _pct(d["corr_ok"]) if d["n_corr"] >= 20 else "n<20", d["n_corr"],
                _pct(d["meas_ok"]), d["t_mean"], d["t_p95"], _pct(d["t_over"])))
    A("")
    A("### 验证拍位置扫描（f = 走完 f·d 后补拍；S2 = 重瞄 + 在线重标 mmps）\n")
    for kind in ("uncal", "cal10"):
        A("**%s**\n" % SCEN[kind])
        A("| f | S2 达标率 | 量测可用率 | 修正成功率 | 修正次数 | 在线重标次数 | 重标 k 中位 | 第2拍类别分布 |")
        A("|---|---|---|---|---|---|---|---|")
        for r in js["verify_frac"][kind]:
            A("| %.2f | %s | %s | %s | %d | %d | %.2f | %s |" % (
                r["f"], _pct(r["rate"]), _pct(r["meas_ok"]), _pct(r["corr_ok"]), r["n_corr"],
                r.get("n_fix", 0), r.get("k_med", 1.0),
                " ".join("%s %d" % (k, v) for k, v in r["cls2"].items() if v)))
        A("")
    A("### 判据灵敏度（0.50 = 题目规则「>50%」）\n")
    A("| 阈值 | 场景 | S1 | S2 | S3 |")
    A("|---|---|---|---|---|")
    for c in js["crit"]:
        A("| ≥%.0f%% | %s | %s | %s | %s |" % (c["thr"] * 100, c["scen"],
                                              _pct(c["S1"]), _pct(c["S2"]), _pct(c["S3"])))
    A("")
    A("### 修正成功率（配对口径：同一 case 跑 S1 与 S2 各一次，f=%s）\n" % js.get("f_s2", 0.30))
    A("| 场景 | 变体 | S1 | S2 | S1 失败例数 | 救回 | **修正成功率** | 帮倒忙率 |")
    A("|---|---|---|---|---|---|---|---|")
    for r in js.get("fixrate", []):
        A("| %s | %s | %s | %s | %d | %d | **%s** | %s |" % (
            SCEN[r["scen"]], r["var"], _pct(r["s1"]), _pct(r["s2"]), r["n_bad1"],
            r["n_rescued"], _pct(r["rescue"]), _pct(r["backfire"])))
    A("")
    A("> 修正成功率 = P(S2 达标 | S1 不达标)；帮倒忙率 = P(S2 不达标 | S1 达标)。"
      "已标定场景 S1 无失败，故修正成功率不可定义（—）。\n")
    A("### 修正基元（到位以后还能不能救）\n")
    pr = js["prims"]
    A("S1 基线达标率 %s；到位后 \\|Δx\\| p95 = %.0f mm、\\|Δy\\| p95 = %.0f mm；"
      "到位后补拍可用的比例 %s；类别 %s\n" % (
          _pct(pr["base_rate"]), pr["ex_p95"], pr["ey_p95"], _pct(pr["meas_ok"]),
          " ".join("%s %d" % (k, v) for k, v in pr["cls"].items())))
    A("| 基元 | Δ已知(上界) 成功率 | 耗时 | 只靠到位补拍 成功率 | 耗时 |")
    A("|---|---|---|---|---|")
    for p, nm in (("reaim", "P1 重瞄（原地转 + 直行）"), ("shift", "P2 横移（±90°+走Δx+∓90°）"),
                  ("fwd", "P3 补纵深（直行）"), ("back", "P4 倒回来（180°+走+180°）")):
        a, b = pr["truth"][p], pr["shot"][p]
        A("| %s | %s | %.1f s | %s | %.1f s |" % (nm, _pct(a["rate"]), a["t_mean"],
                                                 _pct(b["rate"]), b["t_mean"]))
    A("")

    A("## ④ 速度策略\n")
    A("| 策略 | S1 达标率 | 平均耗时 | 平均足迹占比 | 足迹占比 p05 |")
    A("|---|---|---|---|---|")
    for k, nm in (("mid", "全程中速 arg=55"), ("fast", "远段快 75% + 末段慢停 35%")):
        A("| %s | %s | %.1f s | %.3f | %.3f |" % (nm, _pct(js["speed"][k]["rate"]),
                                                 js["speed"][k]["t_mean"],
                                                 js["speed"][k]["ov_mean"], js["speed"][k]["ov_p05"]))
    A("")
    A("### 时间预算\n")
    A("| mmps | S1 均值/最坏 | S2 均值/最坏 | S3 均值/最坏 |")
    A("|---|---|---|---|")
    for m in sorted(js["speed"]["budget"], key=float):
        b = js["speed"]["budget"][m]
        A("| %.0f | %.1f / %.1f s | %.1f / %.1f s | %.1f / %.1f s |" % (
            float(m), b["S1"]["t_mean"], b["S1"]["t_max"], b["S2"]["t_mean"], b["S2"]["t_max"],
            b["S3"]["t_mean"], b["S3"]["t_max"]))
    A("")

    A("## ⑤ 实测 mmps/degps 之后的期望达标率\n")
    A("| 标定水平 | mmps | degps | S1 | S2 | S3 | S1 耗时 |")
    A("|---|---|---|---|---|---|---|")
    for r in sorted(js["postcal"], key=lambda r: (r["level"], r["mmps"], r["degps"])):
        A("| %s | %.0f | %.0f | %s | %s | %s | %.1f s |" % (
            r["level"], r["mmps"], r["degps"], _pct(r["S1"]), _pct(r["S2"]), _pct(r["S3"]),
            r["S1_t"]))
    A("")
    with open(md_path, "w", encoding="utf-8") as f:
        f.write("\n".join(L))
    return md_path


# =====================================================================
# 12. main
# =====================================================================
def main(argv=None):
    ap = argparse.ArgumentParser(description="区域二 单拍开环可行性仿真 v2（原地旋转+直行）")
    ap.add_argument("--stage", default="all",
                    choices=["all", "grid", "sens", "schemes", "prims", "fixrate", "budget",
                             "speed", "postcal", "obsmap", "tables", "figs"])
    ap.add_argument("--n", type=int, default=0, help="每格蒙特卡洛次数（0=用默认）")
    ap.add_argument("--out", default=OUT_DIR)
    ap.add_argument("--all", action="store_true", help="等价于 --stage all")
    args = ap.parse_args(argv)
    if args.all:
        args.stage = "all"
    os.makedirs(args.out, exist_ok=True)
    js_path = os.path.join(args.out, "result.json")

    def N(d):
        return args.n if args.n > 0 else d

    t0 = time.time()
    st = args.stage
    js = {}
    if os.path.exists(js_path):
        with open(js_path, encoding="utf-8") as f:
            js = json.load(f)
        print("读入已有 %s (%.0f KB)" % (js_path, os.path.getsize(js_path) / 1024))

    if st in ("all", "grid"):
        print("[1/6] ① S1 网格 (mmps × degps) ...")
        js["grid_uncal"] = sec_grid(N(400), calibrated=False)
        js["grid_cal"] = sec_grid(N(400), calibrated=True)
        js["grid_cal_s"] = sec_grid(N(300), calibrated=True, thr=0.99)
        print("    uncal %.0f%%~%.0f%%   cal %.0f%%~%.0f%%" % (
            min(r["rate"] for r in js["grid_uncal"]) * 100,
            max(r["rate"] for r in js["grid_uncal"]) * 100,
            min(r["rate"] for r in js["grid_cal"]) * 100,
            max(r["rate"] for r in js["grid_cal"]) * 100))
    if st in ("all", "budget"):
        print("[1b ] ① 误差预算 ...")
        js["budget"] = sec_budget(N(500))
    if st in ("all", "sens"):
        print("[2/6] ② 标定容差扫描 ...")
        js["sens"] = sec_sens(N(300))
        print("      -- 严格判据(>=99%) 再跑一遍 --")
        js["sens_s"] = sec_sens(N(300), thr=0.99)
    if st in ("all", "schemes"):
        print("[3/6] ③ 方案对比 + 验证拍位置扫描 ...")
        js["verify_frac"] = _verify_frac_scan(N(400))
        f_s2 = _best_f(js["verify_frac"])
        js["f_s2"] = f_s2
        print("    取 f=%.2f 作为 S2/S3 的验证点" % f_s2)
        js["schemes"] = sec_schemes(N(500), f_s2=f_s2)
        js["crit"] = sec_crit(N(350), f_s2=f_s2)
    if st in ("all", "prims"):
        print("[3b ] ③ 修正基元 ...")
        js["prims"] = sec_prims(N(400))
    if st in ("all", "fixrate"):
        print("[3c ] ③ 需要修正时的修正成功率 ...")
        js["fixrate"] = sec_fixrate(N(500), float(js.get("f_s2", 0.30)))
    if st in ("all", "speed"):
        print("[4/6] ④ 速度策略 + 时间预算 ...")
        js["speed"] = sec_speed(N(500))
        print("    mid %.2f%%  fast/slow %.2f%%" % (
            js["speed"]["mid"]["rate"] * 100, js["speed"]["fast"]["rate"] * 100))
    if st in ("all", "postcal"):
        print("[5/6] ⑤ 标定之后的期望达标率 ...")
        js["postcal"] = sec_postcal(N(350))
    if st in ("all", "obsmap"):
        print("[5b ] 可观测性图 ...")
        js["obsmap"] = sec_obsmap()
    if st not in ("figs", "tables") or "meta" not in js:
        js["meta"] = dict(
            car=dict(L=CAR_L, W=CAR_W, cam_off=CAM_OFF, h=CAM.h, pitch=CAM.pitch_deg,
                     vfov=round(CAM.vfov_deg, 2), fov=CAM.fov_h_deg),
            target=TARGET, success_thr=SUCCESS_THR, img=(CAM.img_w, CAM.img_h),
            p95_ref=P95, t_shot=T_SHOT, t_total=T_TOTAL, shot_budget=SHOT_BUDGET,
            arg=dict(rot=ARG_ROT, mid=ARG_MID, fast=ARG_FAST, slow=ARG_SLOW),
            generated=time.strftime("%Y-%m-%d %H:%M:%S"),
            elapsed_s=round(time.time() - t0, 1))
        with open(js_path, "w", encoding="utf-8") as f:
            json.dump(js, f, ensure_ascii=False, indent=1, default=str)
        print("    -> %s (%.0f KB)" % (js_path, os.path.getsize(js_path) / 1024))

    if st in ("all", "tables", "figs"):
        print("[6/6] 表格 + 6 张图 ...")
        build_tables(js, os.path.join(args.out, "tables.md"))
        print("    tables.md")
        figs = [("fig_s1_heatmap.png", fig_grid), ("fig_s1_sens.png", fig_sens),
                ("fig_error_budget.png", fig_budget), ("fig_schemes.png", fig_schemes),
                ("fig_observability.png", fig_obs), ("fig_speed_postcal.png", fig_speed)]
        for name, fn in figs:
            p = os.path.join(args.out, name)
            try:
                fn(js, p)
                print("    %-26s %6.0f KB" % (name, os.path.getsize(p) / 1024))
            except Exception as e:
                import traceback
                traceback.print_exc()
                print("    !! %s 失败: %s" % (name, e))
    print("总耗时 %.1f s" % (time.time() - t0))
    return 0


if __name__ == "__main__":
    sys.exit(main())
