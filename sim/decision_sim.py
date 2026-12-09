# -*- coding: utf-8 -*-
"""区域二 · 三拍决策逻辑仿真器（离散模式，与固件 zone2_nav.ino 同构）

    S_SNAP ─拍照（静止）→ S_INFER（静止 5 s）→ 判定 ─┬ 进区成立      → 停 2 s → 成功
                                                  ├ 见蓝 & |Δθ|<=3° → 算距离 → 直行 → S_SNAP
                                                  ├ 见蓝 & 没对准    → 原地转 Δθ(≤45°) → S_SNAP
                                                  ├ 见红不见蓝      → 原地右转 45° → S_SNAP
                                                  └ 蓝红都没有      → 原地左转 90°(截 45°) → S_SNAP
    上限：单次 45° / 累计 ±180° / 盲转 ≤2 / 见红 ≤3 / 拍照 ≤8 / 总时长 60 s

⚠ 检测是**解析检测**（几何投影出 bbox + 可见像素占比映射成置信度），**不是真模型输出**。
   真模型（int8 YOLO）在近距/大角度/低对比下会掉分，本仿真不覆盖这部分。
   几何是确定的；检测阈值、漏检判据、运动学参数都是本文件里的假设，报告里逐条列出。

用法
----
    python decision_sim.py            # 跑完整套：100 次 MC + 三条敏感性 + 两张图 + _mc.json
    python decision_sim.py --quick     # 只跑 20 次 + 少采样（调试用）
"""

from __future__ import annotations

import argparse
import json
import math
import os
from dataclasses import dataclass, field, replace

import numpy as np

import geometry as G
from geometry import Camera, Pose, BLUE_RECT, RED_RECT, IMG_W, IMG_H, PAD_Y0, PAD_Y1

HERE = os.path.dirname(os.path.abspath(__file__))

# =====================================================================
# 1. 参数
# =====================================================================
@dataclass
class SimParams:
    """一组完整参数：plant（真值）+ controller（固件认为的值）+ 检测模型。"""
    # ---- 真值（被控对象真实参数）----
    h_true: float = 250.0
    pitch_true: float = 20.0
    mmps_true: float = 600.0
    degps_true: float = 35.0
    # ---- 控制器认为的值（= 固件里的常数）----
    h_est: float = 250.0
    pitch_est: float = 20.0
    mmps_est: float = 600.0
    degps_est: float = 35.0

    # ---- 运动学 ----
    mmps: float = 600.0          # arg=100 时的前进速度
    degps: float = 35.0          # arg=100 时的转向角速度
    lag_ms: float = 150.0        # 起步延迟
    turn_arg: int = 50
    fwd_arg: int = 40

    # ---- 时序 ----
    infer_ms: float = 5000.0     # 静止推理 5 s（题面要求）
    settle_ms: float = 120.0     # 进 SNAP 后等这么久再按快门（固件 SNAP_SETTLE_MS）
    capture_ms: float = 100.0    # 取帧 + JPEG 解码
    pre_stop_ms: float = 200.0   # 动作前显式停车（PRE_MOVE_STOP_MS）
    post_stop_ms: float = 300.0  # 动作后强制停（POST_STOP_MS）
    verify_hold_s: float = 2.0   # 停稳 2 s

    # ---- 决策 ----
    align_deg: float = 3.0       # |Δθ| <= 3° 才算对准
    gain: float = 30.0           # Δθ = e * gain
    ytarget: float = 900.0       # 想停的"相机 y"（R5 安全区中点附近）
    enter_btm_min: float = 0.95
    enter_area_min: float = 0.18
    enter_e_max: float = 0.30
    # 进区判据的额外守卫：要求 yest >= 这个值（0=不加）。
    # 为什么需要：btm/area 在 y_center≈465 就已经全部满足（见 geometry 扫描），
    # 光靠它们无法区分"在垫子上"和"离垫子还有 250 mm"。
    enter_require_yest: float = 0.0
    single_turn_max: float = 45.0
    cum_turn_max: float = 180.0
    blind_fix_deg: float = 90.0
    red_fix_deg: float = 45.0
    blind_max: int = 2
    red_max: int = 3
    max_shots: int = 8
    timeout_s: float = 60.0
    yest_retry: int = 2          # yest 无效时最多重拍几次（绝不盲走）
    # 距离反演用哪条边：'far' = 固件（远边/top）；'near' = 近边/btm（对俯角误差不敏感）
    y_from: str = "far"
    # 前进距离符号：'to_go' = ytarget - yest（应有的方向）；
    #               'fw'    = yest - ytarget（固件 zone2_nav.ino:2049 现在的写法，符号相反）
    dist_sign: str = "to_go"
    # 直行时是否按 cos(yaw) 补偿：yest 给的是"纵向差"，但车是沿车头走的，
    # 不对齐 +y 时纵向只前进 dist·cos(yaw)（yaw=28° 时少走 12%）→ 系统性提前停
    drive_compensate_yaw: bool = False

    # ---- 解析检测模型（不是真模型！）----
    det_min_frac: float = 0.02   # 可见像素占比 < 2% → 当看不见
    det_min_px: float = 10.0     # bbox 任一边 < 10 px → 当看不见
    conf_min_blue: float = 0.35  # 固件 CONF_MIN_BLUE
    conf_min: float = 0.45       # 固件 CONF_MIN（转向用）
    # ---- 随机噪声 ----
    turn_sigma_deg: float = 2.0
    drive_sigma_rel: float = 0.02
    det_jitter_px: float = 1.0
    conf_sigma: float = 0.02
    det_dropout: float = 0.02


@dataclass
class Detection:
    cls: str            # 'blue' / 'red'
    conf: float
    bbox: tuple         # (x0, y0, x1, y1) 像素


@dataclass
class Meas:
    """一张照片的测量结果（口径与固件 planMeasure() 一致）。"""
    has_blue: bool = False
    has_red: bool = False
    conf: float = 0.0
    red_conf: float = 0.0
    e: float = 0.0
    area: float = 0.0
    top: float = 0.0
    btm: float = 0.0
    vis: float = 0.0
    yest: float = -1.0e6
    yest_src: str = "-"


@dataclass
class Result:
    success: bool               # 状态机判定"进区并停稳"（题面口径）
    r5: bool                    # 真实规则 R5：车身俯视投影 >50% 在蓝区内
    r5_frac: float
    shots: int
    t_s: float
    reason: str
    final: tuple = (0.0, 0.0, 0.0)
    path: list = field(default_factory=list)


# =====================================================================
# 2. 解析检测（几何 → bbox → 置信度）
# =====================================================================
def conf_of_vis(vis: float, p: SimParams) -> float:
    """可见像素占比 → 置信度的**代理模型**（不是真模型标定曲线）。

    依据只有一条：越"只露出一条边"越容易漏/掉分。0.02 → 0.43，0.15 以上饱和到 0.95。
    """
    return 0.35 + 0.60 * min(1.0, vis / 0.15)


def simulate_detection(pose: Pose, p: SimParams, rng) -> list:
    """按真实位姿把两块垫子投成检测框（解析检测），再按可见占比模拟漏检。"""
    cam = Camera(p.h_true, p.pitch_true)
    out = []
    for name, rect in (("blue", BLUE_RECT), ("red", RED_RECT)):
        pv = G.pad_view(pose, rect, cam, name)
        if pv is None:
            continue
        if pv.vis_frac < p.det_min_frac:
            continue
        if pv.w_px < p.det_min_px or pv.h_px < p.det_min_px:
            continue
        if rng.random() < p.det_dropout:          # 真模型偶发漏检
            continue
        conf = conf_of_vis(pv.vis_frac, p)
        conf = float(np.clip(conf + rng.normal(0.0, p.conf_sigma), 0.0, 0.95))
        x0, y0, x1, y1 = pv.bbox
        j = p.det_jitter_px
        if j > 0:                                  # bbox 抖动（真模型不会像素级精确）
            x0 = np.clip(x0 + rng.uniform(-j, j), 0, IMG_W)
            x1 = np.clip(x1 + rng.uniform(-j, j), 0, IMG_W)
            y0 = np.clip(y0 + rng.uniform(-j, j), 0, IMG_H)
            y1 = np.clip(y1 + rng.uniform(-j, j), 0, IMG_H)
            if x1 - x0 < 1 or y1 - y0 < 1:
                x0, y0, x1, y1 = pv.bbox
        out.append(Detection(name, conf, (float(x0), float(y0), float(x1), float(y1))))
    return out


def measure(dets: list, p: SimParams) -> Meas:
    """固件 planMeasure()：取置信度最高的蓝/红框，算出 e / area / top / btm / yest。"""
    m = Meas()
    blue = max((d for d in dets if d.cls == "blue"), key=lambda d: d.conf, default=None)
    red = max((d for d in dets if d.cls == "red"), key=lambda d: d.conf, default=None)
    m.conf = blue.conf if blue else 0.0
    m.red_conf = red.conf if red else 0.0
    m.has_red = red is not None and red.conf >= p.conf_min
    if blue is None or blue.conf < p.conf_min_blue:
        return m
    m.has_blue = True
    x0, y0, x1, y1 = blue.bbox
    cx = 0.5 * (x0 + x1)
    m.e = (cx - IMG_W / 2.0) / (IMG_W / 2.0)
    m.area = (x1 - x0) * (y1 - y0) / float(IMG_W * IMG_H)
    m.top = y0 / IMG_H
    m.btm = y1 / IMG_H
    m.vis = m.area
    cam_est = Camera(p.h_est, p.pitch_est)
    if p.y_from == "near" and m.btm < 0.97:
        # 近边还在画面里 → 用近边（y=750）反推，俯角敏感度低 ~5 倍
        m.yest = G.est_y_from_row(cam_est, m.btm, PAD_Y0)
        m.yest_src = "near"
    else:
        m.yest = G.est_y_from_row(cam_est, m.top, PAD_Y1)
        m.yest_src = "far"
    return m


def enter_ok(m: Meas, p: SimParams) -> bool:
    """固件的进区判据（几何量全是比例，与分辨率无关）+ 可选 yest 守卫。"""
    if not (m.has_blue and m.btm >= p.enter_btm_min and m.area >= p.enter_area_min
            and abs(m.e) <= p.enter_e_max):
        return False
    if p.enter_require_yest > 0.0 and m.yest < p.enter_require_yest:
        return False
    return True


# =====================================================================
# 3. 状态机 + plant
# =====================================================================
class Plant:
    """被控对象：只认真值参数（mmps_true / degps_true），控制器永远看不到。"""

    def __init__(self, pose: Pose, p: SimParams):
        self.pose = pose
        self.p = p

    def turn(self, cmd_deg: float, rng) -> float:
        """按控制器算出的时长转 cmd_deg 那么大；实际转角由真值角速度决定。"""
        p = self.p
        d = max(-p.single_turn_max, min(p.single_turn_max, cmd_deg))
        rate_est = p.degps_est * (p.turn_arg / 100.0)
        dur = abs(d) / rate_est * 1000.0 - p.lag_ms
        dur = max(60.0, min(6000.0, dur))
        rate_true = p.degps_true * (p.turn_arg / 100.0)
        actual = math.copysign(rate_true * (dur + p.lag_ms) / 1000.0, d)
        actual += rng.normal(0.0, p.turn_sigma_deg)
        self.pose = Pose(self.pose.x, self.pose.y, self.pose.yaw_deg + actual)
        self.pose = Pose(self.pose.x, self.pose.y,
                         (self.pose.yaw_deg + 180.0) % 360.0 - 180.0)
        return (p.pre_stop_ms + dur + p.lag_ms + p.post_stop_ms) / 1000.0

    def drive(self, dist_mm: float, rng) -> float:
        p = self.p
        rate_est = p.mmps_est * (p.fwd_arg / 100.0)
        dur = dist_mm / rate_est * 1000.0 - p.lag_ms
        dur = max(60.0, min(8000.0, dur))
        rate_true = p.mmps_true * (p.fwd_arg / 100.0)
        d = rate_true * (dur + p.lag_ms) / 1000.0
        d *= 1.0 + rng.normal(0.0, p.drive_sigma_rel)
        a = math.radians(self.pose.yaw_deg)
        self.pose = Pose(self.pose.x + d * math.sin(a), self.pose.y + d * math.cos(a),
                         self.pose.yaw_deg)
        return (p.pre_stop_ms + dur + p.lag_ms + p.post_stop_ms) / 1000.0


def run_episode(pose0: Pose, p: SimParams, rng, record: bool = False) -> Result:
    """跑一轮。返回状态机判定结果 + 真实 R5 是否满足。"""
    plant = Plant(pose0, p)
    t = 0.0
    shots = 0
    blind = 0
    red_fix = 0
    cum = 0.0
    yest_ng = 0
    path = [(0.0, plant.pose.x, plant.pose.y, plant.pose.yaw_deg, "START")] if record else []
    reason = "shot_limit"

    def r5() -> tuple:
        return G.r5_overlap(plant.pose), plant.pose

    while True:
        # ---------------- S_SNAP ----------------
        t += (p.settle_ms + p.capture_ms) / 1000.0
        if t > p.timeout_s:
            reason = "timeout"
            break
        if shots >= p.max_shots:
            reason = "shot_limit"
            break
        shots += 1
        if record:
            path.append((t, plant.pose.x, plant.pose.y, plant.pose.yaw_deg, "SHOT%d" % shots))

        # ---------------- S_INFER（静止 5 s，不许动）----------------
        dets = simulate_detection(plant.pose, p, rng)
        t += p.infer_ms / 1000.0
        if t > p.timeout_s:
            reason = "timeout"
            break
        m = measure(dets, p)

        # ---------------- S_DECIDE ----------------
        # ① 进区成立 → 停 2 s（与固件 planDecide 的 at_target 分支等价）
        if enter_ok(m, p):
            t += p.verify_hold_s
            reason = "enter_ok"
            break
        if m.has_blue:
            dtheta = m.e * p.gain
            if abs(dtheta) > p.align_deg:
                # ② 见蓝但没对准 → 原地转 Δθ（单次截 45°）
                d = max(-p.single_turn_max, min(p.single_turn_max, dtheta))
                if abs(cum + d) > p.cum_turn_max:
                    reason = "cum_limit"
                    break
                cum += d
                t += plant.turn(d, rng)
                if record:
                    path.append((t, plant.pose.x, plant.pose.y, plant.pose.yaw_deg, "TURN"))
                if t > p.timeout_s:
                    reason = "timeout"
                    break
                continue
            # ③ 已对准 → 用这张图算距离 → 直行
            if m.yest <= -1.0e5:
                if yest_ng < p.yest_retry:
                    yest_ng += 1
                    reason = "yest_retry"
                    continue
                reason = "yest_invalid"
                break
            dist = (p.ytarget - m.yest) if p.dist_sign == "to_go" else (m.yest - p.ytarget)
            if dist > 0.0 and p.drive_compensate_yaw:
                ca = max(0.5, math.cos(math.radians(plant.pose.yaw_deg)))
                dist /= ca
            if dist <= 0.0:
                # S_VERIFY：先按这张图复核进区判据（固件 planDecide 的 at_target → PH_VERIFY）
                t += p.verify_hold_s
                if enter_ok(m, p):
                    reason = "enter_ok"
                    break
                reason = "verify_not_enter"      # 没进区 → 回 S_SNAP 重拍（不盲走）
                if record:
                    path.append((t, plant.pose.x, plant.pose.y, plant.pose.yaw_deg, "VERIFYNG"))
                continue
            t += plant.drive(dist, rng)
            if record:
                path.append((t, plant.pose.x, plant.pose.y, plant.pose.yaw_deg, "DRIVE"))
            if t > p.timeout_s:
                reason = "timeout"
                break
            continue
        # ④ 见红不见蓝 → 右转 45°
        if m.has_red:
            if red_fix >= p.red_max:
                reason = "red_limit"
                break
            red_fix += 1
            d = min(p.single_turn_max, p.red_fix_deg)
            if abs(cum + d) > p.cum_turn_max:
                reason = "cum_limit"
                break
            cum += d
            t += plant.turn(d, rng)
            if record:
                path.append((t, plant.pose.x, plant.pose.y, plant.pose.yaw_deg, "REDFIX"))
            continue
        # ⑤ 蓝红都没有 → 左转 90°（单次截 45°）
        if blind >= p.blind_max:
            reason = "blind_limit"
            break
        blind += 1
        d = -min(p.single_turn_max, p.blind_fix_deg)
        if abs(cum + d) > p.cum_turn_max:
            reason = "cum_limit"
            break
        cum += d
        t += plant.turn(d, rng)
        if record:
            path.append((t, plant.pose.x, plant.pose.y, plant.pose.yaw_deg, "BLINDFIX"))
        if t > p.timeout_s:
            reason = "timeout"
            break

    frac, pose = r5()
    ok = reason in ("enter_ok", "at_target")
    return Result(success=ok, r5=(ok and frac > 0.5), r5_frac=frac, shots=shots,
                  t_s=t, reason=reason, final=(pose.x, pose.y, pose.yaw_deg), path=path)


# =====================================================================
# 4. 蒙特卡洛
# =====================================================================
def sample_start(rng) -> Pose:
    """起始框内随机 ±150 mm、朝向 ±10°（框本身 350×350，不会出框）。"""
    return Pose(G.START_CX + rng.uniform(-150, 150),
                G.START_CY + rng.uniform(-150, 150),
                rng.uniform(-10, 10))


def monte_carlo(p: SimParams, n: int = 100, seed: int = 0, record: bool = False) -> dict:
    rng = np.random.default_rng(seed)
    res = []
    for _ in range(n):
        pose0 = sample_start(rng)
        res.append(run_episode(pose0, p, rng, record=record))
    succ = [r for r in res if r.success]
    good = [r for r in res if r.r5]
    reasons = {}
    for r in res:
        if not r.success:
            reasons[r.reason] = reasons.get(r.reason, 0) + 1
    return dict(
        n=n,
        success_rate=len(succ) / n,
        r5_rate=len(good) / n,
        shots_mean=(float(np.mean([r.shots for r in res]))),
        shots_mean_succ=(float(np.mean([r.shots for r in succ])) if succ else float("nan")),
        t_mean_succ=(float(np.mean([r.t_s for r in succ])) if succ else float("nan")),
        t_mean_all=float(np.mean([r.t_s for r in res])),
        fail_reasons=reasons,
        r5_frac_mean=float(np.mean([r.r5_frac for r in res])),
        results=res,
    )


# =====================================================================
# 5. 敏感性
# =====================================================================
def _rate(p: SimParams, n: int, seed: int) -> dict:
    r = monte_carlo(p, n=n, seed=seed)
    return dict(success_rate=r["success_rate"], r5_rate=r["r5_rate"],
                shots=r["shots_mean_succ"], t_s=r["t_mean_succ"],
                fail_reasons=r["fail_reasons"])


def sensitivity(p: SimParams, n: int = 100, seed: int = 7) -> dict:
    """三条敏感性曲线：DEGPS / MMPS 各 ±20%±40%，真实俯角 ±5°。"""
    out = {"degps": [], "mmps": [], "pitch": []}
    for e in (-0.4, -0.3, -0.2, -0.1, 0.0, 0.1, 0.2, 0.3, 0.4):
        q = replace(p, degps_true=p.degps_est * (1 + e))
        out["degps"].append(dict(err_nom=e, err=e, **_rate(q, n, seed)))
        q = replace(p, mmps_true=p.mmps_est * (1 + e))
        out["mmps"].append(dict(err_nom=e, err=e, **_rate(q, n, seed)))
    for d in (-5.0, -4.0, -3.0, -2.0, -1.0, 0.0, 1.0, 2.0, 3.0, 4.0, 5.0):
        q = replace(p, pitch_true=p.pitch_est + d)
        out["pitch"].append(dict(err_nom=d, err=d, **_rate(q, n, seed)))
        # 缓解方案：改用"近边"反推距离
        q2 = replace(q, y_from="near")
        out["pitch"][-1].update(near=_rate(q2, n, seed))
    return out


def pitch_budget(p: SimParams, n: int = 60, seed: int = 11):
    """扫俯角误差，找"成功率首次掉下 95%/50%"的 |误差| —— 回答"支架能做多准"。"""
    rows = []
    for d in np.arange(-8, 8.01, 0.5):
        q = replace(p, pitch_true=p.pitch_est + float(d))
        r = _rate(q, n, seed)
        rows.append((float(d), r["success_rate"], r["r5_rate"]))
    return rows


# =====================================================================
# 6. 出图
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


def fig_success_vs_error(sens: dict, p: SimParams, path: str):
    plt = _setup_cjk()
    fig, axes = plt.subplots(1, 3, figsize=(15.5, 4.6))
    specs = [
        ("degps", "DEGPS 标定误差 (%)", "%", "转向角速度标定误差"),
        ("mmps", "MMPS 标定误差 (%)", "%", "前进速度标定误差"),
        ("pitch", "真实俯角 − 设定俯角 (°)", "°", "俯角误差"),
    ]
    for ax, (key, xlab, unit, title) in zip(axes, specs):
        rows = sens[key]
        xs = [r["err_nom"] * (100 if unit == "%" else 1) for r in rows]
        ax.plot(xs, [r["success_rate"] * 100 for r in rows], "o-", lw=2, ms=5,
                label="状态机判定成功", color="#1f77b4")
        ax.plot(xs, [r["r5_rate"] * 100 for r in rows], "s--", lw=1.6, ms=4,
                label="真正满足 R5(>50% 投影)", color="#d62728")
        if key == "pitch":
            ax.plot(xs, [r["near"]["success_rate"] * 100 for r in rows], "^:", lw=1.6, ms=5,
                    label="缓解：改近边反推(btm)", color="#2ca02c")
            ax.plot(xs, [r["near"]["r5_rate"] * 100 for r in rows], "v:", lw=1.4, ms=4,
                    label="缓解方案 + R5", color="#7fbf7f")
        ax.axhline(95, color="gray", ls=":", lw=1)
        ax.set_xlabel(xlab)
        ax.set_ylabel("成功率 (%)")
        ax.set_ylim(-4, 104)
        ax.grid(alpha=.3)
        ax.set_title(title)
        ax.legend(fontsize=8, loc="lower left")
    fig.suptitle("区域二 三拍方案 · 标定误差敏感性（每点 100 次蒙特卡洛，解析检测）", fontsize=12)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


CAT_STYLE = {
    "ok":    dict(color="#1a7f37", label="成功且压进蓝区（R5 成立）"),
    "false": dict(color="#d68910", label="假成功：MMPS −40%（少走 → 提前判进区）"),
    "under": dict(color="#7d3c98", label="假成功：俯角 −3°（yest 偏大 → 停太早）"),
    "over":  dict(color="#c0392b", label="失败：俯角 +3°（冲过头 → 盲转/超时）"),
    "slow":  dict(color="#2471a3", label="失败：MMPS +40%（一次走太远 → 张数/超时）"),
}


def fig_trajectory(runs: list, path: str):
    """画几条成功/失败轨迹（带拍照点）。runs 里每项 = {res, path, cat}。"""
    plt = _setup_cjk()
    fig, ax = plt.subplots(figsize=(7.6, 8.6))
    # 场地
    ax.add_patch(plt.Rectangle((0, 0), 1500, 750, fc="#f7f7f7", ec="k", lw=1.2))
    ax.add_patch(plt.Rectangle((0, 750), 750, 750, fc="#f4b6b6", ec="k", lw=1.2))
    ax.add_patch(plt.Rectangle((750, 750), 750, 750, fc="#a9c8e8", ec="k", lw=1.2))
    ax.add_patch(plt.Rectangle((575, 75), 350, 350, fc="none", ec="#888", ls="--", lw=1.4))
    ax.text(750, 1512, "y=1500（蓝区远边）", ha="center", fontsize=8)
    ax.text(20, 1470, "红区（干扰）", fontsize=9, color="#8b1a1a")
    ax.text(1140, 1470, "蓝区（目标）", fontsize=9, color="#123f6d")
    ax.text(750, 250, "起始框", ha="center", va="center", fontsize=9, color="#555")
    ax.axhline(770, color="#555", ls=":", lw=1.1)
    ax.text(1495, 782, "R5 线 y≈770（车身投影>50% 的起点）", ha="right", fontsize=7.5, color="#444")
    for q in runs:
        pts = q["path"]
        r = q["res"]
        if not pts:
            continue
        st = CAT_STYLE[q["cat"]]
        xs = [p[1] for p in pts]
        ys = [p[2] for p in pts]
        ax.plot(xs, ys, "-", color=st["color"], lw=1.7, alpha=.85, zorder=3)
        for p in pts:
            if p[4].startswith("SHOT"):
                ax.plot(p[1], p[2], "o", ms=4.2, mfc="w", mec=st["color"], mew=1.2, zorder=4)
        ax.plot(xs[-1], ys[-1], "*", ms=14, color=st["color"], mec="k", mew=.4, zorder=5)
    from matplotlib.lines import Line2D
    h = [Line2D([], [], color=CAT_STYLE[k]["color"], lw=2.2, label=CAT_STYLE[k]["label"])
         for k in CAT_STYLE]
    h.append(Line2D([], [], color="w", marker="o", ms=5, mfc="w", mec="k", label="拍照点"))
    h.append(Line2D([], [], color="w", marker="*", ms=11, mfc="k", label="终点"))
    ax.legend(handles=h, fontsize=7.6, loc="upper center", bbox_to_anchor=(0.5, -0.075),
              ncol=2, frameon=False)
    ax.set_xlim(-15, 1515)
    ax.set_ylim(-15, 1555)
    ax.set_aspect("equal")
    ax.set_xlabel("x (mm)")
    ax.set_ylabel("y (mm)")
    ax.set_title("区域二 三拍方案 · 典型轨迹（圆点=每次拍照的位置）", fontsize=11)
    fig.subplots_adjust(bottom=0.20, top=0.94, left=0.09, right=0.98)
    fig.savefig(path, dpi=130)
    plt.close(fig)


# =====================================================================
# 7. main
# =====================================================================
def _base_params() -> SimParams:
    return SimParams()


def summarize(tag: str, p: SimParams, n: int = 100, seed: int = 1) -> dict:
    r = monte_carlo(p, n=n, seed=seed)
    print(f"\n=== {tag} ===")
    print(f"  判定成功 {r['success_rate']*100:5.1f}%   R5 成立 {r['r5_rate']*100:5.1f}%   "
          f"平均拍照 {r['shots_mean']:.2f} 张（成功轮 {r['shots_mean_succ']:.2f}）  "
          f"成功轮平均耗时 {r['t_mean_succ']:.1f} s  平均投影重叠 {r['r5_frac_mean']*100:.0f}%")
    if r["fail_reasons"]:
        print(f"  失败原因：{r['fail_reasons']}")
    return {k: v for k, v in r.items() if k != "results"}


def mitigation_table(base: SimParams, n: int = 60, seed: int = 5) -> list:
    """在 ±5° 俯角误差下比较几种"打补丁"的效果（回答"能不能不做机械标定"）。"""
    variants = {
        "原样（只修 dist 符号）": dict(),
        "① +yest 守卫 800": dict(enter_require_yest=800.0),
        "② 改用近边反推": dict(y_from="near"),
        "③ 直行 cos(yaw) 补偿": dict(drive_compensate_yaw=True),
        "①②③ 全补": dict(enter_require_yest=800.0, y_from="near",
                        drive_compensate_yaw=True),
    }
    rows = []
    for name, kw in variants.items():
        row = {"name": name}
        for d in (0.0, -3.0, 3.0, -5.0, 5.0):
            q = replace(base, pitch_true=base.pitch_est + d, **kw)
            r = _rate(q, n, seed)
            row[f"{d:+.0f}"] = (r["success_rate"], r["r5_rate"], r["shots"])
        rows.append(row)
    return rows


def robustness_map(base: SimParams, hs=(200.0, 250.0, 300.0), pitch: float = 25.0,
                   deltas=(-4, -3, -2, -1.5, -1, 0, 1, 1.5, 2, 3, 4),
                   n: int = 50, seed: int = 13) -> dict:
    """相机高度对"俯角误差容忍度"的影响（其他条件不变）。

    解析上 dyest/dδ = h/sin²θ（θ = 起点处蓝区远边的视线俯角）→ h 越大越不敏感；
    这里用蒙特卡洛验证这条推算。
    """
    out = {}
    for h in hs:
        q0 = replace(base, h_true=h, h_est=h, pitch_true=pitch, pitch_est=pitch)
        rows = []
        for d in deltas:
            q = replace(q0, pitch_true=pitch + d)
            r = _rate(q, n, seed)
            rows.append((float(d), r["success_rate"], r["r5_rate"]))
        neg = [d for d, s, g in rows if d <= 0 and g >= 0.90]
        pos = [d for d, s, g in rows if d >= 0 and g >= 0.90]
        out[h] = dict(rows=rows,
                      tol=min(-min(neg) if neg else 0.0, max(pos) if pos else 0.0),
                      tol_lo=-min(neg) if neg else 0.0,
                      tol_hi=max(pos) if pos else 0.0)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true")
    args = ap.parse_args()
    N = 20 if args.quick else 100
    out = {"n": N, "runs": {}}

    print("#" * 78)
    print("# 区域二 三拍方案 · 决策逻辑蒙特卡洛（解析检测，非真模型）")
    print("#" * 78)

    p_fw = _base_params()                      # 固件默认：pitch 20, ytarget 650
    out["runs"]["A0_fw_as_is"] = summarize(
        "A0. 固件原样（dist=yest-ytarget，符号反）：pitch=20 / ytarget=650",
        replace(p_fw, ytarget=650.0, dist_sign="fw"), N)
    out["runs"]["A_fw_sign_fixed"] = summarize(
        "A. 只把符号改对：pitch=20° / ytarget=650",
        replace(p_fw, ytarget=650.0), N)

    p_rec = replace(_base_params(), pitch_true=25.0, pitch_est=25.0, ytarget=900.0)
    out["runs"]["B_p25_yt900"] = summarize("B. 推荐：pitch=25° / ytarget=900", p_rec, N)
    out["runs"]["C_p20_yt900"] = summarize(
        "C. 对照：pitch=20° / ytarget=900", replace(p_rec, pitch_true=20.0, pitch_est=20.0), N)
    out["runs"]["D_p30_yt900"] = summarize(
        "D. 对照：pitch=30° / ytarget=900", replace(p_rec, pitch_true=30.0, pitch_est=30.0), N)
    out["runs"]["E_p25_guard"] = summarize(
        "E. B + yest 守卫 800", replace(p_rec, enter_require_yest=800.0), N)

    # ---- 敏感性 ----
    print("\n" + "#" * 78)
    print("# 标定 / 俯角误差敏感性（每点 %d 次）" % N)
    print("#" * 78)
    sens = sensitivity(p_rec, n=N)
    out["sens"] = sens
    for key, lab in (("degps", "DEGPS"), ("mmps", "MMPS")):
        print(f"\n-- {lab} 标定误差 --")
        for r in sens[key]:
            print(f"   {r['err']*100:+5.0f}%  判定成功 {r['success_rate']*100:5.1f}%   "
                  f"R5 {r['r5_rate']*100:5.1f}%  拍照 {r['shots']:.2f}  耗时 {r['t_s']:.1f}s  "
                  f"{r['fail_reasons']}")
    print("\n-- 真实俯角偏离设定值 --")
    for r in sens["pitch"]:
        print(f"   {r['err']:+5.1f}°  判定成功 {r['success_rate']*100:5.1f}%  "
              f"R5 {r['r5_rate']*100:5.1f}%  |  近边反推 {r['near']['success_rate']*100:5.1f}%  "
              f"R5 {r['near']['r5_rate']*100:5.1f}%")

    # ---- 俯角误差预算 ----
    print("\n-- 俯角误差预算扫描（每点 %d 次）--" % max(20, N // 2))
    bud = pitch_budget(p_rec, n=max(20, N // 2))
    out["pitch_budget"] = bud
    for d, s, g in bud:
        print(f"   {d:+5.1f}°  判定 {s*100:5.1f}%  R5 {g*100:5.1f}%")

    # ---- 缓解方案对照 ----
    print("\n-- 俯角误差下的缓解方案（每点 %d 次，括号里是 R5）--" % max(20, N // 2))
    mit = mitigation_table(p_rec, n=max(20, N // 2))
    out["mitigation"] = mit
    print("   %-22s %s" % ("方案", "  0°      -3°      +3°      -5°      +5°"))
    for row in mit:
        cells = "  ".join(f"{row[k][0]*100:3.0f}%({row[k][1]*100:3.0f}%)" for k in ("+0", "-3", "+3", "-5", "+5"))
        print(f"   {row['name']:<22s} {cells}")
    # 同一张表里的拍照张数（看补丁是不是靠"多拍"换稳定）
    for row in mit:
        print(f"      {row['name']:<20s} 拍照张数 "
              + "  ".join(f"{row[k][2]:.2f}" for k in ("+0", "-3", "+3", "-5", "+5")))

    # ---- 相机高度 → 俯角容忍度 ----
    print("\n-- 相机高度对俯角允差的影响（pitch=25°，每点 %d 次）--" % max(20, N // 2))
    rmap = robustness_map(p_rec, n=max(20, N // 2))
    out["robust_map"] = {f"h{k:.0f}": dict(tol=v["tol"], tol_lo=v["tol_lo"],
                                           tol_hi=v["tol_hi"], rows=v["rows"])
                         for k, v in rmap.items()}
    print("   h(mm)  允差   " + "  ".join(f"{d:+.1f}°" for d in
                                          (-4, -3, -2, -1.5, -1, 0, 1, 1.5, 2, 3, 4)))
    for h, v in rmap.items():
        print(f"   {h:5.0f}  ±{v['tol']:.1f}°  " +
              "  ".join(f"{r[2]*100:4.0f}%" for r in v["rows"]))

    # ---- 图 ----
    fig_success_vs_error(sens, p_rec, os.path.join(HERE, "fig_success_vs_error.png"))

    # 轨迹图：成功 3 条 + 三类失败各 1 条（失败样本故意用偏差参数制造）
    def collect(q: SimParams, n: int, seed: int) -> list:
        rng = np.random.default_rng(seed)
        out = []
        for _ in range(n):
            pose0 = sample_start(rng)
            out.append(run_episode(pose0, q, rng, record=True))
        return out

    runs = []
    for r in collect(p_rec, 30, 3):
        if r.success and r.r5:
            runs.append(dict(res=r, path=r.path, cat="ok"))
            if len([x for x in runs if x["cat"] == "ok"]) >= 3:
                break
    for r in collect(replace(p_rec, mmps_true=p_rec.mmps_est * 0.6), 30, 4):
        if r.success and not r.r5:
            runs.append(dict(res=r, path=r.path, cat="false"))
            break
    for r in collect(replace(p_rec, pitch_true=p_rec.pitch_est + 3.0), 30, 5):
        if not r.success:
            runs.append(dict(res=r, path=r.path, cat="over"))
            break
    for r in collect(replace(p_rec, pitch_true=p_rec.pitch_est - 3.0), 30, 6):
        if r.success and not r.r5:
            runs.append(dict(res=r, path=r.path, cat="under"))
            break
    for r in collect(replace(p_rec, mmps_true=p_rec.mmps_est * 1.4), 40, 7):
        if not r.success:
            runs.append(dict(res=r, path=r.path, cat="slow"))
            break
    fig_trajectory(runs, os.path.join(HERE, "fig_trajectory.png"))

    with open(os.path.join(HERE, "_mc.json"), "w", encoding="utf-8") as f:
        json.dump(out, f, ensure_ascii=False, indent=1, default=str)
    print("\n已写 _mc.json / fig_success_vs_error.png / fig_trajectory.png")


if __name__ == "__main__":
    main()
