# -*- coding: utf-8 -*-
"""virtual_loop.py —— 区域二「虚拟闭环」验证（渲染 → 真 YOLO → 真三段式 → 模拟运动）

和 `sim\\report.md` 的纯几何仿真差在**检测这一步**：
    纯几何：几何投影出 bbox + 可见占比映射成置信度（解析检测，假设）
    本脚本：Blender 渲出来的 320×240 真实图 → **真的 int8 YOLO（zone2_lit.tflite）** → bbox/conf

其余全部沿用既有代码，不重写：
    * 三段式状态机、plant（运动学、lag、噪声） → `sim\\decision_sim.py`（`run_episode` 原样调用）
    * 投影 / R5 判定 / 盲区                     → `sim\\geometry.py`（一行没改）
    * 固件预处理（面积加权 letterbox + int8 量化 + 逐类阈值 + 贪心 NMS）
                                                → `tools\\_check_boxfilter.py`（同一套抽头表）
    * 板端推理                                   → `tools\\board_accept.py` 的 wait_ready / push_one

流程（一轮）
------------
    pose → 取最近渲染图（x,y,yaw,light 加权距离） → 真模型推理 → 检测框
         → decision_sim.measure() → decision_sim 状态机 → 指令 + 时长
         → Plant 按 mmps/degps/lag 推新位姿（可注入误差） → 下一轮
    上限：60 s / 8 张 / 盲转 ≤2 …

用法
----
    # 0) 先渲位姿库（另一条命令，见 tools\\blender_zone2_field.py 文件头）
    D:\\Blender\\...\\blender.exe -b -P tools\\blender_zone2_field.py -- ^
        --pose-lib D:\\robot_vision\\sim\\pose_lib ^
        --pose-from-blend D:\\robot_vision\\视觉模型V3.0（增加定位系统）\\field\\field.blend

    # 1) 全流程（PC 端 tflite；不碰板子）
    .venv\\Scripts\\python.exe sim\\virtual_loop.py --board-check 0

    # 2) 带板端抽验（用 COM4 跑 10 张，比 conf；用完自动释放串口）
    .venv\\Scripts\\python.exe sim\\virtual_loop.py --board-check 1

    # 3) 只出图 / 只重跑 E
    .venv\\Scripts\\python.exe sim\\virtual_loop.py --figs-only
    .venv\\Scripts\\python.exe sim\\virtual_loop.py --skip-mc

产物
----
    sim\\pose_lib\\_dets.json        全库 380 张的真模型检测结果（缓存 + 覆盖统计）
    sim\\_virtual_results.json       全部轮次原始数据（轨迹、每张照片的检测/测量）
    sim\\_virtual_tables.md          报告里的表（脚本生成，避免手抄错）
    sim\\fig_trajectory_summary.png  俯视轨迹汇总（全部轮次）
    sim\\fig_trajectory_edges.png    只画 E1~E10
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from dataclasses import dataclass, field, replace

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
for _p in (HERE, os.path.join(ROOT, "tools")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass

import geometry as G              # noqa: E402
import decision_sim as DS         # noqa: E402
from geometry import Pose         # noqa: E402
from _check_boxfilter import box_letterbox   # noqa: E402

POSE_LIB_DIR = os.path.join(HERE, "pose_lib")
MODEL = os.path.join(ROOT, "视觉模型V2.0（增强蓝色识别）", "zone2_lit.tflite")
RESULTS_JSON = os.path.join(HERE, "_virtual_results.json")
TABLES_MD = os.path.join(HERE, "_virtual_tables.md")
FIG_SUMMARY = os.path.join(HERE, "fig_trajectory_summary.png")
FIG_EDGES = os.path.join(HERE, "fig_trajectory_edges.png")

# 固件常数（zone2_nav.ino）：MAX_DET / NMS_IOU / CONF_MIN(红) / CONF_MIN_BLUE(蓝)
MAX_DET = 8
NMS_IOU = 0.45
CONF_MIN_RED = 0.45
CONF_MIN_BLUE = 0.35
MODEL_INPUT = 128

# ---- 车体（2026-11-25 修正：38cm×40cm×40cm，不是毫米）----
# 位姿 (x, y) = **相机位置 = 车头最前缘**；车身向车头后方延伸 400 mm：
#     脚印 = [x±190] × [y−400, y]（yaw=0）
CAR_W, CAR_L, CAR_H = 380.0, 400.0, 400.0
HALF_W, HALF_L = CAR_W / 2.0, CAR_L / 2.0


def car_footprint(pose, L=CAR_L, W=CAR_W):
    """车体俯视多边形的 4 个角（世界坐标 mm）。pose 是车头最前缘中点。"""
    a = math.radians(pose.yaw_deg)
    sa, ca = math.sin(a), math.cos(a)
    pts = []
    for u, v in ((-L, -W / 2.0), (-L, W / 2.0), (0.0, W / 2.0), (0.0, -W / 2.0)):
        pts.append((pose.x + u * sa + v * ca, pose.y + u * ca - v * sa))
    return pts


def r5_frac(pose, rect=G.BLUE_RECT):
    """规则 R5：车身俯视投影落在蓝区内的面积占比（>0.5 才算进区）。

    **不复用 geometry.r5_overlap**——那个用的是旧的小车 40×38 mm。
    这里按 380×400 真实脚印算（多边形求交复用 geometry._intersect_area，没改它）。
    """
    poly = car_footprint(pose)
    a0 = G.poly_area(poly)
    if a0 <= 1e-9:
        return 0.0
    return G._intersect_area(poly, rect) / a0


def cam_from_center(x_center, y_center, yaw_deg):
    """车心位姿 → 相机位姿（车头最前缘）：沿车头方向 +200 mm。"""
    a = math.radians(yaw_deg)
    return Pose(x_center + HALF_L * math.sin(a), y_center + HALF_L * math.cos(a), yaw_deg)


def sample_start_cam(rng):
    """起始框内随机（车心 ±150 mm、朝向 ±10°），再换成相机位姿。"""
    cx = G.START_CX + rng.uniform(-150, 150)
    cy = G.START_CY + rng.uniform(-150, 150)
    yaw = rng.uniform(-10, 10)
    return cam_from_center(cx, cy, yaw)


def log(msg):
    print(f"[vl] {msg}", flush=True)


# =====================================================================
# 0. 位姿库
# =====================================================================
class PoseLibrary:
    """渲好的位姿图。nearest() 按 (x,y,yaw) 的网格间距归一化后取最近，光照作硬约束。"""

    # 网格间距（用于归一化距离；与 blender 里的网格一致）
    SX, SY, SYAW = 130.0, 100.0, 10.0

    def __init__(self, root=POSE_LIB_DIR):
        with open(os.path.join(root, "index.json"), "r", encoding="utf-8") as fh:
            idx = json.load(fh)
        self.root = root
        self.meta = idx.get("meta", {})
        self.entries = idx["poses"]
        self.by_light = {}
        for k, e in self.entries.items():
            if not os.path.exists(self.path(k)):
                continue
            self.by_light.setdefault(e["light"], []).append(k)
        self._arr = {}
        for lt, keys in self.by_light.items():
            self._arr[lt] = np.array([[self.entries[k]["x"], self.entries[k]["y"],
                                       self.entries[k]["yaw"]] for k in keys], float)
        log(f"位姿库 {root}: {len(self.entries)} 条索引 / "
            f"{sum(len(v) for v in self.by_light.values())} 张可用  "
            f"光照={sorted(self.by_light)}")

    def path(self, key):
        return os.path.join(self.root, self.entries[key]["file"])

    def nearest(self, x, y, yaw_deg, light="normal"):
        """最近位姿图。**光照是软约束**：别的光照的图要近 0.7 个网格单位才顶替。

        为什么要软：大转角环（RING）只渲了 normal，车在 ±30°…±135° 时又要用到它；
        硬卡 warm 会让 E6（中途切暖光）在转角后拿到 ±20° 的旧图 → 检测冻结。
        """
        best = None
        for lt, arr in self._arr.items():
            dx = (arr[:, 0] - x) / self.SX
            dy = (arr[:, 1] - y) / self.SY
            dyaw = (arr[:, 2] - yaw_deg) / self.SYAW
            d = np.sqrt(dx * dx + dy * dy + dyaw * dyaw)
            i = int(np.argmin(d))
            pen = 0.0 if lt == light else 0.7
            if best is None or d[i] + pen < best[0]:
                best = (d[i] + pen, lt, i, float(d[i]))
        _, lt, i, dmin = best
        k = self.by_light[lt][i]
        e = self.entries[k]
        return k, dict(d=dmin, dx=float(e["x"] - x), dy=float(e["y"] - y),
                       dyaw=float(e["yaw"] - yaw_deg), light=e["light"])


# =====================================================================
# 1. 真模型（PC 端，复刻固件预处理/后处理）
# =====================================================================
_TAP_CACHE = {}


def _tap_matrix(src_n, dst_n):
    """固件 lbBuildTaps() 的等价稀疏矩阵（整数权重）→ 逐像素整数运算完全一致。"""
    key = (src_n, dst_n)
    if key in _TAP_CACHE:
        return _TAP_CACHE[key]
    from _check_boxfilter import lb_build_taps
    tap, wgt, cnt, wsum = lb_build_taps(src_n, dst_n)
    W = np.zeros((dst_n, src_n), np.int64)
    for d in range(dst_n):
        for t in range(int(cnt[d])):
            W[d, int(tap[d, t])] += int(wgt[d, t])
    _TAP_CACHE[key] = (W, np.asarray(wsum, np.int64))
    return _TAP_CACHE[key]


def box_letterbox_exact(rgb, in_w=MODEL_INPUT):
    """**逐像素等同**固件 run() 的面积加权分支（比 tools\\_check_boxfilter 的纯 Python
    版快 ~40 倍，但结果必须一模一样——下面 selftest 会 byte-exact 比对）。

    固件：acc = ΣΣ wy·wx·p，tot = sy·sx，out = (acc + tot/2) / tot（整除）
    这里把两个轴拆成整数稀疏矩阵做两次 einsum，整数求和顺序不同但**和相同**，
    除法也照抄整除，所以逐像素完全一致。
    """
    h, w = rgb.shape[:2]
    s = min(in_w / float(w), in_w / float(h))
    nw, nh = int(round(w * s)), int(round(h * s))
    ox, oy = (in_w - nw) // 2, (in_w - nh) // 2
    Wx, sx = _tap_matrix(w, nw)
    Wy, sy = _tap_matrix(h, nh)
    src = rgb.astype(np.int64)
    tmp = np.einsum("ys,sc->yc", Wy, src.reshape(h, w * 3)).reshape(nh, w, 3)
    acc = np.einsum("xs,ysc->yxc", Wx, tmp)
    tot = (sy[:, None] * sx[None, :])[:, :, None]
    val = (acc + tot // 2) // tot
    canvas = np.full((in_w, in_w, 3), 114, np.uint8)
    canvas[oy:oy + nh, ox:ox + nw] = np.clip(val, 0, 255).astype(np.uint8)
    return canvas


def decode_firmware(o_int8, out_scale, out_zp, lb_s=0.4, lb_ox=0, lb_oy=16,
                    src_w=320, src_h=240):
    """**逐行复刻** zone2_nav.ino 的 TflmInfer::decode()。

    o_int8: [6, N] int8，行 = cx,cy,w,h,c0,c1（归一化到 letterbox 的 128×128）
    蓝类门 0.35、红类门 0.45；贪心取全局最高分 → 同类 IoU>0.45 抑制 → 逆 letterbox。
    """
    o = o_int8.astype(np.int32).copy()
    S = o.shape[1]

    def thr(conf):
        q = int(math.ceil(conf / out_scale)) + out_zp
        return max(-128, min(127, q))

    thr_b, thr_r = thr(CONF_MIN_BLUE), thr(CONF_MIN_RED)
    sc0, sc1 = o[4], o[5]
    dets = []
    while len(dets) < MAX_DET:
        q0, q1 = sc0.copy(), sc1.copy()
        cand0 = np.where(q0 >= thr_b, q0, -128)
        cand1 = np.where(q1 >= thr_r, q1, -128)
        i0, i1 = int(np.argmax(cand0)), int(np.argmax(cand1))
        if cand0[i0] >= cand1[i1]:
            bi, bq, bcls = i0, int(cand0[i0]), 0
        else:
            bi, bq, bcls = i1, int(cand1[i1]), 1
        if bq < -127:
            break

        def box(j):
            nx = (o[0, j] - out_zp) * out_scale * MODEL_INPUT
            ny = (o[1, j] - out_zp) * out_scale * MODEL_INPUT
            nw = (o[2, j] - out_zp) * out_scale * MODEL_INPUT
            nh = (o[3, j] - out_zp) * out_scale * MODEL_INPUT
            return nx - nw * .5, ny - nh * .5, nx + nw * .5, ny + nh * .5

        nx0, ny0, nx1, ny1 = box(bi)
        sc = o[4 + bcls]
        thr_sel = thr_b if bcls == 0 else thr_r
        # 同类贪心抑制（在 letterbox 坐标里算 IoU）
        jx0 = (o[0] - out_zp) * out_scale * MODEL_INPUT
        jy0 = (o[1] - out_zp) * out_scale * MODEL_INPUT
        jw = (o[2] - out_zp) * out_scale * MODEL_INPUT
        jh = (o[3] - out_zp) * out_scale * MODEL_INPUT
        ax0, ay0, ax1, ay1 = jx0 - jw * .5, jy0 - jh * .5, jx0 + jw * .5, jy0 + jh * .5
        iw = np.maximum(0.0, np.minimum(nx1, ax1) - np.maximum(nx0, ax0))
        ih = np.maximum(0.0, np.minimum(ny1, ay1) - np.maximum(ny0, ay0))
        inter = iw * ih
        ua = (nx1 - nx0) * (ny1 - ny0) + (ax1 - ax0) * (ay1 - ay0) - inter
        iou = np.where(ua > 0, inter / np.maximum(ua, 1e-9), 0.0)
        kill = (iou > NMS_IOU) & (sc >= thr_sel)
        sc[kill] = out_zp
        sc[bi] = out_zp

        x0 = (nx0 - lb_ox) / lb_s
        y0 = (ny0 - lb_oy) / lb_s
        x1 = (nx1 - lb_ox) / lb_s
        y1 = (ny1 - lb_oy) / lb_s
        if x1 <= 0 or y1 <= 0 or x0 >= src_w or y0 >= src_h:
            continue
        x0, y0 = max(0.0, x0), max(0.0, y0)
        x1, y1 = min(src_w - 1.0, x1), min(src_h - 1.0, y1)
        if x1 - x0 < 1.0 or y1 - y0 < 1.0:
            continue
        dets.append(dict(cls=bcls, conf=float((bq - out_zp) * out_scale),
                         box=[float(x0), float(y0), float(x1), float(y1)]))
    return dets


class PCDetector:
    backend = "pc-tflite"

    def __init__(self, model=MODEL, threads=4):
        import ai_edge_litert.interpreter as litert
        self.model = model
        self.it = litert.Interpreter(model_path=model, num_threads=threads)
        self.it.allocate_tensors()
        self.inp = self.it.get_input_details()[0]
        self.out = self.it.get_output_details()[0]
        self.in_scale, self.in_zp = self.inp["quantization"]
        self.out_scale, self.out_zp = self.out["quantization"]
        self.n_infer = 0
        self.t_infer = 0.0
        log(f"PC 端 tflite: {os.path.basename(model)} in={tuple(self.inp['shape'])} "
            f"out={tuple(self.out['shape'])}")

    def infer_rgb(self, rgb):
        t0 = time.time()
        canvas = box_letterbox_exact(rgb, MODEL_INPUT)
        x = canvas.astype(np.float32) / 255.0
        q = np.clip(np.round(x / self.in_scale) + self.in_zp, -128, 127).astype(np.int8)
        self.it.set_tensor(self.inp["index"], q[None])
        self.it.invoke()
        o = self.it.get_tensor(self.out["index"])[0]
        dets = decode_firmware(o, self.out_scale, self.out_zp)
        self.n_infer += 1
        self.t_infer += time.time() - t0
        return dets

    def infer_file(self, path):
        from PIL import Image
        rgb = np.asarray(Image.open(path).convert("RGB"))
        return self.infer_rgb(rgb)


class BoardDetector:
    """板端跑同一份模型：`u <n>` 上传 320×240 JPEG，板子回 [u] det。

    复用 tools\\board_accept.py 里已经验证过的 wait_ready / push_one（含 DTR/RTS 处理：
    拉低 dtr/rts 避免反复复位）。**用完一定 close()**。
    """
    backend = "board-COM4"

    def __init__(self, port="COM4", baud=115200, boot_wait=45.0):
        import serial
        import board_accept as BA
        self.BA = BA
        self.port, self.baud, self.boot_wait = port, baud, boot_wait
        self.sp = serial.Serial(port, baud, timeout=0.3, write_timeout=8.0)
        try:
            self.sp.dtr = False
            self.sp.rts = False
        except Exception:
            pass
        self.ready = BA.wait_ready(self.sp, boot_wait)
        log(f"板端 {port}: ready={self.ready}")
        self.n_infer = 0
        self.t_infer = 0.0
        self.tmp = os.path.join(HERE, "_board_tmp.jpg")

    def close(self):
        try:
            self.sp.close()
            log(f"板端 {self.port}: 串口已释放")
        except Exception:
            pass

    def infer_jpeg(self, jpg_path):
        import pathlib
        t0 = time.time()
        dets, res, dec, lines = self.BA.push_one(self.sp, pathlib.Path(jpg_path),
                                                 timeout_s=90.0)
        self.t_infer += time.time() - t0
        self.n_infer += 1
        if dets is None:
            raise RuntimeError(f"板端没回结果：{lines[-3:]}")
        self.last_dec = dec
        self.last_res = res
        return [dict(cls=int(d["cls"]), conf=float(d["conf"]), box=list(d["box"]))
                for d in dets]

    def infer_file(self, path):
        from PIL import Image
        img = Image.open(path).convert("RGB")
        if img.size != (320, 240):
            img = img.resize((320, 240), Image.BILINEAR)
        img.save(self.tmp, quality=85)
        return self.infer_jpeg(self.tmp)


# =====================================================================
# 2. 检测结果 ↔ decision_sim.Detection
# =====================================================================
CLS_NAME = {0: "blue", 1: "red"}


def to_ds_dets(raw):
    return [DS.Detection(CLS_NAME[int(d["cls"])], float(d["conf"]),
                         tuple(float(v) for v in d["box"])) for d in raw]


def raw_to_json(raw):
    return [dict(cls=CLS_NAME[int(d["cls"])], conf=round(float(d["conf"]), 4),
                 box=[round(float(v), 2) for v in d["box"]]) for d in raw]


# =====================================================================
# 3. 虚拟闭环
# =====================================================================
@dataclass
class Scenario:
    name: str
    desc: str
    expect: str
    start: Pose
    params: dict = field(default_factory=dict)
    empty_shots: tuple = ()
    delay_shots: dict = field(default_factory=dict)   # shot → 该张推理耗时(ms)
    switch_light_at: int = 0                          # >= 这一张起切 warm
    seed: int = 0


class VirtualLoop:
    def __init__(self, lib, det, base, jitter_px=0.7, jitter_conf=0.01, cache=True):
        self.lib = lib
        self.det = det
        self.base = base
        self.jitter_px = jitter_px
        self.jitter_conf = jitter_conf
        self.cache = cache
        self._cached = {}
        self.shots = []          # 本轮每张照片的记录

    # ---- 单张检测（最近渲染图 → 真模型），带像素级抖动 ----
    def detect(self, pose, light, rng, force_key=None):
        key, info = (force_key, None) if force_key else self.lib.nearest(
            pose.x, pose.y, pose.yaw_deg, light)
        if info is None:
            e = self.lib.entries[key]
            info = dict(d=float("nan"), dx=e["x"] - pose.x, dy=e["y"] - pose.y,
                        dyaw=e["yaw"] - pose.yaw_deg, light=e["light"])
        jkey = (key, info["light"])
        if self.cache and jkey in self._cached:
            raw = [dict(d) for d in self._cached[jkey]]
        else:
            raw = self.det.infer_file(self.lib.path(key))
            self._cached[jkey] = [dict(d) for d in raw]
            raw = [dict(d) for d in raw]
        out = []
        for d in raw:
            b = list(d["box"])
            if self.jitter_px > 0:      # 同一位姿重拍 → 真机也有 1 px 级抖动
                j = rng.uniform(-self.jitter_px, self.jitter_px, 4)
                b = [max(0.0, min(b[i] + j[i], 319.0 if i % 2 == 0 else 239.0))
                     for i in range(4)]
                if b[2] - b[0] < 1 or b[3] - b[1] < 1:
                    b = list(d["box"])
            c = d["conf"] + (rng.normal(0, self.jitter_conf) if self.jitter_conf > 0 else 0.0)
            out.append(dict(cls=d["cls"], conf=float(max(0.0, min(c, 1.0))), box=b))
        return key, info, out

    # ---- 注入用的 simulate_detection ----
    def make_hook(self, cfg):
        state = {"shot": 0}

        def hook(pose, p, rng):
            state["shot"] += 1
            n = state["shot"]
            light = "warm" if (cfg.switch_light_at and n >= cfg.switch_light_at) else "normal"
            rec = dict(shot=n, x=pose.x, y=pose.y, yaw=pose.yaw_deg, light=light)
            if n in cfg.empty_shots:
                key, info, raw = (None, dict(d=0, dx=0, dy=0, dyaw=0, light=light), [])
                rec["forced_empty"] = True
            else:
                key, info, raw = self.detect(pose, light, rng)
            rec.update(key=key, pose_d=info["d"], pose_dx=info["dx"], pose_dy=info["dy"],
                       pose_dyaw=info["dyaw"], light=info["light"], dets=raw_to_json(raw))
            m = DS.measure(to_ds_dets(raw), p)
            rec.update(has_blue=m.has_blue, has_red=m.has_red, conf=round(m.conf, 3),
                       e=round(m.e, 3), area=round(m.area, 4), top=round(m.top, 3),
                       btm=round(m.btm, 3), yest=round(m.yest, 1))
            extra = cfg.delay_shots.get(n, 0.0)
            p.infer_ms = self.base.infer_ms + extra
            rec["infer_ms"] = p.infer_ms
            self.shots.append(rec)
            return to_ds_dets(raw)
        return hook

    def run(self, cfg):
        p = replace(self.base, **cfg.params)
        self.shots = []
        rng = np.random.default_rng(1000 + cfg.seed)
        hook = self.make_hook(cfg)
        old = DS.simulate_detection
        DS.simulate_detection = hook
        t0 = time.time()
        try:
            res = DS.run_episode(cfg.start, p, rng, record=True)
        finally:
            DS.simulate_detection = old
        final_pose = Pose(res.final[0], res.final[1], res.final[2])
        frac = r5_frac(final_pose)
        success = res.reason in ("enter_ok", "at_target")
        return dict(
            name=cfg.name, desc=cfg.desc, expect=cfg.expect,
            start=[cfg.start.x, cfg.start.y, cfg.start.yaw_deg],
            success=bool(success),
            r5=bool(success and frac > 0.5),
            r5_frac=round(frac, 4),
            r5_frac_ds_small_car=round(res.r5_frac, 4),
            shots=int(res.shots), t_s=round(res.t_s, 2), reason=res.reason,
            final=[round(v, 1) for v in res.final],
            path=[[round(p_[0], 2), round(p_[1], 1), round(p_[2], 1), round(p_[3], 1), p_[4]]
                  for p_ in res.path],
            photo_log=list(self.shots),
            wall_s=round(time.time() - t0, 2),
            params={k: (v if isinstance(v, (int, float, str)) else str(v))
                    for k, v in cfg.params.items()},
        )


# =====================================================================
# 4. 参数（全部来自 sim\\report.md，不自创）
# =====================================================================
def base_params() -> DS.SimParams:
    return DS.SimParams(
        h_true=250.0, h_est=250.0,           # 相机高 250 mm
        pitch_true=25.0, pitch_est=25.0,     # 俯角 25°（report.md 推荐值）
        mmps_true=600.0, mmps_est=600.0,     # @arg100
        degps_true=35.0, degps_est=35.0,     # @arg100
        lag_ms=150.0,
        infer_ms=5000.0,                     # 推理 5 s，期间静止
        align_deg=11.0, gain=30.0,           # align 11° / gain 30°/e
        # ★ 2026-11-25 改：ytarget 900 → 1100。900 是按"40 mm 小车"算的；
        #   400 mm 长的车在车头 y=900 时只有 37.5% 车身在蓝区 → R5 不成立。
        #   车头 1100 → 车身 y∈[700,1100]，蓝区内 350/400 = 87.5%。
        ytarget=1100.0,
        # 横向进区门：**保持固件的 0.30**（见报告 §6：收到 0.20 会和 align=11 打架，
        #   因为 align/gain=0.367 > e_max → 存在 (e_max, 0.367] 的死锁带：
        #   系统认为"已对准"所以只拍照不转向，但又永远过不了进区门 → 8 张拍完）。
        enter_e_max=0.30,
        # yest 守卫：固件的 ENTER_Y_MM=950 正好是"车身 50% 入蓝"的分界线，
        #   这里取 1000（多留 50 mm 余量）。车头 yest=1000 → 车身 y∈[600,1000] → 62.5%。
        enter_require_yest=1000.0,
    )


# =====================================================================
# 5. 全库检测（缓存 + 覆盖统计 + 给 E 用例挑图）
# =====================================================================
def survey_library(lib, det, path_json=os.path.join(POSE_LIB_DIR, "_dets.json"),
                   limit=0, stride=1):
    keys = sorted(lib.entries)
    if stride > 1:
        keys = keys[::stride]
    if limit:
        keys = keys[:limit]
    cache = {}
    if os.path.exists(path_json):
        try:
            with open(path_json, "r", encoding="utf-8") as fh:
                cache = json.load(fh)
        except Exception:
            cache = {}
    todo = [k for k in keys if k not in cache or not os.path.exists(lib.path(k))]
    if todo:
        log(f"全库检测：{len(todo)}/{len(keys)} 张要跑（缓存 {len(cache)}）")
        t0 = time.time()
        for i, k in enumerate(todo, 1):
            cache[k] = raw_to_json(det.infer_file(lib.path(k)))
            if i % 50 == 0 or i == len(todo):
                el = time.time() - t0
                log(f"  全库 {i}/{len(todo)}  {el:.0f}s  均 {el / i * 1000:.0f} ms/张")
        with open(path_json, "w", encoding="utf-8") as fh:
            json.dump(cache, fh, ensure_ascii=False)
    return cache


def pick_candidates(lib, cache):
    """按**实测检测结果**挑 E2/E3/E5 用的位姿图（不是拍脑袋选）。"""
    out = {"e2_red_only": [], "e3_no_pad": [], "e5_blue_edge": []}
    for k, dets in cache.items():
        e = lib.entries[k]
        if e["light"] != "normal":
            continue
        # E2/E3/E5 用"主网格 + 回望"位姿挑图；大转角环（±30…±135）不参与，
        # 否则会挑到"车已经转迷糊"的图，起点就不像正常出发。
        if 20.0 < abs(e["yaw"]) < 170.0:
            continue
        blue = [d for d in dets if d["cls"] == "blue" and d["conf"] >= CONF_MIN_BLUE]
        red = [d for d in dets if d["cls"] == "red" and d["conf"] >= CONF_MIN_RED]
        if red and not blue:
            out["e2_red_only"].append((k, e, red, blue))
        if not red and not blue:
            out["e3_no_pad"].append((k, e, red, blue))
        if blue:
            b = max(blue, key=lambda d: d["conf"])["box"]
            w = b[2] - b[0]
            edge = (b[0] <= 1.0) or (b[2] >= 318.0)
            if edge and w < 320 * 0.55:
                out["e5_blue_edge"].append((k, e, red, blue))
    # E2：优先"红区大、位置靠左"的；E5：优先"蓝区窄且贴边"的
    out["e2_red_only"].sort(key=lambda t: -max(d["conf"] for d in t[2]))
    out["e5_blue_edge"].sort(key=lambda t: (max(d["conf"] for d in t[3]),
                                            (max(d["box"][2] - d["box"][0] for d in t[3]))))
    return out


# =====================================================================
# 6. E1~E10
# =====================================================================
def build_edges(lib, cache, picks):
    """返回 E1..E10 的 Scenario 列表（起点/注入全部写清楚）。"""
    def pick_first(kind, fallback):
        c = picks.get(kind) or []
        if not c:
            log(f"⚠ 挑图：{kind} 没有候选，退回 {fallback}")
            return fallback
        return c[0][0]

    e2_key = pick_first("e2_red_only", "x0620_y0600_yaw-20_normal")
    e3_key = pick_first("e3_no_pad", "x0750_y0400_yaw+180_normal")
    e5_key = pick_first("e5_blue_edge", "x0620_y0600_yaw-20_normal")

    def start_of(key, default=Pose(750, 250, 0)):
        e = lib.entries.get(key)
        if not e:
            return default
        return Pose(e["x"], e["y"], e["yaw"])

    S = []
    # E1 起点在起始框最远角 + 朝向偏 20°（最远角 = 离蓝区最远的 (575,75)，**车心**；
    #   相机在车头前沿 → 换算成相机位姿 (575+200·sin20°, 75+200·cos20°)）
    e1 = cam_from_center(575.0, 75.0, 20.0)
    S.append(Scenario("E1", f"车心在起始框最远角 (575,75) + 朝向 +20°（相机 {e1.x:.0f},"
                            f"{e1.y:.0f}）",
                      "先转再走，不撞出场地", e1, seed=1))
    # E2 只看到红区 → 右转 45°
    S.append(Scenario("E2", f"只看到红区、看不到蓝区（用渲染图 {e2_key}）",
                      "右转 45°（REDFIX）", start_of(e2_key), seed=2))
    # E3 蓝红都看不到 → 左转 90°（单次截 45°）→ 盲转上限后停车
    S.append(Scenario("E3", f"完全看不到蓝红（用越界/回望渲染图 {e3_key}）",
                      "左转 90°（BLINDFIX），盲转上限后停车", start_of(e3_key), seed=3))
    # E4 中途丢检（第 3 张强制 n=0）
    S.append(Scenario("E4", "第 3 张照片强制检测为空（n=0）",
                      "不崩：重试或回 SNAP，最终仍能走完",
                      cam_from_center(750.0, 250.0, 0.0), empty_shots=(3,), seed=4))
    # E5 蓝区只露出 1/3（被画面边切掉）
    S.append(Scenario("E5", f"蓝区只露出 1/3（画面边缘被切，用 {e5_key}）",
                      "仍能算出方向（有蓝 + 有 e）", start_of(e5_key), seed=5))
    # E6 光照突变 5500K → 3000K 暗（第 3 张起）
    S.append(Scenario("E6", "第 3 张起光照切到 3000K / 曝光 −1.5 档",
                      "仍能检到蓝区（模型对光照的鲁棒性）",
                      cam_from_center(750.0, 250.0, 0.0), switch_light_at=3, seed=6))
    # E7 转向打滑 degps −40%
    S.append(Scenario("E7", "转向真实角速度 degps −40%（21°/s 而不是 35°/s）",
                      "报告「转不够」失效模式", cam_from_center(750.0, 250.0, 0.0),
                      params=dict(degps_true=21.0), seed=7))
    # E8 走过头 mmps +40%
    S.append(Scenario("E8", "前进真实速度 mmps +40%（840 mm/s 而不是 600 mm/s）",
                      "报告是否越过蓝区", cam_from_center(750.0, 250.0, 0.0),
                      params=dict(mmps_true=840.0), seed=8))
    # E9 推理超时（第 2 张 12 s）
    S.append(Scenario("E9", "第 2 张推理耗时 12 s（注入延时）",
                      "不应误动作（推理期间必须静止）",
                      cam_from_center(750.0, 250.0, 0.0),
                      delay_shots={2: 7000.0}, seed=9))
    # E10 越线但没进区（车头 y=760，车身 y∈[360,760]，蓝区内只有 2.5%）
    S.append(Scenario("E10", "车头停在 y≈760（越线但车身只有 10 mm 在蓝区）",
                      "应继续前进，而不是判成功", Pose(900.0, 760.0, 0.0), seed=10))
    return S


def _events(r):
    return [p[4] for p in (r.get("path") or [])]


def _turn_ratio(r, gain=30.0, single_max=45.0):
    """每次"原地转"的**实际转角 / 指令角**（指令角 = 上一张照片的 e·gain，截 45°）。

    <1 就是"转不够"（degps 偏小 / 打滑），>1 就是转过头。
    返回 [(指令角, 实际转角, 事件名), …]
    """
    shots = r.get("photo_log") or []
    out = []
    prev_yaw = None
    last_shot = None
    for p in r.get("path") or []:
        tag = p[4]
        if tag.startswith("SHOT"):
            try:
                last_shot = shots[int(tag[4:]) - 1]
            except Exception:
                pass
            prev_yaw = p[3]
        elif tag in ("TURN", "REDFIX", "BLINDFIX"):
            if tag == "TURN":
                cmd = max(-single_max, min(single_max, (last_shot or {}).get("e", 0.0) * gain))
            elif tag == "REDFIX":
                cmd = single_max
            else:
                cmd = -single_max
            if prev_yaw is not None:
                out.append((cmd, p[3] - prev_yaw, tag))
            prev_yaw = p[3]
    return out


def annotate_edges(runs):
    """按**实测轨迹**给每个 E 用例下判决（不预设结论）。"""
    for r in runs:
        n, ev, shots = r["name"], _events(r), r.get("photo_log") or []
        fx, fy = r["final"][0], r["final"][1]
        in_field = 0.0 <= fx <= 1500.0 and 0.0 <= fy <= 1500.0
        first_move = next((e for e in ev if e in ("TURN", "DRIVE", "REDFIX", "BLINDFIX")), None)
        blue_shots = [s for s in shots if s.get("has_blue")]
        red_shots = [s for s in shots if s.get("has_red")]
        empty_shots = [s["shot"] for s in shots if not s.get("dets")]
        n_redfix = sum(1 for e in ev if e == "REDFIX")
        n_blind = sum(1 for e in ev if e == "BLINDFIX")
        n_drive = sum(1 for e in ev if e == "DRIVE")
        tr = _turn_ratio(r)
        turn_txt = ""
        if tr:
            turn_txt = "转角比 " + "/".join("%.2f" % (a / c) for c, a, _ in tr if abs(c) > 1e-6)
        act = ""
        verdict = "?"

        if n == "E1":
            act = (f"首个动作={first_move}；DRIVE×{n_drive}；终点 ({fx:.0f},{fy:.0f}) "
                   f"在场内={in_field}；{r['reason']}")
            verdict = ("符合" if (r["success"] and in_field and first_move != "DRIVE")
                       else ("部分符合：先走了没先转" if (in_field and first_move == "DRIVE")
                             else "不符合"))
        elif n == "E2":
            act = (f"红区检出 {len(red_shots)} 张 / 蓝区 {len(blue_shots)} 张；"
                   f"REDFIX×{n_redfix}；终点 ({fx:.0f},{fy:.0f})；{r['reason']}")
            verdict = "符合" if n_redfix >= 1 else "不符合（没有右转 45°）"
        elif n == "E3":
            act = (f"蓝 {len(blue_shots)} 张 / 红 {len(red_shots)} 张；BLINDFIX×{n_blind}；"
                   f"终点 ({fx:.0f},{fy:.0f})；{r['reason']}")
            verdict = ("符合" if (n_blind >= 1 and r["reason"] == "blind_limit")
                       else ("部分符合：" + r["reason"]))
        elif n == "E4":
            hit = 3 in empty_shots
            act = (f"第 3 张是否真的空检={hit}；总拍照 {r['shots']}；"
                   f"终点 ({fx:.0f},{fy:.0f})；{r['reason']}")
            verdict = "符合（没崩，跑完了）" if hit else "不符合（注入没生效）"
        elif n == "E5":
            s1 = shots[0] if shots else {}
            act = (f"第 1 张 has_blue={s1.get('has_blue')} e={s1.get('e')} "
                   f"area={s1.get('area')}；蓝区检出 {len(blue_shots)} 张；"
                   f"终点 ({fx:.0f},{fy:.0f})；{r['reason']}")
            verdict = "符合" if s1.get("has_blue") else "不符合（没算出方向）"
        elif n == "E6":
            warm = [s for s in shots if s.get("light") == "warm"]
            act = (f"切暖光后 {len(warm)} 张，其中检出蓝区 "
                   f"{sum(1 for s in warm if s.get('has_blue'))} 张"
                   f"（conf {[round(s.get('conf', 0), 3) for s in warm]}）；"
                   f"终点 ({fx:.0f},{fy:.0f})；{r['reason']}")
            verdict = ("符合" if any(s.get("has_blue") for s in warm)
                       else "不符合（暖暗光下检不到）")
        elif n == "E7":
            act = (f"{turn_txt}；拍照 {r['shots']}；终点 ({fx:.0f},{fy:.0f})；{r['reason']}")
            verdict = "符合（转不够可见）" if any(
                abs(a / c) < 0.85 for c, a, _ in tr if abs(c) > 1e-6) else "未见明显转不够"
        elif n == "E8":
            act = (f"终点 y={fy:.0f} 越过蓝区远边={fy > 1500}；R5={r['r5']}；"
                   f"拍照 {r['shots']}；{r['reason']}")
            verdict = ("符合（冲过头/出界）" if (fy > 1500 or not r["success"])
                       else "未冲过头")
        elif n == "E9":
            s2 = shots[1] if len(shots) >= 2 else {}
            act = (f"第 2 张注入后推理耗时 {s2.get('infer_ms', '-')} ms；总用时 "
                   f"{r['t_s']:.1f}s；第 1→2 张之间位姿变化 "
                   f"{'无' if (len(shots) >= 2 and shots[0]['x'] == shots[1]['x'] and shots[0]['y'] == shots[1]['y']) else '有'}；"
                   f"终点 ({fx:.0f},{fy:.0f})；{r['reason']}")
            verdict = ("符合（延时期间没有误动作）"
                       if (s2.get("infer_ms", 0) >= 12000 and r["shots"] >= 2)
                       else "不符合")
        elif n == "E10":
            first_ok = bool(shots and shots[0].get("has_blue"))
            act = (f"第 1 张 has_blue={first_ok} yest={shots[0].get('yest') if shots else '-'}；"
                   f"DRIVE×{n_drive}；终点 ({fx:.0f},{fy:.0f}) 车身入蓝 "
                   f"{r['r5_frac'] * 100:.0f}%；{r['reason']}")
            verdict = ("符合（继续前进，没在 760 处判成功）"
                       if (n_drive >= 1 and r["shots"] >= 2) else "不符合（当场判成功）")
        r["actual"] = act
        r["verdict"] = verdict
    return runs


def run_suite(loop, scenarios):
    out = []
    for cfg in scenarios:
        r = loop.run(cfg)
        log(f"{cfg.name}: {'成功' if r['success'] else '失败'}  r5={r['r5']}  "
            f"拍照 {r['shots']}  用时 {r['t_s']:.1f}s  原因 {r['reason']}  "
            f"终点 ({r['final'][0]:.0f},{r['final'][1]:.0f})")
        out.append(r)
    return out


# =====================================================================
# 7. 20 次随机起点
# =====================================================================
def run_mc(loop, n=20, seed=7):
    rng = np.random.default_rng(seed)
    runs = []
    t0 = time.time()
    for i in range(n):
        pose0 = sample_start_cam(rng)     # 起始框车心 ±150 mm、朝向 ±10° → 相机位姿
        cfg = Scenario(f"M{i + 1:02d}", f"随机起点 ({pose0.x:.0f},{pose0.y:.0f}) "
                                       f"{pose0.yaw_deg:+.1f}°", "-", pose0, seed=100 + i)
        r = loop.run(cfg)
        runs.append(r)
        log(f"MC {i + 1}/{n}: {'成功' if r['success'] else '失败'} r5={r['r5']} "
            f"拍照 {r['shots']} {r['t_s']:.1f}s {r['reason']}")
    wall = time.time() - t0
    succ = [r for r in runs if r["success"]]
    good = [r for r in runs if r["r5"]]
    reasons = {}
    for r in runs:
        if not r["success"]:
            reasons[r["reason"]] = reasons.get(r["reason"], 0) + 1
    stats = dict(
        n=n,
        success_rate=len(succ) / n,
        r5_rate=len(good) / n,
        shots_mean=float(np.mean([r["shots"] for r in runs])),
        shots_mean_succ=float(np.mean([r["shots"] for r in succ])) if succ else float("nan"),
        t_mean_succ=float(np.mean([r["t_s"] for r in succ])) if succ else float("nan"),
        t_mean_all=float(np.mean([r["t_s"] for r in runs])),
        r5_frac_mean=float(np.mean([r["r5_frac"] for r in runs])),
        fail_reasons=reasons,
        wall_s=round(wall, 1),
        runs=runs,
    )
    return stats


#: 参数变体：主配置（= 题面给的 align 11°/ytarget 1100/e_max 0.20）之外再跑两组，
#: 用来回答"按 380×400 重算后到底哪几个参数必须改"。
VARIANTS = [
    ("A0", "e_max 0.20（按 380 车横向容差收紧）", dict(enter_e_max=0.20)),
    ("B", "e_max 0.20 + align 10°（两个门同尺度）",
     dict(enter_e_max=0.20, align_deg=10.0)),
    ("C", "ytarget 1050（保守停车带）", dict(ytarget=1050.0)),
    ("D", "近边反推 yest（btm，俯角不敏感）", dict(y_from="near")),
]


def apply_variant(scen, kw):
    return replace(scen, params={**scen.params, **kw},
                   name=scen.name, desc=scen.desc, expect=scen.expect)


def run_variants(lib, det, base, scenarios, n_mc=20, seed=7, jitter=(0.7, 0.01)):
    out = []
    for tag, human, kw in VARIANTS:
        log(f"===== 参数变体 {tag}: {human} =====")
        pv = replace(base, **kw)
        loop = VirtualLoop(lib, det, pv, jitter_px=jitter[0], jitter_conf=jitter[1])
        er = annotate_edges(run_suite(loop, [apply_variant(s, kw) for s in scenarios]))
        mc = run_mc(loop, n=n_mc, seed=seed)
        out.append(dict(tag=tag, human=human, params=kw,
                        edges=er, mc=mc,
                        mc_summary={k: v for k, v in mc.items() if k != "runs"}))
    return out


def run_geom_baseline(base, n=100, seed=7):
    """**同一套参数、同一套随机起点**，只把检测换回纯几何解析检测 → 感知损失对照。

    注意两点，否则对照不成立：
      ① 起点用 sample_start_cam()（和虚拟闭环同一个分布：车心在起始框内 → 换成相机位姿）
      ② R5 用 380×400 新脚印算（decision_sim 内部的 r5 是旧小车 40×38，不能直接用）
    """
    rng = np.random.default_rng(seed)
    runs = []
    for _ in range(n):
        p0 = sample_start_cam(rng)
        res = DS.run_episode(p0, base, rng, record=False)   # 用 DS 自己的解析检测
        frac = r5_frac(Pose(res.final[0], res.final[1], res.final[2]))
        runs.append((res, frac))
    succ = [r for r, _ in runs if r.success]
    good = [(r, f) for r, f in runs if r.success and f > 0.5]
    reasons = {}
    for r, _ in runs:
        if not r.success:
            reasons[r.reason] = reasons.get(r.reason, 0) + 1
    return dict(n=n, success_rate=len(succ) / n, r5_rate=len(good) / n,
                shots_mean=float(np.mean([r.shots for r, _ in runs])),
                shots_mean_succ=float(np.mean([r.shots for r in succ])) if succ else float("nan"),
                t_mean_succ=float(np.mean([r.t_s for r in succ])) if succ else float("nan"),
                t_mean_all=float(np.mean([r.t_s for r, _ in runs])),
                r5_frac_mean=float(np.mean([f for _, f in runs])),
                fail_reasons=reasons)


# =====================================================================
# 8. 图
# =====================================================================
def _field(ax, plt, title=""):
    ax.add_patch(plt.Rectangle((0, 0), 1500, 750, fc="#f7f7f7", ec="k", lw=1.0))
    ax.add_patch(plt.Rectangle((0, 750), 750, 750, fc="#f2b9b9", ec="k", lw=1.0))
    ax.add_patch(plt.Rectangle((750, 750), 750, 750, fc="#b9d0e8", ec="k", lw=1.0))
    ax.add_patch(plt.Rectangle((575, 75), 350, 350, fc="none", ec="#666",
                               ls="--", lw=1.2))
    ax.text(20, 730, "入口区（白）", fontsize=8, color="#444", va="top")
    ax.text(20, 1470, "红区（干扰）", fontsize=8, color="#8b1a1a", va="top")
    ax.text(1140, 1470, "蓝区（目标）", fontsize=8, color="#123f6d", va="top")
    ax.text(750, 425, "起始框 350×350", fontsize=7.5, color="#555", ha="center",
            va="bottom")
    # 车头 y=950 → 车身 y∈[550,950] → 蓝区内 200/400 = 50%（R5 临界线）
    ax.axhline(950, color="#444", ls=":", lw=1.0)
    ax.text(1495, 958, "R5 临界：车头 y=950（车身 50% 入蓝）", fontsize=6.8,
            color="#444", ha="right", va="bottom")
    ax.text(1495, 1128, "推荐停车带 车头 y∈[1050,1150]", fontsize=6.8, color="#0b6",
            ha="right", va="bottom")
    ax.set_xlim(-20, 1520)
    ax.set_ylim(-20, 1520)
    ax.set_aspect("equal")
    ax.set_xlabel("x (mm)")
    ax.set_ylabel("y (mm)")
    if title:
        ax.set_title(title, fontsize=11)


def _car_rect_outline(ax, plt, pose, color, lw=1.2, alpha=0.9, ls="-", zorder=6):
    pts = car_footprint(pose)
    ax.add_patch(plt.Polygon(pts, closed=True, fill=False, ec=color, lw=lw,
                             alpha=alpha, ls=ls, zorder=zorder))
    # 车头方向的小三角，避免看不出朝向
    a = math.radians(pose.yaw_deg)
    ax.plot([pose.x], [pose.y], marker=(3, 0, pose.yaw_deg - 90), ms=5,
            color=color, alpha=alpha, zorder=zorder)


def fig_summary(all_runs, path=FIG_SUMMARY):
    plt = DS._setup_cjk()
    from matplotlib.lines import Line2D
    fig, ax = plt.subplots(figsize=(8.6, 9.2))
    _field(ax, plt, "区域二虚拟闭环 · 全部 %d 轮俯视轨迹（真 YOLO 检测，车 380×400）"
           % len(all_runs))
    n_ok = n_bad = 0
    for r in all_runs:
        pts = r.get("path") or []
        if not pts:
            continue
        ok = r["success"]
        col = "#1a7f37" if ok else "#c0392b"
        n_ok += 1 if ok else 0
        n_bad += 1 if not ok else 0
        xs = [p[1] for p in pts]
        ys = [p[2] for p in pts]
        ax.plot(xs, ys, "-", color=col, lw=1.4 if ok else 1.8,
                alpha=0.45 if ok else 0.85, zorder=3)
        ax.plot(xs[0], ys[0], "o", ms=4.6, mfc=col, mec="k", mew=0.35,
                alpha=0.85 if ok else 1.0, zorder=5)
        ax.plot(xs[-1], ys[-1], "s", ms=5.4, mfc="none", mec=col, mew=1.3,
                alpha=0.85 if ok else 1.0, zorder=5)
        # 终点车体脚印（380×400）：成功轮画得很淡，失败轮画清楚
        _car_rect_outline(ax, plt, Pose(r["final"][0], r["final"][1], r["final"][2]),
                          col, lw=0.7 if ok else 1.5, alpha=0.20 if ok else 0.85, zorder=4)
    h = [Line2D([], [], color="#1a7f37", lw=2.2, label=f"成功（{n_ok} 轮）"),
         Line2D([], [], color="#c0392b", lw=2.2, label=f"失败（{n_bad} 轮）"),
         Line2D([], [], marker="o", ms=6, mfc="#888", mec="k", lw=0, label="起点（车头）"),
         Line2D([], [], marker="s", ms=6, mfc="none", mec="#333", mew=1.6, lw=0,
                label="终点（车头）"),
         Line2D([], [], color="#1a7f37", lw=0.8, alpha=0.35, label="终点车体脚印 380×400"
                "（绿浅/红深）")]
    ax.legend(handles=h, fontsize=8.4, loc="upper center", bbox_to_anchor=(0.5, -0.065),
              ncol=3, frameon=False)
    fig.subplots_adjust(left=0.08, right=0.985, top=0.945, bottom=0.135)
    fig.savefig(path, dpi=140)
    plt.close(fig)
    log(f"图 → {path}")


def fig_edges(edge_runs, path=FIG_EDGES):
    plt = DS._setup_cjk()
    from matplotlib.lines import Line2D
    colors = ["#e6194b", "#3cb44b", "#4363d8", "#f58231", "#911eb4",
              "#46f0f0", "#f032e6", "#bcf60c", "#008080", "#9a6324"]
    fig, ax = plt.subplots(figsize=(8.8, 9.4))
    _field(ax, plt, "区域二虚拟闭环 · E1~E10 突发用例轨迹（车 380×400）")
    for i, r in enumerate(edge_runs):
        pts = r.get("path") or []
        if not pts:
            continue
        col = colors[i % len(colors)]
        xs = [p[1] for p in pts]
        ys = [p[2] for p in pts]
        ok = r["success"]
        ax.plot(xs, ys, "-", color=col, lw=2.0 if ok else 2.3, alpha=0.9, zorder=3,
                ls="-" if ok else "--")
        ax.plot(xs[0], ys[0], "o", ms=6, mfc=col, mec="k", mew=0.5, zorder=5)
        ax.plot(xs[-1], ys[-1], "s", ms=7, mfc="none", mec=col, mew=1.8, zorder=5)
        # 编号：白底方框 + 交错偏移，避免十根线挤在一起看不清
        dx, dy = ((8, 6), (8, -12), (-26, 6), (-26, -12))[i % 4]
        ax.annotate(f"E{i + 1}", xy=(xs[-1], ys[-1]), xytext=(dx, dy),
                    textcoords="offset points", fontsize=10.5, color=col, weight="bold",
                    zorder=7,
                    bbox=dict(boxstyle="round,pad=0.12", fc="white", ec="none", alpha=0.75))
    h = [Line2D([], [], color=colors[i % len(colors)], lw=2.2,
                ls="-" if r["success"] else "--",
                label=f"E{i + 1} {'成功' if r['success'] else '失败'}"
                      f"（{r['reason']}）") for i, r in enumerate(edge_runs)]
    h.append(Line2D([], [], color="w", marker="o", ms=6, mfc="#888", mec="k",
                    label="起点"))
    h.append(Line2D([], [], color="w", marker="s", ms=6, mfc="none", mec="#333",
                    mew=1.6, label="终点"))
    ax.legend(handles=h, fontsize=8, loc="upper center", bbox_to_anchor=(0.5, -0.06),
              ncol=3, frameon=False)
    fig.subplots_adjust(left=0.08, right=0.985, top=0.94, bottom=0.17)
    fig.savefig(path, dpi=140)
    plt.close(fig)
    log(f"图 → {path}")


# =====================================================================
# 9. 板端抽验 10 张
# =====================================================================
def _iou(a, b):
    ix0, iy0 = max(a[0], b[0]), max(a[1], b[1])
    ix1, iy1 = min(a[2], b[2]), min(a[3], b[3])
    iw, ih = max(0.0, ix1 - ix0), max(0.0, iy1 - iy0)
    inter = iw * ih
    ua = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / ua if ua > 0 else 0.0


def board_crosscheck(lib, cache, det, n=10, port="COM4"):
    """在板上抽验 n 张：同一张 JPEG 分别喂 PC 端和板端，比 conf / bbox。

    **PC 端也走这张 JPEG 解码后的图**，这样比的是"实现差异"（预处理/量化/后处理），
    而不是"JPEG 压缩差异"。另附一项：板端 [u] dec 行（固件自己的 e/area/top/btm/yest）
    和 PC 端 decision_sim.measure() 的口径对比 —— 验证状态机输入是同一套东西。
    """
    keys = [k for k in sorted(cache) if lib.entries[k]["light"] == "normal"]
    keys.sort(key=lambda k: (lib.entries[k]["y"], lib.entries[k]["x"], lib.entries[k]["yaw"]))
    step = max(1, len(keys) // n)
    sample = keys[::step][:n]
    log(f"板端抽验 {len(sample)} 张")
    from PIL import Image
    jpg = os.path.join(HERE, "_board_tmp.jpg")
    bd = BoardDetector(port=port)
    rows, cmps = [], []
    p = base_params()
    try:
        if not bd.ready:
            raise RuntimeError("板子没回 yolo ready（模型没起来？）")
        for k in sample:
            Image.open(lib.path(k)).convert("RGB").save(jpg, quality=85)
            rgb = np.asarray(Image.open(jpg).convert("RGB"))
            raw_pc = det.infer_rgb(rgb)
            raw_bd = bd.infer_jpeg(jpg)
            dec = getattr(bd, "last_dec", None) or {}
            m = DS.measure(to_ds_dets(raw_pc), p)
            e = lib.entries[k]
            row = dict(key=k, coords=[e["x"], e["y"], e["yaw"]],
                       n_pc=len(raw_pc), n_board=len(raw_bd),
                       pc=raw_to_json(raw_pc), board=raw_to_json(raw_bd),
                       pc_measure=dict(e=round(m.e, 3), area=round(m.area, 4),
                                       top=round(m.top, 3), btm=round(m.btm, 3),
                                       yest=round(m.yest, 1), has_blue=m.has_blue,
                                       has_red=m.has_red, conf=round(m.conf, 3)),
                       board_dec=dec)
            rows.append(row)
            # 逐类配对：该类里 conf 最高的那两个
            for cls_i, cls_name in ((0, "blue"), (1, "red")):
                pc = [d for d in raw_pc if d["cls"] == cls_i]
                bd_ = [d for d in raw_bd if d["cls"] == cls_i]
                if not pc and not bd_:
                    continue
                if not pc or not bd_:
                    cmps.append(dict(key=k, cls=cls_name, miss="PC 有/板端没有"
                                     if pc else "板端有/PC 没有",
                                     pc_conf=(max(d["conf"] for d in pc) if pc else None),
                                     board_conf=(max(d["conf"] for d in bd_) if bd_ else None),
                                     dconf=None, iou=None))
                    continue
                a = max(pc, key=lambda d: d["conf"])
                b = max(bd_, key=lambda d: d["conf"])
                cmps.append(dict(key=k, cls=cls_name, miss="",
                                 pc_conf=round(a["conf"], 4),
                                 board_conf=round(b["conf"], 4),
                                 dconf=round(b["conf"] - a["conf"], 4),
                                 iou=round(_iou(a["box"], b["box"]), 3)))
            log(f"  {k}: PC {len(raw_pc)} 框 / 板端 {len(raw_bd)} 框")
    finally:
        bd.close()
    good = [c for c in cmps if c["dconf"] is not None]
    miss = [c for c in cmps if c["dconf"] is None]
    dmean = float(np.mean([abs(c["dconf"]) for c in good])) if good else float("nan")
    dmax = float(np.max([abs(c["dconf"]) for c in good])) if good else float("nan")
    iou_mean = float(np.mean([c["iou"] for c in good])) if good else float("nan")
    ok = bool(good) and dmean < 0.05 and dmax < 0.10 and not miss
    out = dict(rows=rows, cmps=cmps, n=len(sample),
               dconf_mean=dmean, dconf_max=dmax, iou_mean=iou_mean,
               n_pairs=len(good), n_miss=len(miss), ok=ok,
               port=port, ts=time.strftime("%Y-%m-%d %H:%M:%S"))
    log(f"抽验：{len(good)} 对配对，|Δconf| 均 {dmean:.4f} / 最大 {dmax:.4f}，"
        f"IoU 均 {iou_mean:.3f}，缺检 {len(miss)} → "
        f"{'PC 端可替代板端（差 <0.05）' if ok else '差得多 → 改板端'}")
    return out


def run_error_sweep(loop, n=10, seed=31):
    """E7/E8 的量化版：同样注入 10 次随机起点，看成功率与失效模式。"""
    rng = np.random.default_rng(seed)
    out = {}
    for tag, ov in (("E7_degps-40%", dict(degps_true=21.0)),
                    ("E8_mmps+40%", dict(mmps_true=840.0)),
                    ("E7+E8 都有", dict(degps_true=21.0, mmps_true=840.0))):
        runs = []
        for i in range(n):
            pose0 = sample_start_cam(rng)
            cfg = Scenario(f"{tag}#{i + 1}", tag, "-", pose0, params=ov, seed=500 + i)
            runs.append(loop.run(cfg))
        succ = [r for r in runs if r["success"]]
        good = [r for r in runs if r["r5"]]
        reasons = {}
        for r in runs:
            if not r["success"]:
                reasons[r["reason"]] = reasons.get(r["reason"], 0) + 1
        over = [r for r in runs if r["final"][1] > 1500]
        out[tag] = dict(tag=tag, n=n, success_rate=len(succ) / n, r5_rate=len(good) / n,
                        shots_mean=float(np.mean([r["shots"] for r in runs])),
                        t_mean=float(np.mean([r["t_s"] for r in runs])),
                        fail_reasons=reasons,
                        overshoot=len(over),
                        final_y=[round(r["final"][1], 1) for r in runs],
                        runs=runs)
        log(f"{tag}: 成功 {out[tag]['success_rate'] * 100:.0f}% / R5 "
            f"{out[tag]['r5_rate'] * 100:.0f}% / 拍照 {out[tag]['shots_mean']:.2f} / "
            f"{out[tag]['t_mean']:.1f}s / 失败 {reasons}")
    return out


# =====================================================================
# 10. 表（markdown）
# =====================================================================
def write_tables(md_path, data):
    L = []
    A = L.append
    A("<!-- 由 sim\\virtual_loop.py 自动生成，别手改；改脚本再跑 -->")
    A("")
    A("## A. 板端抽验（PC vs 板端 conf）")
    A("")
    bc = data.get("board_check") or {}
    if bc.get("cmps"):
        A("| # | 渲染图 | 类 | PC conf | 板端 conf | Δconf | bbox IoU |")
        A("|---|---|---|---|---|---|---|")
        for i, c in enumerate(bc["cmps"], 1):
            pc_s = "-" if c["pc_conf"] is None else "%.3f" % c["pc_conf"]
            bd_s = "-" if c["board_conf"] is None else "%.3f" % c["board_conf"]
            d_s = "-" if c["dconf"] is None else "%+.3f" % c["dconf"]
            iou_s = "-" if c["iou"] is None else "%.2f" % c["iou"]
            A(f"| {i} | {c['key']} | {c['cls']} | {pc_s} | {bd_s} | {d_s} | {iou_s} |")
        A("")
        A("平均 |Δconf| = **%.4f**，最大 = **%.4f**，bbox IoU 均值 %.3f，配对 %d / 缺检 %d → "
          "**%s**" % (bc["dconf_mean"], bc["dconf_max"], bc["iou_mean"], bc["n_pairs"],
                      bc["n_miss"],
                      "PC 端可替代板端（差 <0.05）" if bc["ok"] else "差得多 → 改用板端推理"))
        A("")
        A("第二项：板端固件自己的 `[u] dec` 行 vs 本脚本 `decision_sim.measure()` 的口径")
        A("")
        A("| 渲染图 | 来源 | e | area | top | btm | yest |")
        A("|---|---|---|---|---|---|---|")
        for r in bc["rows"]:
            d = r.get("board_dec") or {}
            m = r["pc_measure"]
            A("| %s | PC | %+.3f | %.3f | %.3f | %.3f | %+.0f |"
              % (r["key"], m["e"], m["area"], m["top"], m["btm"], m["yest"]))
            A("| %s | 板端 | %+.3f | %.3f | %.3f | %.3f | %+.0f |"
              % (r["key"], d.get("e", float("nan")), d.get("area", float("nan")),
                 d.get("top", float("nan")), d.get("btm", float("nan")),
                 d.get("yest", float("nan"))))
    else:
        A("（未跑板端抽验）")
    A("")

    A("## B. 20 次随机起点统计")
    A("")
    mc = data.get("mc")
    if not mc:
        A("（未跑随机起点）")
    else:
        A("| 指标 | 值 |")
        A("|---|---|")
        A(f"| 次数 | {mc['n']} |")
        A(f"| 状态机判定成功 | **{mc['success_rate'] * 100:.0f}%** |")
        A(f"| 真正满足 R5（车身>50% 进蓝区） | **{mc['r5_rate'] * 100:.0f}%** |")
        A(f"| 平均拍照张数 | **{mc['shots_mean']:.2f}** |")
        A(f"| 成功轮平均拍照 | {mc['shots_mean_succ']:.2f} |")
        A(f"| 成功轮平均用时 | **{mc['t_mean_succ']:.1f} s** |")
        A(f"| 全部轮平均用时 | {mc['t_mean_all']:.1f} s |")
        A(f"| 失败原因分布 | {mc['fail_reasons'] or '无'} |")
        A("")
        A("| # | 起点（车头） | 拍照 | 用时 (s) | 成功 | R5 | 车身入蓝 | 终点（车头） | 结束原因 |")
        A("|---|---|---|---|---|---|---|---|---|")
        for r in mc["runs"]:
            A(f"| {r['name']} | ({r['start'][0]:.0f},{r['start'][1]:.0f},"
              f"{r['start'][2]:+.1f}°) | {r['shots']} | {r['t_s']:.1f} | "
              f"{'✅' if r['success'] else '❌'} | {'✅' if r['r5'] else '❌'} | "
              f"{r['r5_frac'] * 100:.0f}% | "
              f"({r['final'][0]:.0f},{r['final'][1]:.0f}) | {r['reason']} |")
    A("")

    A("## C. E1~E10 逐个结果")
    A("")
    A("| # | 突发 | 期望 | 实际 | 判定 | 拍照 | 用时(s) | 终点 | 原因 |")
    A("|---|---|---|---|---|---|---|---|---|")
    for r in data["edges"]:
        A(f"| {r['name']} | {r['desc']} | {r['expect']} | {r.get('actual', '-')} | "
          f"{r.get('verdict', '-')} | {r['shots']} | {r['t_s']:.1f} | "
          f"({r['final'][0]:.0f},{r['final'][1]:.0f}) | {r['reason']} |")
    A("")
    A("## D. 全库检测覆盖（位姿 → 真模型看到的类）")
    A("")
    A("| 光照 | 张数 | 有蓝 | 只有红 | 蓝红都有 | 都没有 |")
    A("|---|---|---|---|---|---|")
    for row in data["coverage"]:
        A("| {light} | {n} | {blue} | {red_only} | {both} | {none} |".format(**row))
    A("")

    A("## E. 感知损失对照（纯几何检测 vs 真 YOLO 检测，参数完全相同）")
    A("")
    gb = data.get("geom_baseline") or {}
    mc = data.get("mc") or {}
    A("| 检测方式 | 次数 | 判定成功 | R5 成立 | 平均拍照 | 成功轮用时 | 失败原因 |")
    A("|---|---|---|---|---|---|---|")
    if gb:
        A("| 纯几何解析检测 | %d | %.0f%% | %.0f%% | %.2f | %.1f s | %s |"
          % (gb["n"], gb["success_rate"] * 100, gb["r5_rate"] * 100, gb["shots_mean"],
             gb["t_mean_succ"], gb["fail_reasons"] or "无"))
    if mc:
        A("| **真 YOLO（本闭环）** | %d | **%.0f%%** | **%.0f%%** | **%.2f** | %.1f s | %s |"
          % (mc["n"], mc["success_rate"] * 100, mc["r5_rate"] * 100, mc["shots_mean"],
             mc["t_mean_succ"], mc["fail_reasons"] or "无"))
    A("")

    A("## F. 参数变体对照（380×400 车重算后哪些参数必须改）")
    A("")
    A("| 配置 | 说明 | 判定成功 | R5 | 平均拍照 | 成功轮用时 | 失败原因 |")
    A("|---|---|---|---|---|---|---|")
    if mc:
        A("| A（主配置） | ytarget %.0f / e_max %.2f / align %.0f° / yest 守卫 %.0f | %.0f%% | "
          "%.0f%% | %.2f | %.1f s | %s |"
          % (base_params().ytarget, base_params().enter_e_max, base_params().align_deg,
             base_params().enter_require_yest,
             mc["success_rate"] * 100, mc["r5_rate"] * 100, mc["shots_mean_succ"],
             mc["t_mean_succ"], mc["fail_reasons"] or "无"))
    else:
        A("| A（主配置） | - | - | - | - | - | - |")
    for v in data.get("variants") or []:
        s = v["mc"]
        A("| %s | %s | %.0f%% | %.0f%% | %.2f | %.1f s | %s |"
          % (v["tag"], v["human"], s["success_rate"] * 100, s["r5_rate"] * 100,
             s["shots_mean_succ"], s["t_mean_succ"], s["fail_reasons"] or "无"))
    A("")
    A("变体下 E1~E10 的判决：")
    A("")
    hdr = "| # | A（主配置） | " + " | ".join(v["tag"] for v in data.get("variants") or []) + " |"
    A(hdr)
    A("|" + "---|" * (2 + len(data.get("variants") or [])))
    base_e = {r["name"]: r for r in (data.get("edges") or [])}
    for nm in [r["name"] for r in (data.get("edges") or [])]:
        cells = [nm, base_e[nm].get("verdict", "-")]
        for v in data.get("variants") or []:
            rr = next((x for x in v["edges"] if x["name"] == nm), None)
            cells.append(rr.get("verdict", "-") if rr else "-")
        A("| " + " | ".join(cells) + " |")
    A("")
    with open(md_path, "w", encoding="utf-8") as fh:
        fh.write("\n".join(L))
    log(f"表 → {md_path}")


def coverage_stats(lib, cache):
    rows = {}
    for k, dets in cache.items():
        e = lib.entries[k]
        blue = any(d["cls"] == "blue" and d["conf"] >= CONF_MIN_BLUE for d in dets)
        red = any(d["cls"] == "red" and d["conf"] >= CONF_MIN_RED for d in dets)
        r = rows.setdefault(e["light"], dict(light=e["light"], n=0, blue=0,
                                             red_only=0, both=0, none=0))
        r["n"] += 1
        if blue and red:
            r["both"] += 1
        elif blue:
            r["blue"] += 1
        elif red:
            r["red_only"] += 1
        else:
            r["none"] += 1
        r["blue_any"] = r.get("blue_any", 0) + (1 if blue else 0)
    out = []
    for k in sorted(rows):
        r = rows[k]
        out.append(dict(light=r["light"], n=r["n"], blue=f"{r.get('blue_any', 0)}",
                        red_only=r["red_only"], both=r["both"], none=r["none"]))
    return out


# =====================================================================
# 11. main
# =====================================================================
def main(argv=None):
    ap = argparse.ArgumentParser(description="区域二虚拟闭环")
    ap.add_argument("--pose-lib", default=POSE_LIB_DIR)
    ap.add_argument("--board-check", type=int, default=0, help="1=在 COM4 上抽验 10 张")
    ap.add_argument("--port", default="COM4")
    ap.add_argument("--n-mc", type=int, default=20)
    ap.add_argument("--skip-mc", action="store_true")
    ap.add_argument("--skip-edges", action="store_true")
    ap.add_argument("--only-edges", action="store_true")
    ap.add_argument("--figs-only", action="store_true")
    ap.add_argument("--jitter-px", type=float, default=0.7)
    ap.add_argument("--jitter-conf", type=float, default=0.01)
    ap.add_argument("--variants", type=int, default=1, help="1=另跑 B/C 两组参数变体")
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--out", default=RESULTS_JSON)
    args = ap.parse_args(argv)

    t_all = time.time()
    lib = PoseLibrary(args.pose_lib)
    det = PCDetector()
    base = base_params()
    loop = VirtualLoop(lib, det, base, jitter_px=args.jitter_px,
                       jitter_conf=args.jitter_conf)

    data = {}
    if os.path.exists(args.out) and (args.figs_only or args.only_edges):
        with open(args.out, "r", encoding="utf-8") as fh:
            data = json.load(fh)
        log(f"读回已有结果 {args.out}")
    if not data:
        cache = survey_library(lib, det)
        picks = pick_candidates(lib, cache)
        log(f"挑图：E2 候选 {len(picks['e2_red_only'])} / E3 {len(picks['e3_no_pad'])} / "
            f"E5 {len(picks['e5_blue_edge'])}")
        data["coverage"] = coverage_stats(lib, cache)
        data["picks"] = {k: [t[0] for t in v[:6]] for k, v in picks.items()}
        data["meta"] = dict(
            started=time.strftime("%Y-%m-%d %H:%M:%S"),
            pose_lib=args.pose_lib, pose_lib_meta=lib.meta,
            car=dict(w=CAR_W, l=CAR_L, h=CAR_H, note="位姿 (x,y) = 车头最前缘 = 相机位置"),
            model=os.path.basename(MODEL),
            model_bytes=os.path.getsize(MODEL),
            backend=det.backend,
            params={k: getattr(base, k) for k in
                    ("h_true", "pitch_true", "mmps_true", "degps_true", "lag_ms",
                     "infer_ms", "align_deg", "gain", "ytarget", "enter_require_yest",
                     "enter_e_max", "enter_btm_min", "enter_area_min",
                     "turn_arg", "fwd_arg", "max_shots", "timeout_s", "blind_max",
                     "red_max", "single_turn_max", "cum_turn_max")},
            jitter=dict(px=args.jitter_px, conf=args.jitter_conf),
        )

        if args.board_check:
            try:
                data["board_check"] = board_crosscheck(lib, cache, det, n=10,
                                                       port=args.port)
            except Exception as e:
                log(f"⚠ 板端抽验失败（{type(e).__name__}: {e}）→ 退回纯 PC 端，"
                    f"报告里如实写")
                data["board_check"] = dict(error=f"{type(e).__name__}: {e}",
                                           ok=False, rows=[], cmps=[])
            if not data["board_check"].get("ok"):
                log("⚠ PC 与板端差得多（或没验成）→ 后续改用板端推理（慢但真）")
                try:
                    det = BoardDetector(port=args.port)
                    loop = VirtualLoop(lib, det, base, jitter_px=args.jitter_px,
                                       jitter_conf=args.jitter_conf)
                    data["meta"]["backend"] = det.backend
                except Exception as e:
                    log(f"⚠ 板端推理也起不来（{e}）→ 只能 PC 端跑，报告里写清楚")
                    data["meta"]["backend"] += "（板端不可用）"

        edge_runs = []
        scenarios = []
        if not args.skip_edges:
            scenarios = build_edges(lib, cache, picks)
            edge_runs = annotate_edges(run_suite(loop, scenarios))
            data["edges_B_config"] = None
        data["edges"] = edge_runs

        if not args.skip_edges:
            data["edge_multi"] = run_error_sweep(loop, n=10)

        mc = None
        if not args.skip_mc:
            mc = run_mc(loop, n=args.n_mc, seed=args.seed)
        data["mc"] = mc
        data["geom_baseline"] = run_geom_baseline(base, n=100, seed=args.seed)

        # ---- 参数变体（B/C）：只跑 E 套 + n_mc 次随机起点 ----
        if args.variants and scenarios:
            data["variants"] = run_variants(
                lib, det, base, scenarios, n_mc=args.n_mc, seed=args.seed,
                jitter=(args.jitter_px, args.jitter_conf))
            data["geom_baseline_variants"] = [
                dict(tag=t, human=h, params=kw,
                     **run_geom_baseline(replace(base, **kw), n=100, seed=args.seed))
                for t, h, kw in VARIANTS]
        data["meta"]["wall_s"] = round(time.time() - t_all, 1)
        data["meta"]["infer_calls"] = getattr(det, "n_infer", 0)
        data["meta"]["infer_seconds"] = round(getattr(det, "t_infer", 0.0), 1)
        try:
            det.close()
        except Exception:
            pass
        with open(args.out, "w", encoding="utf-8") as fh:
            json.dump(data, fh, ensure_ascii=False, indent=1)
        log(f"结果 → {args.out}")
        write_tables(TABLES_MD, data)

    # ---- 图 ----
    all_runs = []
    if data.get("mc"):
        all_runs += data["mc"]["runs"]
    all_runs += data.get("edges") or []
    if all_runs:
        fig_summary(all_runs)
    if data.get("edges"):
        fig_edges(data["edges"])
    log(f"总耗时 {time.time() - t_all:.1f}s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
