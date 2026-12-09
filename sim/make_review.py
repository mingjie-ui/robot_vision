# -*- coding: utf-8 -*-
"""
复盘讲解.mp4 生成器：把 4 段已有仿真视频（demo_normal / demo_twice /
demo_fail_turn / demo_blind）合成一条带中文字幕讲解的 1280×720 复盘片。

* 不重跑仿真：只解码 viz_out\\*.mp4 + 读 viz_out\\viz_scenes.json
* 不改 sim\\viz.py：只 import 它的中文字体查找（失败则用内置同序列表）
* 写字幕：PIL.ImageDraw + msyh.ttc → 透明层 → 叠加（cv2 画不了中文）
* 编码：cv2.VideoWriter + mp4v（本机 avc1 缺 openh264，不用）

用法：
    python sim\\make_review.py --plan       # 只打印时间轴（不编码）
    python sim\\make_review.py --preview    # 导出若干预览帧 PNG
    python sim\\make_review.py              # 完整编码 + 交付文件
"""
from __future__ import annotations

import json
import os
import sys
import time

import numpy as np
import cv2
from PIL import Image, ImageDraw, ImageFont

# --------------------------------------------------------------------------
# 0. 常量
# --------------------------------------------------------------------------
ROOT = r"D:\robot_vision"
OUT_DIR = os.path.join(ROOT, "sim", "viz_out")
JSON_PATH = os.path.join(OUT_DIR, "viz_scenes.json")

FPS_OUT = 15            # 输出帧率 = 源帧率（15 fps）：每帧重复 N 次即 N 倍慢放
FPS_SRC = 15
W, H = 1280, 720

# 字幕条（横跨底部，HUD 关键行 475~620 全部让开，不遮）
BAR_Y0 = 628
BAR_H = H - BAR_Y0      # 92 px
BAR_ALPHA = 0.93

# 配色（与 sim\viz.py 同族）
C_TXT = (238, 238, 240)
C_DIM = (150, 152, 160)
C_BG = (8, 9, 11)
ACCENTS = {
    "s1": (76, 205, 130),      # 绿
    "s2": (255, 190, 70),      # 琥珀
    "s3": (240, 96, 96),       # 红
    "s4": (110, 220, 235),     # 青
    "intro": (200, 200, 210),
    "outro": (200, 200, 210),
}

# 每段原视频各"段型"的重复次数（15 fps 源 → 15 fps 输出，重复 N 次 = N 倍时长）
#   repeat 1 = 1.000×   repeat 2 = 0.500×   repeat 3 = 0.333×
REPEATS = {
    "s1": dict(hold=2, infer=3, move=2, verify=2, end=2),   # 运动 0.50×，推理段 0.33×
    "s2": dict(hold=2, infer=3, move=2, verify=2, end=2),
    "s3": dict(hold=1, infer=2, move=1, verify=2, end=2),   # 原速看"磨 7 次"
    "s4": dict(hold=2, infer=3, move=2, verify=2, end=2),
}

SCENES = [
    dict(key="s1", name="demo_normal",
         title="场景一：一次就对准"),
    dict(key="s2", name="demo_twice",
         title="场景二：为什么要转两次"),
    dict(key="s3", name="demo_fail_turn",
         title="场景三：转不够会怎样"),
    dict(key="s4", name="demo_blind",
         title="场景四：完全看不到蓝区"),
]

INTRO_FRAMES = 7 * FPS_OUT      # 7.0 s
CARD_FRAMES = 1 * FPS_OUT       # 1.0 s 黑场 + 标题
OUTRO_FRAMES = 10 * FPS_OUT    # 10.0 s（任务书片尾 10 秒）

# --------------------------------------------------------------------------
# 1. 字体
# --------------------------------------------------------------------------
_FONT_PATH = None
_FONT_BOLD_PATH = None
_FONT_CACHE: dict = {}


def resolve_fonts() -> tuple[str, str, str]:
    """返回 (regular, bold, 来源说明)。优先复用 sim\\viz.py 的查找。"""
    global _FONT_PATH, _FONT_BOLD_PATH
    if _FONT_PATH:
        return _FONT_PATH, _FONT_BOLD_PATH, "viz.py"

    cands = [r"C:\Windows\Fonts\msyh.ttc", r"C:\Windows\Fonts\simhei.ttf",
             r"C:\Windows\Fonts\Deng.ttf", r"C:\Windows\Fonts\simsun.ttc"]
    bold = [r"C:\Windows\Fonts\msyhbd.ttc", r"C:\Windows\Fonts\simhei.ttf"]

    src = "内置列表"
    try:                                   # 复用 viz.py 的中文字体查找
        if os.path.join(ROOT, "sim") not in sys.path:
            sys.path.insert(0, os.path.join(ROOT, "sim"))
        import viz as _viz                 # noqa: F401  （只取字体，不碰渲染逻辑）
        p = _viz.find_cjk_font()
        if p:
            cands.insert(0, p)
            src = "sim\\viz.py:find_cjk_font()"
    except Exception as e:                 # 导入失败不影响主流程
        print("  [font] import viz 失败（用内置列表）：%s" % e)

    reg = None
    for p in cands:
        if os.path.exists(p):
            try:
                ImageFont.truetype(p, 24).getbbox("蓝区")
                reg = p
                break
            except Exception:
                continue
    if reg is None:
        try:
            from matplotlib import font_manager
            for name in ("Microsoft YaHei", "SimHei", "Noto Sans CJK SC"):
                try:
                    fp = font_manager.findfont(font_manager.FontProperties(family=name),
                                               fallback_to_default=False)
                except Exception:
                    continue
                if os.path.exists(fp):
                    reg, src = fp, "matplotlib.font_manager"
                    break
        except Exception:
            pass
    if reg is None:
        raise SystemExit("找不到中文字体，无法生成中文字幕")

    bld = None
    for p in bold:
        if os.path.exists(p):
            try:
                ImageFont.truetype(p, 24).getbbox("蓝区")
                bld = p
                break
            except Exception:
                continue
    if bld is None:
        bld = reg
    _FONT_PATH, _FONT_BOLD_PATH = reg, bld
    return reg, bld, src


def font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont:
    key = (size, bold)
    if key in _FONT_CACHE:
        return _FONT_CACHE[key]
    reg, bld, _ = resolve_fonts()
    f = ImageFont.truetype(bld if bold else reg, size)
    _FONT_CACHE[key] = f
    return f


# --------------------------------------------------------------------------
# 2. 从 viz_scenes.json 重建"视频帧 → 仿真段"的时间轴
#    （与 sim\viz.py:frame_times() 同一套规则；用帧数校验：4 段全部逐帧对上）
# --------------------------------------------------------------------------
MOTION_ACTIONS = ("TURN", "DRIVE", "REDFIX", "BLINDFIX")


def build_segments(sc: dict) -> list[dict]:
    """还原 run_trace() 生成的段序列（hold / infer / turn|drive / verify / end）。"""
    shots = sc["shots"]
    moves = list(sc["moves"])
    t_end = float(sc["t_end"])
    segs: list[dict] = []
    t_cur, mi = 0.0, 0

    for sh in shots:
        snap, dec = float(sh["t_snap"]), float(sh["t_decide"])
        if snap - t_cur > 1e-9:                                # 快门前的静止（0.22 s）
            segs.append(dict(kind="hold", t0=t_cur, t1=snap, shot=sh["idx"]))
        segs.append(dict(kind="infer", t0=snap, t1=dec, shot=sh["idx"]))
        t_cur = dec
        has_move = sh["action"] in MOTION_ACTIONS and sh.get("dur_ms")
        if has_move and mi < len(moves):
            mv = moves[mi]
            mi += 1
            segs.append(dict(kind="move", t0=t_cur, t1=t_cur + float(mv["dt"]),
                             shot=sh["idx"], move=mv, action=sh["action"]))
            t_cur += float(mv["dt"])

    last = segs[-1]
    if last["kind"] == "infer" and t_end - t_cur > 0.5:        # 结尾"停 2 s 复核"
        segs.append(dict(kind="verify", t0=t_cur, t1=t_end, shot=last["shot"]))
    segs.append(dict(kind="end", t0=t_end, t1=t_end, shot=shots[-1]["idx"]))
    return segs


SEG_SRC_N = {"infer": 8, "verify": 4, "end": 26, "hold": 2}   # 与 viz.frame_times 一致


def seg_src_frames(seg: dict) -> int:
    if seg["kind"] == "move":
        return max(2, int(round((seg["t1"] - seg["t0"]) * FPS_SRC)))
    return SEG_SRC_N[seg["kind"]]


def scene_label(seg: dict) -> str:
    if seg["kind"] == "end":
        return "end"
    return "%s-%d" % (seg["kind"], seg["shot"])


def build_scene_plan(sc: dict, key: str) -> dict:
    """输出：段列表（含源帧数 / 输出帧数 / 输出起点）+ 每帧源帧号。"""
    segs = build_segments(sc)
    reps = REPEATS[key]
    out_start = 0
    src_cursor = 0
    for s in segs:
        n_src = seg_src_frames(s)
        n_out = n_src * reps[s["kind"]]
        s["label"] = scene_label(s)
        s["n_src"] = n_src
        s["n_out"] = n_out
        s["src0"] = src_cursor
        s["out0"] = out_start
        src_cursor += n_src
        out_start += n_out
    return dict(key=key, name=sc["name"], segs=segs, n_src=src_cursor,
                n_out=out_start, meta=sc)


# --------------------------------------------------------------------------
# 3. 字幕脚本（时间点用 "段标签 + 段内比例" 锚定，编码前算出真实秒数）
# --------------------------------------------------------------------------
#  (起段, 起比例, 止段, 止比例, 台词, 是否原任务书给定原文)
CUES = {
    "s1": [
        ("hold-1", 0.0, "move-1", 1.0,
         "第 1 张：看到蓝区在右边，还差 14.9°，先原地右转", True),
        ("hold-2", 0.0, "infer-2", 1.0,
         "转完停住 —— 推理这 5 秒里车一动不动", True),
        ("infer-2", 1.0, "move-2", 0.5,
         "第 2 张：偏差只剩 0.305，可以往前开", True),
        ("move-2", 0.5, "move-2", 1.0,
         "前进 776 毫米（照算的时间走），走完停住", True),
        ("hold-3", 0.0, "verify-3", 1.0,
         "第 3 张：已经压在蓝区上，停 2 秒 → 成功", True),
        ("verify-3", 1.0, "end", 1.0,
         "一共 3 张照片、22.7 秒 —— 这就是理想情况", True),
    ],
    "s2": [
        ("hold-1", 0.0, "infer-1", 1.0,
         "起点歪 25°：蓝区挤在画面最右边", False),
        ("infer-1", 1.0, "hold-2", 1.0,
         "起点歪得更多，第 1 次转完还不够", True),
        ("hold-2", 1.0, "move-2", 0.65,
         "第 2 张再看一眼，再转一次", True),
        ("move-2", 0.65, "move-3", 0.0,
         "这就是“拍一张、动一次、再看一眼”", True),
        ("move-3", 0.0, "move-3", 0.5,
         "第 3 张：偏差 10.6° 压线过关 → 前进 742 毫米", False),
        ("move-3", 0.5, "hold-4", 0.0,
         "照算的时间直着开 742 毫米", False),
        ("hold-4", 0.0, "verify-4", 1.0,
         "第 4 张：蓝区压到画面底边 → 进区成立", False),
        ("verify-4", 1.0, "end", 1.0,
         "转了 2 次、用了 4 张照片、29.8 秒", False),
    ],
    "s3": [
        ("hold-1", 0.0, "move-1", 1.0,
         "假设车实际转得比设定的慢 40%", True),
        ("move-1", 1.0, "move-2", 1.0,
         "第 1 次转向：要转 24.9°，实际只转出 8.5°", False),
        ("move-2", 1.0, "move-3", 1.0,
         "每次只转到位一半，照片先用完了", True),
        ("move-3", 1.0, "move-5", 1.0,
         "第 3、4、5 张：一张补一点点，就是补不够", False),
        ("move-5", 1.0, "move-6", 1.0,
         "又转一次 4.6° —— 离对准还差 13.3°", False),
        ("move-6", 1.0, "infer-8", 1.0,
         "第 7、8 张：磨到 8.8° 才算对准，照片已用完", False),
        ("infer-8", 1.0, "end", 0.0,
         "车其实已经压在蓝区上 —— 可它没有第 9 张复核", False),
        ("end", 0.0, "end", 1.0,
         "结论：转向速度必须实测标定", True),
    ],
    "s4": [
        ("hold-1", 0.0, "infer-1", 1.0,
         "开局画面里没有蓝区", True),
        ("infer-1", 1.0, "move-1", 0.45,
         "它会原地左转 90 度去找", True),
        ("move-1", 0.45, "hold-2", 1.0,
         "一次最多转 45°，转两下才够 90°", False),
        ("hold-2", 1.0, "infer-2", 1.0,
         "转完再看一眼 —— 还是什么都没有", False),
        ("infer-2", 1.0, "move-2", 0.45,
         "再转 45°", False),
        ("move-2", 0.45, "hold-3", 1.0,
         "两次盲转，已经到上限了", False),
        ("hold-3", 1.0, "end", 0.35,
         "找两次还是没有 → 停车，不瞎跑", True),
        ("end", 0.35, "end", 1.0,
         "宁可不动，也不乱走", True),
    ],
}

OUTRO_LINES = [
    "一次完整的跑法：拍照 → 静止推理 → 精确动作 → 停 → 再拍",
    "理想情况 3 张照片，实际 3~5 张",
    "判断“进去了”靠两个数：底边压到画面底部 + 距离够近",
    "还有三个数必须实测：俯角 / 转向速度 / 前进速度",
]

INTRO_LINES = [
    ("区域二 · 小车怎么跑进蓝区", 46),
    ("左边＝场地上方俯视　右边＝车上摄像头看到的样子", 29),
    ("下面数字：第几张照片 / 偏了多少 / 接下来做什么", 29),
]


# --------------------------------------------------------------------------
# 4. 画字幕条 / 文字卡
# --------------------------------------------------------------------------
_STRIP_CACHE: dict = {}


def _text_width(text: str, f: ImageFont.FreeTypeFont) -> float:
    im = Image.new("L", (8, 8), 0)
    return ImageDraw.Draw(im).textlength(text, font=f)


def subtitle_strip(text: str, accent: tuple[int, int, int]) -> tuple[np.ndarray, np.ndarray]:
    """渲染一条字幕条：返回 (BGR uint8 [BAR_H, W, 3], alpha float32 [BAR_H, W, 1])。"""
    key = text
    if key in _STRIP_CACHE:
        return _STRIP_CACHE[key]

    # 字号自适应：放不下就缩，直到 <= 1180 px
    size = 36
    while size > 20:
        f = font(size)
        if _text_width(text, f) <= 1180:
            break
        size -= 1
    f = font(size)

    # 文字层（灰度 = 覆盖度），白字居中
    txt = Image.new("L", (W, BAR_H), 0)
    ImageDraw.Draw(txt).text((W // 2, BAR_H // 2 + 1), text, font=f, fill=255, anchor="mm")
    ta = np.asarray(txt, dtype=np.float32)[..., None] / 255.0

    # 标准 over：底色（黑, BAR_ALPHA）之上再叠白字
    #   alpha = ta + (1 - ta) * BAR_ALPHA
    #   颜色（非预乘）= 白 * ta / alpha        （alpha≈0 处写 0 即可）
    alpha = np.clip(ta + (1.0 - ta) * BAR_ALPHA, 0.0, 1.0).astype(np.float32)
    with np.errstate(invalid="ignore", divide="ignore"):
        wgt = np.where(alpha > 1e-6, ta / np.maximum(alpha, 1e-6), 0.0)
    rgb = np.array(C_TXT, dtype=np.float32).reshape(1, 1, 3) * wgt
    rgb_bgr = np.clip(rgb, 0, 255).astype(np.uint8)[:, :, ::-1].copy()
    _STRIP_CACHE[key] = (rgb_bgr, alpha)
    return rgb_bgr, alpha


def composite(frame: np.ndarray, rgb_bgr: np.ndarray, alpha: np.ndarray,
              x0: int, y0: int, gain: float = 1.0) -> None:
    """标准 over 合成（alpha 可整体乘 gain 做淡入）。"""
    h, w = rgb_bgr.shape[:2]
    roi = frame[y0:y0 + h, x0:x0 + w]
    a = alpha * gain
    roi = roi.astype(np.float32) * (1.0 - a) + rgb_bgr.astype(np.float32) * a
    frame[y0:y0 + h, x0:x0 + w] = np.clip(roi, 0, 255).astype(np.uint8)


FADE_H = 30                       # 字幕条上方的一段渐变，避免生硬的白边
_FADE = np.linspace(0.0, BAR_ALPHA, FADE_H, dtype=np.float32).reshape(-1, 1, 1)


def fade_above_bar(frame: np.ndarray) -> None:
    roi = frame[BAR_Y0 - FADE_H:BAR_Y0].astype(np.float32)
    frame[BAR_Y0 - FADE_H:BAR_Y0] = (roi * (1.0 - _FADE)).astype(np.uint8)


def make_intro_card() -> np.ndarray:
    im = Image.new("RGB", (W, H), C_BG)
    d = ImageDraw.Draw(im)
    ys = [250, 340, 400]
    for (t, size), y in zip(INTRO_LINES, ys):
        d.text((W // 2, y), t, font=font(size, bold=(size >= 40)),
               fill=C_TXT, anchor="mm")
    # 标题下的一条细强调线
    d.rectangle([W // 2 - 70, 292, W // 2 + 70, 295], fill=(110, 220, 235))
    im = np.asarray(im)[:, :, ::-1].copy()
    return im


def make_outro_lines() -> list[tuple[np.ndarray, np.ndarray, int]]:
    """片尾 4 行：每行一张透明贴片（居中），按出现顺序返回。"""
    _, _, _ = resolve_fonts()
    out = []
    gap = 88
    y0 = 236
    for i, t in enumerate(OUTRO_LINES):
        size = 40 if i == 0 else 34
        f = font(size, bold=(i == 0))
        while _text_width(t, f) > 1140 and size > 18:
            size -= 1
            f = font(size, bold=(i == 0))
        pad = 10
        wpx = int(_text_width(t, f)) + pad * 2
        hpx = size + pad * 2
        img = Image.new("L", (wpx, hpx), 0)
        ImageDraw.Draw(img).text((wpx // 2, hpx // 2), t, font=f, fill=255, anchor="mm")
        ta = np.asarray(img, dtype=np.float32)[..., None] / 255.0
        rgb = np.zeros((hpx, wpx, 3), np.uint8) + np.array(C_TXT, np.uint8)
        out.append((rgb[:, :, ::-1].copy(), ta, y0 + i * gap - hpx // 2))
    return out


def make_scene_card(idx: int, title: str, sub: str, accent) -> np.ndarray:
    im = Image.new("RGB", (W, H), C_BG)
    d = ImageDraw.Draw(im)
    # 左上角小字：章节进度
    d.text((64, 56), "区域二 · 复盘讲解", font=font(22), fill=C_DIM, anchor="lm")
    d.text((W - 64, 56), "%d / 4" % idx, font=font(22), fill=C_DIM, anchor="rm")
    # 中间大标题
    d.text((W // 2, 330), title, font=font(56, bold=True), fill=C_TXT, anchor="mm")
    # 强调线
    d.rectangle([W // 2 - 90, 380, W // 2 + 90, 384], fill=accent)
    # 副标题：源文件名 + 结果
    d.text((W // 2, 434), sub, font=font(26), fill=C_DIM, anchor="mm")
    return np.asarray(im)[:, :, ::-1].copy()


def make_outro_base() -> np.ndarray:
    im = Image.new("RGB", (W, H), C_BG)
    d = ImageDraw.Draw(im)
    d.text((W // 2, 120), "一次完整跑法的四句话", font=font(34, bold=True),
           fill=C_DIM, anchor="mm")
    d.rectangle([W // 2 - 60, 158, W // 2 + 60, 161], fill=(110, 220, 235))
    d.text((W // 2, 660), "区域二 · 三拍决策复盘　|　sim\\viz_out\\复盘讲解.mp4",
           font=font(20), fill=(96, 98, 106), anchor="mm")
    return np.asarray(im)[:, :, ::-1].copy()


# --------------------------------------------------------------------------
# 5. 组装完整时间轴
# --------------------------------------------------------------------------
def seg_lookup(plan: dict) -> dict:
    return {s["label"]: s for s in plan["segs"]}


def frac_frame(plan: dict, label: str, frac: float) -> int:
    s = seg_lookup(plan)[label]
    return int(round(s["out0"] + frac * s["n_out"]))


def build_timeline() -> dict:
    data = json.load(open(JSON_PATH, encoding="utf-8"))
    by_name = {sc["name"]: sc for sc in data["scenes"]}

    frames: list[tuple] = []      # ('intro',i) ('card',k) ('video',key,src) ('outro',i)
    cues: list[dict] = []         # 绝对帧区间 + 文本
    blocks: list[dict] = []       # 供 md 用：每段的起止 + 类型

    def add(block_kind, **kw):
        f0 = len(frames)
        blocks.append(dict(kind=block_kind, f0=f0, f1=None, **kw))
        return blocks[-1]

    # --- 片头 ---
    b = add("intro", title="片头")
    for i in range(INTRO_FRAMES):
        frames.append(("intro", i))
    b["f1"] = len(frames)

    scene_plans = {}
    for si, sd in enumerate(SCENES):
        sc = by_name[sd["name"]]
        plan = build_scene_plan(sc, sd["key"])
        scene_plans[sd["key"]] = plan

        # --- 标题卡 ---
        reason_cn = {"enter_ok": "进区成立", "shot_limit": "照片用完",
                     "blind_limit": "盲转到顶"}.get(sc["reason"], sc["reason"])
        sub = "%s　·　%d 张照片 / %.1f 秒 / %s（%s）" % (
            sc["name"], sc["n_shots"], sc["t_s"],
            "成功" if sc["success"] else "失败", reason_cn)
        b = add("card", key=sd["key"], title=sd["title"], sub=sub,
                accent=ACCENTS[sd["key"]], idx=si + 1)
        for i in range(CARD_FRAMES):
            frames.append(("card", sd["key"]))
        b["f1"] = len(frames)

        # --- 场景正文 ---
        b = add("video", key=sd["key"], title=sd["title"])
        base = len(frames)
        seg_frames = []      # (src_idx) 每个源帧对应
        for s in plan["segs"]:
            for k in range(s["n_src"]):
                seg_frames.append(s["src0"] + k)
        assert len(seg_frames) == plan["n_src"]
        for si_src in seg_frames:
            s = next(x for x in plan["segs"]
                     if x["src0"] <= si_src < x["src0"] + x["n_src"])
            for _ in range(REPEATS[sd["key"]][s["kind"]]):
                frames.append(("video", sd["key"], si_src))
        assert len(frames) - base == plan["n_out"], (
            "%s 输出帧数不符：%d vs %d" % (sd["key"], len(frames) - base, plan["n_out"]))
        b["f1"] = len(frames)

        # --- 该场景的字幕 ---
        for (la, fa, lb, fb, text, is_src) in CUES[sd["key"]]:
            cues.append(dict(f0=base + frac_frame(plan, la, fa),
                             f1=base + frac_frame(plan, lb, fb),
                             text=text, key=sd["key"], required=is_src))

    # --- 片尾 ---
    b = add("outro", title="片尾总结")
    for i in range(OUTRO_FRAMES):
        frames.append(("outro", i))
    b["f1"] = len(frames)

    # 校验：字幕首尾相接、且刚好铺满该段视频
    for key, plan in scene_plans.items():
        cs = [c for c in cues if c["key"] == key]
        b0 = next(b["f0"] for b in blocks if b["kind"] == "video" and b.get("key") == key)
        assert cs[0]["f0"] == b0, "%s 首条字幕没从段首开始" % key
        assert cs[-1]["f1"] == b0 + plan["n_out"], "%s 末条字幕没铺到段尾" % key
        for a, bq in zip(cs, cs[1:]):
            assert a["f1"] == bq["f0"], "%s 字幕不连续：%r / %r" % (key, a["text"], bq["text"])
        for c in cs:
            assert c["f1"] > c["f0"], "%s 字幕零长：%r" % (key, c["text"])

    return dict(frames=frames, cues=cues, blocks=blocks, plans=scene_plans, meta=data)


# --------------------------------------------------------------------------
# 6. 打印时间轴
# --------------------------------------------------------------------------
def tc(frame: int, fps: int = FPS_OUT) -> str:
    s = frame / fps
    return "%02d:%05.2f" % (int(s // 60), s % 60)


def print_plan(tl: dict) -> None:
    n = len(tl["frames"])
    print("=" * 96)
    print("总帧数 %d  @ %d fps  →  总时长 %.2f s" % (n, FPS_OUT, n / FPS_OUT))
    print("=" * 96)
    print("%-14s %6s %6s  %-10s %s" % ("类型", "起(s)", "止(s)", "帧数", "备注"))
    for b in tl["blocks"]:
        nf = b["f1"] - b["f0"]
        print("%-14s %6.2f %6.2f  %-10d %s" % (
            b["kind"] + ":" + b.get("key", ""), b["f0"] / FPS_OUT, b["f1"] / FPS_OUT,
            nf, b.get("title", "")))
    print("-" * 96)
    for key, plan in tl["plans"].items():
        print("[%s] %s  源帧 %d → 输出帧 %d" % (key, plan["name"], plan["n_src"], plan["n_out"]))
        for s in plan["segs"]:
            print("   %-9s t=%6.2f~%6.2f  源%3d 帧 ×%-2d = %4d 帧   out %s → %s" % (
                s["label"], s["t0"], s["t1"], s["n_src"],
                REPEATS[key][s["kind"]], s["n_out"],
                tc(s["out0"] + _block_off(tl, key)), tc(s["out0"] + s["n_out"] + _block_off(tl, key))))
    print("-" * 96)
    print("字幕表：")
    for c in tl["cues"]:
        print("  %s → %s  (%4.2f s)  [%s]%s %s" % (
            tc(c["f0"]), tc(c["f1"]), (c["f1"] - c["f0"]) / FPS_OUT, c["key"],
            "★" if c["required"] else " ", c["text"]))


def _block_off(tl: dict, key: str) -> int:
    for b in tl["blocks"]:
        if b["kind"] == "video" and b.get("key") == key:
            return b["f0"]
    return 0


# --------------------------------------------------------------------------
# 7. 渲染
# --------------------------------------------------------------------------
class FrameSource:
    """按需顺序读源 mp4（同一场景内帧号单调递增）。"""

    def __init__(self, path: str):
        self.path = path
        self.cap = cv2.VideoCapture(path)
        if not self.cap.isOpened():
            raise RuntimeError("打不开 %s" % path)
        self.pos = -1
        self.last = None
        self.misses = 0

    def reset(self) -> None:
        self.cap.release()
        self.cap = cv2.VideoCapture(self.path)
        self.pos = -1

    def get(self, idx: int) -> np.ndarray:
        if idx < self.pos:                     # 只有要回退才重开文件（重复帧不算）
            self.reset()
        while self.pos < idx:
            ok, fr = self.cap.read()
            if not ok:
                self.misses += 1
                return self.last if self.last is not None else np.zeros((H, W, 3), np.uint8)
            self.pos += 1
            self.last = fr
        return self.last

    def close(self) -> None:
        self.cap.release()


def render(out_path: str | None, tl: dict, preview_frames: list[int] | None = None) -> dict:
    reg, bld, fsrc = resolve_fonts()
    print("  字体：%s / %s（来源 %s）" % (reg, bld, fsrc))

    # 预渲染
    intro_img = make_intro_card()
    outro_base = make_outro_base()
    outro_lines = make_outro_lines()
    cards = {}
    for b in tl["blocks"]:
        if b["kind"] == "card":
            cards[b["key"]] = make_scene_card(b["idx"], b["title"], b["sub"], b["accent"])

    # 字幕条缓存
    for c in tl["cues"]:
        c["strip"] = subtitle_strip(c["text"], ACCENTS[c["key"]])
    cue_of = np.full(len(tl["frames"]), -1, dtype=np.int32)
    for ci, c in enumerate(tl["cues"]):
        cue_of[c["f0"]:c["f1"]] = ci

    # 源
    srcs = {sd["key"]: FrameSource(os.path.join(OUT_DIR, sd["name"] + ".mp4"))
            for sd in SCENES}

    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
    vw = None
    if out_path:
        vw = cv2.VideoWriter(out_path, fourcc, FPS_OUT, (W, H))
        if not vw.isOpened():
            raise SystemExit("VideoWriter 打不开：%s" % out_path)

    n = len(tl["frames"])
    first_frame = None
    t0 = time.time()
    previews = {}
    want = set(preview_frames or [])

    # 片尾出现时刻
    outro_frames_start = next(b["f0"] for b in tl["blocks"] if b["kind"] == "outro")
    outro_frames_end = next(b["f1"] for b in tl["blocks"] if b["kind"] == "outro")
    o_in = [0.5, 2.1, 3.7, 5.3]        # 每行出现时刻（片尾内秒数）
    o_dur = 0.4

    for i, spec in enumerate(tl["frames"]):
        kind = spec[0]
        if kind == "intro":
            fr = intro_img.copy()
        elif kind == "card":
            fr = cards[spec[1]].copy()
        elif kind == "outro":
            fr = outro_base.copy()
            t_in = spec[1] / FPS_OUT
            for li, (rgb, alpha, y) in enumerate(outro_lines):
                if t_in < o_in[li]:
                    continue
                g = min(1.0, (t_in - o_in[li]) / o_dur)
                x = (W - rgb.shape[1]) // 2
                composite(fr, rgb, alpha, x, y, gain=g)
        else:                                    # video
            key, src_idx = spec[1], spec[2]
            fr = srcs[key].get(src_idx).copy()
            ci = cue_of[i]
            if ci >= 0:
                c = tl["cues"][ci]
                rgb, alpha = c["strip"]
                composite(fr, rgb, alpha, 0, BAR_Y0)
                fade_above_bar(fr)
                # 进度线：画在字幕条内侧上沿，随全片进度填充（不遮任何内容）
                acc = ACCENTS[c["key"]]
                prog = i / max(1, n - 1)
                py = BAR_Y0 + 4
                cv2.line(fr, (0, py), (W, py), (46, 46, 52), 3)
                cv2.line(fr, (0, py), (max(1, int(W * prog)), py),
                         (acc[2], acc[1], acc[0]), 3, cv2.LINE_AA)

        if first_frame is None:
            first_frame = fr.copy()
        if i in want:
            previews[i] = fr.copy()
        if vw is not None:
            vw.write(fr)
        if i and i % 600 == 0:
            print("    %d/%d 帧  (%.1f s)" % (i, n, time.time() - t0))

    if vw is not None:
        vw.release()
    for s in srcs.values():
        s.close()
    print("  渲染完成 %.1f s，缺帧次数 %s" % (
        time.time() - t0, {k: v.misses for k, v in srcs.items()}))

    return dict(first=first_frame, previews=previews, n=n)


# --------------------------------------------------------------------------
# 8. 交付物
# --------------------------------------------------------------------------
def save_png(path: str, bgr: np.ndarray) -> None:
    ok, buf = cv2.imencode(".png", bgr)
    if not ok:
        raise RuntimeError("PNG 编码失败")
    with open(path, "wb") as f:
        f.write(buf.tobytes())


def main() -> None:
    argv = sys.argv[1:]
    tl = build_timeline()
    if "--plan" in argv:
        print_plan(tl)
        return

    print("开始渲染 ...")
    out_mp4 = os.path.join(OUT_DIR, "复盘讲解.mp4")
    is_preview = "--preview" in argv
    if "--md" in argv:                     # 只按当前 mp4 重新生成时间轴文档
        write_timeline_md(tl, out_mp4)
        return

    preview_at = []
    if is_preview:
        # 片头 / 一张标题卡 / 每段前 4 条字幕的中点 / 片尾最后一帧附近
        preview_at += [30, INTRO_FRAMES + 12]
        for b in tl["blocks"]:
            if b["kind"] == "video":
                cs = [c for c in tl["cues"] if c["key"] == b["key"]]
                for c in cs[:4]:
                    preview_at.append((c["f0"] + c["f1"]) // 2)
        preview_at += [len(tl["frames"]) - 20]

    # --preview：只出 PNG，不编码（版式迭代用，几十秒）
    res = render(None if is_preview else out_mp4, tl,
                 preview_frames=sorted(set(preview_at)))

    if is_preview:
        pdir = os.path.join(ROOT, "sim", "viz_out", "_preview")
        os.makedirs(pdir, exist_ok=True)
        for i, fr in res["previews"].items():
            save_png(os.path.join(pdir, "p%05d_%s.png" % (i, tc(i).replace(":", "-"))), fr)
        print("预览帧已写入", pdir)
        return

    # --- 主交付 ---
    save_png(os.path.join(OUT_DIR, "复盘讲解_首帧.png"), res["first"])
    write_timeline_md(tl, out_mp4)

    cap = cv2.VideoCapture(out_mp4)
    nf = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    fps = cap.get(cv2.CAP_PROP_FPS)
    cap.release()
    size = os.path.getsize(out_mp4)
    print("完成：%s" % out_mp4)
    print("  帧数 %d / fps %.1f / 时长 %.2f s / 大小 %.2f MB" % (
        nf, fps, nf / fps, size / 1e6))


def write_timeline_md(tl: dict, mp4: str) -> None:
    n = len(tl["frames"])
    reg, bld, fsrc = resolve_fonts()
    size = os.path.getsize(mp4)
    lines = []
    A = lines.append
    A("# 复盘讲解.mp4 · 时间轴与字幕原稿")
    A("")
    A("> 由 `sim\\make_review.py` 自动生成。改台词请改 `CUES`，重跑即同步本文件。")
    A("")
    A("## 0. 技术参数")
    A("")
    A("| 项 | 值 |")
    A("|---|---|")
    A("| 分辨率 / 帧率 | 1280×720 / **%d fps** |" % FPS_OUT)
    A("| 总帧数 | **%d** |" % n)
    A("| 总时长 | **%.2f s**（%s） |" % (n / FPS_OUT, tc(n)))
    A("| 文件大小 | **%.2f MB**（%.1f Mbps） |" % (size / 1e6, size * 8 / (n / FPS_OUT) / 1e6))
    A("| 编码 | `cv2.VideoWriter` + `mp4v`（avc1 缺 openh264，未用） |")
    A("| 中文字体 | `%s`（正文）/ `%s`（粗体） |" % (os.path.basename(reg), os.path.basename(bld)))
    A("| 字体查找 | %s |" % ("复用 `sim\\viz.py` 的 `find_cjk_font()`"
                            if fsrc.startswith("sim") else fsrc))
    A("| 源素材 | 4 段 `viz_out\\demo_*.mp4`（1280×720 / 15 fps），**未重跑仿真** |")
    A("| 放慢方式 | 每帧重复 N 次（源 15 fps → 输出 %d fps）：N=1 即 **1.00×**，"
      "N=2 即 **0.50×**，N=3 即 **0.333×** |" % FPS_OUT)
    A("")
    A("## 1. 分段总览")
    A("")
    A("| 段 | 起 | 止 | 时长 | 内容 |")
    A("|---|---|---|---|---|")
    for b in tl["blocks"]:
        A("| %s | %s | %s | %.2f s | %s |" % (
            b["kind"] + (":" + b["key"] if b.get("key") else ""),
            tc(b["f0"]), tc(b["f1"]), (b["f1"] - b["f0"]) / FPS_OUT,
            b.get("title", "")))
    A("")
    A("## 2. 逐条字幕（★ = 任务书给定原文，其余为补充讲解）")
    A("")
    A("| # | 出现 | 结束 | 时长 | 段 | 字幕原文 |")
    A("|---|---|---|---|---|---|")
    for i, c in enumerate(tl["cues"], 1):
        A("| %d | %s | %s | %.2f s | %s | %s%s |" % (
            i, tc(c["f0"]), tc(c["f1"]), (c["f1"] - c["f0"]) / FPS_OUT, c["key"],
            "★ " if c["required"] else "", c["text"]))
    A("")
    A("## 3. 片头 / 片尾原文")
    A("")
    A("**片头（%s – %s，黑底白字三行）**" % (tc(0), tc(INTRO_FRAMES)))
    A("")
    for t, size_ in INTRO_LINES:
        A("- %s" % t)
    A("")
    A("**片尾（%s – %s，逐行出现）**" % (
        tc(next(b["f0"] for b in tl["blocks"] if b["kind"] == "outro")), tc(n)))
    for t in OUTRO_LINES:
        A("- %s" % t)
    A("")
    A("## 4. 每段源视频的放慢倍数与段长")
    A("")
    A("| 段 | 源文件 | 源帧 | 输出帧 | 时长 | hold | infer | 动作 | verify | end |")
    A("|---|---|---|---|---|---|---|---|---|---|")
    for key, plan in tl["plans"].items():
        r = REPEATS[key]
        A("| %s | %s | %d | %d | %.2f s | ×%d | ×%d | ×%d | ×%d | ×%d |" % (
            key, plan["name"], plan["n_src"], plan["n_out"], plan["n_out"] / FPS_OUT,
            r["hold"], r["infer"], r["move"], r["verify"], r["end"]))
    A("")
    A("> 字幕条几何：`y = %d … %d`（高 %d px，半透明黑 alpha %.2f，上沿 30 px 渐变过渡），"
      "HUD 前 5 行（y≈475~620）完整露出，未被遮挡。" % (BAR_Y0, H, BAR_H, BAR_ALPHA))
    A("")
    A("## 5. 已知取舍（如实记录）")
    A("")
    A("1. **字幕条压住了源视频最下面 %d px**（左边俯视图的图例 3 行、右边 HUD 的第 6 行「结果」与两行脚注）。"
      "HUD 前 5 行（阶段+拍照 n/8+用时 / 本张 e·Δθ·btm / 决策 / 进区判据 / 动作实测指令 vs 实走）"
      "全部在字幕条上方，逐字可读；「成功/失败」这一行被压住但结果已由字幕和标题卡讲明。" % BAR_H)
    A("2. **场景一慢放到 %.2f×**（15 fps 下每帧重复 %d 次），比任务书提到的 0.7× 更慢一档 —— "
      "15 fps 输出只有 1×/2×/3× 三档整数重复，取 2× 才能给 6 条字幕留足阅读时间。"
      % (FPS_SRC / (FPS_OUT * REPEATS["s1"]["move"]), REPEATS["s1"]["move"]))
    A("3. **源视频的推理段本身是压缩过的**（5 s 静止推理在源里只有 8 帧），"
      "所以本片里「静止推理」看起来是快进倒计时；数字以 HUD 的「用时 xx.x s」为准。")
    A("4. **没有音轨**：源素材无音频，输出为静音 MP4（可后期加旁白，字幕条位置已让出画面下方 %d px）。" % BAR_H)
    A("")
    with open(os.path.join(OUT_DIR, "复盘讲解_时间轴.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print("  时间轴 → 复盘讲解_时间轴.md")


if __name__ == "__main__":
    main()
