# -*- coding: utf-8 -*-
"""区域二 · 三拍决策可视化 —— 四个典型场景

每个场景输出：1 个 mp4 + 6 张全分辨率关键帧 PNG + 1 张 6 格横排拼图。

    demo_normal     正常：起点框中心、车头 +y；蓝区在右前方 → 起手判 15.0°
                    → 转 1 次 15.0° → 第二张 |Δθ|=9.3° ≤ align 11° 对准
                    → 前进 776 mm → 进区成功
    demo_twice      起点歪 25° → 每次只消掉 30~45% 的 e → 要转 2 次才对准
    demo_fail_turn  DEGPS 真值只有标定值的 40%（"转不够"）→ 每张只转到位 40%
                    → 7 次才把 e 压进 align → 第 8 张才敢前进 → 张数用完 → 失败
    demo_blind      车头朝 -y（起点就看不到蓝区）→ 左转 45° ×2 → 仍看不到
                    → 盲转次数用完 → 失败停车

⚠ 两个与任务书原话不一致的地方（都是**实测**，见 viz_report.md 第 4 节）
   1) 任务书写 demo_normal"车头歪 15°"。实测：车头真歪 15°（yaw=+15）时 e 只读出
      0.28 → 控制器认为已经对准，**一次都不转**。要"转 1 次就对"，起手那一次的指令
      必须是 15.0°（yaw=0 时 e=0.50 → 15.0°）。所以本场景用 yaw=0，并在报告里
      把"真歪 15°"的反直觉结果单独列出来（这正好是 e 低估方位角的证据）。
   2) 任务书写 demo_fail_turn"degps 设成 60%"。实测：align=11° 下 60% 会**自愈**
      （6 张 / 43.1 s / 成功），要 40% 才会失败。两个都跑，表里都给。

用法
----
    python viz_demo.py            # 全部 4 个场景（mp4 + 拼图 + PNG）
    python viz_demo.py --fast     # 只渲染 demo_normal 的视频，其余只出 PNG/拼图
    python viz_demo.py --scenes demo_normal demo_blind --no-video
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from dataclasses import replace

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import geometry as G
import decision_sim as DM
import viz as V
from geometry import Pose

OUT_DIR = os.path.join(HERE, "viz_out")


# =====================================================================
# 1. 场景定义
# =====================================================================
def base_params() -> DM.SimParams:
    """report.md 第 3 节推荐的参数：h=250 / pitch=25 / ytarget=900 / align=11。"""
    return replace(DM.SimParams(), h_true=250.0, h_est=250.0,
                   pitch_true=25.0, pitch_est=25.0, ytarget=900.0, align_deg=11.0)


def K(label, slug, spec):
    return dict(label=label, slug=slug, spec=spec)


SCENARIOS = [
    dict(
        key="demo_normal",
        title="正常：转 1 次对准 → 前进 → 进区",
        pose0=Pose(750.0, 250.0, 0.0),
        params=base_params(),
        seed=1,
        desc=("车在起始框中心、车头 +y。蓝区在右前方，起手 e=+0.50 → 判 15.0° 右转；"
              "转完再看，|Δθ|=12.2° 还 >11°；第二张 e=+0.31 → Δθ=9.2° ≤ 11° → 认为对准 → "
              "用这张图的 yest 算距离直行；到位后第三张照片 btm/area/|e| 三个判据同时成立 → 进区。"),
        expect="成功（3 张 / 22.8 s / R5 100%）",
        kf=[K("起点", "start", "0"),
            K("转向中", "turn", "turn1:mid"),
            K("对准后", "aligned", "decide2"),
            K("前进中", "drive", "drive1:mid"),
            K("进区判定", "enter", "decide3"),
            K("成功", "success", "end")],
        kf_note=["起点：e=+0.498 → 指令 +14.9°",
                 "原地右转：指令 14.9°，转到位 14.9°（DEGPS 准）",
                 "对准：|Δθ|=9.2° ≤ align 11° → 前进 776 mm",
                 "直行中：车头 +13.5°（和'正对蓝区中心'还差 9.7°）",
                 "进区：btm 0.997 / area 0.553 / e 0.000 三条全过",
                 "成功，车身 100% 压在蓝区"],
    ),
    dict(
        key="demo_twice",
        title="转 2 次：起点歪 25°",
        pose0=Pose(750.0, 250.0, -25.0),
        params=base_params(),
        seed=1,
        desc=("车头向左歪 25°，蓝区被挤到画面右侧且被画幅裁掉一部分 → e=+0.83 → 指令 24.9°，"
              "转完 e 只掉到 +0.52（每次只消掉 30~45%），仍 >align → 再转 15.5°，"
              "第三次才 ≤11° → 前进。这就是报告里'三拍实际是 5 拍'的机制。"),
        expect="成功（4 张 / 29.8 s / R5 100%）",
        kf=[K("起点歪 25°", "start", "0"),
            K("第 1 次转", "turn1", "turn1:mid"),
            K("第 2 次转", "turn2", "turn2:mid"),
            K("对准后", "aligned", "decide3"),
            K("前进中", "drive", "drive1:mid"),
            K("进区成功", "success", "decide4")],
        kf_note=["起点歪 25°：e=+0.831 → 指令 +24.9°",
                 "转 24.9° 后 e 只降到 0.52（Δθ=15.5°，仍 >11°）",
                 "再转 15.5° 后 e=0.354（Δθ=10.6°，压线过）",
                 "对准：|Δθ|=10.6° ≤ 11° → 前进 742 mm",
                 "直行中，车头 +10.2°",
                 "进区成功（R5 100%）"],
    ),
    dict(
        key="demo_fail_turn",
        title="转不够：DEGPS 真值 = 标定的 40%",
        pose0=Pose(750.0, 250.0, -25.0),
        params=replace(base_params(), degps_true=35.0 * 0.40),
        seed=1,
        desc=("控制器以为转得动 35°/s，实际只有 14°/s → 每一条转向指令只兑现 40%。"
              "e 从 0.83 一格一格往下磨（0.71→0.65→0.60→0.49→0.44→0.38→0.29），"
              "转了 7 次才进 align；第 8 张才敢前进，走完 780 mm 已经没照片复核 → "
              "8 张上限判失败。注意终点其实已经压在蓝区上（R5 100%），"
              "'物理上到了'但'判定上没到'。"),
        expect="失败：shot_limit（8 张 / 56.2 s）",
        kf=[K("起点歪 25°", "start", "0"),
            K("第 1 次转", "turn1", "turn1:mid"),
            K("第 4 次转", "turn4", "turn4:mid"),
            K("第 8 张才对准", "aligned", "decide8"),
            K("前进中", "drive", "drive1:mid"),
            K("张数用完", "fail", "end")],
        kf_note=["起点歪 25°：e=+0.831 → 指令 +24.9°",
                 "指令 24.9°，实转只有 8.5°（差 16.4°）",
                 "第 4 次转：指令 17.8°/实转 7.8° —— 一直在磨",
                 "第 8 张 e=0.292 → 总算 ≤11° → 前进 780 mm",
                 "直行 780 mm，车头 +14.2°（斜着走）",
                 "8 张用完，没有第 9 张可复核 → 判失败"],
    ),
    dict(
        key="demo_blind",
        title="盲区：起点就看不到蓝区 → 左转找 → 找不到",
        pose0=Pose(750.0, 250.0, 180.0),
        params=base_params(),
        seed=1,
        desc=("车头朝 -y（背对场地）。相机 65° 水平视场里只有白区，蓝红都看不到 → "
              "按固件规则左转 90°（单次截到 45°）；转完仍看不到 → 再左转 45°；"
              "盲转计数到 2 上限 → 失败停车。这一步不前进也不瞎撞。"),
        expect="失败：blind_limit（3 张 / 21.8 s）",
        kf=[K("起点车头 -y", "start", "0"),
            K("盲转 1 中", "turn1", "turn1:mid"),
            K("盲转 1 后", "after1", "decide2"),
            K("盲转 2 中", "turn2", "turn2:mid"),
            K("第 3 张推理中", "infer3", "infer3:mid"),
            K("失败停车", "fail", "end")],
        kf_note=["车头 180°：画面里只有入口区，蓝红都没有",
                 "盲转左 45°（第 1 次），指令 45° 实转 44.3°",
                 "转完再看：仍然 has_blue=False → 再盲转",
                 "盲转左 45°（第 2 次），累计 88°",
                 "第 3 张推理中，仍未见蓝区",
                 "盲转次数用完（≤2）→ 失败停车，全程没前进"],
    ),
]


# =====================================================================
# 2. 记录整理（给报告用）
# =====================================================================
def trace_summary(tr: V.Trace, vid: dict | None) -> dict:
    res = tr.result
    shots = []
    for s in tr.shots:
        d = dict(idx=s.idx, t_snap=round(s.t_snap, 3), t_decide=round(s.t_decide, 3),
                 x=round(s.pose.x, 1), y=round(s.pose.y, 1),
                 yaw=round(G.wrap180(s.pose.yaw_deg) if hasattr(G, "wrap180")
                           else s.pose.yaw_deg, 2),
                 action=s.action, e=round(float(s.m.e), 4),
                 dtheta=round(float(s.dtheta), 2),
                 has_blue=bool(s.m.has_blue), has_red=bool(s.m.has_red),
                 btm=round(float(s.m.btm), 4), top=round(float(s.m.top), 4),
                 area=round(float(s.m.area), 4), yest=round(float(s.m.yest), 1),
                 conf=round(float(s.m.conf), 3),
                 enter_ok=bool(DM.enter_ok(s.m, tr.params)),
                 dist_mm=None if s.dist_mm is None else round(s.dist_mm, 1),
                 dur_ms=None if s.dur_ms is None else round(s.dur_ms, 0),
                 r5=round(float(G.r5_overlap(s.pose)), 3))
        if s.move is not None:
            d["achieved"] = round(s.move.achieved, 2)
        d["det_classes"] = [x.cls for x in s.dets]
        shots.append(d)
    moves = []
    for m in tr.moves:
        moves.append(dict(kind=m.kind, cmd=round(m.cmd, 1), dt=round(m.dt, 3),
                          achieved=round(m.achieved, 2),
                          x0=round(m.p0.x, 1), y0=round(m.p0.y, 1),
                          yaw0=round(m.p0.yaw_deg, 2),
                          x1=round(m.p1.x, 1), y1=round(m.p1.y, 1),
                          yaw1=round(m.p1.yaw_deg, 2)))
    return dict(
        name=tr.name,
        shots=shots,
        moves=moves,
        n_shots=res.shots,
        success=bool(res.success),
        reason=res.reason,
        t_s=round(res.t_s, 2),
        final=dict(x=round(res.final[0], 1), y=round(res.final[1], 1),
                   yaw=round(res.final[2], 2)),
        r5_frac=round(tr.r5_frac, 4),
        r5_ok=bool(tr.r5_frac > 0.5),
        t_end=round(tr.t_end, 2),
        cam=dict(pitch=tr.params.pitch_true, h=tr.params.h_true,
                 d_near=round(G.near_blind_mm(tr.cam_true), 1),
                 fx=round(tr.cam_true.fx, 2), k=round(tr.cam_true.k, 4)),
        video=vid,
    )


# =====================================================================
# 3. 主流程
# =====================================================================
def run_one(sc: dict, do_video: bool, verbose: bool = True) -> dict:
    t0 = time.time()
    print("\n" + "=" * 72)
    print("### %s   %s" % (sc["key"], sc["title"]))
    print("=" * 72)
    tr = V.run_trace(sc["pose0"], sc["params"], seed=sc.get("seed", 1), name=sc["key"])
    print("  起点 (%.0f, %.0f, %+.0f°)   结果：%s / %s / %d 张 / %.1f s / R5 %.0f%%" % (
        sc["pose0"].x, sc["pose0"].y, sc["pose0"].yaw_deg,
        "成功" if tr.result.success else "失败", tr.result.reason,
        tr.result.shots, tr.result.t_s, tr.r5_frac * 100))

    # ---- 关键帧 ----
    print("  关键帧：")
    kfd = V.resolve_kf(tr, sc["kf"])
    kf = V.save_keyframes(tr, OUT_DIR, sc["key"], kfd=kfd)
    sheet = V.contact_sheet(kf, os.path.join(OUT_DIR, sc["key"] + "_sheet.png"),
                            scale=0.5)
    print("  拼图：%s (%dx%d)" % (os.path.basename(sheet["path"]), sheet["w"], sheet["h"]))

    # ---- 视频 ----
    vid = None
    if do_video:
        print("  渲染 mp4：")
        vid = V.render_video(tr, os.path.join(OUT_DIR, sc["key"] + ".mp4"))
        vid.pop("frame_times", None)
    data = trace_summary(tr, vid)
    data.update(dict(key=sc["key"], title=sc["title"], desc=sc["desc"],
                     expect=sc["expect"], kf_note=sc["kf_note"],
                     keyframes=[dict(label=k["label"], t=round(k["t"], 3),
                                     path=os.path.relpath(k["path"], HERE).replace("\\", "/"),
                                     slug=k["slug"], sub=k["sub"]) for k in kf],
                     sheet=dict(path=os.path.relpath(sheet["path"], HERE).replace("\\", "/"),
                                w=sheet["w"], h=sheet["h"])))
    print("  用时 %.1f s" % (time.time() - t0))
    return data


def extra_evidence() -> dict:
    """报告里要引用的两条"实测 vs 任务书"对照（不渲染，只算数）。"""
    out = {}
    bp = base_params()

    # ① degps 倍数扫描：60% 到底会不会失败
    rows = []
    for mul in (1.00, 0.80, 0.60, 0.50, 0.40, 0.35):
        for yaw in (-15.0, -25.0):
            p = replace(bp, degps_true=bp.degps_est * mul)
            tr = V.run_trace(Pose(750.0, 250.0, yaw), p, seed=1)
            rows.append(dict(mul=mul, yaw=yaw, shots=tr.result.shots,
                             ok=bool(tr.result.success), reason=tr.result.reason,
                             t=round(tr.result.t_s, 1),
                             drives=len([m for m in tr.moves if m.kind == "drive"]),
                             turns=len([m for m in tr.moves if m.kind == "turn"]),
                             r5=round(tr.r5_frac, 3)))
    out["degps_sweep"] = rows

    # ② 起点朝向扫描：真歪 15° 会怎样
    rows = []
    for yaw in (0.0, 5.0, 8.0, 10.0, 12.0, 15.0, 20.0, 25.0, -5.0, -10.0, -15.0,
                -20.0, -25.0, -30.0):
        tr = V.run_trace(Pose(750.0, 250.0, yaw), bp, seed=1)
        rows.append(dict(yaw=yaw, shots=tr.result.shots, ok=bool(tr.result.success),
                         turns=len([m for m in tr.moves if m.kind == "turn"]),
                         t=round(tr.result.t_s, 1),
                         e1=round(float(tr.shots[0].m.e), 3),
                         dth1=round(float(tr.shots[0].dtheta), 1),
                         final_yaw=round(tr.result.final[2], 1),
                         r5=round(tr.r5_frac, 3)))
    out["yaw_sweep"] = rows
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--fast", action="store_true", help="只渲染 demo_normal 的 mp4")
    ap.add_argument("--no-video", action="store_true", help="完全不渲染 mp4")
    ap.add_argument("--scenes", nargs="*", default=None)
    args = ap.parse_args()

    os.makedirs(OUT_DIR, exist_ok=True)
    todo = [s for s in SCENARIOS if not args.scenes or s["key"] in args.scenes]

    print("#" * 72)
    print("# 区域二 三拍决策 · 可视化仿真（解析投影，非真模型渲染）")
    print("# 输出目录：%s" % OUT_DIR)
    print("#" * 72)

    t_all = time.time()
    data = []
    for sc in todo:
        do_vid = (not args.no_video) and ((not args.fast) or sc["key"] == "demo_normal")
        data.append(run_one(sc, do_vid))

    print("\n跑补充对照（不渲染）…")
    extra = extra_evidence()

    # ---- 汇总 ----
    print("\n" + "=" * 72)
    print("### 汇总")
    print("=" * 72)
    print("%-16s %-6s %-14s %4s %7s %6s %6s" % (
        "场景", "结果", "原因", "张数", "用时s", "R5%", "补间转"))
    for d in data:
        print("%-16s %-6s %-14s %4d %7.1f %6.0f %6d" % (
            d["key"], "成功" if d["success"] else "失败", d["reason"],
            d["n_shots"], d["t_s"], d["r5_frac"] * 100,
            len([m for m in d["moves"] if m["kind"] == "turn"])))
    if data and data[0].get("video"):
        print("\n视频：")
        for d in data:
            v = d.get("video")
            if not v:
                continue
            print("  %-16s %d 帧 / %.1f s / %.1f KB / %s" % (
                d["key"], v["n_frames"], v["duration_s"],
                v.get("size_bytes", 0) / 1024.0, v["mode"]))

    js = os.path.join(OUT_DIR, "viz_scenes.json")
    with open(js, "w", encoding="utf-8") as f:
        json.dump(dict(scenes=data, extra=extra,
                       layout=dict(w=V.W_TOTAL, h=V.H_TOTAL, fps=V.FPS,
                                   panels=dict(topdown=V.PANEL_LEFT, fpv=V.PANEL_FPV,
                                               hud=V.PANEL_HUD)),
                       cjk=bool(V.CJK), font=V.find_cjk_font()),
                  f, ensure_ascii=False, indent=1)
    print("\n数据 -> %s" % js)
    print("总用时 %.1f s" % (time.time() - t_all))


if __name__ == "__main__":
    main()
