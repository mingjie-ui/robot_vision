#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""_patch_zone2_discrete_fix2.py —— 按 sim\\report.md（纯几何 MC）改 4 个致命/重要问题

依据：D:\\robot_vision\\sim\\report.md（100 次蒙特卡洛，仿真里当前实现 0/100 全失败）

  ① **距离符号反了（致命）**
     `distMm = yest - ytarget` → 起点 yest≈272 < ytarget → dist<0 → 直接 S_VERIFY →
     没进区 → 回 SNAP → 烧完 8 张 → S_FAIL。仿真 100/100 死在这一行。
     改成 `distMm = ytarget - yest`。

  ② **ytarget=650 停在蓝区外（致命，"板上判成功、裁判判 0 分"）**
     650 让车心停在 y≈630，而规则要"底盘投影 >50% 在蓝区"= 车心 y>750；
     更糟的是 btm≥0.95&area≥0.18 在车心 y≈524 就成立（近端盲区效应）→ 静默假成功。
     默认改成 900（仿真 98%/98%；安全区间 y_center ∈ [800,1100]）。

  ③ **planEnterOk 加 yest 守卫**（仿真：MMPS −40% 的静默假成功 13%→94%，
     俯角 −3° 12%→94%）。蓝框整个消失时（车已压到垫子上、近场看不到）沿用老逻辑。

  ④ **align 默认 3° → 11°**（3° 时平均 4.99 张/34.8 s，11° 时 3.02 张/23.0 s，
     R5 98%→100%；进区判据本来就只要求 |e|≤0.30≈11°）。

  ⑤ **俯角改成运行期参数**（`set pitch <deg>`，默认 25°）
     sim 报告：俯角允差只有 ±1.5°（每错 1° 纵向错 110 mm），机械保证不了，
     必须装好后实测标定 → 一定要能串口改，不许重编译。

  ⑥ **直行按 cos(yaw) 补偿**（sim 补丁③）：车头偏了 cumDeg 时，沿车头走的 d
     只有 d·cos 落在 y 上；不补就系统性少走 12%。3 行，零风险。

  ⑦ `[stat]` 打印 pitch / ytarget / align / cum_deg / shots（验收要求）。

用法：
    python tools\\_patch_zone2_discrete_fix2.py --check
    python tools\\_patch_zone2_discrete_fix2.py
"""

from __future__ import annotations

import argparse
import shutil
import sys
from pathlib import Path

INO = Path(r"D:\robot_vision\esp32\zone2_nav\zone2_nav.ino")

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass


# ---- ⑤ 俯角：编译默认 20 → 25，并注明依据 ----
OLD_P = r'''#define CAM_PITCH_DEG      20.0f   // ★ 未确认；合成数据里的假设值。实测后改这一行
'''
NEW_P = r'''// ★ 俯角：仍是**未实测**的数，但它对纵向定位的影响大到必须当参数养着：
//   dyest/dδ = h/sin²(θ)，h=250 时 **每错 1° 纵向错 110 mm**，而整个安全预算只有约
//   ±130 mm → 俯角允差只有 ±1.5°（sim\report.md 第 5.2 节，纯几何 + 解析检测 MC）。
//   所以：① 默认值按 sim 推荐的支架角 25°（可用 22~30°，硬上限 30°：再大蓝区远边
//        会出画面上沿，top 被钳到 0，yest 立刻偏 +100 mm 以上）；
//        ② **运行期可改**：串口 `set pitch <deg>`，实测标定后写进 params.txt 即可，
//        不许为了改一个角度重编译（estYFromTop 里用的是 g_pp.pitch，不是这个宏）。
#define CAM_PITCH_DEG      25.0f   // 编译默认值；运行期用 set pitch 覆盖
'''


# ---- ⑤ PlanParams 增加 pitch 字段 ----
OLD_F = r'''  float align;     // 对准容差 deg
  float gain;      // °/e：横向偏差 e=1 时车头要修多少度
  float ytarget;   // 目标 yest(mm)：让车头越过 y=750 的判别区交界线
};

PlanParams g_pp = {35.0f, 600.0f, 150, 50, 40, 3.0f, 30.0f, 650.0f};
'''
NEW_F = r'''  float align;     // 对准容差 deg
  float gain;      // °/e：横向偏差 e=1 时车头要修多少度
  float ytarget;   // 目标 yest(mm)：**车头要走到哪里停**，默认 900
                   //   ★ 为什么不是题面的 600~700：规则要"底盘投影 >50% 在蓝区"，
                   //   等价于车心 y>750；停在 650 时车心 y≈630，离蓝区还差 120 mm，
                   //   而 btm≥0.95&area≥0.18 早在车心 y≈524 就成立了（近端盲区效应）
                   //   → 板上日志全绿、裁判判 0 分。sim\report.md 5.1 的 A 组就是这坑
                   //   （判定 99%、R5 只有 72%）。安全区间 y_center ∈ [800,1100]。
  float pitch;     // 相机俯角 deg（运行期参数，set pitch；见 CAM_PITCH_DEG 那段注释）
};

PlanParams g_pp = {35.0f, 600.0f, 150, 50, 40, 11.0f, 30.0f, 900.0f, CAM_PITCH_DEG};
'''


# ---- ④⑤ planParamsDefault ----
OLD_D = r'''  g_pp.degps = 35.0f; g_pp.mmps = 600.0f; g_pp.lag = 150;
  g_pp.align = 3.0f;  g_pp.turnarg = 50;  g_pp.fwdarg = 40;
  g_pp.gain = 30.0f;  g_pp.ytarget = 650.0f;
'''
NEW_D = r'''  g_pp.degps = 35.0f; g_pp.mmps = 600.0f; g_pp.lag = 150;
  g_pp.align = 11.0f; g_pp.turnarg = 50; g_pp.fwdarg = 40;
  g_pp.gain = 30.0f;  g_pp.ytarget = 900.0f; g_pp.pitch = CAM_PITCH_DEG;
'''


# ---- ⑤ planPrintParams 带上 pitch ----
OLD_PP = r'''static void planPrintParams(const char *tag) {
  Serial.printf("%s degps=%.2f mmps=%.1f lag=%d align=%.2f turnarg=%d fwdarg=%d "
                "gain=%.2f ytarget=%.1f\n",
                tag, (double)g_pp.degps, (double)g_pp.mmps, g_pp.lag, (double)g_pp.align,
                g_pp.turnarg, g_pp.fwdarg, (double)g_pp.gain, (double)g_pp.ytarget);
'''
NEW_PP = r'''static void planPrintParams(const char *tag) {
  Serial.printf("%s degps=%.2f mmps=%.1f lag=%d align=%.2f turnarg=%d fwdarg=%d "
                "gain=%.2f ytarget=%.1f pitch=%.2f\n",
                tag, (double)g_pp.degps, (double)g_pp.mmps, g_pp.lag, (double)g_pp.align,
                g_pp.turnarg, g_pp.fwdarg, (double)g_pp.gain, (double)g_pp.ytarget,
                (double)g_pp.pitch);
'''


# ---- ⑤ planParamApply: pitch（硬上限 30°，见 CAM_PITCH_DEG 注释）----
OLD_A = r'''  if (!strcmp(k, "ytarget")) { if (v >= 0.0f && v <= 1500.0f)   { g_pp.ytarget = v; return 0; } return 2; }
  return 1;
'''
NEW_A = r'''  if (!strcmp(k, "ytarget")) { if (v >= 0.0f && v <= 1500.0f)   { g_pp.ytarget = v; return 0; } return 2; }
  // 俯角：允许 5~30°。>30° 蓝区远边会出画面上沿（top 被钳到 0 → yest 偏 +100 mm 以上），
  // 所以这里直接挡住，而不是让人现场试出来（sim\report.md 3.2 的硬上限）。
  if (!strcmp(k, "pitch"))   { if (v >= 5.0f && v <= 30.0f)     { g_pp.pitch = v; return 0; } return 2; }
  return 1;
'''


# ---- ⑤ 存盘带 pitch ----
OLD_S = r'''      "degps %.3f\nmmps %.3f\nlag %d\nalign %.3f\nturnarg %d\nfwdarg %d\ngain %.3f\n"
      "ytarget %.1f\n",
      (double)g_pp.degps, (double)g_pp.mmps, g_pp.lag, (double)g_pp.align,
      g_pp.turnarg, g_pp.fwdarg, (double)g_pp.gain, (double)g_pp.ytarget);
'''
NEW_S = r'''      "degps %.3f\nmmps %.3f\nlag %d\nalign %.3f\nturnarg %d\nfwdarg %d\ngain %.3f\n"
      "ytarget %.1f\npitch %.3f\n",
      (double)g_pp.degps, (double)g_pp.mmps, g_pp.lag, (double)g_pp.align,
      g_pp.turnarg, g_pp.fwdarg, (double)g_pp.gain, (double)g_pp.ytarget,
      (double)g_pp.pitch);
'''


# ---- ⑤ estYFromTop 用运行期俯角 ----
OLD_Y = r'''float estYFromTop(float topRatio, int w, int h) {
  const float k = ((float)h / (float)w) * 2.0f *
                  tanf(0.5f * CAM_FOV_H_DEG * DEG2RAD);
  const float u = (topRatio - 0.5f) * k;
  const float theta = atanf(u) * RAD2DEG + CAM_PITCH_DEG;
'''
NEW_Y = r'''// ★ 用的是**运行期**俯角 g_pp.pitch（串口 set pitch 改），不是编译常量 CAM_PITCH_DEG。
//   理由：俯角允差只有 ±1.5°（每错 1° 纵向错 110 mm），装好后必须实测标定，
//   而标定时一定是在板子上试出来的，不能每次都重编译。
float estYFromTop(float topRatio, int w, int h) {
  const float k = ((float)h / (float)w) * 2.0f *
                  tanf(0.5f * CAM_FOV_H_DEG * DEG2RAD);
  const float u = (topRatio - 0.5f) * k;
  const float theta = atanf(u) * RAD2DEG + g_pp.pitch;
'''


# ---- ⑤ 仿真台也用运行期俯角 ----
OLD_S1 = r'''      top = 0.5f + tanf(thf - CAM_PITCH_DEG * DEG2RAD) / k;
'''
NEW_S1 = r'''      top = 0.5f + tanf(thf - g_pp.pitch * DEG2RAD) / k;
'''
OLD_S2 = r'''      btm = 0.5f + tanf(thn - CAM_PITCH_DEG * DEG2RAD) / k;
'''
NEW_S2 = r'''      btm = 0.5f + tanf(thn - g_pp.pitch * DEG2RAD) / k;
'''


# ---- ①⑥ 距离符号 + cos(yaw) 补偿 ----
OLD_M = r'''    g_pl.distMm = g_pl.yest - g_pp.ytarget;
    if (g_pl.distMm <= 0.0f) {
      planGo(PH_VERIFY, "at_target", 0);
      return;
    }
    const float rate = g_pp.mmps * (g_pp.fwdarg / 100.0f);       // mm/s（按 arg 线性折算）
    float dur = (rate > 1.0f) ? (g_pl.distMm / rate * 1000.0f - (float)g_pp.lag) : 60.0f;
    if (dur < 60.0f)   dur = 60.0f;
    if (dur > 8000.0f) dur = 8000.0f;
    g_pl.durMs   = dur;
    g_pl.lastCmd = 0;                                            // F
    g_pl.lastArg = g_pp.fwdarg;
    Serial.printf("[plan] 已对准 → 前进 %.0f mm（yest %+.0f → 目标 %.0f）@%.0fmm/s dur=%.0fms\n",
                  (double)g_pl.distMm, (double)g_pl.yest, (double)g_pp.ytarget,
                  (double)rate, (double)dur);
'''
NEW_M = r'''    // ★★ 距离符号（2026-11-25 修正，sim\report.md 6.1）：yest 是相机在场地上的
    //    **绝对** y（见 estYFromTop 的推导），所以要走的距离是 ytarget − yest。
    //    第一版写成 yest − ytarget，起点 yest≈270 < ytarget → dist<0 → 直接进
    //    S_VERIFY → 没进区 → 回 SNAP → 烧完 8 张 → S_FAIL（仿真 100/100 死在这）。
    g_pl.distMm = g_pp.ytarget - g_pl.yest;
    if (g_pl.distMm <= 0.0f) {
      planGo(PH_VERIFY, "at_target", 0);
      return;
    }
    const float rate = g_pp.mmps * (g_pp.fwdarg / 100.0f);       // mm/s（按 arg 线性折算）
    // 累计转过 cumDeg 之后车头不一定正对 +y：沿车头走 d，只有 d·cos(yaw) 落在 y 上，
    // 不补就系统性少走（起步 e=0.5 时对准要转 ~15°，约少走 3%；转过 45° 时少走 29%）。
    // 下限 0.5：别在 ±60° 以上把时长放大到离谱（那时蓝区也早不在正前方了）。
    float cy = cosf(g_pl.cumDeg * DEG2RAD);
    if (cy < 0.5f) cy = 0.5f;
    const float travel = g_pl.distMm / cy;                       // 车头方向实际要走的距离
    float dur = (rate > 1.0f) ? (travel / rate * 1000.0f - (float)g_pp.lag) : 60.0f;
    if (dur < 60.0f)   dur = 60.0f;
    if (dur > 8000.0f) dur = 8000.0f;
    g_pl.durMs   = dur;
    g_pl.lastCmd = 0;                                            // F
    g_pl.lastArg = g_pp.fwdarg;
    Serial.printf("[plan] 已对准 → 前进 %.0f mm（yest %+.0f → 目标 %.0f；cum=%+.1f° → "
                  "车头方向 %.0f mm）@%.0fmm/s dur=%.0fms\n",
                  (double)g_pl.distMm, (double)g_pl.yest, (double)g_pp.ytarget,
                  (double)g_pl.cumDeg, (double)travel, (double)rate, (double)dur);
'''


# ---- ③ planEnterOk 加 yest 守卫 ----
OLD_E = r'''static bool planEnterOk() {
  return g_pl.btm >= ENTER_BOTTOM_MIN && g_pl.area >= ENTER_AREA_MIN &&
         fabsf(g_pl.e) <= ENTER_E_MAX;
}
'''
NEW_E = r'''// "进区"判定。★★ 2026-11-25 加的 yest 守卫（依据 sim\report.md 3.1①、5.2、6.3①）：
//   btm≥0.95 只在"蓝区近边掉进画面前端盲区"时成立，那时车心 y 只有 ~524 ——
//   也就是**车身完全还在白区里**，可 btm/area/e 三个条件已经全绿了。
//   这种"板上判成功、裁判判 0 分"的静默失败，只能靠一条物理位置守卫兜住：
//   MMPS 偏小 40% 时假成功从 13% → 94%，俯角 −3° 时 12% → 94%。
//   代价是吃时间预算（张数 4.8→6.9），所以 align 放宽（④）要同时上。
//   蓝框整个消失时（车已压到垫子上、近场看不到蓝区）用老逻辑：**之前成立过**就算成立。
static bool planEnterOk() {
  if (!g_pl.hasBlue) return g_pl.verifyT0 != 0;
  if (!(g_pl.yest >= PLAN_ENTER_Y_MIN)) return false;   // yest 无效或还没走到 800 → 不算进
  return g_pl.btm >= ENTER_BOTTOM_MIN && g_pl.area >= ENTER_AREA_MIN &&
         fabsf(g_pl.e) <= ENTER_E_MAX;
}
'''


# ---- ③ 常数 ----
OLD_K = r'''#define YEST_INVALID_RETRY      2    // yest 无效时最多重拍几次（**绝不盲走**）
'''
NEW_K = r'''#define YEST_INVALID_RETRY      2    // yest 无效时最多重拍几次（**绝不盲走**）
// "进区"的物理位置守卫：车心 yest 必须 ≥ 这个值才算进区（sim\report.md 6.3①）。
// 规则要"底盘投影 >50% 在蓝区" ⇒ 车心 y>750；留 50 mm 余量取 800。
// 注意 ENTER_BOTTOM_MIN/ENTER_AREA_MIN 是**必要条件不是充分条件**：它们在车心 y≈524
// 就成立（近端盲区），单靠它们会在蓝区外宣布成功。
#define PLAN_ENTER_Y_MIN    800.0f
'''


# ---- ⑦ stat 的 pitch 打印改成运行期值 ----
OLD_ST = r'''    // 决策/标定常数（俯角给机械确认后只需要改 CAM_PITCH_DEG 一个数）
    Serial.printf("[stat] cam h=%.0fmm pitch=%.0f° fov=%.0f° padFar=%.0f | "
                  "ENTER y=%.0f btm>=%.2f area>=%.2f |e|<=%.2f hold=%dms NEAR y=%.0f\n",
                  (double)CAM_HEIGHT_MM, (double)CAM_PITCH_DEG, (double)CAM_FOV_H_DEG,
'''
NEW_ST = r'''    // 决策/标定常数（俯角：运行期 g_pp.pitch，串口 set pitch 改；编译默认 CAM_PITCH_DEG）
    Serial.printf("[stat] cam h=%.0fmm pitch=%.2f°(编译默认 %.0f°) fov=%.0f° padFar=%.0f | "
                  "ENTER y=%.0f btm>=%.2f area>=%.2f |e|<=%.2f yest>=%.0f hold=%dms NEAR y=%.0f\n",
                  (double)CAM_HEIGHT_MM, (double)g_pp.pitch, (double)CAM_PITCH_DEG,
                  (double)CAM_FOV_H_DEG,
'''


REPLACEMENTS = [
    ("⑤ CAM_PITCH_DEG 25°", OLD_P, NEW_P),
    ("⑤ PlanParams+pitch 字段与默认值", OLD_F, NEW_F),
    ("④⑤ 默认参数(reset)", OLD_D, NEW_D),
    ("⑤ 打印 pitch", OLD_PP, NEW_PP),
    ("⑤ set pitch", OLD_A, NEW_A),
    ("⑤ 存盘带 pitch", OLD_S, NEW_S),
    ("⑤ estYFromTop 用运行期俯角", OLD_Y, NEW_Y),
    ("⑤ sim top 用运行期俯角", OLD_S1, NEW_S1),
    ("⑤ sim btm 用运行期俯角", OLD_S2, NEW_S2),
    ("①⑥ 距离符号+cos 补偿", OLD_M, NEW_M),
    ("③ planEnterOk yest 守卫", OLD_E, NEW_E),
    ("③ PLAN_ENTER_Y_MIN", OLD_K, NEW_K),
    ("⑦ stat pitch", OLD_ST, NEW_ST),
]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args(argv)

    raw = INO.read_bytes()
    text = raw.decode("utf-8", "strict")
    crlf = text.count("\r\n")
    if crlf and (text.count("\n") - crlf):
        raise SystemExit("[fix2] 混行尾，先统一")
    eol = "\r\n" if crlf else "\n"

    plans = []
    for name, old, new in REPLACEMENTS:
        o = old.replace("\r\n", "\n").replace("\n", eol)
        n = new.replace("\r\n", "\n").replace("\n", eol)
        c = text.count(o)
        if c != 1:
            raise SystemExit(f"[fix2] ✗ {name}：锚点出现 {c} 次（必须恰好 1 次）")
        plans.append((name, o, n))
        print(f"[fix2] ✓ {name}（{len(o)} → {len(n)} 字符）")

    if args.check:
        print("[fix2] --check 通过，未写文件")
        return 0

    out = text
    for _, o, n in plans:
        out = out.replace(o, n, 1)
    bak = INO.with_suffix(".ino.bak_discrete_pre_fix2")
    shutil.copy2(INO, bak)
    print(f"[fix2] 备份 → {bak}")
    INO.write_bytes(out.encode("utf-8"))
    print(f"[fix2] 写入 → {INO}（{len(raw)} → {len(out.encode('utf-8'))} B）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
