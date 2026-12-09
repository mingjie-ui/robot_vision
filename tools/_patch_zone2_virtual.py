#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""_patch_zone2_virtual.py —— 按 sim\\VIRTUAL_REPORT.md（真渲染+真 int8+真三段式闭环）改 4 处

依据：D:\\robot_vision\\sim\\VIRTUAL_REPORT.md（980 张渲染图、真 int8 模型、20 次随机起点 + E1~E10）

  ① **ytarget 900 → 1050**（不是 1100）
     车体 380×**400 长**×400，相机在**车头最前缘** → `yest` = 车头 y，车身 = [yest−400, yest]。
     规则要"底盘投影 >50% 在蓝区(y≥750)"：
       车头 900  → 蓝区内 (900−750)/400 = **37.5%** ❌（固件现值，不合格）
       车头 1050 → **75%** ✅（真闭环 100%）
       车头 1100 → 87.5%，但真闭环掉到 80%（开更远更容易过头）
     同时 `PLAN_ENTER_Y_MIN` 800 → **1000**（车头 ≥1000 才有 >62% 在区内）。

  ② **【最大增益】`yest` 改用近边(btm)反推**，不再用远边(top)
     真模型 bbox 上边比几何投影高 0.8 px（绝对 1.7 px）→ 远边反推 yest **中位偏 −105 mm**
     → 一次直行冲过 y=1294（蓝区整个出视场）→ 盲转耗尽。
     近边的 dy/dθ 只有 20 mm/°（远边 110 的 1/5.5）→ 真闭环 **100% / R5 100%**（原 80%/80%）。
     做法与 `sim\\decision_sim.py:204` 完全一致：`btm < 0.97` 用近边(y=750)，否则回落远边(y=1800→1500)。
     **新增 `estYFromBottom()`，`estYFromTop()` 原样保留**；日志/证据里标明这次用的是哪个。

  ③ `e_max` **不动**（保持 `ENTER_E_MAX=0.30`）—— 实测收紧到 0.20 掉 5 点、再叠 align 10° 掉 25 点。
     但顺手补掉它指出的**死锁带**：`align/gain = 11/30 = 0.367 > e_max = 0.30`，落在
     (0.30, 0.367] 的 |e| 会"自认为对准 → 去 VERIFY → 进区门不过 → 回 SNAP"空转。
     现在到目标位置时若 |e| 还过不了横向门，就再转一次（`reason=align_gate`），不让它空转。

  ④ 拍照上限 8 → **12**（60 s ÷ 5 s ≈ 12 次推理；fail_turn 场景里出现过"已经在蓝区上、
     8 张用完没机会复核"）。

  ⑤ README 增加"上场地必做"标定警告：mmps 偏 +40% → 车冲到场外 y=1535（E8：20% 成功、4/10 出界）；
     degps 偏 ±40% → 张数/精度都崩。这两个必须实测标定。

用法：
    python tools\\_patch_zone2_virtual.py --check
    python tools\\_patch_zone2_virtual.py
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


# ---------------------------------------------------------------- ①④ 上限
OLD_1 = r'''#define PLAN_MAX_SHOTS          8    // 一轮最多拍几张
'''
NEW_1 = r'''// 一轮最多拍几张：60 s ÷ ~5 s/次 = 12 次推理，所以 12 张是"时间允许的上限"。
// （虚拟闭环 fail_turn 场景出现过"车已经在蓝区上、8 张却用完没机会复核"，故 8 → 12）
#define PLAN_MAX_SHOTS         12    // 一轮最多拍几张
'''

OLD_2 = r'''#define PLAN_ARRIVE_TOL_MM   40.0f
// "进区"的物理位置守卫：车心 yest 必须 ≥ 这个值才算进区（sim\report.md 6.3①）。
// 规则要"底盘投影 >50% 在蓝区" ⇒ 车心 y>750；留 50 mm 余量取 800。
// 注意 ENTER_BOTTOM_MIN/ENTER_AREA_MIN 是**必要条件不是充分条件**：它们在车心 y≈524
// 就成立（近端盲区），单靠它们会在蓝区外宣布成功。
'''
NEW_2 = r'''#define PLAN_ARRIVE_TOL_MM   40.0f
// "进区"的物理位置守卫：**车头** yest 必须 ≥ 这个值才算进区。
// ★ 2026-11-25 修正（sim\VIRTUAL_REPORT.md §0.2）：车体是 **400 mm 长**、相机在**车头最前缘**，
//   所以 `yest` = 车头 y，车身 = [yest−400, yest]。规则要"底盘投影 >50% 在蓝区(y≥750)"：
//     车头  900 → 蓝区内 (900−750)/400 = 37.5%  ❌（上一版就是这个值，板上全绿、裁判 0 分）
//     车头 1050 → 75% ✅（真闭环 100%，所以 ytarget=1050）
//     车头 1100 → 87.5%，但真闭环掉到 80%（要开更远、更容易过头）
//   守卫取 1000（车头 ≥1000 ⇒ 至少 (1000−750)/400 = 62.5% 在区内）。
// 注意 ENTER_BOTTOM_MIN/ENTER_AREA_MIN 是**必要条件不是充分条件**：它们在车头 y≈524
// 就成立（近端盲区），单靠它们会在蓝区外宣布成功。
'''
OLD_3 = r'''#define PLAN_ENTER_Y_MIN    800.0f
'''
NEW_3 = r'''#define PLAN_ENTER_Y_MIN   1000.0f

// ---- yest 反推：近边优先 ----
// 蓝垫近边 y=750（判别区交界线）、远边 y=1500。
// ★ 为什么优先用近边：真模型 bbox 上边比几何投影高 0.8 px（绝对 1.7 px），经远边反推放大成
//   yest 中位 −105 mm（偏低）→ 一次直行冲过 y=1294（近端盲区 205.8 mm 的临界）→ 蓝区整个
//   出视场 → 只剩盲转。近边的 dy/dθ 只有 ~20 mm/°（远边 ~110 的 1/5.5），对俯角误差和框偏差
//   都没那么敏感；虚拟闭环实测把成功率从 80% 拉到 **100% / R5 100%**。
// 代价：车头快到蓝区时（y ≳ 540）近边会掉出画面底 → `btm` 被裁到 1.0 → 这时必须回落远边。
//   回落阈值 0.97 与 sim\decision_sim.py:204 完全一致。
#define PAD_NEAR_Y_MM      750.0f
#define BTM_VALID_MAX        0.97f
#define YEST_SRC_FAR            0
#define YEST_SRC_NEAR           1
'''


# ---------------------------------------------------------------- ② estYFromBottom
OLD_4 = r'''// 按"每帧位移预算"算 (arg, 占空比)。arg 不压到电机死区以下，剩下的差用占空比补，
'''
NEW_4 = r'''// 由"蓝区框**底边**比例"反推自车纵向位置 y(mm) —— 用**近边** y=750 当参考。
//
//     u     = (btm - 0.5) * k                    # k 与 estYFromTop 同一个常数
//     theta = atan(u) + pitch                    # 近边那条视线俯角
//     d     = height / tan(theta)                # 近边在相机前方多远
//     y     = PAD_NEAR_Y_MM - d                  # 车头 y
//
// 与 estYFromTop 的区别只有一个：拿哪条边当参考（近边 750 / 远边 1500）。
// 精度：dy/dθ ≈ h/sin²θ，近边在起点 θ≈27.5° → **20 mm/°**；远边 θ≈11.5° → 110 mm/°。
// 这就是为什么近边反推能把"yest 系统性偏低 105 mm"消掉（见文件头 §1.5 的注释）。
// 注意：近边掉出画面（btm 被裁到 ≈1.0）时这个式子**不成立**，必须回落 estYFromTop。
float estYFromBottom(float btmRatio, int w, int h) {
  const float k = ((float)h / (float)w) * 2.0f *
                  tanf(0.5f * CAM_FOV_H_DEG * DEG2RAD);
  const float u = (btmRatio - 0.5f) * k;
  const float theta = atanf(u) * RAD2DEG + g_pp.pitch;
  if (theta <= 0.05f) return -1.0e6f;         // 反推到地平线以上 → 无效
  return PAD_NEAR_Y_MM - CAM_HEIGHT_MM / tanf(theta * DEG2RAD);
}

// 选边：近边还在画面里（btm < BTM_VALID_MAX）就用近边，否则回落远边。
// *src 记下用的是哪个（写进 [plan]/证据，现场判断"这次 yest 可信不可信"要看它）。
float estYAuto(float topRatio, float btmRatio, int w, int h, int *src) {
  if (btmRatio < BTM_VALID_MAX) {
    const float y = estYFromBottom(btmRatio, w, h);
    if (y > -1.0e5f) { if (src) *src = YEST_SRC_NEAR; return y; }
  }
  if (src) *src = YEST_SRC_FAR;
  return estYFromTop(topRatio, w, h);
}

// 按"每帧位移预算"算 (arg, 占空比)。arg 不压到电机死区以下，剩下的差用占空比补，
'''


# ---------------------------------------------------------------- ① ytarget 默认 1050
OLD_5 = r'''PlanParams g_pp = {35.0f, 600.0f, 150, 50, 40, 11.0f, 30.0f, 900.0f, CAM_PITCH_DEG};
'''
NEW_5 = r'''// 默认值依据见 §1.5 / §2 的注释：ytarget=1050 是"400 mm 车长 + 相机在车头"算出来的
// （车头 1050 ⇒ 车身 [650,1050]，蓝区内 75%）；align=11°；pitch=25°。
PlanParams g_pp = {35.0f, 600.0f, 150, 50, 40, 11.0f, 30.0f, 1050.0f, CAM_PITCH_DEG};
'''

OLD_6 = r'''  g_pp.align = 11.0f; g_pp.turnarg = 50; g_pp.fwdarg = 40;
  g_pp.gain = 30.0f;  g_pp.ytarget = 900.0f; g_pp.pitch = CAM_PITCH_DEG;
'''
NEW_6 = r'''  g_pp.align = 11.0f; g_pp.turnarg = 50; g_pp.fwdarg = 40;
  g_pp.gain = 30.0f;  g_pp.ytarget = 1050.0f; g_pp.pitch = CAM_PITCH_DEG;
'''


# ---- ytarget 字段注释同步 ----
OLD_7 = r'''  float ytarget;   // 目标 yest(mm)：**车头要走到哪里停**，默认 900
                   //   ★ 为什么不是题面的 600~700：规则要"底盘投影 >50% 在蓝区"，
                   //   等价于车心 y>750；停在 650 时车心 y≈630，离蓝区还差 120 mm，
                   //   而 btm≥0.95&area≥0.18 早在车心 y≈524 就成立了（近端盲区效应）
                   //   → 板上日志全绿、裁判判 0 分。sim\report.md 5.1 的 A 组就是这坑
                   //   （判定 99%、R5 只有 72%）。安全区间 y_center ∈ [800,1100]。
'''
NEW_7 = r'''  float ytarget;   // 目标 yest(mm)：**车头要走到哪里停**，默认 1050
                   //   ★ 为什么不是题面的 600~700：规则要"底盘投影 >50% 在蓝区"。
                   //   车体 400 mm 长、相机在车头最前缘 ⇒ 车头 y − 400 = 车尾 y。
                   //   车头 1050 → 车身 [650,1050] → 蓝区内 300/400 = 75% ✅
                   //   车头  900 → 37.5% ❌（上一版，板上全绿但裁判判 0 分）
                   //   车头 1100 → 87.5%，但真闭环掉到 80%（要开更远、更容易过头）
                   //   依据：sim\VIRTUAL_REPORT.md（真渲染 + 真 int8 + 真三段式，20 次）
'''

OLD_8 = r'''  float    conf, redConf, e, area, top, btm, yest;
'''
NEW_8 = r'''  float    conf, redConf, e, area, top, btm, yest;
  int      yestSrc;       // 这张照片的 yest 是近边还是远边反推的（YEST_SRC_NEAR/FAR）
'''


# ---------------------------------------------------------------- ② planMeasure 用新反推
OLD_9 = r'''  g_pl.btm  = blue->y1 / (float)h;
  g_pl.top  = blue->y0 / (float)h;
  g_pl.yest = estYFromTop(g_pl.top, w, h);
}
'''
NEW_9 = r'''  g_pl.btm  = blue->y1 / (float)h;
  g_pl.top  = blue->y0 / (float)h;
  // ★ 近边优先（btm<0.97），近边被画面裁掉才回落远边；estYFromTop 原样留着
  g_pl.yest = estYAuto(g_pl.top, g_pl.btm, w, h, &g_pl.yestSrc);
}
'''


# ---------------------------------------------------------------- ② 日志标明用的是哪个边
OLD_10 = r'''  Serial.printf("[plan] shot=%d/%d n=%d infer=%lums decMs=%lu | blue=%d cf=%.2f "
                "red=%d cf=%.2f | e=%+.2f area=%.3f top=%.3f btm=%.3f yest=%+.0f\n",
'''
NEW_10 = r'''  Serial.printf("[plan] shot=%d/%d n=%d infer=%lums decMs=%lu | blue=%d cf=%.2f "
                "red=%d cf=%.2f | e=%+.2f area=%.3f top=%.3f btm=%.3f yest=%+.0f(%s)\n",
'''
OLD_11 = r'''                g_pl.hasRed ? 1 : 0, (double)g_pl.redConf, (double)g_pl.e,
                (double)g_pl.area, (double)g_pl.top, (double)g_pl.btm, (double)g_pl.yest);
  planLogJson("shot");
'''
NEW_11 = r'''                g_pl.hasRed ? 1 : 0, (double)g_pl.redConf, (double)g_pl.e,
                (double)g_pl.area, (double)g_pl.top, (double)g_pl.btm, (double)g_pl.yest,
                (g_pl.yestSrc == YEST_SRC_NEAR) ? "near" : "far");
  planLogJson("shot");
'''


# ---------------------------------------------------------------- ② 证据里也标明
OLD_12 = r'''           "\"top\":%.3f,\"btm\":%.3f,\"yest\":%.0f,"
           "\"cmd\":\"%s\",\"arg\":%d,\"enter\":%d,\"stop\":%d,\"inf\":1,\"ims\":%lu,"
           "\"phase\":\"%s\",\"cum_deg\":%.1f,\"shots\":%d,\"aligned\":%d,"
           "\"dist_mm\":%.0f,\"dur_ms\":%lu,\"reason\":\"%s\"}",
'''
NEW_12 = r'''           "\"top\":%.3f,\"btm\":%.3f,\"yest\":%.0f,\"yest_src\":\"%s\","
           "\"cmd\":\"%s\",\"arg\":%d,\"enter\":%d,\"stop\":%d,\"inf\":1,\"ims\":%lu,"
           "\"phase\":\"%s\",\"cum_deg\":%.1f,\"shots\":%d,\"aligned\":%d,"
           "\"dist_mm\":%.0f,\"dur_ms\":%lu,\"reason\":\"%s\"}",
'''
OLD_13 = r'''           (double)g_pl.yest, cmdName(g_pl.lastCmd), g_pl.lastArg,
'''
NEW_13 = r'''           (double)g_pl.yest,
           (g_pl.yestSrc == YEST_SRC_NEAR) ? "near" : "far",
           cmdName(g_pl.lastCmd), g_pl.lastArg,
'''


# ---------------------------------------------------------------- ③ 死锁带：到目标处横向门不过就再转一次
OLD_14 = r'''    g_pl.distMm = g_pp.ytarget - g_pl.yest;
    if (g_pl.distMm <= PLAN_ARRIVE_TOL_MM) {     // 含 40 mm 容差（见 PLAN_ARRIVE_TOL_MM）
      planGo(PH_VERIFY, "at_target", 0);
      return;
    }
'''
NEW_14 = r'''    g_pl.distMm = g_pp.ytarget - g_pl.yest;
    if (g_pl.distMm <= PLAN_ARRIVE_TOL_MM) {     // 含 40 mm 容差（见 PLAN_ARRIVE_TOL_MM）
      // ★ 死锁带（sim\VIRTUAL_REPORT.md §0.4）：align/gain = 11/30 = 0.367 > e_max = 0.30，
      //   落在 (0.30, 0.367] 的 |e| 会"自认为对准 → 去 VERIFY → 进区门不过 → 回 SNAP"空转，
      //   把 12 张照片耗在同一个位姿上。到目标位置时若横向门还不过，就**再转一次**。
      if (fabsf(g_pl.e) > ENTER_E_MAX) {
        Serial.printf("[plan] 到目标位置但 |e|=%.2f>%.2f（进区横向门）→ 再修一次角\n",
                      (double)fabsf(g_pl.e), (double)ENTER_E_MAX);
        planTurn(g_pl.e * g_pp.gain, "align_gate");
        return;
      }
      planGo(PH_VERIFY, "at_target", 0);
      return;
    }
'''


# ---------------------------------------------------------------- stat：反推方式 + 上限
OLD_15 = r'''    // 离散模式（mode 2）：模式/阶段/累计角/拍照/重试 + 全部可调参数与折算速率
    Serial.printf("[stat] plan mode=%d phase=%s tx=%d cum=%+.1f° shots=%d/%d aligned=%d "
'''
NEW_15 = r'''    // yest 反推方式 / 目标 / 进区守卫 / 拍照上限（验收要求 stat 里能看到这四项）
    Serial.printf("[stat] plan yestVia=%s（btm<%.2f 用近边 y=%.0f，否则回落远边 y=%.0f）"
                  " ytarget=%.0f enter_y>=%.0f shots<=%d\n",
                  (g_pl.yestSrc == YEST_SRC_NEAR) ? "near(btm)" : "far(top)",
                  (double)BTM_VALID_MAX, (double)PAD_NEAR_Y_MM, (double)PAD_FAR_Y_MM,
                  (double)g_pp.ytarget, (double)PLAN_ENTER_Y_MIN, PLAN_MAX_SHOTS);
    // 离散模式（mode 2）：模式/阶段/累计角/拍照/重试 + 全部可调参数与折算速率
    Serial.printf("[stat] plan mode=%d phase=%s tx=%d cum=%+.1f° shots=%d/%d aligned=%d "
'''


# ---------------------------------------------------------------- plan 命令也打印反推方式
OLD_16 = r'''  Serial.printf("[plan] last e=%+.2f area=%.3f top=%.3f btm=%.3f yest=%+.0f blue=%d(cf=%.2f) "
                "red=%d(cf=%.2f) dist=%+.0fmm dur=%lums turn=%+.1f°(请求 %+.1f°) cmd=%s%d armed=%d\n",
                (double)g_pl.e, (double)g_pl.area, (double)g_pl.top, (double)g_pl.btm,
                (double)g_pl.yest, g_pl.hasBlue ? 1 : 0, (double)g_pl.conf,
'''
NEW_16 = r'''  Serial.printf("[plan] last e=%+.2f area=%.3f top=%.3f btm=%.3f yest=%+.0f(%s) blue=%d(cf=%.2f) "
                "red=%d(cf=%.2f) dist=%+.0fmm dur=%lums turn=%+.1f°(请求 %+.1f°) cmd=%s%d armed=%d\n",
                (double)g_pl.e, (double)g_pl.area, (double)g_pl.top, (double)g_pl.btm,
                (double)g_pl.yest, (g_pl.yestSrc == YEST_SRC_NEAR) ? "near" : "far",
                g_pl.hasBlue ? 1 : 0, (double)g_pl.conf,
'''


REPLACEMENTS = [
    ("④ 拍照上限 8→12", OLD_1, NEW_1),
    ("① PLAN_ENTER_Y_MIN 注释", OLD_2, NEW_2),
    ("① PLAN_ENTER_Y_MIN 800→1000", OLD_3, NEW_3),
    ("② estYFromBottom + estYAuto", OLD_4, NEW_4),
    ("① g_pp 默认 ytarget 1050", OLD_5, NEW_5),
    ("① planParamsDefault ytarget", OLD_6, NEW_6),
    ("① ytarget 字段注释", OLD_7, NEW_7),
    ("② PlanState.yestSrc", OLD_8, NEW_8),
    ("② planMeasure 用 estYAuto", OLD_9, NEW_9),
    ("② shot 日志 yest 边", OLD_10, NEW_10),
    ("② shot 日志参数", OLD_11, NEW_11),
    ("② json 格式串 yest_src", OLD_12, NEW_12),
    ("② json 参数 yest_src", OLD_13, NEW_13),
    ("③ 死锁带 align_gate", OLD_14, NEW_14),
    ("③ stat 反推方式/上限", OLD_15, NEW_15),
    ("③ plan 打印反推方式", OLD_16, NEW_16),
]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args(argv)

    raw = INO.read_bytes()
    text = raw.decode("utf-8", "strict")
    crlf = text.count("\r\n")
    if crlf and (text.count("\n") - crlf):
        raise SystemExit("[virt] 混行尾，先统一")
    eol = "\r\n" if crlf else "\n"

    plans = []
    for name, old, new in REPLACEMENTS:
        o = old.replace("\r\n", "\n").replace("\n", eol)
        n = new.replace("\r\n", "\n").replace("\n", eol)
        c = text.count(o)
        if c != 1:
            raise SystemExit(f"[virt] ✗ {name}：锚点出现 {c} 次（必须恰好 1 次）")
        plans.append((name, o, n))
        print(f"[virt] ✓ {name}（{len(o)} → {len(n)} 字符）")

    if args.check:
        print("[virt] --check 通过，未写文件")
        return 0

    out = text
    for _, o, n in plans:
        out = out.replace(o, n, 1)
    bak = INO.with_suffix(".ino.bak_before_virtual")
    shutil.copy2(INO, bak)
    print(f"[virt] 备份 → {bak}")
    INO.write_bytes(out.encode("utf-8"))
    print(f"[virt] 写入 → {INO}（{len(raw)} → {len(out.encode('utf-8'))} B）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
