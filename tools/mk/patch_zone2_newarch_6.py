# -*- coding: utf-8 -*-
"""patch_zone2_newarch_6.py —— 按用户确认：底盘**只会原地转**，删掉弧线模型

背景（用户/电控确认，2026-12）：`Chassis_Drive(forward, left, right_turn)` 的
`right_turn` 是**纯自转**（左前右后），底盘**不能边走边转**。所以：

  * `ARC_K` / `set k` / 弧线公式 / simApplyTurn 的圆弧位移 **全部删除**（不留死代码）
  * L/R = 原地旋转（arg = 角速度百分比），F = 直行（arg = 线速度百分比）
  * 转向段时长 = Δθ / (degps × arg/100)（原地转公式）
  * mode 3 = "先原地转到位 → 再直行"，纯旋转与纯平移解耦
  * 横向偏差**可以修**了：转 ±90° → 直行 |Δx| → 转回 ∓90°（朝向不变）
    保护：修正 ≤ 2 次、累计转角 ≤ ±180°、侧移前检查场地是否还有空间
  * 日志字段改成 dtheta / turn_ms / dist / drive_ms / verify_x / verify_y / verify_ok

执行段从 2 段扩到 3 段（g_seg[3]）：侧移需要"转-走-转回"三段。
mode 1/2 只用 g_seg[0]/[1]，行为不变。
"""
from __future__ import annotations

import argparse
import io
from pathlib import Path

INO = Path(r"D:\robot_vision\esp32\zone2_nav\zone2_nav.ino")


def load() -> str:
    return io.open(INO, "r", encoding="utf-8", newline="").read().replace("\r\n", "\n")


def save(s: str) -> None:
    io.open(INO, "w", encoding="utf-8", newline="").write(s.replace("\n", "\r\n"))


class Patcher:
    def __init__(self, src: str, dry: bool):
        self.src, self.dry, self.n, self.log = src, dry, 0, []

    def rep(self, old: str, new: str, tag: str) -> None:
        c = self.src.count(old)
        if c != 1:
            raise SystemExit("[FAIL] %s：命中 %d 次（应为 1）\n---\n%s\n---" % (tag, c, old[:400]))
        trial = self.src.replace(old, new, 1)
        if not self.dry:
            self.src = trial
        self.log.append("%-22s -> 行 %d" % (tag, trial[:trial.find(new)].count("\n") + 1))
        self.n += 1


# ---------------------------------------------------------------------
# 1. 常量：删 ARC_K_DEF，加原地转/侧移的保护常量
# ---------------------------------------------------------------------
C1_OLD = """#define ARC_K_DEF           0.7f    // L/R 的转向占比 k（协议 §4 推荐 0.5，实测按 0.7 更稳）
"""
C1_NEW = """// ★ 底盘**只会原地转**（电控 2026-12 确认）：L/R 不前进，只改航向。
//   曾按"边走边转"（协议 v1.1 §4 的 ARC_K=0.7、R≈1403 mm）实现过一版，
//   2026-12 按要求**整段删除**（连宏一起）—— 留两套语义以后一定有人误用。
"""
C2_OLD = """#define E_PRE_STOP_MS       300     // 收尾：先连发这么久 S,0（≥3 帧），再发一帧 E,0
"""
C2_NEW = """#define E_PRE_STOP_MS       300     // 收尾：先连发这么久 S,0（≥3 帧），再发一帧 E,0

// ---- mode 3 的动作保护（原地转 + 直行）----
#define TS_MAX_FIXES          2     // 一轮最多修正几次（用户要求"不得超过 2 次"）
#define TS_MIN_TURN_DEG     1.5f    // 小于这个角度不值得单独发一段转
#define TS_MIN_DRIVE_MM    15.0f    // 小于这个距离不值得单独发一段走
#define TS_MAX_DRIVE_MM  1400.0f    // 单段直行上限（场地只有 1500）
#define TS_SHIFT_MAX_MM   400.0f    // 直角侧移的单次上限（再大就不该用侧移，直接重规划）
#define TS_FIELD_X_MIN    150.0f    // 侧移后车头 x 必须留在这个范围里（车身 380 宽）
#define TS_FIELD_X_MAX   1350.0f
"""

# ---------------------------------------------------------------------
# 2. §5.2：弧线模型 → 原地旋转模型
# ---------------------------------------------------------------------
ARC_OLD = """// ---------------------------------------------------------------------
// 5.2 L/R 的"弧线"模型（协议 v1.1 §4：forward=arg, right_turn=±k·arg）
// ---------------------------------------------------------------------
// ★ 老固件把 L/R 当**原地转**（时长 = |Δθ| / (degps×arg/100)），协议 v1.1 明确
//   L/R 是"边走边转"：前进强度和转向强度都跟着 arg 走，转向分量乘 k（默认 0.7）。
//   于是（arg 为当前指令的强度百分比）：
//
//     ω [°/s]  = degps × k×arg/100              偏航速率
//     v [mm/s] = mmps  × arg/100                前进速率
//     R [mm]   = v / (ω·π/180) = mmps / (degps·k·0.017453)
//              = 600 / (35×0.7×0.01745) ≈ **1403 mm**
//     每转 1° 前进 R×0.01745 ≈ 24.5 mm/deg  ⇒  单步 250 mm 恰好转 10.2°
//
//   单步 250 mm / 10.2° 这两个数正好落在 mode 2 的 STEP_MM_FAR=250、
//   TURN_MAX_DEG_FAR=12° 上，也就是说一次修正不会顶出 burst 上限 —— 这是 k=0.7
//   这个值的**推导**依据（不是拍脑袋）。
//
//   ⚠ 全文件"把 L/R 当时长算"的地方都必须走下面三个 inline（planTurn、decide、
//     simApplyTurn、mode 3 的 planPlanOnce 都在用），不要再自己写 rate。
static inline float arcYawRate(float arg) {          // °/s
  return g_pp.degps * (g_pp.k * arg) / 100.0f;
}
static inline float arcFwdRate(float arg) {          // mm/s
  return g_pp.mmps * arg / 100.0f;
}
static inline float arcRadiusMm() {                  // mm（= 每弧度前进多少 mm）
  const float w = g_pp.degps * g_pp.k * DEG2RAD;     // rad/s（arg=100 时）
  return (w > 1e-6f) ? (g_pp.mmps / w) : 0.0f;
}
// 走一段 Δθ（度，右正）的弧，位移在**起始车头坐标系**里：前进 fwd、右 rgt
static inline void arcDisplacement(float dthetaDeg, float *fwd, float *rgt) {
  const float R = arcRadiusMm();
  const float a = dthetaDeg * DEG2RAD;
  *fwd = R * sinf(a);
  *rgt = R * (1.0f - cosf(a));
}

// 动作发出时按参数模型推进被控对象（和固件自己的折算完全一致 → "转一次就对准"可验证；
// turnErrDeg 用来故意制造残余角，验证"第 2 张照片再修一次"）。
// ★ 弧线版：L/R 同时给出偏航和前进，位移是**圆弧**（不是"原地转"再走直线）。
static void simApplyTurn(int cmd, int arg, uint32_t durMs) {
  if (!g_sim.on) return;
  const float w = arcYawRate(arg);                                       // °/s
  float deg = w * ((float)durMs + (float)g_pp.lag) / 1000.0f;            // 停指令后还会多走 lag ms
  // 比例误差 = 底盘 degps 标定偏了（例如 -60 = 实际只有 40% 转速）→ 转向永远转不够，
  // 只能靠下一张照片继续修，这正是"第 2 张不只是备胎"要演示的场景。
  deg = deg * (1.0f + g_sim.turnErrPct / 100.0f) + g_sim.turnErrDeg;
  const float sgn = (cmd == 2) ? 1.0f : -1.0f;
  const float dth = sgn * deg * DEG2RAD;
  const float d = arcFwdRate(arg) * ((float)durMs + (float)g_pp.lag) / 1000.0f *
                  (1.0f + g_sim.drvErrPct / 100.0f);                     // 弧长
  const float th0 = g_sim.yawDeg * DEG2RAD;
  if (fabsf(dth) > 1e-6f) {
    const float Rr = d / fabsf(dth);                  // 用实际弧长定半径（drvErrPct 只改速度）
    g_sim.xMm += Rr * (cosf(th0) - cosf(th0 + dth));
    g_sim.yMm += Rr * (sinf(th0 + dth) - sinf(th0));
  } else {
    g_sim.xMm += d * sinf(th0);
    g_sim.yMm += d * cosf(th0);
  }
  g_sim.yawDeg += deg * sgn;
}
"""
ARC_NEW = """// ---------------------------------------------------------------------
// 5.2 L / R = **原地旋转**（不做弧线，底盘没有"边走边转"这个能力）
// ---------------------------------------------------------------------
// 底盘的真实能力（电控确认）：`Chassis_Drive(forward, left, right_turn)` 里
// right_turn 是**纯自转**（左前右后），forward 是纯平移。两者互不耦合。所以：
//
//     L / R : 原地转，arg = 角速度百分比     ω[°/s]  = degps × arg/100
//     F     : 直行，  arg = 线速度百分比     v[mm/s] = mmps  × arg/100
//     S / E : 停车 / 收尾帧（arg = 0）
//
//   转向段时长 = |Δθ| / ω × 1000 − lag      直行段时长 = d / v × 1000 − lag
//
// ★★ 协议 v1.1 §4 原本写的是"边走边转（forward=arg, right_turn=±k·arg）"，
//    固件曾按弧线模型（ARC_K=0.7、半径≈1403 mm）实现过一版，2026-12 按要求
//    **整段删除**（连宏一起），不留第二条语义。Z 的文档会同步改成"原地转"。
//
//    好处很实在：能原地转 ⇒ **横向偏差真的能修**。mode 3 的修正轮用
//    "转 ±90° → 直行 |Δx| → 转回 ∓90°"把车横着挪过去，朝向一点不用变。
//
//   ⚠ 全文件"把 L/R 折算成时长"的地方都必须走下面两个 inline（planTurn、decide、
//     simApplyTurn、mode 3 的 planPlanOnce 都在用），不要再自己写 rate。
static inline float rotRate(float arg) {             // °/s（原地旋转）
  return g_pp.degps * arg / 100.0f;
}
static inline float fwdRate(float arg) {             // mm/s（直行）
  return g_pp.mmps * arg / 100.0f;
}

// 动作发出时按参数模型推进**仿真被控对象**（和固件自己的折算完全一致 →
// "转一次就对准"可验证；turnErrDeg/turnErrPct 用来故意制造残余角）。
// ★ 原地旋转：只改 yaw、**不改位置**（位置由随后的 F 段改）。
static void simApplyTurn(int cmd, int arg, uint32_t durMs) {
  if (!g_sim.on) return;
  const float w = rotRate((float)arg);                                   // °/s
  float deg = w * ((float)durMs + (float)g_pp.lag) / 1000.0f;            // 停指令后还会多转 lag ms
  // 比例误差 = 底盘 degps 标定偏了（例如 -60 = 实际只有 40% 转速）→ 转向永远转不够，
  // 只能靠下一张照片继续修，这正是"第 2 张不只是备胎"要演示的场景。
  deg = deg * (1.0f + g_sim.turnErrPct / 100.0f) + g_sim.turnErrDeg;
  g_sim.yawDeg += (cmd == 2) ? deg : -deg;
}
"""

# ---------------------------------------------------------------------
# 3. simApplyDrive：arcFwdRate → fwdRate
# ---------------------------------------------------------------------
SD_OLD = """  const float rate = arcFwdRate((float)arg);                             // mm/s
"""
SD_NEW = """  const float rate = fwdRate((float)arg);                                // mm/s（直行）
"""

# ---------------------------------------------------------------------
# 4. PlanParams：删 k
# ---------------------------------------------------------------------
PP_OLD = """  // ---- 协议 v1.1 / mode 3 新增（2026-12 单拍规划升级）----
  float k;         // L/R 的转向占比（协议 §4）：right_turn = ±k×arg，默认 0.7
                   //   R = mmps/(degps·k·0.01745)；k=0.7 时 ≈ 1403 mm，每转 1° 前进 24.5 mm
  float padnear;   // 色垫**近边**的实际世界 y（标定值 762.05，不是名义 750）
"""
PP_NEW = """  // ---- mode 3 新增（2026-12 单拍规划升级）----
  // ★ degps/mmps 的口径（电控确认"只会原地转"之后）：
  //   degps = arg=100 时**原地旋转**的角速度 °/s；mmps = arg=100 时**直行**的线速度 mm/s。
  float padnear;   // 色垫**近边**的实际世界 y（标定值 762.05，不是名义 750）
"""

PPINIT_OLD = """PlanParams g_pp = {35.0f, 600.0f, 150, 50, 40, 11.0f, 30.0f, 1050.0f, CAM_PITCH_DEG,
                   ARC_K_DEF, TS_PAD_NEAR_DEF, TS_PAD_FAR_DEF,
                   TS_YTARGET_X_DEF, TS_YTARGET_Y_DEF, TS_PITCH_FIX_DEF, TS_U_BIAS_DEF, 1};
"""
PPINIT_NEW = """PlanParams g_pp = {35.0f, 600.0f, 150, 50, 40, 11.0f, 30.0f, 1050.0f, CAM_PITCH_DEG,
                   TS_PAD_NEAR_DEF, TS_PAD_FAR_DEF,
                   TS_YTARGET_X_DEF, TS_YTARGET_Y_DEF, TS_PITCH_FIX_DEF, TS_U_BIAS_DEF, 1};
"""

PDEF_OLD = """  // 协议 v1.1 / mode 3
  g_pp.k = ARC_K_DEF;
  g_pp.padnear = TS_PAD_NEAR_DEF; g_pp.padfar = TS_PAD_FAR_DEF;
"""
PDEF_NEW = """  // mode 3
  g_pp.padnear = TS_PAD_NEAR_DEF; g_pp.padfar = TS_PAD_FAR_DEF;
"""

# ---------------------------------------------------------------------
# 5. 参数打印：原地转速率
# ---------------------------------------------------------------------
PPR_OLD = """  // 折算后的**实际**速率：改完参数一眼能看出"到底会转多快、走多快"
  // ★ 转向速率已按弧线模型算（degps × k×arg/100），不再是"原地转"的 degps×arg/100。
  Serial.printf("%s 实际速率：转 %.2f°/s（= degps %.2f × k %.2f × turnarg %d/100）  "
                "直行 %.1f mm/s（= mmps %.1f × fwdarg %d/100）  弧半径 R=%.0f mm\\n",
                tag, (double)arcYawRate((float)g_pp.turnarg), (double)g_pp.degps,
                (double)g_pp.k, g_pp.turnarg, (double)(g_pp.mmps * g_pp.fwdarg / 100.0f),
                (double)g_pp.mmps, g_pp.fwdarg, (double)arcRadiusMm());
  Serial.printf("%s mode3 k=%.2f padnear=%.2f padfar=%.2f ytx=%.0f yty=%.0f "
                "tspitch=%.3f ubias=%.3f useyolo=%d\\n",
                tag, (double)g_pp.k, (double)g_pp.padnear, (double)g_pp.padfar,
                (double)g_pp.ytx, (double)g_pp.yty, (double)g_pp.tspitch,
                (double)g_pp.ubias, g_pp.useyolo);
"""
PPR_NEW = """  // 折算后的**实际**速率：改完参数一眼能看出"到底会转多快、走多快"
  // ★ 底盘只会原地转：转向速率 = degps × turnarg/100，转向段不走直线。
  Serial.printf("%s 实际速率：原地转 %.2f°/s（= degps %.2f × turnarg %d/100）  "
                "直行 %.1f mm/s（= mmps %.1f × fwdarg %d/100）\\n",
                tag, (double)rotRate((float)g_pp.turnarg), (double)g_pp.degps,
                g_pp.turnarg, (double)fwdRate((float)g_pp.fwdarg),
                (double)g_pp.mmps, g_pp.fwdarg);
  Serial.printf("%s mode3 padnear=%.2f padfar=%.2f ytx=%.0f yty=%.0f "
                "tspitch=%.3f ubias=%.3f useyolo=%d fixes<=%d\\n",
                tag, (double)g_pp.padnear, (double)g_pp.padfar,
                (double)g_pp.ytx, (double)g_pp.yty, (double)g_pp.tspitch,
                (double)g_pp.ubias, g_pp.useyolo, TS_MAX_FIXES);
"""

# ---------------------------------------------------------------------
# 6. 参数赋值：删 k
# ---------------------------------------------------------------------
PA_OLD = """  // ---- 协议 v1.1 / mode 3 ----
  // k：L/R 的转向占比。0 = 只前进不转（画不出弧），2 = 接近原地转（协议 §4 的上限意思）
  if (!strcmp(k, "k"))       { if (v >= 0.05f && v <= 2.0f)     { g_pp.k = v; return 0; } return 2; }
  // padnear/padfar：色垫**可见彩色边界**的实测世界 y（标定 762.05 / 1482.50）。
"""
PA_NEW = """  // ---- mode 3 ----
  // padnear/padfar：色垫**可见彩色边界**的实测世界 y（标定 762.05 / 1482.50）。
"""

PSAVE_OLD = """      "k %.4f\\npadnear %.3f\\npadfar %.3f\\nytarget_x %.1f\\nytarget_y %.1f\\n"
      "tspitch %.4f\\nubias %.4f\\nuseyolo %d\\n",
      (double)g_pp.degps, (double)g_pp.mmps, g_pp.lag, (double)g_pp.align,
      g_pp.turnarg, g_pp.fwdarg, (double)g_pp.gain, (double)g_pp.ytarget,
      (double)g_pp.pitch,
      (double)g_pp.k, (double)g_pp.padnear, (double)g_pp.padfar,
"""
PSAVE_NEW = """      "padnear %.3f\\npadfar %.3f\\nytarget_x %.1f\\nytarget_y %.1f\\n"
      "tspitch %.4f\\nubias %.4f\\nuseyolo %d\\n",
      (double)g_pp.degps, (double)g_pp.mmps, g_pp.lag, (double)g_pp.align,
      g_pp.turnarg, g_pp.fwdarg, (double)g_pp.gain, (double)g_pp.ytarget,
      (double)g_pp.pitch,
      (double)g_pp.padnear, (double)g_pp.padfar,
"""

SET_OLD = """        Serial.printf("[set] 用法：set <degps|mmps|lag|align|turnarg|fwdarg|gain|ytarget|"
                      "pitch|k|padnear|padfar|ytarget_x|ytarget_y|tspitch|ubias|useyolo> <值>\\n");
"""
SET_NEW = """        Serial.printf("[set] 用法：set <degps|mmps|lag|align|turnarg|fwdarg|gain|ytarget|"
                      "pitch|padnear|padfar|ytarget_x|ytarget_y|tspitch|ubias|useyolo> <值>\\n"
                      "       degps=原地转角速度°/s@arg100  mmps=直行线速度mm/s@arg100\\n");
"""

SETNG_OLD = """                                   "fwdarg gain ytarget pitch k padnear padfar ytarget_x "
                                   "ytarget_y tspitch ubias useyolo）\\n", k.c_str());
"""
SETNG_NEW = """                                   "fwdarg gain ytarget pitch padnear padfar ytarget_x "
                                   "ytarget_y tspitch ubias useyolo）\\n", k.c_str());
"""

# ---------------------------------------------------------------------
# 7. planTurn：回到原地转公式
# ---------------------------------------------------------------------
PT_OLD = """  // ★ 协议 v1.1：L/R 是弧线（边走边转），偏航速率 = degps×k×arg/100，不再按原地转算。
  const float rate = arcYawRate(g_pp.turnarg);                  // °/s（弧线模型）
  float dur = (rate > 0.2f) ? (fabsf(d) / rate * 1000.0f - (float)g_pp.lag) : 0.0f;
  if (dur < 60.0f)   dur = 60.0f;
  if (dur > 6000.0f) dur = 6000.0f;
  g_pl.turnReqDeg = reqDeg;
  g_pl.turnDeg    = d;
  g_pl.durMs      = dur;
  g_pl.lastCmd    = (d > 0.0f) ? 2 : 1;                          // 右=R(2) 左=L(1)
  g_pl.lastArg    = g_pp.turnarg;
  // 弧线顺带前进的距离（= R×|Δθ|×π/180）：现场看到这个数才知道"转一次走多远"。
  const float arcMm = (arcRadiusMm() * fabsf(d) * DEG2RAD);
  Serial.printf("[plan] 转向请求 %+.1f°（截到 %+.1f°）@%.2f°/s(k=%.2f) → dur=%.0fms "
                "弧长=%.0fmm cmd=%s%d\\n",
                (double)reqDeg, (double)d, (double)rate, (double)g_pp.k, (double)dur,
                (double)arcMm, cmdName(g_pl.lastCmd), g_pl.lastArg);
  planGo(PH_TURN, reason, d);
"""
PT_NEW = """  // ★ 底盘只会原地转：L/R 不前进，只改航向。时长 = |Δθ| / (degps×arg/100) − lag。
  const float rate = rotRate((float)g_pp.turnarg);               // °/s（原地旋转）
  float dur = (rate > 0.2f) ? (fabsf(d) / rate * 1000.0f - (float)g_pp.lag) : 0.0f;
  if (dur < 60.0f)   dur = 60.0f;
  if (dur > 6000.0f) dur = 6000.0f;
  g_pl.turnReqDeg = reqDeg;
  g_pl.turnDeg    = d;
  g_pl.durMs      = dur;
  g_pl.lastCmd    = (d > 0.0f) ? 2 : 1;                          // 右=R(2) 左=L(1)
  g_pl.lastArg    = g_pp.turnarg;
  Serial.printf("[plan] 原地转请求 %+.1f°（截到 %+.1f°）@%.2f°/s → dur=%.0fms cmd=%s%d\\n",
                (double)reqDeg, (double)d, (double)rate, (double)dur,
                cmdName(g_pl.lastCmd), g_pl.lastArg);
  planGo(PH_TURN, reason, d);
"""

# ---------------------------------------------------------------------
# 8. decide()（mode 1）：回到原地转速率
# ---------------------------------------------------------------------
DEC_OLD = """    // ★ 协议 v1.1：L/R 是弧线，转向分量只有 k×arg（k 默认 0.7），所以速率乘 k。
    const float rate = YAW_DEG_S_AT_ARG100 * (g_pp.k * TURN_ARG / 100.0f);   // °/s（推算）
"""
DEC_NEW = """    // 原地旋转：速率 = 满力偏航速率 × arg/100（底盘只会自转，没有前进耦合）
    const float rate = YAW_DEG_S_AT_ARG100 * (TURN_ARG / 100.0f);   // °/s（推算）
"""

# ---------------------------------------------------------------------
# 9. g_seg[2] → g_seg[3]
# ---------------------------------------------------------------------
SEG_OLD = """struct Seg { int8_t cmd; int8_t arg; uint32_t ms; };
volatile Seg      g_seg[2];
"""
SEG_NEW = """// ★ 2026-12：段数从 2 扩到 3 —— mode 3 的"直角侧移"需要 转90° → 走Δx → 转回90°。
//   mode 1 / mode 2 只写 seg[0]/seg[1]，行为一个字没变；seg[2].ms 默认 0。
struct Seg { int8_t cmd; int8_t arg; uint32_t ms; };
volatile Seg      g_seg[3];
"""

# ---------------------------------------------------------------------
# 10. cmdTask 的 mode 3 分支：三段
# ---------------------------------------------------------------------
CT_OLD = """    } else if (g_planMode == 3) {
      // ---- 单拍规划（mode 3）：两段：ARC（L/R）→ F → 停 ----
      // 和 mode 2 同一条铁律：只有状态机把 g_motionArmed 置 1 才允许发动作。
      // 推理/解算/规划期间（S_SOLVE、S_PLAN）它一定是 0，所以那段时间只可能发 S。
      if (!g_motionArmed)                      { c = CMD_S; a = 0; }
      else if (t < g_seg[0].ms)                { c = g_seg[0].cmd; a = g_seg[0].arg; }
      else if (t < g_seg[0].ms + g_seg[1].ms)  { c = g_seg[1].cmd; a = g_seg[1].arg; }
      else                                     { c = CMD_S; a = 0; }
"""
CT_NEW = """    } else if (g_planMode == 3) {
      // ---- 单拍规划（mode 3）：最多三段 原地转 → 直行 → 转回 → 停 ----
      // 和 mode 2 同一条铁律：只有状态机把 g_motionArmed 置 1 才允许发动作。
      // 推理/解算/规划期间（S_SOLVE、S_PLAN）它一定是 0，所以那段时间只可能发 S。
      const uint32_t t1 = g_seg[0].ms;
      const uint32_t t2 = t1 + g_seg[1].ms;
      const uint32_t t3 = t2 + g_seg[2].ms;
      if (!g_motionArmed)   { c = CMD_S; a = 0; }
      else if (t < t1)      { c = g_seg[0].cmd; a = g_seg[0].arg; }
      else if (t < t2)      { c = g_seg[1].cmd; a = g_seg[1].arg; }
      else if (t < t3)      { c = g_seg[2].cmd; a = g_seg[2].arg; }
      else                  { c = CMD_S; a = 0; }
"""

# ---------------------------------------------------------------------
# 11. planStopMotion：三段都写 S
# ---------------------------------------------------------------------
PSM_OLD = """static void planStopMotion() {
  g_motionArmed = false;
  segSet(0, 3, 0, 0xFFFFFFFFu);
  segSet(1, 3, 0, 0);
  g_pl.motionLive = false;
}
"""
PSM_NEW = """static void planStopMotion() {
  g_motionArmed = false;
  segSet(0, 3, 0, 0xFFFFFFFFu);
  segSet(1, 3, 0, 0);
  segSet(2, 3, 0, 0);
  g_pl.motionLive = false;
}
"""

# ---------------------------------------------------------------------
# 12. PlanState：加 mode 3 执行相关字段
# ---------------------------------------------------------------------
PST_OLD = """  // ---- 可观性（哪条线看得见，才谈得上判哪个量）----
  bool     hasX, hasY, hasPsi;   // x 只有阶段 B 可观；psi 只有 V750 在时才有；y 恒有
};
"""
PST_NEW = """  // ---- 可观性（哪条线看得见，才谈得上判哪个量）----
  bool     hasX, hasY, hasPsi;   // x 只有阶段 B 可观；psi 只有 V750 在时才有；y 恒有
  // ---- 段计划（原地转最多 3 段：转 → 走 → 转回）----
  int      nseg;                 // 本次规划用了几段
  int      segCmd[3], segArg[3];
  uint32_t segMs[3];
  float    turnMs3, driveMs3;    // 日志用：转向段 / 直行段时长
  float    verify_x, verify_y;   // 验证那张解出来的位置（看差多少）
  bool     verifyXOk, verifyYOk, verifyPsiOk;
};
"""

# ---------------------------------------------------------------------
# 13. planPlanOnce：原地转 + 直行（+ 直角侧移）
# ---------------------------------------------------------------------
PLAN_OLD_START = "static void planPlanOnce() {\n  const int argA = g_pp.turnarg;"
PLAN_OLD_END = """                (double)((cmdF != 3) ? dist : 0.0f), (double)xA, (double)yA,
                (double)g_pp.ytx, (double)g_pp.yty);
}
"""


# ---------------------------------------------------------------------
# 14. planVerifyOk：把每一项判据都存下来（日志要能看出"哪一项没过"）
# ---------------------------------------------------------------------
VOK_OLD = """  if (g_pl.poseOk && g_pl.hasY) {
    const bool xOk = !g_pl.hasX   || (fabsf(g_pl.x0 - g_pp.ytx) <= TS_VERIFY_TOL_MM);
    const bool yOk = (fabsf(g_pl.y0 - g_pp.yty) <= TS_VERIFY_TOL_MM);
    const bool pOk = !g_pl.hasPsi || (fabsf(g_pl.psi) <= TS_VERIFY_TOL_PHI);
    if (xOk && yOk && pOk) return true;
  }
"""
VOK_NEW = """  g_pl.verify_x = g_pl.x0;
  g_pl.verify_y = g_pl.y0;
  if (g_pl.poseOk && g_pl.hasY) {
    g_pl.verifyXOk   = !g_pl.hasX   || (fabsf(g_pl.x0 - g_pp.ytx) <= TS_VERIFY_TOL_MM);
    g_pl.verifyYOk   = (fabsf(g_pl.y0 - g_pp.yty) <= TS_VERIFY_TOL_MM);
    g_pl.verifyPsiOk = !g_pl.hasPsi || (fabsf(g_pl.psi) <= TS_VERIFY_TOL_PHI);
    if (g_pl.verifyXOk && g_pl.verifyYOk && g_pl.verifyPsiOk) return true;
  }
"""

# ---------------------------------------------------------------------
# 15. planLog3：字段按用户要求 dtheta / turn_ms / dist / drive_ms / verify_x / verify_y / verify_ok
# ---------------------------------------------------------------------
PL3_OLD = """  Serial.printf("[plan3] phase=%s stage=%s x0=%s y0=%s phi=%s psi=%s dtheta=%+.1f "
                "dist=%+.0f durA=%lu durF=%lu dur=%lu verify_ok=%d fix=%d shots=%d/%d "
                "det=%.1fms solve=%.2fms armed=%d %s\\n",
                ph, g_pl.poseOk ? g_pl.stage : "-", bx, by, bph, bps,
                (double)g_pl.dtheta, (double)g_pl.dist,
                (unsigned long)(uint32_t)g_pl.durA, (unsigned long)(uint32_t)g_pl.durF,
                (unsigned long)(uint32_t)(g_pl.durA + g_pl.durF),
                g_pl.verifyOk ? 1 : 0, g_pl.m3Fixes, g_pl.shots, PLAN_MAX_SHOTS,
                (double)g_pl.tsDetUs / 1000.0, (double)g_pl.tsSolveUs / 1000.0,
                g_motionArmed ? 1 : 0);
"""
PL3_NEW = """  char bvx[16], bvy[16];
  tsNum(bvx, sizeof(bvx), g_pl.verifyShotDone && g_pl.hasX, g_pl.verify_x, 1);
  tsNum(bvy, sizeof(bvy), g_pl.verifyShotDone && g_pl.hasY, g_pl.verify_y, 1);
  // ★ 一次把验收要的字段全打出来（原地转口径）：
  //   dtheta/turn_ms = 转了多少度、转多久；dist/drive_ms = 走多远、走多久；
  //   verify_x/verify_y/verify_ok = 验证那张解出来在哪、判过没判过。
  Serial.printf("[plan] m3 phase=%s stage=%s x0=%s y0=%s phi=%s psi=%s "
                "dtheta=%+.1f turn_ms=%lu dist=%+.0f drive_ms=%lu "
                "verify_x=%s verify_y=%s verify_ok=%d fix=%d seg=%d shots=%d/%d "
                "det=%.1fms solve=%.2fms armed=%d\\n",
                ph, g_pl.poseOk ? g_pl.stage : "-", bx, by, bph, bps,
                (double)g_pl.dtheta, (unsigned long)(uint32_t)g_pl.turnMs3,
                (double)g_pl.dist, (unsigned long)(uint32_t)g_pl.driveMs3,
                bvx, bvy, g_pl.verifyOk ? 1 : 0, g_pl.m3Fixes, g_pl.nseg,
                g_pl.shots, PLAN_MAX_SHOTS,
                (double)g_pl.tsDetUs / 1000.0, (double)g_pl.tsSolveUs / 1000.0,
                g_motionArmed ? 1 : 0);
"""
PL3J_OLD = """             "\\"dtheta\\":%.1f,\\"dist\\":%.0f,\\"durA\\":%lu,\\"durF\\":%lu,"
             "\\"verify_ok\\":%d,\\"fix\\":%d,\\"shots\\":%d,\\"det_us\\":%lu,"
             "\\"solve_us\\":%lu,\\"pose_ok\\":%d,\\"has_x\\":%d,\\"has_y\\":%d,\\"has_psi\\":%d}",
             (long)el, ph, g_pl.poseOk ? g_pl.stage : "-",
             (double)g_pl.x0, (double)g_pl.y0, (double)g_pl.phi, (double)g_pl.psi,
             (double)g_pl.dtheta, (double)g_pl.dist,
             (unsigned long)(uint32_t)g_pl.durA, (unsigned long)(uint32_t)g_pl.durF,
             g_pl.verifyOk ? 1 : 0, g_pl.m3Fixes, g_pl.shots,
"""
PL3J_NEW = """             "\\"dtheta\\":%.1f,\\"dist\\":%.0f,\\"turn_ms\\":%lu,\\"drive_ms\\":%lu,"
             "\\"verify_x\\":%.1f,\\"verify_y\\":%.1f,"
             "\\"verify_ok\\":%d,\\"fix\\":%d,\\"shots\\":%d,\\"det_us\\":%lu,"
             "\\"solve_us\\":%lu,\\"pose_ok\\":%d,\\"has_x\\":%d,\\"has_y\\":%d,\\"has_psi\\":%d}",
             (long)el, ph, g_pl.poseOk ? g_pl.stage : "-",
             (double)g_pl.x0, (double)g_pl.y0, (double)g_pl.phi, (double)g_pl.psi,
             (double)g_pl.dtheta, (double)g_pl.dist,
             (unsigned long)(uint32_t)g_pl.turnMs3, (unsigned long)(uint32_t)g_pl.driveMs3,
             (double)g_pl.verify_x, (double)g_pl.verify_y,
             g_pl.verifyOk ? 1 : 0, g_pl.m3Fixes, g_pl.shots,
"""

# ---------------------------------------------------------------------
# 16. PH_EXEC：三段执行 + 仿真台按段回放
# ---------------------------------------------------------------------
EX_OLD = """    case PH_EXEC: {
      if (!g_pl.motionLive) {
        planStopMotion();                        // 动作前先显式发一会儿 S
        if (now - g_pl.tPhase < (uint32_t)PRE_MOVE_STOP_MS) return;
        g_segT0 = now;
        g_pl.tMotionEnd = now + (uint32_t)g_pl.durMs;
        // 仿真台：按同一套模型推进被控对象（两段，顺序和真车一致）
        if (g_sim.on) {
          if (g_pl.durA >= 20.0f)
            simApplyTurn((g_pl.dtheta > 0) ? 2 : 1, g_pl.argA, (uint32_t)g_pl.durA);
          if (g_pl.durF >= 20.0f) simApplyDrive(g_pl.argF, (uint32_t)g_pl.durF);
          simPrint();
        }
        g_pl.motionLive = true;
        g_motionArmed   = true;                  // ★ 只有这里放开闸门
        Serial.printf("[plan3] ACT ARC=%s%d %lums → F%d %lums（合计 %lums）armed=1\\n",
                      (g_pl.dtheta > 0) ? "R" : "L", g_pl.argA,
                      (unsigned long)(uint32_t)g_pl.durA, g_pl.argF,
                      (unsigned long)(uint32_t)g_pl.durF,
                      (unsigned long)(uint32_t)(g_pl.durA + g_pl.durF));
        return;
      }
"""
EX_NEW = """    case PH_EXEC: {
      if (!g_pl.motionLive) {
        planStopMotion();                        // 动作前先显式发一会儿 S
        if (now - g_pl.tPhase < (uint32_t)PRE_MOVE_STOP_MS) return;
        g_segT0 = now;
        g_pl.tMotionEnd = now + (uint32_t)g_pl.durMs;
        // 仿真台：按**同一顺序**回放这一次的段计划（转/走/转回），耗时也照抄
        if (g_sim.on) {
          for (int i = 0; i < g_pl.nseg; ++i) {
            if (g_pl.segMs[i] < 20) continue;
            if (g_pl.segCmd[i] == 0) simApplyDrive(g_pl.segArg[i], g_pl.segMs[i]);
            else                     simApplyTurn(g_pl.segCmd[i], g_pl.segArg[i], g_pl.segMs[i]);
          }
          simPrint();
        }
        g_pl.motionLive = true;
        g_motionArmed   = true;                  // ★ 只有这里放开闸门
        Serial.printf("[plan] m3 ACT %d 段：", g_pl.nseg);
        for (int i = 0; i < g_pl.nseg; ++i)
          Serial.printf(" [%d]%s%d %lums", i, cmdName(g_pl.segCmd[i]), g_pl.segArg[i],
                        (unsigned long)g_pl.segMs[i]);
        Serial.printf("（合计 %lums）armed=1\\n", (unsigned long)(uint32_t)g_pl.durMs);
        return;
      }
"""

# ---------------------------------------------------------------------
# 17. PH_VERIFY：修正上限 TS_MAX_FIXES（2 次），并说清楚修哪一轴
# ---------------------------------------------------------------------
VF_OLD = """      // 不达标 → 修正**一次**（用刚拍的这张照片的位姿重算两段）
      if (g_pl.m3Fixes == 0) {
        g_pl.m3Fixes = 1;
        g_pl.verifyShotDone = false;
        g_pl.verifyT0 = 0;
        Serial.printf("[plan3] ✗ 验证不达标（x=%.1f/%.1f y=%.1f/%.1f ψ=%+.2f°）→ "
                      "修正一次（同一张照片重算两段）\\n",
                      (double)g_pl.x0, (double)g_pp.ytx, (double)g_pl.y0,
                      (double)g_pp.yty, (double)g_pl.psi);
        planGo(PH_PLAN, "correct_once", 0);
        return;
      }
      planFail("verify_fail_after_fix");
      return;
"""
VF_NEW = """      // 不达标 → 修正（用**刚拍的这张**照片的位姿重算段计划），最多 TS_MAX_FIXES 次
      if (g_pl.m3Fixes < TS_MAX_FIXES) {
        g_pl.m3Fixes++;
        g_pl.verifyShotDone = false;
        g_pl.verifyT0 = 0;
        const bool lat = g_pl.hasX && (fabsf(g_pp.ytx - g_pl.x0) > TS_VERIFY_TOL_MM) &&
                         (fabsf(g_pp.ytx - g_pl.x0) >= fabsf(g_pp.yty - g_pl.y0));
        Serial.printf("[plan] m3 ✗ 验证不达标（x=%.1f/%.1f Δx=%+.0f %s；y=%.1f/%.1f "
                      "Δy=%+.0f %s；ψ=%+.2f° %s）→ 第 %d/%d 次修正，本轮修%s\\n",
                      (double)g_pl.x0, (double)g_pp.ytx, (double)(g_pp.ytx - g_pl.x0),
                      g_pl.verifyXOk ? "OK" : "NG",
                      (double)g_pl.y0, (double)g_pp.yty, (double)(g_pp.yty - g_pl.y0),
                      g_pl.verifyYOk ? "OK" : "NG",
                      (double)g_pl.psi, g_pl.verifyPsiOk ? "OK" : "NG",
                      g_pl.m3Fixes, TS_MAX_FIXES, lat ? "横向（直角侧移）" : "纵深/朝向");
        planGo(PH_PLAN, "correct", 0);
        return;
      }
      Serial.printf("[plan] m3 NG 修正 %d 次仍不达标 → S_FAIL 停车\\n", g_pl.m3Fixes);
      planFail("verify_fail_after_fix");
      return;
"""

# ---------------------------------------------------------------------
# 18. §8.2.5 头注释：弧线 → 原地转
# ---------------------------------------------------------------------
H_OLD = """//     ③ S_PLAN   按 degps/mmps/ARC_K 换成**两段时长**：弧线 ARC（L/R）+ 直行 F
//     ④ S_EXEC   一口气执行完（中间不拍、不推理、不决策）
//     ⑤ S_VERIFY 再拍**一张**：达标 → 显式发 S 停 2 s → S_DONE
//                            不达标 → 用这张的位姿修正一次 → 再验 → 还不达标 → S_FAIL
//
// 静止铁律（和 mode 2 同一条）：S_SOLVE / S_PLAN 里 g_motionArmed 一定是 0，
// 10 Hz 任务只看它，所以推理那 1.9 s 里发出去的一定全是 S。
//
// 位姿 → 两段时长的推导（arc 模型见 §5.2）
//   目标：车头走到 (ytx,yty) 且朝向 +y（默认 1125 / 1050）
//   弧线段：航向从 ψ 转到 0，Δθ = −ψ
//           ω = degps·k·argA/100 [°/s]    → durA = |Δθ|/ω·1000 − lag
//           同时按半径 R = mmps/(degps·k·0.01745) 前进/横移：
//             dxA = R(cos ψ − cos(ψ+Δθ))、dyA = R(sin(ψ+Δθ) − sin ψ)
//   直行段：朝向已经是 +y，所以只剩 y 差：dist = yty − (y0+dyA)
//           durF = dist/(mmps·argF/100)·1000 − lag
//   x 差这一段**修不了**：弧半径只由底盘参数决定，arg 改不了它（v 和 ω 同比例）。
//   所以横向误差交给 S_VERIFY 判、由"修正一次"补 —— 这也是"一次验证"必须存在的原因。
"""
H_NEW = """//     ③ S_PLAN   按 degps/mmps 换成**两段时长**：原地转 Δθ + 直行 d
//     ④ S_EXEC   一口气执行完（中间不拍、不推理、不决策）
//     ⑤ S_VERIFY 再拍**一张**：达标 → 显式发 S 停 2 s → S_DONE
//                            不达标 → 用这张的位姿修正 → 再验 → 还不达标 → S_FAIL
//
// 静止铁律（和 mode 2 同一条）：S_SOLVE / S_PLAN 里 g_motionArmed 一定是 0，
// 10 Hz 任务只看它，所以推理那 1.9 s 里发出去的一定全是 S。
//
// ★ 底盘**只会原地转**（电控确认），所以规划是"纯旋转 + 纯平移"解耦的：
//   ① Δθ = 目标朝向 − 当前朝向 = −ψ      → 转向段时长 = |Δθ| / (degps×turnarg/100)
//   ② d  = 目标距离（沿 +y）= yty − y0    → 直行段时长 = d / (mmps×fwdarg/100)
//   ③ 横向偏差 Δx：首轮不修（走过去让 S_VERIFY 用新照片判）；
//      修正轮用"转 ±90° → 直行 |Δx| → 转回 ∓90°"的直角侧移，**朝向保持不变**。
//      能原地转 ⇒ 横向真的能修，这是这一版和"弧线版"最大的区别。
//   保护：修正 ≤ TS_MAX_FIXES(2) 次、累计转角 ≤ ±180°、侧移 ≤ 400 mm 且不出场地。
"""

def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry", action="store_true")
    args = ap.parse_args(argv)
    src = load()
    if "arcYawRate" not in src:
        print("[skip] 已经不剩弧线代码")
        return 0

    # planPlanOnce 整段替换：用"起点/终点标记"切片，避免贴 60 行原文
    i = src.find(PLAN_OLD_START)
    j = src.find(PLAN_OLD_END)
    if i < 0 or j < 0:
        raise SystemExit("[FAIL] 找不到 planPlanOnce 的边界")
    j += len(PLAN_OLD_END)
    old_plan = src[i:j]
    new_plan = open(str(Path(__file__).with_name("_m3_planner.txt")), "r",
                    encoding="utf-8").read().replace("\r\n", "\n")
    if not new_plan.endswith("\n"):
        new_plan += "\n"

    p = Patcher(src, args.dry)
    p.rep(C1_OLD, C1_NEW, "删 ARC_K 宏")
    p.rep(C2_OLD, C2_NEW, "加保护常量")
    p.rep(ARC_OLD, ARC_NEW, "§5.2 原地转模型")
    p.rep(SD_OLD, SD_NEW, "simApplyDrive fwdRate")
    p.rep(PP_OLD, PP_NEW, "PlanParams 删 k")
    p.rep(PPINIT_OLD, PPINIT_NEW, "初始化列表删 ARC_K")
    p.rep(PDEF_OLD, PDEF_NEW, "planParamsDefault 删 k")
    p.rep(PPR_OLD, PPR_NEW, "planPrintParams 原地转")
    p.rep(PA_OLD, PA_NEW, "planParamApply 删 k")
    p.rep(PSAVE_OLD, PSAVE_NEW, "planParamsSave 删 k")
    p.rep(SET_OLD, SET_NEW, "set 帮助")
    p.rep(SETNG_OLD, SETNG_NEW, "set NG 帮助")
    p.rep(PT_OLD, PT_NEW, "planTurn 原地转")
    p.rep(DEC_OLD, DEC_NEW, "decide 原地转")
    p.rep(SEG_OLD, SEG_NEW, "g_seg[3]")
    p.rep(CT_OLD, CT_NEW, "cmdTask mode3 三段")
    p.rep(PSM_OLD, PSM_NEW, "planStopMotion 三段")
    p.rep(PST_OLD, PST_NEW, "PlanState 段计划字段")
    p.rep(old_plan, new_plan, "planPlanOnce 重写")
    p.rep(VOK_OLD, VOK_NEW, "planVerifyOk 存判据")
    p.rep(PL3_OLD, PL3_NEW, "planLog3 字段")
    p.rep(PL3J_OLD, PL3J_NEW, "jsonl 字段")
    p.rep(EX_OLD, EX_NEW, "PH_EXEC 三段")
    p.rep(VF_OLD, VF_NEW, "PH_VERIFY 修正上限")
    p.rep(H_OLD, H_NEW, "§8.2.5 头注释")
    if not args.dry:
        save(p.src)
    print("[ok] %d 处替换%s" % (p.n, "（dry-run）" if args.dry else ""))
    for ln in p.log:
        print("   " + ln)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
