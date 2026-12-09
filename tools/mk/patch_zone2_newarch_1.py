# -*- coding: utf-8 -*-
"""patch_zone2_newarch_1.py —— 协议 v1.1（E 帧 / $STS / L R 弧线）+ 新参数

只做"纯协议层"的改动，不含三阶段/mode 3（那部分在 _2.py）。
每条替换都 assert 命中次数 == 1，改完打印新行号，便于报告里写清楚位置。

用法：
    python tools\\mk\\patch_zone2_newarch_1.py            # 应用（幂等：已打过就跳过）
    python tools\\mk\\patch_zone2_newarch_1.py --dry      # 只检查锚点
"""
from __future__ import annotations

import argparse
import io
import re
import sys
from pathlib import Path

INO = Path(r"D:\robot_vision\esp32\zone2_nav\zone2_nav.ino")
BACKUP_SUFFIX = ".bak_before_newarch1"


def load() -> str:
    """读源文件。★ 这个 .ino 是**纯 CRLF、无 BOM**（实测 3588 个 CRLF、0 个裸 LF），
    所以内部统一按 '\\n' 处理、写回时再还原 CRLF —— 否则锚点里的 '\\n' 永远匹配不上。"""
    s = io.open(INO, "r", encoding="utf-8", newline="").read()
    return s.replace("\r\n", "\n")


def save(s: str) -> None:
    io.open(INO, "w", encoding="utf-8", newline="").write(s.replace("\n", "\r\n"))


class Patcher:
    def __init__(self, src: str, dry: bool):
        self.src = src
        self.dry = dry
        self.n = 0
        self.log: list[str] = []

    def rep(self, old: str, new: str, tag: str) -> None:
        c = self.src.count(old)
        if c != 1:
            raise SystemExit("[FAIL] %s：锚点命中 %d 次（应为 1）\n---\n%s\n---"
                             % (tag, c, old[:400]))
        if not self.dry:
            self.src = self.src.replace(old, new, 1)
        # 记录新位置
        idx = (self.src if not self.dry else self.src.replace(old, new, 1)).find(new)
        line = (self.src if not self.dry else self.src.replace(old, new, 1))[:idx].count("\n") + 1
        self.log.append("%-28s -> 行 %d" % (tag, line))
        self.n += 1


# =====================================================================
# 1. 头文件 include
# =====================================================================
INC_OLD = '#include "zone2_model_data.h"        // const unsigned char zone2_model_tflite[]\n'
INC_NEW = ('#include "zone2_model_data.h"        // const unsigned char zone2_model_tflite[]\n'
           '#include "ts_port.h"                  // 三阶段定位（three_stage.py 的 C++ 移植）\n')

# =====================================================================
# 2. 新常量块（插在 YEST_SRC_* 之后、§1.6 之前）
# =====================================================================
DEF_OLD = """#define YEST_SRC_FAR            0
#define YEST_SRC_NEAR           1
"""
DEF_NEW = """#define YEST_SRC_FAR            0
#define YEST_SRC_NEAR           1

// =====================================================================
// 1.5.2 单拍规划（mode 3）+ 协议 v1.1 的常量
// =====================================================================
// 协议 v1.1（docs 里 Z 给的文档，2026-12-02）补齐了三件事：
//   ① E 帧：一轮结束时先 S,0 再 E,0 然后停发（cmdTask 里实现）
//   ② 上行 $STS 2 Hz：STM32 回执，固件解析后进 stat，online=0/fault≠0 高亮
//   ③ L/R 的真实语义是"边走边转"（弧线），转向分量 = k×arg（默认 k=0.7）
#define PLAN_MODE_SINGLE      3     // mode 3 = 单拍规划 + 一气呵成 + 一次验证
#define ARC_K_DEF           0.7f    // L/R 的转向占比 k（协议 §4 推荐 0.5，实测按 0.7 更稳）
#define E_PRE_STOP_MS       300     // 收尾：先连发这么久 S,0（≥3 帧），再发一帧 E,0

// ---- mode 3 的目标点与容差 ----
// 目标点是**相机（=车头最前缘）**的场地位置。蓝区 y∈[750,1500]，车长 400 mm、
// 相机在车头 ⇒ 车头 1050 时车身 [650,1050] 有 75% 落在蓝区内（规则要 >50%）。
// 横向取蓝区中心 x=1125（车头朝 +y 时车头 x 就是车身中心 x）。
#define TS_YTARGET_X_DEF  1125.0f
#define TS_YTARGET_Y_DEF  1050.0f
#define TS_VERIFY_TOL_MM    60.0f   // 位置判定容差（x/y 都按这个）
#define TS_VERIFY_TOL_PHI    6.0f   // 朝向判定容差（deg）
#define TS_SOLVE_MIN_CONF    0.10f  // 三阶段解算的最低"可信度"门槛（给不给用）
#define TS_DET_WORK_BYTES  (320 * 240)   // 掩码暂存（PSRAM）
"""

# =====================================================================
# 3. PlanParams：追加新参数
# =====================================================================
PP_OLD = """  float pitch;     // 相机俯角 deg（运行期参数，set pitch；见 CAM_PITCH_DEG 那段注释）
};

// 默认值依据见 §1.5 / §2 的注释：ytarget=1050 是"400 mm 车长 + 相机在车头"算出来的
// （车头 1050 ⇒ 车身 [650,1050]，蓝区内 75%）；align=11°；pitch=25°。
PlanParams g_pp = {35.0f, 600.0f, 150, 50, 40, 11.0f, 30.0f, 1050.0f, CAM_PITCH_DEG};
"""
PP_NEW = """  float pitch;     // 相机俯角 deg（运行期参数，set pitch；见 CAM_PITCH_DEG 那段注释）

  // ---- 协议 v1.1 / mode 3 新增（2026-12 单拍规划升级）----
  float k;         // L/R 的转向占比（协议 §4）：right_turn = ±k×arg，默认 0.7
                   //   R = mmps/(degps·k·0.01745)；k=0.7 时 ≈ 1403 mm，每转 1° 前进 24.5 mm
  float padnear;   // 色垫**近边**的实际世界 y（标定值 762.05，不是名义 750）
  float padfar;    // 色垫**远边**的实际世界 y（标定值 1482.50，不是名义 1500）
  float ytx;       // mode 3 目标：车头（=相机）x，默认 1125（蓝区中线）
  float yty;       // mode 3 目标：车头 y，默认 1050（车身 75% 进蓝区）
  float tspitch;   // 三阶段阶段 B/C 用的**已标定俯角**（calib.json 的 phi_cal=25.121°）
  float ubias;     // 竖线像素偏置（calib.json 的 u_bias=0.7385，红/蓝判别不对称）
  int   useyolo;   // mode 3 的 S_SOLVE 里是否顺便跑一次 YOLO（1=跑，给 btm/area 兜底）
};

// 默认值依据见 §1.5 / §2 的注释：ytarget=1050 是"400 mm 车长 + 相机在车头"算出来的
// （车头 1050 ⇒ 车身 [650,1050]，蓝区内 75%）；align=11°；pitch=25°。
PlanParams g_pp = {35.0f, 600.0f, 150, 50, 40, 11.0f, 30.0f, 1050.0f, CAM_PITCH_DEG,
                   ARC_K_DEF, TS_PAD_NEAR_DEF, TS_PAD_FAR_DEF,
                   TS_YTARGET_X_DEF, TS_YTARGET_Y_DEF, TS_PITCH_FIX_DEF, TS_U_BIAS_DEF, 1};
"""

# =====================================================================
# 4. cmdName：加 E（c==4），既有 c==3 判断不受影响（default 仍是 "S"）
# =====================================================================
CMD_OLD = """const char *cmdName(int c) {
  switch (c) {
    case 0: return "F";
    case 1: return "L";
    case 2: return "R";
    default: return "S";
  }
}
"""
CMD_NEW = """// 协议 v1.1 §2：五个命令 F/L/R/S/E。**编号约定不能动**：
//   0=F 1=L 2=R 3=S 4=E
// c==3 的判断在全文件里有十几处（segSet(0,3,...)、c==3 → arg 归零、cmdTask 的
// 静止分支……），所以 3 必须继续是 S；E 只能新增到 4，且依旧走 default→"S" 的兜底，
// 这样任何"意料之外的编号"仍然安全地当成停车。
const char *cmdName(int c) {
  switch (c) {
    case 0: return "F";
    case 1: return "L";
    case 2: return "R";
    case CMD_E: return "E";
    default: return "S";
  }
}
"""

# =====================================================================
# 5. 弧线模型：插在 simApplyTurn 之前
# =====================================================================
ARC_OLD = """// 动作发出时按参数模型推进被控对象（和固件自己的折算完全一致 → "转一次就对准"可验证；
// turnErrDeg 用来故意制造残余角，验证"第 2 张照片再修一次"）。
static void simApplyTurn(int cmd, uint32_t durMs) {
  if (!g_sim.on) return;
  const float rate = g_pp.degps * (g_pp.turnarg / 100.0f);               // °/s
  const float deg = rate * ((float)durMs + (float)g_pp.lag) / 1000.0f;   // 场景：停指令后还会多转 lag ms
  // 比例误差 = 底盘 degps 标定偏了（例如 -60 = 实际只有 40% 转速）→ 转向永远转不够，
  // 只能靠下一张照片继续修，这正是"第 2 张不只是备胎"要演示的场景。
  const float real = deg * (1.0f + g_sim.turnErrPct / 100.0f) + g_sim.turnErrDeg;
  g_sim.yawDeg += (cmd == 2) ? real : -real;
}
"""
ARC_NEW = """// ---------------------------------------------------------------------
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

# =====================================================================
# 6. planTurn：弧线模型（mode 2 的转向时长）
# =====================================================================
TURN_OLD = """  const float rate = g_pp.degps * (g_pp.turnarg / 100.0f);      // °/s（按 arg 线性折算）
  float dur = (rate > 0.2f) ? (fabsf(d) / rate * 1000.0f - (float)g_pp.lag) : 0.0f;
  if (dur < 60.0f)   dur = 60.0f;
  if (dur > 6000.0f) dur = 6000.0f;
  g_pl.turnReqDeg = reqDeg;
  g_pl.turnDeg    = d;
  g_pl.durMs      = dur;
  g_pl.lastCmd    = (d > 0.0f) ? 2 : 1;                          // 右=R(2) 左=L(1)
  g_pl.lastArg    = g_pp.turnarg;
  Serial.printf("[plan] 转向请求 %+.1f°（截到 %+.1f°）@%.2f°/s → dur=%.0fms cmd=%s%d\\n",
                (double)reqDeg, (double)d, (double)rate, (double)dur,
                cmdName(g_pl.lastCmd), g_pl.lastArg);
  planGo(PH_TURN, reason, d);
"""
TURN_NEW = """  // ★ 协议 v1.1：L/R 是弧线（边走边转），偏航速率 = degps×k×arg/100，不再按原地转算。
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

# =====================================================================
# 7. decide()（mode 1）：转向时长同样按 k 折算
# =====================================================================
DEC_OLD = """    const float rate = YAW_DEG_S_AT_ARG100 * (TURN_ARG / 100.0f);   // °/s（推算）
"""
DEC_NEW = """    // ★ 协议 v1.1：L/R 是弧线，转向分量只有 k×arg（k 默认 0.7），所以速率乘 k。
    const float rate = YAW_DEG_S_AT_ARG100 * (g_pp.k * TURN_ARG / 100.0f);   // °/s（推算）
"""

# =====================================================================
# 8. E 帧收尾状态 + cmdTask
# =====================================================================
CMDT_OLD = """void cmdTask(void *arg) {
  (void)arg;
  uint16_t seq = 0;
  for (;;) {
    const uint32_t t = millis() - g_segT0;
    int c, a;
    if (g_planMode == 2) {
"""
CMDT_NEW = """// ---- 一轮结束的收尾（协议 v1.1 §2.1 的 E 帧）----
// 顺序写死：连发 E_PRE_STOP_MS 的 S,0（≥3 帧）→ 发**一帧** E,0 → 之后彻底停发。
// 为什么不能"直接停发"：STM32 侧 300 ms 收不到合法帧就判失联停车（赛规硬要求），
// 直接停会让对面记成 fault=1；E 的作用是告诉它"这是正常收尾"（协议 §6）。
// g_txEndPhase：0=正常 → 1=收尾发 S → 2=该发 E → 3=已停发
volatile int      g_txEndPhase = 0;
volatile uint32_t g_txEndT0    = 0;

void cmdTask(void *arg) {
  (void)arg;
  uint16_t seq = 0;
  for (;;) {
    // 收尾序列推进：S 发够 E_PRE_STOP_MS 就切到 E
    if (g_txEndPhase == 1 && (millis() - g_txEndT0) >= (uint32_t)E_PRE_STOP_MS) {
      g_txEndPhase = 2;
    }
    if (g_txEndPhase >= 3) {        // 已经发过 E → 彻底停发（不再占用 UART）
      vTaskDelay(pdMS_TO_TICKS(CMD_PERIOD_MS));
      continue;
    }
    const uint32_t t = millis() - g_segT0;
    int c, a;
    if (g_txEndPhase == 2) {
      c = CMD_E; a = 0;             // 只发这一帧，发完置 3
    } else if (g_txEndPhase == 1) {
      c = CMD_S; a = 0;
    } else if (g_planMode == 3) {
      // ---- 单拍规划（mode 3）：两段：ARC（L/R）→ F → 停 ----
      // 和 mode 2 同一条铁律：只有状态机把 g_motionArmed 置 1 才允许发动作。
      // 推理/解算/规划期间（S_SOLVE、S_PLAN）它一定是 0，所以那段时间只可能发 S。
      if (!g_motionArmed)                      { c = CMD_S; a = 0; }
      else if (t < g_seg[0].ms)                { c = g_seg[0].cmd; a = g_seg[0].arg; }
      else if (t < g_seg[0].ms + g_seg[1].ms)  { c = g_seg[1].cmd; a = g_seg[1].arg; }
      else                                     { c = CMD_S; a = 0; }
    } else if (g_planMode == 2) {
"""

CMDT2_OLD = """    } else {
      // ---- mode 1：老的"两段计划"（边走边算），原样保留做对照 ----
      const uint32_t m0 = g_seg[0].ms;
      const uint32_t m1 = g_seg[1].ms;
      if (t < m0)                     { c = g_seg[0].cmd; a = g_seg[0].arg; }
      else if (t < m0 + m1)           { c = g_seg[1].cmd; a = g_seg[1].arg; }
      else                            { c = 3;             a = 0; }   // 周期剩余 → 停
    }
    if (c == 3) a = 0;
"""
CMDT2_NEW = """    } else {
      // ---- mode 1：老的"两段计划"（边走边算），原样保留做对照 ----
      const uint32_t m0 = g_seg[0].ms;
      const uint32_t m1 = g_seg[1].ms;
      if (t < m0)                     { c = g_seg[0].cmd; a = g_seg[0].arg; }
      else if (t < m0 + m1)           { c = g_seg[1].cmd; a = g_seg[1].arg; }
      else                            { c = 3;             a = 0; }   // 周期剩余 → 停
    }
    if (c == 3) a = 0;
"""

# 在 [tx] 回显之后插入 "E 发完就停发"
CMDE_OLD = """    g_cmdSent++;
    vTaskDelay(pdMS_TO_TICKS(CMD_PERIOD_MS));
  }
}
"""
CMDE_NEW = """    g_cmdSent++;
    if (c == CMD_E) {
      g_txEndPhase = 3;             // ★ E 只发一帧，之后彻底停发（协议 v1.1 §2.1）
      Serial.printf("[tx] E 帧已发（seq=%u）→ 停发 UART（协议 v1.1 收尾完成）\\n",
                    (unsigned)((seq - 1) & 0xFFFF));
    }
    vTaskDelay(pdMS_TO_TICKS(CMD_PERIOD_MS));
  }
}

// 触发收尾序列（由 loop 检测 g_finished 的上升沿调用）
static void planTxEndBegin() {
  if (g_txEndPhase != 0) return;
  g_txEndT0 = millis();
  g_txEndPhase = 1;
  Serial.println("[tx] 收尾：S,0 ×≥3 帧 → E,0 → 停发");
}
"""

# =====================================================================
# 9. $STS 解析（插在 cmdTask 之后、drainCmdEvidence 之前）
# =====================================================================
STS_OLD = """// 主循环把这批"已发出"的指令写进 cmd_*.jsonl
void drainCmdEvidence() {
"""
STS_NEW = """// =====================================================================
// 5.1 上行 $STS（协议 v1.1 §5）
// =====================================================================
//   格式：$STS,<seq>,<online>,<fault>,<ok>,<bad>,<drop>*<xor>\\n    2 Hz
//   xor = '$' 与 '*' 之间所有字符逐字节异或（和下行帧同一套算法）
//   online = 最近 300 ms 内是否收到过合法下行帧；fault: 0 无 1 超时停车 2 校验错超限 3 初始化失败
//
// 解析放在**独立任务**（stsTask，core 0）：主循环可能卡在 1.9 s 的推理里，
// 2 Hz 的帧只有 ~20 字节，落一串还有串口 FIFO 兜着，但主循环一卡就会漏；
// 独立任务 20 ms 轮询一次，既不占 CPU 也不会漏帧。
struct StsState {
  uint32_t seq, online, fault, ok, bad, drop;
  uint32_t frames, xerr, lastMs;
  bool     have;
  char     last[64];
};
static StsState g_sts;

static const char *stsFaultName(unsigned f) {
  switch (f) {
    case 0: return "无";
    case 1: return "超时停车";
    case 2: return "校验错超限";
    case 3: return "初始化失败";
    default: return "未知";
  }
}

// 解析一行（不含 \\r\\n）。返回 1=合法 2=异或错 3=格式错
static int stsParseLine(const char *line, bool injected) {
  if (!line || line[0] != '$') return 3;
  const char *star = strchr(line, '*');
  if (!star || star[1] == 0 || star[2] == 0) return 3;
  unsigned x = 0;
  for (const char *p = line + 1; p < star; ++p) x ^= (uint8_t)(*p);
  char hx[3] = {star[1], star[2], 0};
  const unsigned got = (unsigned)strtoul(hx, nullptr, 16);
  if (got != x) {
    g_sts.xerr++;
    Serial.printf("[sts] ✗ 异或校验错：帧内 0x%02X，帧尾 0x%02X（bad 帧不采信）%s\\n",
                  x, got, injected ? "（注入）" : "");
    return 2;
  }
  unsigned s = 0, on = 0, fl = 0, ok = 0, bad = 0, dr = 0;
  if (strncmp(line, "$STS,", 5) != 0) return 3;
  if (sscanf(line + 5, "%u,%u,%u,%u,%u,%u", &s, &on, &fl, &ok, &bad, &dr) != 6) return 3;
  g_sts.seq = s; g_sts.online = on; g_sts.fault = fl;
  g_sts.ok = ok; g_sts.bad = bad; g_sts.drop = dr;
  g_sts.frames++;
  g_sts.lastMs = millis();
  g_sts.have = true;
  snprintf(g_sts.last, sizeof(g_sts.last), "%s", line);
  Serial.printf("[sts] seq=%u online=%u fault=%u ok=%u bad=%u drop=%u%s\\n",
                s, on, fl, ok, bad, dr, injected ? "（注入）" : "");
  // ★ 高亮：online=0（对面 300 ms 没收到我们的帧）或 fault≠0（对面已经停车/自检失败）
  if (on == 0 || fl != 0) {
    Serial.printf("[sts] ⚠⚠⚠ 告警 online=%u fault=%u(%s) ok=%u bad=%u drop=%u"
                  " —— %s\\n",
                  on, fl, stsFaultName(fl), ok, bad, dr,
                  (on == 0) ? "下行链路断了：STM32 已按 300 ms 超时停车"
                            : "STM32 报故障，车不会动");
  }
  return 1;
}

static void stsTask(void *arg) {
  (void)arg;
  static char line[96];
  int n = 0;
  for (;;) {
    while (Serial1.available()) {
      const int ch = Serial1.read();
      if (ch < 0) break;
      if (ch == '\\n' || ch == '\\r') {
        if (n > 0) { line[n] = 0; stsParseLine(line, false); n = 0; }
      } else if (n < (int)sizeof(line) - 1) {
        line[n++] = (char)ch;
      } else {
        n = 0;                          // 超长行整行丢掉
      }
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// 主循环把这批"已发出"的指令写进 cmd_*.jsonl
void drainCmdEvidence() {
"""

# =====================================================================
# 10. 参数默认/打印/赋值/存盘/读回  —— 全部换成带新字段的版本
# =====================================================================
PDEF_OLD = """static void planParamsDefault() {
  g_pp.degps = 35.0f; g_pp.mmps = 600.0f; g_pp.lag = 150;
  g_pp.align = 11.0f; g_pp.turnarg = 50; g_pp.fwdarg = 40;
  g_pp.gain = 30.0f;  g_pp.ytarget = 1050.0f; g_pp.pitch = CAM_PITCH_DEG;
}
"""
PDEF_NEW = """static void planParamsDefault() {
  g_pp.degps = 35.0f; g_pp.mmps = 600.0f; g_pp.lag = 150;
  g_pp.align = 11.0f; g_pp.turnarg = 50; g_pp.fwdarg = 40;
  g_pp.gain = 30.0f;  g_pp.ytarget = 1050.0f; g_pp.pitch = CAM_PITCH_DEG;
  // 协议 v1.1 / mode 3
  g_pp.k = ARC_K_DEF;
  g_pp.padnear = TS_PAD_NEAR_DEF; g_pp.padfar = TS_PAD_FAR_DEF;
  g_pp.ytx = TS_YTARGET_X_DEF;    g_pp.yty = TS_YTARGET_Y_DEF;
  g_pp.tspitch = TS_PITCH_FIX_DEF; g_pp.ubias = TS_U_BIAS_DEF;
  g_pp.useyolo = 1;
}
"""

PPRINT_OLD = """  // 折算后的**实际**速率：改完参数一眼能看出"到底会转多快、走多快"
  Serial.printf("%s 实际速率：转 %.2f°/s（= degps %.2f × turnarg %d/100）  "
                "直行 %.1f mm/s（= mmps %.1f × fwdarg %d/100）\\n",
                tag, (double)(g_pp.degps * g_pp.turnarg / 100.0f), (double)g_pp.degps,
                g_pp.turnarg, (double)(g_pp.mmps * g_pp.fwdarg / 100.0f),
                (double)g_pp.mmps, g_pp.fwdarg);
}
"""
PPRINT_NEW = """  // 折算后的**实际**速率：改完参数一眼能看出"到底会转多快、走多快"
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
}
"""

PAPPLY_OLD = """  if (!strcmp(k, "pitch"))   { if (v >= 5.0f && v <= 30.0f)     { g_pp.pitch = v; return 0; } return 2; }
  return 1;
}
"""
PAPPLY_NEW = """  if (!strcmp(k, "pitch"))   { if (v >= 5.0f && v <= 30.0f)     { g_pp.pitch = v; return 0; } return 2; }
  // ---- 协议 v1.1 / mode 3 ----
  // k：L/R 的转向占比。0 = 只前进不转（画不出弧），2 = 接近原地转（协议 §4 的上限意思）
  if (!strcmp(k, "k"))       { if (v >= 0.05f && v <= 2.0f)     { g_pp.k = v; return 0; } return 2; }
  // padnear/padfar：色垫**可见彩色边界**的实测世界 y（标定 762.05 / 1482.50）。
  // 留出 ±120 mm 的调整范围：现场重标一次就能改，不许为了这两个数重编译。
  if (!strcmp(k, "padnear")) { if (v >= 600.0f && v <= 900.0f)  { g_pp.padnear = v; return 0; } return 2; }
  if (!strcmp(k, "padfar"))  { if (v >= 1300.0f && v <= 1600.0f){ g_pp.padfar = v; return 0; } return 2; }
  if (!strcmp(k, "ytarget_x")) { if (v >= 0.0f && v <= 1500.0f) { g_pp.ytx = v; return 0; } return 2; }
  if (!strcmp(k, "ytarget_y")) { if (v >= 0.0f && v <= 1500.0f) { g_pp.yty = v; return 0; } return 2; }
  // 老名字 ytarget 仍可用：mode 3 里它就是 ytarget_y（mode 2 的 ytarget 语义不变）
  if (!strcmp(k, "tspitch")) { if (v >= 5.0f && v <= 55.0f)     { g_pp.tspitch = v; return 0; } return 2; }
  if (!strcmp(k, "ubias"))   { if (v >= -20.0f && v <= 20.0f)   { g_pp.ubias = v; return 0; } return 2; }
  if (!strcmp(k, "useyolo")) { if (v >= 0.0f && v <= 1.0f)      { g_pp.useyolo = (int)lroundf(v); return 0; } return 2; }
  return 1;
}
"""

PSAVE_OLD = """  char buf[384];
  const int n = snprintf(buf, sizeof(buf),
      "# zone2_nav 离散模式参数（串口 set 自动写这里；删掉即恢复默认）\\n"
      "degps %.3f\\nmmps %.3f\\nlag %d\\nalign %.3f\\nturnarg %d\\nfwdarg %d\\ngain %.3f\\n"
      "ytarget %.1f\\npitch %.3f\\n",
      (double)g_pp.degps, (double)g_pp.mmps, g_pp.lag, (double)g_pp.align,
      g_pp.turnarg, g_pp.fwdarg, (double)g_pp.gain, (double)g_pp.ytarget,
      (double)g_pp.pitch);
"""
PSAVE_NEW = """  char buf[640];
  const int n = snprintf(buf, sizeof(buf),
      "# zone2_nav 离散/单拍参数（串口 set 自动写这里；删掉即恢复默认）\\n"
      "degps %.3f\\nmmps %.3f\\nlag %d\\nalign %.3f\\nturnarg %d\\nfwdarg %d\\ngain %.3f\\n"
      "ytarget %.1f\\npitch %.3f\\n"
      "k %.4f\\npadnear %.3f\\npadfar %.3f\\nytarget_x %.1f\\nytarget_y %.1f\\n"
      "tspitch %.4f\\nubias %.4f\\nuseyolo %d\\n",
      (double)g_pp.degps, (double)g_pp.mmps, g_pp.lag, (double)g_pp.align,
      g_pp.turnarg, g_pp.fwdarg, (double)g_pp.gain, (double)g_pp.ytarget,
      (double)g_pp.pitch,
      (double)g_pp.k, (double)g_pp.padnear, (double)g_pp.padfar,
      (double)g_pp.ytx, (double)g_pp.yty, (double)g_pp.tspitch,
      (double)g_pp.ubias, g_pp.useyolo);
"""

PLOAD_OLD = """  char buf[448];
  int n = -1;
"""
PLOAD_NEW = """  char buf[768];
  int n = -1;
"""


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry", action="store_true")
    args = ap.parse_args(argv)

    src = load()
    if "ts_port.h" in src and "g_txEndPhase" in src:
        print("[skip] 已经打过 newarch_1")
        return 0
    if not args.dry:
        io.open(str(INO) + BACKUP_SUFFIX, "w", encoding="utf-8", newline="").write(src)

    p = Patcher(src, args.dry)
    p.rep(INC_OLD, INC_NEW, "include ts_port.h")
    p.rep(DEF_OLD, DEF_NEW, "常量块 1.5.2")
    p.rep(PP_OLD, PP_NEW, "PlanParams 新字段")
    p.rep(CMD_OLD, CMD_NEW, "cmdName 加 E")
    p.rep(ARC_OLD, ARC_NEW, "弧线模型 + simApplyTurn")
    p.rep(TURN_OLD, TURN_NEW, "planTurn 弧线")
    p.rep(DEC_OLD, DEC_NEW, "decide 弧线")
    p.rep(CMDT_OLD, CMDT_NEW, "cmdTask 收尾+mode3")
    p.rep(CMDE_OLD, CMDE_NEW, "E 帧停发 + planTxEndBegin")
    p.rep(STS_OLD, STS_NEW, "$STS 解析任务")
    p.rep(PDEF_OLD, PDEF_NEW, "planParamsDefault")
    p.rep(PPRINT_OLD, PPRINT_NEW, "planPrintParams")
    p.rep(PAPPLY_OLD, PAPPLY_NEW, "planParamApply")
    p.rep(PSAVE_OLD, PSAVE_NEW, "planParamsSave")
    p.rep(PLOAD_OLD, PLOAD_NEW, "planParamsLoad buf")

    if not args.dry:
        save(p.src)
    print("[ok] %d 处替换%s" % (p.n, "（dry-run，未写盘）" if args.dry else ""))
    for ln in p.log:
        print("   " + ln)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
