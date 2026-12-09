# -*- coding: utf-8 -*-
"""patch_zone2_newarch_8.py —— 加 `B`（倒车）：电控的 uart_cmd.c 已经实现了

★ 编号冲突的处理（重要）
  电控/需求方说"加 case 4: return B，不要占用 3"。但**本固件已经把 4 给了 E 帧**
  （协议 v1.1 §2.1 的结束帧，前面的任务要求加的）。所以这里定成：

      0=F  1=L  2=R  3=S  4=B  5=E

  * 3 仍然是 S —— 全文件十几处 `c == 3` 的停车判断一个字没动（这是硬约束）
  * 4 = B（按需求给的编号）
  * 5 = E（E 是本次新加的，挪到 5 不破坏任何历史语义；下行帧里是文本 "E"，
    STM32 侧按字符收，编号只影响我们自己的日志/证据）

改动
  ① cmdName 加 B；CMD_B/CMD_E 宏
  ② PlanParams 加 rarg（倒车力度，默认 = fwdarg）/ revmax（最大倒车距离，默认 150 mm）
     → set rarg / set revmax
  ③ mode 3 的**修正轮**：纵深过头（车头 y > 目标 + 容差）→ B 倒车退回来
     * 只在修正轮（g_pl.m3Fixes > 0）里允许，S_EXEC 主阶段永不倒车
     * 倒车距离 ≤ revmax(150)，且车尾 y − 400 − 倒车距离 必须 > 0（不出场）
     * 日志：[plan] reverse dx=.. dist=.. dur=.. reason=overshoot
  ④ 仿真台也要会倒退（否则 sim 里验证不了）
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


def rep(s: str, old: str, new: str, tag: str) -> str:
    c = s.count(old)
    if c != 1:
        raise SystemExit("[FAIL] %s：命中 %d 次\n---\n%s\n---" % (tag, c, old[:300]))
    print("   %-26s ok" % tag)
    return s.replace(old, new, 1)


# ---------------------------------------------------------------------
# 1. 命令编号：B=4, E=5（3 仍然是 S）
# ---------------------------------------------------------------------
D_OLD = """// 下行命令编号（协议 v1.1 §2）。★ CMD_S 必须是 3：全文件有十几处 c==3 的判断（静止闸门、segSet(0,3,..)、
// cmdTask 的停车分支……），改它就等于把整个安全链路改了。E 只能新增到 4。
#define CMD_S                 3     // 停车（等于老固件里的字面量 3，不能改！）
#define CMD_E                 4     // 结束帧（协议 v1.1 §2.1）
"""
D_NEW = """// 下行命令编号。★ CMD_S 必须是 3：全文件有十几处 c==3 的判断（静止闸门、
// segSet(0,3,..)、cmdTask 的停车分支……），改它就等于把整个安全链路改了。
//   0=F 1=L 2=R **3=S** 4=B 5=E
// B（倒车）按需求给 4；E（结束帧）挪到 5 —— E 是本次新加的，挪它不破坏历史语义，
// 而且下行帧里是**文本** "B"/"E"，STM32 侧按字符收，编号只影响本固件的日志/证据。
// 电控 uart_cmd.c 已实现：'F' fwd=+arg、'B' fwd=-arg、'L' turn=-arg、'R' turn=+arg。
#define CMD_S                 3     // 停车（等于老固件里的字面量 3，不能改！）
#define CMD_B                 4     // 倒车（fwd = -arg，只用于修正"走过头"）
#define CMD_E                 5     // 结束帧（协议 v1.1 §2.1）
"""

CN_OLD = """const char *cmdName(int c) {
  switch (c) {
    case 0: return "F";
    case 1: return "L";
    case 2: return "R";
    case CMD_E: return "E";
    default: return "S";
  }
}
"""
CN_NEW = """const char *cmdName(int c) {
  switch (c) {
    case 0: return "F";
    case 1: return "L";
    case 2: return "R";
    case CMD_B: return "B";      // 倒车（电控已实现：fwd = -arg）
    case CMD_E: return "E";      // 结束帧
    default:    return "S";      // 3 以及任何意外值都当停车（安全兜底）
  }
}
"""

# ---------------------------------------------------------------------
# 2. 常量
# ---------------------------------------------------------------------
K_OLD = """#define TS_SHIFT_MAX_MM   400.0f    // 直角侧移的单次上限（再大就不该用侧移，直接重规划）
"""
K_NEW = """#define TS_SHIFT_MAX_MM   400.0f    // 直角侧移的单次上限（再大就不该用侧移，直接重规划）
// ---- 倒车保护（B 只用于修正"走过头"，绝不用在主阶段）----
#define TS_REV_MAX_DEF    150.0f    // 单次最大倒车距离 mm（保守值，可用 set revmax 改）
#define TS_REAR_MIN_Y      20.0f    // 倒完之后车尾 y 必须 > 这个值（车长 400，不能出场）
"""

# ---------------------------------------------------------------------
# 3. PlanParams：rarg / revmax
# ---------------------------------------------------------------------
PP_OLD = """  float ubias;     // 竖线像素偏置（calib.json 的 u_bias=0.7385，红/蓝判别不对称）
  int   useyolo;   // mode 3 的 S_SOLVE 里是否顺便跑一次 YOLO（1=跑，给 btm/area 兜底）
};
"""
PP_NEW = """  float ubias;    // 竖线像素偏置（calib.json 的 u_bias=0.7385，红/蓝判别不对称）
  int   useyolo;  // mode 3 的 S_SOLVE 里是否顺便跑一次 YOLO（1=跑，给 btm/area 兜底）
  int   rarg;     // 倒车力度（B 帧的 arg）。默认与 fwdarg 相同，set rarg 可改
  float revmax;   // 单次最大倒车距离 mm（默认 150；超过就放弃修正判 S_FAIL）
};
"""

PPI_OLD = """                   TS_YTARGET_X_DEF, TS_YTARGET_Y_DEF, TS_PITCH_FIX_DEF, TS_U_BIAS_DEF, 1};
"""
PPI_NEW = """                   TS_YTARGET_X_DEF, TS_YTARGET_Y_DEF, TS_PITCH_FIX_DEF, TS_U_BIAS_DEF, 1,
                   40, TS_REV_MAX_DEF};
"""

PD_OLD = """  g_pp.tspitch = TS_PITCH_FIX_DEF; g_pp.ubias = TS_U_BIAS_DEF;
  g_pp.useyolo = 1;
}
"""
PD_NEW = """  g_pp.tspitch = TS_PITCH_FIX_DEF; g_pp.ubias = TS_U_BIAS_DEF;
  g_pp.useyolo = 1;
  g_pp.rarg = g_pp.fwdarg;
  g_pp.revmax = TS_REV_MAX_DEF;
}
"""

PA_OLD = """  if (!strcmp(k, "useyolo")) { if (v >= 0.0f && v <= 1.0f)      { g_pp.useyolo = (int)lroundf(v); return 0; } return 2; }
  return 1;
}
"""
PA_NEW = """  if (!strcmp(k, "useyolo")) { if (v >= 0.0f && v <= 1.0f)      { g_pp.useyolo = (int)lroundf(v); return 0; } return 2; }
  // 倒车：力度（z 已实现 'B' fwd=-arg，占空比上限 40% 由电控兜）与最大距离
  if (!strcmp(k, "rarg"))    { if (v >= 1.0f && v <= 100.0f)    { g_pp.rarg = (int)lroundf(v); return 0; } return 2; }
  if (!strcmp(k, "revmax"))  { if (v >= 10.0f && v <= 500.0f)   { g_pp.revmax = v; return 0; } return 2; }
  return 1;
}
"""

PS_OLD = """      "tspitch %.4f\\nubias %.4f\\nuseyolo %d\\n",
      (double)g_pp.degps, (double)g_pp.mmps, g_pp.lag, (double)g_pp.align,
      g_pp.turnarg, g_pp.fwdarg, (double)g_pp.gain, (double)g_pp.ytarget,
      (double)g_pp.pitch,
      (double)g_pp.padnear, (double)g_pp.padfar,
      (double)g_pp.ytx, (double)g_pp.yty, (double)g_pp.tspitch,
      (double)g_pp.ubias, g_pp.useyolo);
"""
PS_NEW = """      "tspitch %.4f\\nubias %.4f\\nuseyolo %d\\nrarg %d\\nrevmax %.1f\\n",
      (double)g_pp.degps, (double)g_pp.mmps, g_pp.lag, (double)g_pp.align,
      g_pp.turnarg, g_pp.fwdarg, (double)g_pp.gain, (double)g_pp.ytarget,
      (double)g_pp.pitch,
      (double)g_pp.padnear, (double)g_pp.padfar,
      (double)g_pp.ytx, (double)g_pp.yty, (double)g_pp.tspitch,
      (double)g_pp.ubias, g_pp.useyolo, g_pp.rarg, (double)g_pp.revmax);
"""

PPR_OLD = """  Serial.printf("%s mode3 padnear=%.2f padfar=%.2f ytx=%.0f yty=%.0f "
                "tspitch=%.3f ubias=%.3f useyolo=%d fixes<=%d\\n",
                tag, (double)g_pp.padnear, (double)g_pp.padfar,
                (double)g_pp.ytx, (double)g_pp.yty, (double)g_pp.tspitch,
                (double)g_pp.ubias, g_pp.useyolo, TS_MAX_FIXES);
"""
PPR_NEW = """  Serial.printf("%s mode3 padnear=%.2f padfar=%.2f ytx=%.0f yty=%.0f "
                "tspitch=%.3f ubias=%.3f useyolo=%d fixes<=%d rarg=%d revmax=%.0f\\n",
                tag, (double)g_pp.padnear, (double)g_pp.padfar,
                (double)g_pp.ytx, (double)g_pp.yty, (double)g_pp.tspitch,
                (double)g_pp.ubias, g_pp.useyolo, TS_MAX_FIXES, g_pp.rarg,
                (double)g_pp.revmax);
"""

SET_OLD = """                      "pitch|padnear|padfar|ytarget_x|ytarget_y|tspitch|ubias|useyolo> <值>\\n"
"""
SET_NEW = """                      "pitch|padnear|padfar|ytarget_x|ytarget_y|tspitch|ubias|useyolo|"
                      "rarg|revmax> <值>\\n"
"""

SETNG_OLD = """                                   "ytarget_y tspitch ubias useyolo）\\n", k.c_str());
"""
SETNG_NEW = """                                   "ytarget_y tspitch ubias useyolo rarg revmax）\\n", k.c_str());
"""

# ---------------------------------------------------------------------
# 4. simApplyDrive：支持倒退
# ---------------------------------------------------------------------
SD_OLD = """static void simApplyDrive(int arg, uint32_t durMs) {
  if (!g_sim.on) return;
  const float rate = fwdRate((float)arg);                                // mm/s（直行）
  const float d = rate * ((float)durMs + (float)g_pp.lag) / 1000.0f *
                  (1.0f + g_sim.drvErrPct / 100.0f);                     // mmps 标定偏了
  const float th = g_sim.yawDeg * DEG2RAD;
  g_sim.yMm += d * cosf(th);
  g_sim.xMm += d * sinf(th);
}
"""
SD_NEW = """// dirLine = +1 前进（F）/ −1 倒车（B）。倒车方向上的里程标定和前进共用 mmps。
static void simApplyDrive(int arg, uint32_t durMs, int dirLine = 1) {
  if (!g_sim.on) return;
  const float rate = fwdRate((float)arg);                                // mm/s
  const float d = rate * ((float)durMs + (float)g_pp.lag) / 1000.0f *
                  (1.0f + g_sim.drvErrPct / 100.0f) * (float)dirLine;    // mmps 标定偏了
  const float th = g_sim.yawDeg * DEG2RAD;
  g_sim.yMm += d * cosf(th);
  g_sim.xMm += d * sinf(th);
}
"""

# ---------------------------------------------------------------------
# 5. 规划器：修正轮支持"倒车退回来"
# ---------------------------------------------------------------------
PL_OLD = """  // 修正轮先修"误差更大的那一轴"；首轮永远走 ①②
  const bool  doLat = correcting && g_pl.hasX && needLat &&
                      (fabsf(dx) >= fabsf(dy));
"""
PL_NEW = """  // 修正轮先修"误差更大的那一轴"；首轮永远走 ①②
  const bool  doLat = correcting && g_pl.hasX && needLat &&
                      (fabsf(dx) >= fabsf(dy));
  // ★ 倒车（B）：**只在修正轮**、且是"纵深过头"（车头 y 超过目标）时才用。
  //   S_EXEC 的主阶段永远不倒车 —— 主阶段的 dy 恒为"还要往前走多少"（clamp ≥ 0）。
  const bool  doRev = correcting && !doLat && (dy < -TS_VERIFY_TOL_MM);
"""

PL2_OLD = """  if (doLat) {
    // ---- 直角侧移：转 ±90° → 直行 |Δx| → 转回 ∓90° ----
"""
PL2_NEW = """  if (doRev) {
    // ---- 纵深过头 → B 倒车退回来（需求 ②：以前做不到，只能判失败）----
    float back = -dy;                              // 要退多少（正数）
    if (back > g_pp.revmax) {
      Serial.printf("[plan] reverse NG 要退 %.0f mm > revmax %.0f mm（set revmax 可改）"
                    "→ 放弃修正，停车\\n", (double)back, (double)g_pp.revmax);
      planFail("reverse_too_far");
      return;
    }
    // 身后空间：车头 y0，车尾 = y0−400；再退 back 之后车尾不能出场地
    const float rearY = g_pl.y0 - 400.0f - back;
    if (rearY < TS_REAR_MIN_Y) {
      Serial.printf("[plan] reverse NG 退 %.0f mm 后车尾 y=%.0f < %.0f（会开出场地）"
                    "→ 放弃修正，停车\\n", (double)back, (double)rearY,
                    (double)TS_REAR_MIN_Y);
      planFail("reverse_no_space");
      return;
    }
    // 先把朝向修正到位（原地转），再倒 —— 倒车方向和朝向一致，逻辑最简单
    float th = -g_pl.psi;
    if (th >  95.0f) th =  95.0f;
    if (th < -95.0f) th = -95.0f;
    if (fabsf(th) < TS_MIN_TURN_DEG) th = 0.0f;
    if (th != 0.0f) {
      const uint32_t t1 = m3TurnMs(th);
      if (t1 >= 60) { c3[n] = (th > 0.0f) ? 2 : 1; a3[n] = argT; m3[n] = t1; ang3[n] = th; ++n; }
    }
    const uint32_t t2 = m3ReverseMs(back);
    if (t2 >= 60) { c3[n] = CMD_B; a3[n] = g_pp.rarg; m3[n] = t2; ++n; }
    dtheta = th;
    dist   = -back;                                // 负 = 倒车
    kind   = "reverse";
    Serial.printf("[plan] reverse dx=%+.0f dist=%.0f dur=%lums reason=overshoot"
                  "（车头 y=%.0f > 目标 %.0f+%.0f；身后余量 %.0f mm；rarg=%d）\\n",
                  (double)dx, (double)back, (unsigned long)t2,
                  (double)g_pl.y0, (double)g_pp.yty, (double)TS_VERIFY_TOL_MM,
                  (double)(rearY - TS_REAR_MIN_Y), g_pp.rarg);
  } else if (doLat) {
    // ---- 直角侧移：转 ±90° → 直行 |Δx| → 转回 ∓90° ----
"""

# m3ReverseMs 追加在 m3DriveMs 之后
MRV_OLD = """static uint32_t m3DriveMs(float d) {
  const float v = fwdRate((float)g_pp.fwdarg);
  if (v < 1.0f) return 0;
  float ms = fabsf(d) / v * 1000.0f - (float)g_pp.lag;
  if (ms < 0.0f) ms = 0.0f;
  if (ms > 12000.0f) ms = 12000.0f;
  return (uint32_t)ms;
}
"""
MRV_NEW = """static uint32_t m3DriveMs(float d) {
  const float v = fwdRate((float)g_pp.fwdarg);
  if (v < 1.0f) return 0;
  float ms = fabsf(d) / v * 1000.0f - (float)g_pp.lag;
  if (ms < 0.0f) ms = 0.0f;
  if (ms > 12000.0f) ms = 12000.0f;
  return (uint32_t)ms;
}

// 倒车段时长：用 rarg 的线速度（mmps 对正反两个方向共用一套标定）
static uint32_t m3ReverseMs(float back) {
  const float v = fwdRate((float)g_pp.rarg);
  if (v < 1.0f) return 0;
  float ms = fabsf(back) / v * 1000.0f - (float)g_pp.lag;
  if (ms < 0.0f) ms = 0.0f;
  if (ms > 6000.0f) ms = 6000.0f;
  return (uint32_t)ms;
}
"""

# ---------------------------------------------------------------------
# 6. PH_EXEC 的仿真回放：B 要倒退
# ---------------------------------------------------------------------
EX_OLD = """          for (int i = 0; i < g_pl.nseg; ++i) {
            if (g_pl.segMs[i] < 20) continue;
            if (g_pl.segCmd[i] == 0) simApplyDrive(g_pl.segArg[i], g_pl.segMs[i]);
            else                     simApplyTurn(g_pl.segCmd[i], g_pl.segArg[i], g_pl.segMs[i]);
          }
"""
EX_NEW = """          for (int i = 0; i < g_pl.nseg; ++i) {
            if (g_pl.segMs[i] < 20) continue;
            if (g_pl.segCmd[i] == 0)       simApplyDrive(g_pl.segArg[i], g_pl.segMs[i], +1);
            else if (g_pl.segCmd[i] == CMD_B) simApplyDrive(g_pl.segArg[i], g_pl.segMs[i], -1);
            else                            simApplyTurn(g_pl.segCmd[i], g_pl.segArg[i],
                                                          g_pl.segMs[i]);
          }
"""

# ---------------------------------------------------------------------
# 7. 修正轮的日志：说明这一轮修什么（含倒车）
# ---------------------------------------------------------------------
VF_OLD = """        const bool lat = g_pl.hasX && (fabsf(g_pp.ytx - g_pl.x0) > TS_VERIFY_TOL_MM) &&
                         (fabsf(g_pp.ytx - g_pl.x0) >= fabsf(g_pp.yty - g_pl.y0));
"""
VF_NEW = """        const float de = g_pp.ytx - g_pl.x0;      // 横向误差
        const float dn = g_pp.yty - g_pl.y0;      // 纵深误差（负 = 走过头）
        const bool lat = g_pl.hasX && (fabsf(de) > TS_VERIFY_TOL_MM) &&
                         (fabsf(de) >= fabsf(dn));
        const bool rev = !lat && (dn < -TS_VERIFY_TOL_MM);
"""

VF2_OLD = """                      g_pl.m3Fixes, TS_MAX_FIXES, lat ? "横向（直角侧移）" : "纵深/朝向");
"""
VF2_NEW = """                      g_pl.m3Fixes, TS_MAX_FIXES,
                      lat ? "横向（直角侧移）" : (rev ? "纵深（倒车 B 退回来）" : "纵深/朝向"));
"""


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry", action="store_true")
    args = ap.parse_args(argv)
    s = load()
    if "CMD_B" in s:
        print("[skip] 已经打过 newarch_8")
        return 0
    s = rep(s, D_OLD, D_NEW, "命令编号 B=4 E=5")
    s = rep(s, CN_OLD, CN_NEW, "cmdName 加 B")
    s = rep(s, K_OLD, K_NEW, "倒车常量")
    s = rep(s, PP_OLD, PP_NEW, "PlanParams rarg/revmax")
    s = rep(s, PPI_OLD, PPI_NEW, "初始化列表")
    s = rep(s, PD_OLD, PD_NEW, "planParamsDefault")
    s = rep(s, PA_OLD, PA_NEW, "set rarg/revmax")
    s = rep(s, PS_OLD, PS_NEW, "params 存盘")
    s = rep(s, PPR_OLD, PPR_NEW, "参数打印")
    s = rep(s, SET_OLD, SET_NEW, "set 帮助")
    s = rep(s, SETNG_OLD, SETNG_NEW, "set NG 帮助")
    s = rep(s, SD_OLD, SD_NEW, "simApplyDrive 支持倒退")
    s = rep(s, PL_OLD, PL_NEW, "doRev 判据")
    s = rep(s, PL2_OLD, PL2_NEW, "倒车分支")
    s = rep(s, MRV_OLD, MRV_NEW, "m3ReverseMs")
    s = rep(s, EX_OLD, EX_NEW, "PH_EXEC 回放 B")
    s = rep(s, VF_OLD, VF_NEW, "修正轮说明")
    s = rep(s, VF2_OLD, VF2_NEW, "修正轮说明 2")
    if not args.dry:
        save(s)
    print("[ok] 18 处替换%s" % ("（dry-run）" if args.dry else ""))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
