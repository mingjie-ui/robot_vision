#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""_patch_zone2_ack.py —— 给 zone2_nav.ino 加"动作完成回执($ACK)"驱动的流程控制

改动清单（每一条都是"就地插入/替换"，锚点唯一性会被断言）：
  ① §5.1.1 新增 $ACK 解析（挂在**已有的 stsTask** 上，同一条 UART，不新开任务）
  ② planExecStep（S_EXEC / S_EXEC2）改成"等回执，超时兜底"
  ③ 运行时自适应：最近 ACK_FRESH_MS 内有合法 ACK → 等回执；否则 → 定时（原行为）
  ④ /logs/ack_<run>.jsonl 证据（超时兜底记 mode:"timeout"）；E 帧收尾时 flush
  ⑤ stat 加一行：ack ok/bad/timeout/last_dist/mode
  ⑥ set ackmargin <int> / set ackauto <0|1>

★ 只动 ESP32 这一侧；下行帧格式、命令编号（3 必须还是 S）、摄像头/SD/模型相关的一行不碰。
★ 写文件用 Python + encoding='utf-8'（硬约束，不走 PowerShell 文本往返）。

用法：
    python tools\\mk\\_patch_zone2_ack.py --check
    python tools\\mk\\_patch_zone2_ack.py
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


# =====================================================================
# ① 宏
# =====================================================================
ACK_DEFINES = r"""#define ACK_MARGIN_DEF      500     // 回执超时余量 ms（预期时长 + 它 = 兜底时刻；set ackmargin 改）
#define ACK_FRESH_MS       3000     // 最近这么久内收到过合法 $ACK → 用"等回执"模式"""

# =====================================================================
# ② PlanParams 两个新参数
# =====================================================================
ACK_PARAMS = r"""  // ---- 动作完成回执（$ACK，§5.1.1）----
  int   ackmargin; // 回执超时余量 ms：预期时长 + 它 = 兜底时刻（默认 500）
  int   ackauto;   // 1=自适应（最近 ACK_FRESH_MS 内有合法 ACK 就等回执） 0=强制定时"""

# =====================================================================
# ③ §5.1.1 整块（放在 stsTask 之前：这样 stsTask 里直接调 ackParseLine，无前向引用）
# =====================================================================
ACK_BLOCK = r"""// =====================================================================
// 5.1.1 上行 $ACK（动作完成回执）—— 把"定时开环"改成"等回执，超时兜底"
// =====================================================================
//   格式：$ACK,<seq>,<done>,<cmd>,<arg>,<dur_ms>,<dist_mm>*<xor>\n
//     seq     回显它完成的那条下行帧 seq（必需）
//     done    1=正常完成；0=被打断/超时（必需）
//     cmd/arg 它收到的指令（**可省**；解析到就拿来复核"这是不是最后一段的回执"）
//     dur_ms  实际执行时长（可省）
//     dist_mm 实测位移；**没有编码器给 -1**（可省）
//   ★ 字段数不固定：从 seq 往后顺序取，**够几个用几个**（只要前两个就能用）。
//   ★ xor 和 $STS 是**同一套**：'$' 之后到 '*' 之前逐字节异或，两位大写十六进制。
//   ★ 校验错 / 格式错的帧：丢弃、计数（bad）、打印，**绝不采信**。
//
//   为什么只加在 stsTask 里：$ACK 和 $STS 走**同一条** UART1，再开一个任务就是两个
//   读者抢同一串字节（一行被拆成两半，两边互相吃帧）。所以只在行分发处加一句
//   strncmp，解析器各自独立（统计/打印互不影响）。
//
//   ★★ 兜底是硬要求：没有 STM32 接入时板子必须照常跑（改动前就是这样跑的）。所以
//      "等回执"只在**最近 ACK_FRESH_MS 内真收到过合法 $ACK** 时才启用（运行时自适应，
//      不用编译宏 —— 现场插上/拔掉 STM32 都不用重烧），等不到就按"预期时长 +
//      ackmargin"兜底，行为和改动前**完全一样**。
struct AckShared {
  // ---- 统计 ----
  volatile uint32_t ok;        // 合法 $ACK 帧数
  volatile uint32_t bad;       // 异或校验错 / 格式错的帧数（丢弃、不采信）
  volatile uint32_t frames;    // 收到的 $ACK 行总数（含 bad）
  volatile uint32_t timeout;   // "等回执超时 → 退回定时"的次数（定时模式下每次动作 +1）
  volatile uint32_t nack;      // 收到 done=0（对面报"没做完"）的次数
  volatile uint32_t lastOkMs;  // 最近一次合法 ACK 的 millis()
  volatile int32_t  lastDist;  // 最近一次的 dist_mm（-1 = 没给/没编码器）
  volatile bool     have;      // 收到过合法 ACK
  // ---- 一次动作的"等回执"闸门：planExecStep 开，stsTask 命中后置 hit ----
  volatile bool     armed;
  volatile uint32_t armMs;     // 动作发出时刻
  volatile uint32_t expectMs;  // 预期时长（算提前量/超时用）
  volatile uint16_t armSeq;    // 动作发出时的最后 seq（回执 seq 比它新 = 对得上）
  volatile int8_t   expCmd;    // 本次动作**最后一段**的指令编号（-1 = 没有段）
  volatile int8_t   expArg;
  volatile bool     hit;       // 收到匹配的回执
  volatile int8_t   hitDone;
  volatile uint16_t hitSeq;
  volatile int32_t  hitDist;
  volatile uint32_t hitDur;
  volatile uint32_t hitMs;
};
static AckShared g_ack;
static char g_ackLast[80];        // 最近一帧原文（stat 用；只由解析方写）
static int  g_ackModeShown = -1;  // 已经打印过的流程模式（-1 = 还没打印过）

// 证据环：解析在 stsTask(core 0)，落盘在主循环（SD/LittleFS 的句柄只由主循环碰）
struct AckEv {
  uint32_t tMs; uint16_t seq; int8_t done; uint8_t cmd; int8_t arg;
  uint32_t durMs; int32_t distMm; uint8_t timeout;
};
#define ACK_RING 16
static volatile AckEv g_ackRing[ACK_RING];
static volatile uint8_t g_ackHead = 0, g_ackTail = 0;

static void ackStateInit() {
  g_ack.lastDist = -1;
  g_ack.expCmd   = -1;
}

// cmd 字段：既认字母（F/L/R/S/B/E）也认编号（0..5），认不出来就当"没给"
static bool ackCmdFromToken(const char *t, int8_t *out) {
  if (!t || !t[0]) return false;
  if (t[1] == 0) {
    switch (t[0]) {
      case 'F': *out = 0; return true;
      case 'L': *out = 1; return true;
      case 'R': *out = 2; return true;
      case 'S': *out = 3; return true;
      case 'B': *out = 4; return true;
      case 'E': *out = 5; return true;
      default: break;
    }
    if (t[0] >= '0' && t[0] <= '5') { *out = (int8_t)(t[0] - '0'); return true; }
    return false;
  }
  if (t[0] >= '0' && t[0] <= '9') {
    const long v = strtol(t, nullptr, 10);
    if (v >= 0 && v <= 5) { *out = (int8_t)v; return true; }
  }
  return false;
}

// 解析一行 $ACK（不含 \r\n）。返回 1=合法 2=异或错 3=格式错
static int ackParseLine(const char *line, bool injected) {
  const char *inj = injected ? "（注入）" : "";
  if (!line || line[0] != '$') { g_ack.bad++; return 3; }
  const char *star = strchr(line, '*');
  if (!star || star[1] == 0 || star[2] == 0) {
    g_ack.bad++;
    Serial.printf("[ack] ✗ 少了帧尾 *XX（整帧丢弃、不采信）%s\n", inj);
    return 3;
  }
  // ---- xor：与 $STS 同一套（'$' 后到 '*' 前逐字节异或）----
  unsigned x = 0;
  for (const char *p = line + 1; p < star; ++p) x ^= (uint8_t)(*p);
  char hx[3] = {star[1], star[2], 0};
  const unsigned got = (unsigned)strtoul(hx, nullptr, 16);
  if (got != x) {
    g_ack.bad++;
    Serial.printf("[ack] ✗ 异或校验错：帧内 0x%02X，帧尾 0x%02X（bad 帧丢弃、不采信）%s\n",
                  x, got, inj);
    return 2;
  }
  if (strncmp(line, "$ACK,", 5) != 0) { g_ack.bad++; return 3; }
  // ---- 字段数不固定：顺序取，够几个用几个 ----
  const size_t blen = (size_t)(star - (line + 5));
  if (blen == 0 || blen >= 96) {
    g_ack.bad++;
    Serial.printf("[ack] ✗ 字段区长度 %u 不合法（丢弃）%s\n", (unsigned)blen, inj);
    return 3;
  }
  char body[96];
  memcpy(body, line + 5, blen);
  body[blen] = 0;
  char *fields[8];
  int nf = 0;
  {
    char *sv = nullptr;
    for (char *t = strtok_r(body, ",", &sv); t && nf < 8; t = strtok_r(nullptr, ",", &sv))
      fields[nf++] = t;
  }
  if (nf < 2) {
    g_ack.bad++;
    Serial.printf("[ack] ✗ 字段不够（%d 个，至少要 seq,done）%s\n", nf, inj);
    return 3;
  }
  const long seq  = strtol(fields[0], nullptr, 10);
  const long done = strtol(fields[1], nullptr, 10);
  if (seq < 0 || seq > 65535 || done < 0 || done > 1) {
    g_ack.bad++;
    Serial.printf("[ack] ✗ seq=%ld done=%ld 不合法（丢弃）%s\n", seq, done, inj);
    return 3;
  }
  int8_t   cmd = -1, arg = 0;
  bool     hasCmd = false, hasDur = false, hasDist = false;
  uint32_t dur  = 0;
  int32_t  dist = -1;
  if (nf >= 3) hasCmd = ackCmdFromToken(fields[2], &cmd);
  if (nf >= 4 && fields[3][0]) arg = (int8_t)strtol(fields[3], nullptr, 10);
  if (nf >= 5 && fields[4][0]) { dur = (uint32_t)strtoul(fields[4], nullptr, 10); hasDur = true; }
  if (nf >= 6 && fields[5][0]) { dist = (int32_t)strtol(fields[5], nullptr, 10); hasDist = true; }
  // ---- 统计 ----
  g_ack.ok++;
  g_ack.frames++;
  g_ack.lastOkMs = millis();
  g_ack.lastDist = dist;
  g_ack.have     = true;
  snprintf(g_ackLast, sizeof(g_ackLast), "%s", line);
  {
    char bd[16], bdst[16];
    if (hasDur) snprintf(bd, sizeof(bd), "%lu", (unsigned long)dur);
    else        snprintf(bd, sizeof(bd), "-");
    if (hasDist) snprintf(bdst, sizeof(bdst), "%ld", (long)dist);
    else         snprintf(bdst, sizeof(bdst), "-");
    Serial.printf("[ack] seq=%ld done=%ld cmd=%s arg=%d dur=%s dist=%s（字段 %d 个%s）\n",
                  seq, done, hasCmd ? cmdName((int)cmd) : "-", (int)(hasCmd ? arg : 0),
                  bd, bdst, nf, inj);
  }
  // ---- 证据：塞环，主循环写 ack_*.jsonl（文件句柄只由主循环碰）----
  {
    const uint8_t nh = (uint8_t)((g_ackHead + 1) & (ACK_RING - 1));
    if (nh != g_ackTail) {
      int32_t dt = (int32_t)(millis() - g_runStartMs);
      if (dt < 0) dt = 0;
      g_ackRing[g_ackHead].tMs     = (uint32_t)dt;
      g_ackRing[g_ackHead].seq     = (uint16_t)seq;
      g_ackRing[g_ackHead].done    = (int8_t)done;
      g_ackRing[g_ackHead].cmd     = (uint8_t)(hasCmd ? cmd : 0xFF);
      g_ackRing[g_ackHead].arg     = (int8_t)(hasCmd ? arg : 0);
      g_ackRing[g_ackHead].durMs   = dur;
      g_ackRing[g_ackHead].distMm  = dist;
      g_ackRing[g_ackHead].timeout = 0;
      g_ackHead = nh;
    }
  }
  // ---- 这条回执是不是"我这次动作"的？----
  //   ① 回执 seq 比发令时新 → 对得上；或 ② done=1 的任意 ACK（seq 对不上也认，
  //      协议允许对面不回显 / 重排 seq）；
  //   ③ **只要带了 cmd，就必须等于本次动作最后一段的指令** —— 否则中间段的 ACK
  //      会被误当成"整段动作做完了"，车还在走就去拍下一张（这条是硬保护）。
  if (g_ack.armed && !g_ack.hit) {
    const bool newer = ((int16_t)((uint16_t)seq - g_ack.armSeq) > 0);
    const bool cmdOk = !hasCmd || (g_ack.expCmd < 0) || (cmd == g_ack.expCmd);
    if (!cmdOk) {
      Serial.printf("[ack] （这是中间段的回执 cmd=%s，本次动作最后一段是 %s → 不算完成）\n",
                    cmdName((int)cmd),
                    (g_ack.expCmd < 0) ? "-" : cmdName((int)g_ack.expCmd));
    } else if (newer || done == 1) {
      g_ack.hitDone = (int8_t)done;
      g_ack.hitSeq  = (uint16_t)seq;
      g_ack.hitDist = dist;
      g_ack.hitDur  = dur;
      g_ack.hitMs   = millis();
      g_ack.hit     = true;
    }
  }
  return 1;
}

// ---- 自适应：最近 ACK_FRESH_MS 内有合法 ACK → "等回执"，否则 → "定时" ----
static bool ackModeOn(uint32_t now) {
  if (g_pp.ackauto == 0) return false;                          // set ackauto 0 = 强制定时
  return g_ack.have && (uint32_t)(now - g_ack.lastOkMs) <= (uint32_t)ACK_FRESH_MS;
}
static const char *ackModeName(uint32_t now) { return ackModeOn(now) ? "ack" : "timer"; }

// 启动时打一行 + 每次模式切换打一行（要求：运行时自适应，不用编译宏切换）
static void ackModeLog(uint32_t now, const char *why) {
  const int m    = ackModeOn(now) ? 1 : 0;
  const int prev = g_ackModeShown;
  if (m == prev) return;
  g_ackModeShown = m;
  if (prev < 0) {
    Serial.printf("[ack] 流程模式 = %s：%s（ackauto=%d 新鲜窗口 %dms 超时余量 %dms）\n",
                  m ? "ack" : "timer",
                  m ? "最近 3 s 内有合法 $ACK → S_EXEC/S_EXEC2 等回执"
                    : "还没收到合法 $ACK → 等于原来的定时行为",
                  g_pp.ackauto, ACK_FRESH_MS, g_pp.ackmargin);
  } else {
    Serial.printf("[ack] 模式切换 %s → %s（%s；最近 ACK 距今 %ldms）\n",
                  prev ? "ack" : "timer", m ? "ack" : "timer", why ? why : "-",
                  g_ack.have ? (long)(int32_t)(now - g_ack.lastOkMs) : -1L);
  }
}

// 写一行 ack 证据。**只由主循环调**（SD/LittleFS 的句柄不能跨任务用）
static void ackEvWrite(uint32_t tMs, uint16_t seq, int8_t done, uint8_t cmd, int8_t arg,
                       uint32_t durMs, int32_t distMm, bool timeout) {
  if (!g_evidenceOpen || !g_ackFh) return;
  g_ackFh.printf("{\"t\":%lu,\"seq\":%u,\"done\":%d,\"cmd\":\"%s\",\"arg\":%d,"
                 "\"dur_ms\":%lu,\"dist_mm\":%ld,\"mode\":\"%s\"}\n",
                 (unsigned long)tMs, (unsigned)seq, (int)done,
                 (cmd <= 5) ? cmdName((int)cmd) : "-", (int)arg,
                 (unsigned long)durMs, (long)distMm, timeout ? "timeout" : "ack");
  static uint8_t n = 0;
  if (++n >= 3) { n = 0; g_ackFh.flush(); }   // 每条都 flush 会拖帧率；3 条落一次
}

// 主循环每圈调：把 stsTask 收进环的 ACK 写成 ack_<run>.jsonl（和 run_/cmd_ 同一轮）
void drainAckEvidence() {
  while (g_ackTail != g_ackHead) {
    const uint8_t t = g_ackTail;
    const uint32_t tMs   = g_ackRing[t].tMs;
    const uint16_t seq   = g_ackRing[t].seq;
    const int8_t   done  = g_ackRing[t].done;
    const uint8_t  cmd   = g_ackRing[t].cmd;
    const int8_t   arg   = g_ackRing[t].arg;
    const uint32_t durMs = g_ackRing[t].durMs;
    const int32_t  dist  = g_ackRing[t].distMm;
    g_ackTail = (uint8_t)((t + 1) & (ACK_RING - 1));
    ackEvWrite(tMs, seq, done, cmd, arg, durMs, dist, false);
  }
  if (g_ackFlushReq) {              // 收尾 E 帧已发 → 把 ack_*.jsonl flush/收口
    g_ackFlushReq = false;
    if (g_ackFh) g_ackFh.flush();
  }
  ackModeLog(millis(), "自适应");
}
"""

# =====================================================================
# ④ planExecStep：开闸（记最后一段的 cmd/arg）
# =====================================================================
ACK_ARM = r"""    // ★ 开"等回执"闸门：只有**最后一段**的回执才算"整段动作做完了"
    //   （中间段的 ACK 不能提前放行 —— 车还在走，去拍下一张就是假证据）
    {
      int last = -1;
      for (int i = 0; i < g_pl.nseg; ++i)
        if (g_pl.segMs[i] >= 20) last = i;
      g_ack.armSeq   = g_txSeqLast;
      g_ack.armMs    = now;
      g_ack.expectMs = (uint32_t)g_pl.durMs;
      g_ack.expCmd   = (last >= 0) ? (int8_t)g_pl.segCmd[last] : (int8_t)-1;
      g_ack.expArg   = (last >= 0) ? (int8_t)g_pl.segArg[last] : (int8_t)0;
      g_ack.hit      = false;
      g_ack.armed    = true;
    }
    Serial.printf("[ack] 本次动作 armed：最后一段 %s%d、预期 %lums、seq>%u；模式=%s"
                  "（等回执 / 兜底 = 预期+%dms）\n",
                  (g_ack.expCmd < 0) ? "-" : cmdName((int)g_ack.expCmd), (int)g_ack.expArg,
                  (unsigned long)g_ack.expectMs, (unsigned)g_ack.armSeq,
                  ackModeName(now), (int)g_pp.ackmargin);
"""

# =====================================================================
# ⑤ planExecStep：等回执 / 超时兜底（替换原来的"只看 tMotionEnd"）
# =====================================================================
ACK_WAIT = r"""  // ---- 动作已发出：先看"这次动作"的回执 ----
  if (g_ack.hit) {
    const bool     done1 = (g_ack.hitDone == 1);
    const uint32_t used  = (uint32_t)(g_ack.hitMs - g_ack.armMs);
    const int32_t  early = (int32_t)g_ack.expectMs - (int32_t)used;
    const uint16_t hseq  = g_ack.hitSeq;
    const int32_t  hdist = g_ack.hitDist;
    g_ack.armed = false;
    g_ack.hit   = false;
    planStopMotion();                              // 动作后强制 S
    if (done1) {
      Serial.printf("[ack] ✓ 收到 done=1（seq=%u）：动作用时 %lums，定时预期 %lums → "
                    "提前 %ldms 进 %s（dist=%ldmm）\n",
                    (unsigned)hseq, (unsigned long)used, (unsigned long)g_ack.expectMs,
                    (long)early, phaseName(nextPhase), (long)hdist);
      planGo(nextPhase, "ack_done", 0.0f);
    } else {
      g_ack.nack++;
      Serial.printf("[ack] ✗ 收到 done=0（seq=%u，用时 %lums，dist=%ldmm）→ 按动作失败处理："
                    "照常进 %s，由那张照片判（S_VERIFY 会重规划或判 S_FAIL）nack=%lu\n",
                    (unsigned)hseq, (unsigned long)used, (long)hdist,
                    phaseName(nextPhase), (unsigned long)g_ack.nack);
      planGo(nextPhase, "ack_done0", 0.0f);
    }
    return;
  }
  // ---- 没有回执：定时 / 兜底 ----
  //   定时模式（最近没有合法 ACK）= 改动前的行为：到 tMotionEnd 就走。
  //   等回执模式 = 再多等 ackmargin，等不到就**照定时方式继续**（硬要求：不能卡死）。
  const bool     ackMode  = ackModeOn(now);
  const uint32_t margin   = ackMode ? (uint32_t)(g_pp.ackmargin > 0 ? g_pp.ackmargin : 0) : 0;
  const uint32_t deadline = g_pl.tMotionEnd + margin;
  if ((int32_t)(now - deadline) < 0) return;       // 还没到点
  {
    const uint32_t used = (uint32_t)(now - g_ack.armMs);
    const int8_t   ec   = g_ack.expCmd;
    const int8_t   ea   = g_ack.expArg;
    g_ack.armed = false;
    g_ack.hit   = false;
    g_ack.timeout++;
    // 超时兜底也记一条证据（mode:"timeout"）——这样能看出哪几次没等到回执
    int32_t dt = (int32_t)(millis() - g_runStartMs);
    if (dt < 0) dt = 0;
    ackEvWrite((uint32_t)dt, g_ack.armSeq, -1, (uint8_t)(ec < 0 ? 0xFF : ec), ea,
               (uint32_t)g_pl.durMs, -1, true);
    planStopMotion();                              // 走完立刻停（动作后强制 S）
    Serial.printf("[ack] ⏱ 没等到回执（%s）：预期 %lums%s，等到 %lums 兜底 → "
                  "照定时方式继续 %s（timeout=%lu）\n",
                  ackMode ? "等回执模式" : "定时模式", (unsigned long)g_pl.durMs,
                  ackMode ? "（+余量）" : "", (unsigned long)used, phaseName(nextPhase),
                  (unsigned long)g_ack.timeout);
    planGo(nextPhase, ackMode ? "ack_timeout" : nextReason, 0.0f);
  }
"""

STS_DISPATCH = r"""        if (n > 0) {
          line[n] = 0;
          // ★ 同一条 UART、同一个任务：$ACK 和 $STS 各走各的解析器（§5.1.1）
          if (strncmp(line, "$ACK,", 5) == 0) ackParseLine(line, false);
          else                                stsParseLine(line, false);
          n = 0;
        }"""

STAT_ACK = r"""    // 动作完成回执（$ACK）：ok/bad/timeout/last_dist/mode 一行看全（验收要求这五项）
    Serial.printf("[stat] ack ok=%lu bad=%lu timeout=%lu last_dist=%ld mode=%s\n",
                  (unsigned long)g_ack.ok, (unsigned long)g_ack.bad,
                  (unsigned long)g_ack.timeout, (long)g_ack.lastDist,
                  ackModeName(millis()));
    Serial.printf("[stat] ackx rx=%lu nack=%lu armed=%d seq=%u expect=%s%d "
                  "ackmargin=%d ackauto=%d\n",
                  (unsigned long)g_ack.frames, (unsigned long)g_ack.nack,
                  g_ack.armed ? 1 : 0, (unsigned)g_ack.armSeq,
                  (g_ack.expCmd < 0) ? "-" : cmdName((int)g_ack.expCmd), (int)g_ack.expArg,
                  g_pp.ackmargin, g_pp.ackauto);"""

ACK_CMD = r"""  } else if (line == "ack" || line.startsWith("ack ")) {
    // ack                → 打印 $ACK 统计（ok/bad/timeout/last_dist/mode）
    // ack inject <帧>    → 把一行 $ACK **走同一个解析器**（没有 STM32 硬件时验流程用）
    String a = line.substring(3);
    a.trim();
    if (a.startsWith("inject ")) {
      String s = a.substring(7);
      s.trim();
      Serial.printf("[ack] 注入（测试，不是真 STM32 发来的）：%s\n", s.c_str());
      const int rc = ackParseLine(s.c_str(), true);
      Serial.printf("[ack] 解析结果 rc=%d（1=合法 2=异或错 3=格式错）\n", rc);
    } else {
      Serial.printf("[ack] have=%d ok=%lu bad=%lu rx=%lu timeout=%lu nack=%lu "
                    "last_dist=%ld 距今=%ldms mode=%s ackauto=%d ackmargin=%d\n",
                    g_ack.have ? 1 : 0, (unsigned long)g_ack.ok,
                    (unsigned long)g_ack.bad, (unsigned long)g_ack.frames,
                    (unsigned long)g_ack.timeout, (unsigned long)g_ack.nack,
                    (long)g_ack.lastDist,
                    g_ack.have ? (long)(int32_t)(millis() - g_ack.lastOkMs) : -1L,
                    ackModeName(millis()), g_pp.ackauto, g_pp.ackmargin);
      if (g_ack.have) Serial.printf("[ack] last=%s\n", g_ackLast);
      Serial.printf("[ack] 用法：ack | ack inject $ACK,225,1,F,40,2530,-1*XX\n");
    }"""

SETUP_MODE = r"""  // ---- 动作完成回执：启动时打一行当前模式（运行时自适应，不用编译宏切）----
  ackModeLog(millis(), "启动：还没收到过 $ACK");
  Serial.printf("[ack] ackmargin=%dms ackauto=%d（%s） 证据：%s/logs/ack_NNN.jsonl"
                "（超时兜底记 mode:timeout）\n",
                g_pp.ackmargin, g_pp.ackauto,
                g_pp.ackauto ? "自适应：最近 3 s 内有合法 $ACK 就等回执"
                             : "强制定时模式",
                evRoot());"""


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args(argv)

    raw = INO.read_bytes()
    text = raw.decode("utf-8", "strict")
    crlf = text.count("\r\n")
    if crlf == 0 or crlf != text.count("\n"):
        raise SystemExit("[ack] ✗ 这个文件不是纯 CRLF，先别动")
    lines = text.split("\r\n")          # 最后一个是空串（文件以 CRLF 结尾）

    def find(pat: str, what: str) -> int:
        hits = [i for i, ln in enumerate(lines) if pat in ln]
        if len(hits) != 1:
            raise SystemExit(f"[ack] ✗ 锚点 {what!r} 命中 {len(hits)} 次（必须恰好 1 次）：{pat!r}")
        return hits[0]

    def block(s: str, where: str) -> list[str]:
        out = s.split("\n")
        if out and out[-1] == "":
            out.pop()
        for ln in out:
            if "\r" in ln:
                raise SystemExit(f"[ack] ✗ {where} 里有 CR")
        return out

    ops = []          # (index, kind, payload)

    def ins_after(pat, text_block, what, nblank=0):
        i = find(pat, what)
        ops.append((i, "after", block(text_block, what) + [""] * nblank))

    def ins_before(pat, text_block, what):
        i = find(pat, what)
        ops.append((i, "before", block(text_block, what)))

    def repl_line(pat, text_block, what):
        i = find(pat, what)
        ops.append((i, "line", block(text_block, what)))

    def repl_range(start_pat, end_pat, text_block, what):
        i = find(start_pat, what + ".start")
        j = find(end_pat, what + ".end")
        if j < i:
            raise SystemExit(f"[ack] ✗ {what} 起止顺序反了")
        ops.append((i, "range", (j, block(text_block, what))))

    # ---- ① 宏 ----
    i = find("#define E_PRE_STOP_MS", "E_PRE_STOP_MS")
    ops.append((i, "after", [""] + block(
        "// ---- 动作完成回执 $ACK（§5.1.1）：把\"定时开环\"改成\"等回执，超时兜底\" ----\n"
        "// 改动前：S_EXEC/S_EXEC2 只是\"发动作 → 按算好的时长等 → 发 S → 拍下一张\"，\n"
        "// **根本不知道 STM32 到底做完了没有**。有 $ACK 就按回执走，没有就退回原来的定时行为。\n"
        + ACK_DEFINES, "ACK defines")))

    # ---- ② PlanParams ----
    ins_after("  float vfrac;", ACK_PARAMS, "PlanParams")

    # ---- ③ 初始化/默认值/打印/赋值/存盘 ----
    i = find("40, TS_REV_MAX_DEF, TS_VFRAC_DEF};", "g_pp initializer")
    lines[i] = lines[i].replace("40, TS_REV_MAX_DEF, TS_VFRAC_DEF};",
                                "40, TS_REV_MAX_DEF, TS_VFRAC_DEF, ACK_MARGIN_DEF, 1};")
    if "ACK_MARGIN_DEF, 1}" not in lines[i]:
        raise SystemExit("[ack] ✗ g_pp 初始化表没改上")

    ins_after("g_pp.vfrac = TS_VFRAC_DEF;", "  g_pp.ackmargin = ACK_MARGIN_DEF;\n"
              "  g_pp.ackauto   = 1;                 // 1=自适应（默认）0=强制定时", "defaults")

    ins_after("(double)g_pp.revmax, (double)g_pp.vfrac);",
              "  Serial.printf(\"%s ack ackmargin=%d ackauto=%d（0=强制定时 1=自适应）\\n\",\n"
              "                tag, g_pp.ackmargin, g_pp.ackauto);", "planPrintParams")

    ins_after("  if (!strcmp(k, \"vfrac\"))   { if (v >= 0.05f && v <= 1.0f)     { g_pp.vfrac = v; return 0; } return 2; }",
              "  // ---- 动作完成回执（$ACK 驱动的流程，§5.1.1）----\n"
              "  if (!strcmp(k, \"ackmargin\")) { if (v >= 0.0f && v <= 10000.0f) { g_pp.ackmargin = (int)lroundf(v); return 0; } return 2; }\n"
              "  if (!strcmp(k, \"ackauto\"))   { if (v >= 0.0f && v <= 1.0f)     { g_pp.ackauto = (int)lroundf(v); return 0; } return 2; }",
              "planParamApply")

    i = find("  char buf[640];", "planParamsSave buf")
    lines[i] = lines[i].replace("char buf[640];", "char buf[800];")

    ins_after("\"tspitch %.4f\\nubias %.4f\\nuseyolo %d\\nrarg %d\\nrevmax %.1f\\nvfrac %.3f\\n\",",
              "      \"ackmargin %d\\nackauto %d\\n\",", "planParamsSave fmt")

    i = find("      (double)g_pp.vfrac);", "planParamsSave args")
    lines[i] = lines[i].replace("(double)g_pp.vfrac);",
                                "(double)g_pp.vfrac, g_pp.ackmargin, g_pp.ackauto);")

    i = find("\"rarg|revmax> <值>\\n\"", "set usage")
    lines[i] = lines[i].replace("\"rarg|revmax> <值>\\n\"", "\"rarg|revmax|ackmargin|ackauto> <值>\\n\"")

    i = find("\"ytarget_y tspitch ubias useyolo rarg revmax）\\n\", k.c_str());", "set NG usage")
    lines[i] = lines[i].replace("tspitch ubias useyolo rarg revmax）",
                                "tspitch ubias useyolo rarg revmax ackmargin ackauto）")

    # ---- ④ 证据文件句柄 ----
    repl_line("File   g_logFh, g_cmdFh;",
              "File   g_logFh, g_cmdFh, g_ackFh;   // ack_*.jsonl 和 run_/cmd_ 同一轮（§5.1.1）\n"
              "// $ACK 证据：cmdTask(core 0) 发完 E 帧置位 → 主循环 flush\n"
              "// （文件句柄只由主循环碰：SD/LittleFS 并发写会写坏，见 §6）\n"
              "volatile bool g_ackFlushReq = false;", "g_logFh")

    ins_after("volatile uint8_t g_cmdHead = 0, g_cmdTail = 0;",
              "// 最后一条**已发出**下行帧的 seq：$ACK 的匹配基准（回执 seq 比它新 = 这条动作之后的帧）\n"
              "volatile uint16_t g_txSeqLast = 0;", "g_cmdHead")

    ins_after("Serial1.printf(\"%s*%02X\\n\", body, x);",
              "    g_txSeqLast = (uint16_t)(seq - 1);                       // $ACK 匹配基准（§5.1.1）",
              "cmdTask send")

    ins_after("g_txEndPhase = 3;",
              "      g_ackFlushReq = true;         // 收尾：让主循环把 ack_*.jsonl 收口（§5.1.1）",
              "cmdTask E")

    # ---- ⑤ §5.1.1 整块 + stsTask 分发 ----
    ins_before("static void stsTask(void *arg) {", ACK_BLOCK, "§5.1.1")
    repl_line("if (n > 0) { line[n] = 0; stsParseLine(line, false); n = 0; }",
              STS_DISPATCH, "stsTask dispatch")

    # ---- ⑥ 证据开关/关闭 ----
    i = find("  snprintf(p, sizeof(p), \"%s/logs/cmd_%03d.jsonl\", evRoot(), g_runIndex);",
             "evidenceOpen cmd")
    ops.append((i, "after", block(
        "  snprintf(p, sizeof(p), \"%s/logs/ack_%03d.jsonl\", evRoot(), g_runIndex);\n"
        "  g_ackFh = evOpen(p, true);", "evidenceOpen ack")))

    ins_after("  if (g_cmdFh) g_cmdFh.close();",
              "  if (g_ackFh) { g_ackFh.flush(); g_ackFh.close(); }", "evidenceClose")

    # ---- ⑦ planStopMotion 关闸 ----
    ins_after("  g_motionArmed = false;",
              "  g_ack.armed   = false;   // $ACK 只认\"正在等的那一次动作\"（§5.1.1）",
              "planStopMotion")

    # ---- ⑧ planExecStep ----
    ins_before("    Serial.printf(\"[plan] m3 ACT %d 段：\", g_pl.nseg);", ACK_ARM, "planExecStep arm")
    repl_range("if ((int32_t)(now - g_pl.tMotionEnd) < 0) return;   // 还在走",
               "planGo(nextPhase, nextReason, 0.0f);",
               ACK_WAIT, "planExecStep wait")

    # ---- ⑨ stat ----
    ins_after("(unsigned long)g_sts.xerr, g_sts.have ? \"\" : \"（还没收到过 $STS）\");",
              STAT_ACK, "stat sts")

    # ---- ⑩ ack 命令 ----
    ins_before("  } else if (line == \"sts\" || line.startsWith(\"sts \")) {", ACK_CMD, "ack cmd")

    # ---- ⑪ loop / setup ----
    ins_after("  drainCmdEvidence();",
              "  drainAckEvidence();              // $ACK 证据落盘 + 模式切换打印（§5.1.1）",
              "loop drain")
    ins_after("Serial.println(\"\\n=== zone2_nav 启动（规则 V1.3 · 板端 YOLO 版）===\");",
              "  ackStateInit();               // $ACK 状态复位（lastDist/expCmd 的 -1 哨兵）",
              "setup init")
    ins_after("\"stat 看全部 | tx 0 关指令流回显\");", SETUP_MODE, "setup mode")

    # ---- 应用（按行号从后往前，保证下标不失效）----
    ops.sort(key=lambda o: (-o[0], o[1]))
    for idx, kind, payload in ops:
        if kind == "after":
            lines[idx + 1:idx + 1] = payload
        elif kind == "before":
            lines[idx:idx] = payload
        elif kind == "line":
            lines[idx:idx + 1] = payload
        elif kind == "range":
            j, payload2 = payload
            lines[idx:j + 1] = payload2
        else:
            raise SystemExit(f"[ack] ✗ 未知 op {kind}")

    out = "\r\n".join(lines)
    print(f"[ack] ✓ 共 {len(ops)} 处改动，{len(raw)} → {len(out.encode('utf-8'))} B")
    if args.check:
        print("[ack] --check 通过，未写文件")
        return 0

    bak = INO.with_suffix(".ino.bak_before_ack")
    if not bak.exists():
        shutil.copy2(INO, bak)
        print(f"[ack] 备份 → {bak}")
    else:
        print(f"[ack] 备份已存在（不动它）→ {bak}")
    INO.write_bytes(out.encode("utf-8"))
    print(f"[ack] 写入 → {INO}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
