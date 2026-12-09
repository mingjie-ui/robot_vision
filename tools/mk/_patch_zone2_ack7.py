#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""_patch_zone2_ack7.py —— 接住电控"800 条执行证据一次性回传"（边收边原样落盘）

新事实（电控侧）：STM32 板上有 **800 条执行证据缓存**，动作结束后**一次性回传**；
现场计划"收到第一条就开始拍照+推理 2.5 s"，后面 799 条继续传。
115200 下 2.5 s ≈ 28.8 KB；每条 30 B 时 800 条 = 24 KB ≈ 2.1 s（刚够）。

这一版做四件事：
  ① UART1 **RX 环缓冲开大**（`Serial1.setRxBufferSize()` 必须在 begin 之前）：
     数值来自 `set rxbuf <KB>`（默认 16 KB），开机打印请求值和来源。
  ② 上行帧**按原文落盘**：stsTask 收字节 → 拼行 → 校验/解析 → 把**原文**塞进证据环
     （PSRAM 1024 条）→ 主循环每圈写 `ack_<run>.jsonl`，**每 32 行 flush 一次**。
     parsed=false 的（xor 错/格式错/字段不够/超长/未知类型）也存，带 why。
  ③ 触发改成 `set acktrig <any|ack>`（默认 any）：any = 收到**任意一条合法 $ACK**
     就把"对面已空闲"判定成立 → 立刻拍下一张；ack = 仍只认 done=1。
  ④ 溢出可观测：`stat` 里 rx/drop/trunc，每轮结束一行
     `[ack] 本轮收到 N 条 parsed=.. bad=.. 溢出=..`，收明显少于 800 条会告警。

台架钩子（只给验收用，注释写明）：
  `ack blast <n>`    —— UART1 打成本地环回，起一次性任务把 n 条合成 $ACK 真写进 TX，
                        从 RX 回来：环缓冲→stsTask→证据环→文件 整条链路真走一遍。
  `ack fillsync <n>` —— 主循环直接灌 n 行且不抽，把"环满丢弃"计数打出来。

用法：python tools\\mk\\_patch_zone2_ack7.py [--check]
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
# 新的 §5.1.1 整块（含 stsTask + 台架钩子）
# =====================================================================
NEW_BLOCK = r"""// =====================================================================
// 5.1.1 上行 $ACK / $STS —— 执行证据"边收边原样落盘" + 回执驱动流程
// =====================================================================
//   $ACK,<seq>,<done>,<cmd>,<arg>,<dur_ms>,<dist_mm>*<xor>\n
//   $STS,<seq>,<online>,<fault>,<ok>,<bad>,<drop>*<xor>\n
//   xor 与下行帧同一套：'$' 之后到 '*' 之前逐字节异或，两位大写十六进制。
//
// ★★ 2026-12 电控侧的事实（这一版就是为它改的）：STM32 板上有 **800 条执行证据缓存**，
//    动作结束后**一次性回传**；现场计划是"收到第一条就开始拍照+推理（2.5 s），这期间
//    不发下行，后面 799 条继续传"。115200 下 2.5 s ≈ 28.8 KB；每条 30 B 时 800 条
//    = 24 KB ≈ 2.1 s（刚够）。由此有三条硬要求：
//      ① **UART1 的 RX 环缓冲必须开大**（默认只有几百字节，24 KB 砸进来会被 ISR 无声丢掉，
//         丢了是不可恢复的）→ setup() 里 `Serial1.setRxBufferSize()`，参数 `set rxbuf <KB>`；
//      ② 上行帧必须**按原文落盘**（800 条里可能有我们还不认识的字段，先存原样事后分析），
//         而写文件**不能阻塞主循环**（主循环正卡在 1.9 s 的推理里，根本没空抽串口）；
//      ③ 触发拍照不能只认 done=1 —— "收到帧"本身已经证明对面空闲、正在吐数据。
//
//   分工（和 §6 的"SD/LittleFS 只由主循环碰"一致，绝不两个任务写同一个文件）：
//     stsTask(core 0)：收字节 → 拼行 → 校验/解析 → 把**原文**塞进证据环（PSRAM 1024 条）
//     主循环：每圈 drainAckEvidence() 把环里的行写进 ack_<run>.jsonl，每 32 行 flush 一次
//   1024 条 > 800 条，所以主循环卡在推理里 2.5 s 也不会丢行；真丢了会进 `drop` 计数。
//
//   ★ 触发模式（set acktrig any|ack，默认 any）只对 **$ACK** 生效：$STS 是 2 Hz 心跳，
//     如果它也能触发，真机上动作刚开始 0~500 ms 就被心跳点着、车会提前停 —— 那不是
//     "对面空闲"，那是"对面在报心跳"。这一点在报告里写明了。
#define ACK_RAW_MAX 96        // 一行原文最长（实测 $ACK 26~50 B；超长整行丢弃并记 trunc）

struct AckShared {
  // ---- 统计（stsTask 写、主循环/stat 读）----
  volatile uint32_t ok;        // 解析成功的上行帧
  volatile uint32_t bad;       // 校验错 / 格式错 / 字段不够
  volatile uint32_t unknown;   // $ 开头但不是 $ACK/$STS（先原样存，parsed=false）
  volatile uint32_t trunc;     // 超长行（行缓冲装不下）
  volatile uint32_t drops;     // **证据环满**丢掉的条数（溢出可观测）
  volatile uint32_t bytes;     // 上行字节数（给"每条平均多少字节"用）
  volatile uint32_t frames;    // 收到的上行帧总行数
  volatile uint32_t timeout;   // "等回执超时 → 退回定时"的次数
  volatile uint32_t nack;      // 收到 done=0 的次数
  volatile uint32_t lastOkMs;  // 最近一次合法 ACK 的 millis()
  volatile int32_t  lastDist;  // 最近一次的 dist_mm（-1 = 没给/没编码器）
  volatile bool     have;
  // ---- 一次动作的"等回执"闸门：planExecStep 开，stsTask 命中后置 hit ----
  volatile bool     armed;
  volatile uint32_t armMs;
  volatile uint32_t expectMs;
  volatile uint16_t armSeq;
  volatile int8_t   expCmd;
  volatile int8_t   expArg;
  volatile bool     hit;
  volatile int8_t   hitKind;   // 0=any（收到任意上行帧）1=done=1 2=done=0
  volatile int8_t   hitDone;
  volatile uint16_t hitSeq;
  volatile int32_t  hitDist;
  volatile uint32_t hitDur;
  volatile uint32_t hitMs;
};
static AckShared g_ack;
static char g_ackLast[ACK_RAW_MAX + 8];   // 最近一帧原文（stat/ack 用）
static int  g_ackModeShown = -1;          // 已打印过的流程模式

// ---- 证据环：stsTask 单生产者、主循环单消费者（和 cmdRing 同一个套路）----
struct AckEv {
  uint32_t tMs;        // 相对本轮开始
  uint16_t bytes;      // 这一行多少字节
  uint8_t  ok;         // 1 = parsed
  uint8_t  err;        // 失败原因（见 ackErrName）
  uint16_t seq;
  int8_t   done;       // -1 = 没解析到
  uint8_t  cmd;        // 0xFF = 没解析到
  int8_t   arg;
  uint32_t durMs;
  int32_t  distMm;
  uint8_t  mode;       // 0=ack（正常上行）1=timeout（兜底记录，没有 raw 行）
  char     raw[ACK_RAW_MAX];
};
static AckEv *g_ackRing = nullptr;
static int     g_ackRingN = 0;
static bool    g_ackRingPsram = false;
static volatile uint16_t g_ackHead = 0, g_ackTail = 0;

// 本轮开始时的计数快照（每轮结束打"本轮收到 N 条"用）
struct AckSnap {
  uint32_t ok, bad, unknown, trunc, drops, bytes, frames;
};
static AckSnap g_ackSnap;

static void ackStateInit() {
  g_ack.lastDist = -1;
  g_ack.expCmd   = -1;
  // 证据环必须能整批装下 800 条（推理期间主循环不抽）：1024 × sizeof(AckEv)
  g_ackRingN = 1024;
  g_ackRing = (AckEv *)heap_caps_malloc((size_t)sizeof(AckEv) * g_ackRingN, MALLOC_CAP_SPIRAM);
  g_ackRingPsram = (g_ackRing != nullptr);
  if (!g_ackRing) {                                  // PSRAM 不可用 → 内部 RAM 兜底
    g_ackRingN = 256;
    g_ackRing = (AckEv *)heap_caps_malloc(
        (size_t)sizeof(AckEv) * g_ackRingN, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  }
  if (!g_ackRing) {
    g_ackRingN = 0;
    Serial.println("[ack] ⚠ 证据环申请失败：上行帧只打印、不落盘");
    return;
  }
  Serial.printf("[ack] 证据环 %d 条 × %u B = %u KB（%s）；800 条突发靠它整批接住\n",
                g_ackRingN, (unsigned)sizeof(AckEv),
                (unsigned)((size_t)sizeof(AckEv) * g_ackRingN / 1024),
                g_ackRingPsram ? "PSRAM" : "内部 RAM");
}

static void ackSnapNow() {
  g_ackSnap.ok = g_ack.ok;           g_ackSnap.bad   = g_ack.bad;
  g_ackSnap.unknown = g_ack.unknown; g_ackSnap.trunc = g_ack.trunc;
  g_ackSnap.drops = g_ack.drops;     g_ackSnap.bytes = g_ack.bytes;
  g_ackSnap.frames = g_ack.frames;
}

static const char *ackErrName(uint8_t e) {
  switch (e) {
    case 0: return "ok";
    case 1: return "xor";
    case 2: return "format";
    case 3: return "fields";
    case 4: return "too_long";
    case 5: return "unknown_type";
    default: return "?";
  }
}

// 把一行**原文**塞进证据环（stsTask / 台架钩子调用；没解析成功的也塞，parsed=false）
static void ackPushRaw(const char *line, int ok, uint8_t err, uint16_t seq, int8_t done,
                       int8_t cmd, int8_t arg, uint32_t durMs, int32_t distMm,
                       uint16_t nbytes, uint8_t mode) {
  if (!g_ackRing || g_ackRingN <= 0) return;
  const uint16_t nh = (uint16_t)((g_ackHead + 1) % (uint16_t)g_ackRingN);
  if (nh == g_ackTail) {                    // 环满：丢掉并计数（溢出可观测）
    g_ack.drops++;
    return;
  }
  AckEv *e = &g_ackRing[g_ackHead];
  int32_t dt = (int32_t)(millis() - g_runStartMs);
  if (dt < 0) dt = 0;
  e->tMs    = (uint32_t)dt;
  e->bytes  = nbytes;
  e->ok     = (uint8_t)(ok ? 1 : 0);
  e->err    = err;
  e->seq    = seq;
  e->done   = done;
  e->cmd    = (uint8_t)cmd;
  e->arg    = arg;
  e->durMs  = durMs;
  e->distMm = distMm;
  e->mode   = mode;
  snprintf(e->raw, sizeof(e->raw), "%s", line ? line : "");
  g_ackHead = nh;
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
// ★ 不论成败都先把**原文**塞进证据环（失败带 why），再决定要不要当回执用。
static int ackParseLine(const char *line, bool injected) {
  const char *inj = injected ? "（注入）" : "";
  const uint16_t nb = (uint16_t)(strlen(line) + 2);
  g_ack.frames++;
  g_ack.bytes += nb;
  if (!line || line[0] != '$') {
    g_ack.bad++;
    ackPushRaw(line, 0, 2, 0, -1, -1, 0, 0, -1, nb, 0);
    return 3;
  }
  const char *star = strchr(line, '*');
  if (!star || star[1] == 0 || star[2] == 0) {
    g_ack.bad++;
    ackPushRaw(line, 0, 2, 0, -1, -1, 0, 0, -1, nb, 0);
    Serial.printf("[ack] ✗ 少了帧尾 *XX（整帧丢弃、不采信，原文已落盘）%s\n", inj);
    return 3;
  }
  // ---- xor：与 $STS 同一套（'$' 后到 '*' 前逐字节异或）----
  unsigned x = 0;
  for (const char *p = line + 1; p < star; ++p) x ^= (uint8_t)(*p);
  char hx[3] = {star[1], star[2], 0};
  const unsigned got = (unsigned)strtoul(hx, nullptr, 16);
  if (got != x) {
    g_ack.bad++;
    ackPushRaw(line, 0, 1, 0, -1, -1, 0, 0, -1, nb, 0);
    Serial.printf("[ack] ✗ 异或校验错：帧内 0x%02X，帧尾 0x%02X（bad 帧丢弃、不采信，"
                  "原文已落盘）%s\n", x, got, inj);
    return 2;
  }
  if (strncmp(line, "$ACK,", 5) != 0) {
    g_ack.bad++;
    ackPushRaw(line, 0, 5, 0, -1, -1, 0, 0, -1, nb, 0);
    return 3;
  }
  // ---- 字段数不固定：顺序取，够几个用几个 ----
  const size_t blen = (size_t)(star - (line + 5));
  if (blen == 0 || blen >= 96) {
    g_ack.bad++;
    ackPushRaw(line, 0, 3, 0, -1, -1, 0, 0, -1, nb, 0);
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
    ackPushRaw(line, 0, 3, 0, -1, -1, 0, 0, -1, nb, 0);
    Serial.printf("[ack] ✗ 字段不够（%d 个，至少要 seq,done）%s\n", nf, inj);
    return 3;
  }
  const long seq  = strtol(fields[0], nullptr, 10);
  const long done = strtol(fields[1], nullptr, 10);
  if (seq < 0 || seq > 65535 || done < 0 || done > 1) {
    g_ack.bad++;
    ackPushRaw(line, 0, 3, 0, -1, -1, 0, 0, -1, nb, 0);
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
  // ---- 统计 + 证据（**成功也存原文**）----
  g_ack.ok++;
  g_ack.lastOkMs = millis();
  g_ack.lastDist = dist;
  g_ack.have     = true;
  snprintf(g_ackLast, sizeof(g_ackLast), "%s", line);
  ackPushRaw(line, 1, 0, (uint16_t)seq, (int8_t)done, cmd, arg, dur, dist, nb, 0);
  if (injected) {                 // 800 条突发时逐条打印会把串口刷爆 → 只有注入才打
    char bd[16], bdst[16];
    if (hasDur) snprintf(bd, sizeof(bd), "%lu", (unsigned long)dur);
    else        snprintf(bd, sizeof(bd), "-");
    if (hasDist) snprintf(bdst, sizeof(bdst), "%ld", (long)dist);
    else         snprintf(bdst, sizeof(bdst), "-");
    Serial.printf("[ack] seq=%ld done=%ld cmd=%s arg=%d dur=%s dist=%s（字段 %d 个%s）\n",
                  seq, done, hasCmd ? cmdName((int)cmd) : "-", (int)(hasCmd ? arg : 0),
                  bd, bdst, nf, inj);
  }
  // ---- 这条回执是不是"我这次动作"的？----
  //   acktrig=any（默认）：**任何一条合法 $ACK** 都算"对面已空闲、在吐数据" → 立刻放行。
  //                        理由：800 条里的第一条可能只是"开始"，对方也可能不实现 done。
  //   acktrig=ack        ：仍只认 done=1（原来那套，带 cmd/seq 复核）。
  if (g_ack.armed && !g_ack.hit) {
    if (g_pp.acktrig == 0) {
      g_ack.hitKind = 0;
      g_ack.hitDone = (int8_t)done;
      g_ack.hitSeq  = (uint16_t)seq;
      g_ack.hitDist = dist;
      g_ack.hitDur  = dur;
      g_ack.hitMs   = millis();
      g_ack.hit     = true;
    } else {
      const bool newer = ((int16_t)((uint16_t)seq - g_ack.armSeq) > 0);
      const bool cmdOk = !hasCmd || (g_ack.expCmd < 0) || (cmd == g_ack.expCmd);
      if (!cmdOk) {
        Serial.printf("[ack] （这是中间段的回执 cmd=%s，本次动作最后一段是 %s → 不算完成）\n",
                      cmdName((int)cmd),
                      (g_ack.expCmd < 0) ? "-" : cmdName((int)g_ack.expCmd));
      } else if (newer || done == 1) {
        g_ack.hitKind = (int8_t)((done == 1) ? 1 : 2);
        g_ack.hitDone = (int8_t)done;
        g_ack.hitSeq  = (uint16_t)seq;
        g_ack.hitDist = dist;
        g_ack.hitDur  = dur;
        g_ack.hitMs   = millis();
        g_ack.hit     = true;
      }
    }
  }
  return 1;
}

// $ 开头但不是 $ACK / $STS 的行：认不出也**先按原文存下来**（事后分析用）
static void ackStoreUnknown(const char *line, bool injected) {
  const uint16_t nb = (uint16_t)(strlen(line) + 2);
  g_ack.frames++;
  g_ack.bytes += nb;
  g_ack.unknown++;
  ackPushRaw(line, 0, 5, 0, -1, -1, 0, 0, -1, nb, 0);
  if (injected) Serial.printf("[ack] （未知上行帧，原文已落盘）%s\n", line);
}

// ---- 自适应：最近 ACK_FRESH_MS 内有合法 ACK → "等回执"，否则 → "定时" ----
static bool ackModeOn(uint32_t now) {
  if (g_pp.ackauto == 0) return false;                          // set ackauto 0 = 强制定时
  return g_ack.have && (uint32_t)(now - g_ack.lastOkMs) <= (uint32_t)ACK_FRESH_MS;
}
static const char *ackModeName(uint32_t now) { return ackModeOn(now) ? "ack" : "timer"; }
static const char *ackTrigName() { return (g_pp.acktrig == 0) ? "any" : "ack"; }

// 启动时打一行 + 每次模式切换打一行（要求：运行时自适应，不用编译宏切换）
static void ackModeLog(uint32_t now, const char *why) {
  const int m    = ackModeOn(now) ? 1 : 0;
  const int prev = g_ackModeShown;
  if (m == prev) return;
  g_ackModeShown = m;
  if (prev < 0) {
    Serial.printf("[ack] 流程模式 = %s：%s（ackauto=%d 新鲜窗口 %dms 超时余量 %dms 触发=%s）\n",
                  m ? "ack" : "timer",
                  m ? "最近 3 s 内有合法 $ACK → S_EXEC/S_EXEC2 等回执"
                    : "还没收到合法 $ACK → 等于原来的定时行为",
                  g_pp.ackauto, ACK_FRESH_MS, g_pp.ackmargin, ackTrigName());
  } else {
    Serial.printf("[ack] 模式切换 %s → %s（%s；最近 ACK 距今 %ldms）\n",
                  prev ? "ack" : "timer", m ? "ack" : "timer", why ? why : "-",
                  g_ack.have ? (long)(int32_t)(now - g_ack.lastOkMs) : -1L);
  }
}

// ---------------------------------------------------------------------
// 证据落盘（**只由主循环碰文件句柄**）
// ---------------------------------------------------------------------
static void ackJsonEsc(char *dst, size_t cap, const char *src) {
  size_t j = 0;
  for (size_t i = 0; src && src[i] && j + 2 < cap; ++i) {
    const char c = src[i];
    if (c == '"' || c == '\\') { dst[j++] = '\\'; dst[j++] = c; }
    else if ((unsigned char)c < 0x20) { dst[j++] = ' '; }
    else dst[j++] = c;
  }
  if (cap) dst[j < cap ? j : cap - 1] = 0;
}

// 写一行证据。统一格式（解析成不成功都一样，方便事后脚本一锅端）：
//   {"t":..,"bytes":..,"raw":"<原样一行>","parsed":bool,"why":"..","seq":..,"done":..,
//    "cmd":"..","arg":..,"dur_ms":..,"dist_mm":..,"mode":"ack|timeout"}
static bool ackEvWriteRaw(uint32_t tMs, uint16_t nbytes, bool ok, uint8_t err,
                          uint16_t seq, int8_t done, uint8_t cmd, int8_t arg,
                          uint32_t durMs, int32_t distMm, const char *raw,
                          bool timeout) {
  if (!g_evidenceOpen || !g_ackFh) return false;
  char esc[ACK_RAW_MAX * 2 + 8];
  ackJsonEsc(esc, sizeof(esc), raw ? raw : "");
  g_ackFh.printf("{\"t\":%lu,\"bytes\":%u,\"raw\":\"%s\",\"parsed\":%s,\"why\":\"%s\","
                 "\"seq\":%u,\"done\":%d,\"cmd\":\"%s\",\"arg\":%d,"
                 "\"dur_ms\":%lu,\"dist_mm\":%ld,\"mode\":\"%s\"}\n",
                 (unsigned long)tMs, (unsigned)nbytes, esc,
                 ok ? "true" : "false", ackErrName(err),
                 (unsigned)seq, (int)done,
                 (cmd <= 5) ? cmdName((int)cmd) : "-", (int)arg,
                 (unsigned long)durMs, (long)distMm,
                 timeout ? "timeout" : "ack");
  return true;
}

// 窄接口（planExecStep 的"超时兜底"还在用）：没有 raw 行
static void ackEvWrite(uint32_t tMs, uint16_t seq, int8_t done, uint8_t cmd, int8_t arg,
                       uint32_t durMs, int32_t distMm, bool timeout) {
  ackEvWriteRaw(tMs, 0, false, 0, seq, done, cmd, arg, durMs, distMm, "", timeout);
}

// 主循环每圈调：把证据环里的行写进 ack_<run>.jsonl，**每 32 行 flush 一次**
void drainAckEvidence() {
  uint32_t pend = 0;
  while (g_ackTail != g_ackHead && g_ackRing) {
    const uint16_t t = g_ackTail;
    AckEv *e = &g_ackRing[t];
    if (e->mode == 0) {
      if (ackEvWriteRaw(e->tMs, e->bytes, e->ok != 0, e->err, e->seq, e->done,
                        e->cmd, e->arg, e->durMs, e->distMm, e->raw, false))
        pend++;
    } else {
      ackEvWrite(e->tMs, e->seq, e->done, e->cmd, e->arg, e->durMs, e->distMm, true);
      pend++;
    }
    g_ackTail = (uint16_t)((t + 1) % (uint16_t)g_ackRingN);
    if (pend >= 32) { if (g_ackFh) g_ackFh.flush(); pend = 0; }   // 批量落盘，别每条都 flush
  }
  if (pend) { if (g_ackFh) g_ackFh.flush(); }                     // 尾批：环空了就落一次
  if (g_ackFlushReq) {              // 收尾 E 帧已发 → 把 ack_*.jsonl 收口
    g_ackFlushReq = false;
    if (g_ackFh) g_ackFh.flush();
  }
  ackModeLog(millis(), "自适应");
}

// =====================================================================
// 5.1.2 上行行分发（stsTask 用；台架钩子也走这里，保证同一条路径）
// =====================================================================
static void stsDispatchLine(const char *line, bool injected) {
  if (!line || !line[0]) return;
  if (strncmp(line, "$CMD,", 5) == 0) return;      // 自己的下行帧（只在环回测试里会回来）
  if (strncmp(line, "$ACK,", 5) == 0) { ackParseLine(line, injected); return; }
  if (strncmp(line, "$STS,", 5) == 0) { stsParseLine(line, injected); return; }
  if (line[0] == '$') { ackStoreUnknown(line, injected); return; }   // 未知上行帧：原样存
  // 非 $ 开头的噪声行：忽略（不计数，免得把"800 条"算花）
}

// 上行解析任务（协议 v1.1 §5）：2 Hz 的 $STS 和 800 条的 $ACK 突发都在这条 UART 上。
// ★ 这里的 20 ms 轮询 + 开大的 RX 环才是"24 KB 砸进来不丢"的关键：环缓冲吸收 UART 到达
//   和本任务被调度之间的抖动，本任务只管尽快把字节搬进证据环。
static void stsTask(void *arg) {
  (void)arg;
  static char line[ACK_RAW_MAX + 4];
  int n = 0;
  bool over = false;                 // 超长行：丢到下一个换行为止（别把尾巴当新行解析）
  for (;;) {
    while (Serial1.available()) {
      const int ch = Serial1.read();
      if (ch < 0) break;
      if (ch == '\n' || ch == '\r') {
        if (over) { over = false; n = 0; }
        else if (n > 0) { line[n] = 0; stsDispatchLine(line, false); n = 0; }
      } else if (over) {
        // 继续丢
      } else if (n < (int)sizeof(line) - 1) {
        line[n++] = (char)ch;
      } else {
        over = true;
        n = 0;
        g_ack.trunc++;
        g_ack.frames++;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ---------------------------------------------------------------------
// 5.1.3 台架钩子（**只给验收用，比赛绝不调用**）
// ---------------------------------------------------------------------
// 把 UART1 打成本地环回，起一个一次性任务把 n 条合成 $ACK 真写进 TX → 从 RX 回来：
// UART 环缓冲 → stsTask → 证据环 → 文件 整条链路都被真的走一遍，而主循环此时正卡在推理里。
static void ackBlastTask(void *arg) {
  const int n = (int)(intptr_t)arg;
  uart_set_loop_back(UART_NUM_1, true);
  char buf[ACK_RAW_MAX];
  int sent = 0;
  int total = 0;
  for (int i = 0; i < n; ++i) {
    int len = snprintf(buf, sizeof(buf), "$ACK,%u,1,F,40,350,-1",
                       (unsigned)((g_txSeqLast + 1u + (unsigned)i) & 0xFFFFu));
    unsigned x = 0;
    for (int k = 1; k < len; ++k) x ^= (uint8_t)buf[k];
    len += snprintf(buf + len, sizeof(buf) - (size_t)len, "*%02X\n", x);
    Serial1.write((const uint8_t *)buf, (size_t)len);     // 115200 下自然限速
    total += len;
    ++sent;
    if ((i & 31) == 0) vTaskDelay(1);                     // 别把 TX FIFO 打满卡死
  }
  Serial1.flush();
  vTaskDelay(pdMS_TO_TICKS(80));
  uart_set_loop_back(UART_NUM_1, false);
  Serial.printf("[ack] 台架：环回注入完成 %d 条 / %d B（平均 %.1f B/条）\n",
                sent, total, sent ? (double)total / (double)sent : 0.0);
  vTaskDelete(nullptr);
}

static void ackBlastBegin(int n) {
  if (n <= 0 || n > 4000) { Serial.println("[ack] blast 只认 1..4000 条"); return; }
  Serial.printf("[ack] 台架：UART1 环回注入 %d 条 $ACK（30 B/条 → 约 %d B，115200 下约 %.1f s）\n",
                n, n * 30, (double)(n * 30 * 10) / 115200.0);
  xTaskCreatePinnedToCore(ackBlastTask, "ackblast", 4096, (void *)(intptr_t)n, 1, nullptr, 0);
}

// 主循环直接把 n 行灌进证据环且**不抽**（故意把环撑满，证明"溢出可观测"）
static void ackFillSync(int n) {
  if (n <= 0 || n > 4000) { Serial.println("[ack] fillsync 只认 1..4000 条"); return; }
  char buf[ACK_RAW_MAX];
  const int before = (int)g_ack.drops;
  for (int i = 0; i < n; ++i) {
    int len = snprintf(buf, sizeof(buf), "$ACK,%u,1,F,40,350,-1",
                       (unsigned)((g_txSeqLast + 1u + (unsigned)i) & 0xFFFFu));
    unsigned x = 0;
    for (int k = 1; k < len; ++k) x ^= (uint8_t)buf[k];
    snprintf(buf + len, sizeof(buf) - (size_t)len, "*%02X", x);
    ackParseLine(buf, true);
  }
  Serial.printf("[ack] 台架：灌了 %d 行（环容量 %d），本批新丢 %d 条（drop 累计 %lu）\n",
                n, g_ackRingN, (int)g_ack.drops - before, (unsigned long)g_ack.drops);
}
"""

# =====================================================================
# 逐块精确替换（旧文本 → 新文本）
# =====================================================================
# ① planPrintParams 的 ack 行
OLD_PRINT = '''  Serial.printf("%s ack ackmargin=%d ackauto=%d（0=强制定时 1=自适应）\\n",
                tag, g_pp.ackmargin, g_pp.ackauto);'''
NEW_PRINT = '''  Serial.printf("%s ack ackmargin=%dms ackauto=%d acktrig=%s rxbuf=%dKB"
                "（acktrig: any=收到任何合法 $ACK 就放行 / ack=只认 done=1）\\n",
                tag, g_pp.ackmargin, g_pp.ackauto, ackTrigName(), g_pp.rxbuf);'''

# ② params.txt 存盘：多两行
OLD_SAVE_FMT = '''      "ackmargin %d\\nackauto %d\\n",'''
NEW_SAVE_FMT = '''      "ackmargin %d\\nackauto %d\\n"
      "rxbuf %d\\nacktrig %d\\n",'''
OLD_SAVE_ARG = '''      (double)g_pp.vfrac, g_pp.ackmargin, g_pp.ackauto);'''
NEW_SAVE_ARG = '''      (double)g_pp.vfrac, g_pp.ackmargin, g_pp.ackauto, g_pp.rxbuf, g_pp.acktrig);'''

# ③ stat ackx
OLD_STAT = '''      Serial.printf("[stat] ackx rx=%lu nack=%lu armed=%d seq=%u expect=%s "
                    "ackmargin=%d ackauto=%d\\n",
                    (unsigned long)g_ack.frames, (unsigned long)g_ack.nack,
                    g_ack.armed ? 1 : 0, (unsigned)g_ack.armSeq, ecb,
                    g_pp.ackmargin, g_pp.ackauto);'''
NEW_STAT = '''      Serial.printf("[stat] ackx rx=%lu bad=%lu unknown=%lu trunc=%lu drop=%lu "
                    "bytes=%lu nack=%lu armed=%d seq=%u expect=%s ackmargin=%d ackauto=%d "
                    "acktrig=%s rxbuf=%dKB ring=%d\\n",
                    (unsigned long)g_ack.frames, (unsigned long)g_ack.bad,
                    (unsigned long)g_ack.unknown, (unsigned long)g_ack.trunc,
                    (unsigned long)g_ack.drops, (unsigned long)g_ack.bytes,
                    (unsigned long)g_ack.nack, g_ack.armed ? 1 : 0,
                    (unsigned)g_ack.armSeq, ecb, g_pp.ackmargin, g_pp.ackauto,
                    ackTrigName(), g_pp.rxbuf, g_ackRingN);'''

# ④ ack 命令体（加 blast / fillsync + 新计数）
OLD_ACKCMD = '''    if (a.startsWith("inject ")) {
      String s = a.substring(7);
      s.trim();
      Serial.printf("[ack] 注入（测试，不是真 STM32 发来的）：%s\\n", s.c_str());
      const int rc = ackParseLine(s.c_str(), true);
      Serial.printf("[ack] 解析结果 rc=%d（1=合法 2=异或错 3=格式错）\\n", rc);
    } else {
      Serial.printf("[ack] have=%d ok=%lu bad=%lu rx=%lu timeout=%lu nack=%lu "
                    "last_dist=%ld 距今=%ldms mode=%s ackauto=%d ackmargin=%d\\n",
                    g_ack.have ? 1 : 0, (unsigned long)g_ack.ok,
                    (unsigned long)g_ack.bad, (unsigned long)g_ack.frames,
                    (unsigned long)g_ack.timeout, (unsigned long)g_ack.nack,
                    (long)g_ack.lastDist,
                    g_ack.have ? (long)(int32_t)(millis() - g_ack.lastOkMs) : -1L,
                    ackModeName(millis()), g_pp.ackauto, g_pp.ackmargin);
      if (g_ack.have) Serial.printf("[ack] last=%s\\n", g_ackLast);
      Serial.printf("[ack] 用法：ack | ack inject $ACK,225,1,F,40,2530,-1*XX\\n");
    }'''
NEW_ACKCMD = '''    if (a.startsWith("inject ")) {
      String s = a.substring(7);
      s.trim();
      Serial.printf("[ack] 注入（测试，不是真 STM32 发来的）：%s\\n", s.c_str());
      const int rc = ackParseLine(s.c_str(), true);
      Serial.printf("[ack] 解析结果 rc=%d（1=合法 2=异或错 3=格式错）\\n", rc);
    } else if (a.startsWith("blast ")) {
      ackBlastBegin(a.substring(6).toInt());          // 台架：UART1 环回灌 n 条
    } else if (a.startsWith("fillsync ")) {
      ackFillSync(a.substring(9).toInt());            // 台架：撑满证据环，验证 drop
    } else {
      Serial.printf("[ack] have=%d ok=%lu bad=%lu rx=%lu unknown=%lu trunc=%lu "
                    "drop=%lu bytes=%lu timeout=%lu nack=%lu last_dist=%ld 距今=%ldms "
                    "mode=%s trig=%s ackauto=%d ackmargin=%d rxbuf=%dKB ring=%d\\n",
                    g_ack.have ? 1 : 0, (unsigned long)g_ack.ok,
                    (unsigned long)g_ack.bad, (unsigned long)g_ack.frames,
                    (unsigned long)g_ack.unknown, (unsigned long)g_ack.trunc,
                    (unsigned long)g_ack.drops, (unsigned long)g_ack.bytes,
                    (unsigned long)g_ack.timeout, (unsigned long)g_ack.nack,
                    (long)g_ack.lastDist,
                    g_ack.have ? (long)(int32_t)(millis() - g_ack.lastOkMs) : -1L,
                    ackModeName(millis()), ackTrigName(), g_pp.ackauto,
                    g_pp.ackmargin, g_pp.rxbuf, g_ackRingN);
      if (g_ack.have) Serial.printf("[ack] last=%s\\n", g_ackLast);
      Serial.printf("[ack] 用法：ack | ack inject $ACK,225,1,F,40,2530,-1*XX | "
                    "ack blast <n>（台架：UART1 环回灌 n 条）| "
                    "ack fillsync <n>（台架：撑满证据环）\\n");
    }'''

# ⑤ planExecStep 的放行分支：加 any 模式
OLD_HIT = '''    const bool     done1 = (g_ack.hitDone == 1);
    const uint32_t used  = (uint32_t)(g_ack.hitMs - g_ack.armMs);
    const int32_t  early = (int32_t)g_ack.expectMs - (int32_t)used;
    const uint16_t hseq  = g_ack.hitSeq;
    const int32_t  hdist = g_ack.hitDist;
    g_ack.armed = false;
    g_ack.hit   = false;
    planStopMotion();                              // 动作后强制 S
    if (done1) {'''
NEW_HIT = '''    const bool     done1 = (g_ack.hitDone == 1);
    const int8_t   kind  = g_ack.hitKind;          // 0=any 1=done=1 2=done=0
    const uint32_t used  = (uint32_t)(g_ack.hitMs - g_ack.armMs);
    const int32_t  early = (int32_t)g_ack.expectMs - (int32_t)used;
    const uint16_t hseq  = g_ack.hitSeq;
    const int32_t  hdist = g_ack.hitDist;
    g_ack.armed = false;
    g_ack.hit   = false;
    planStopMotion();                              // 动作后强制 S
    if (kind == 0) {
      // acktrig=any：收到**任意一条合法 $ACK** 就认为对面已空闲、在往外吐数据
      Serial.printf("[ack] ✓ 收到上行帧（seq=%u done=%d，触发=any）：动作用时 %lums，"
                    "定时预期 %lums → 提前 %ldms 进 %s（dist=%ldmm）\\n",
                    (unsigned)hseq, (int)g_ack.hitDone, (unsigned long)used,
                    (unsigned long)g_ack.expectMs, (long)early, phaseName(nextPhase),
                    (long)hdist);
      planGo(nextPhase, "ack_any", 0.0f);
    } else if (done1) {'''

# ⑥ Serial1.begin 之前：RX 环缓冲
OLD_UART = '''  Serial1.begin(STM32_BAUD, SERIAL_8N1, STM32_RX_PIN, STM32_TX_PIN);'''
NEW_UART = '''  // ---- ① UART1 RX 环缓冲：**必须在 Serial1.begin() 之前**设 ----
  //   电控会一次性回传最多 800 条执行证据（每条 ~30 B = 24 KB）。驱动默认环缓冲只有
  //   几百字节，24 KB 砸进来会被 ISR **无声丢掉** —— 丢了就再也拿不回来。
  //   数值来自 params.txt 的 `rxbuf <KB>`（默认 16 KB）；改它要重启（这里就是重启后第一次）。
  {
    const int kb  = planParamEarlyRxbufKB();
    const int use = (kb >= 1 && kb <= 64) ? kb : 16;
    Serial1.setRxBufferSize((size_t)use * 1024u);
    Serial.printf("[uart] RX 环缓冲 = %d KB（%s）；800 条×30 B=24 KB 的突发靠它 + "
                  "[ack] 证据环两层接住\\n",
                  use, (kb >= 1) ? "来自 params.txt 的 rxbuf" : "默认值（params.txt 没写）");
  }
  Serial1.begin(STM32_BAUD, SERIAL_8N1, STM32_RX_PIN, STM32_TX_PIN);'''

# ⑦ 早读 rxbuf 的函数（放在 §5.1.1 里用不到的地方：planParamsDefault 之前）
OLD_PARAM_TAG = '''// 0 = 已应用；1 = 未知参数；2 = 数值超范围。'''
NEW_PARAM_TAG = '''// set 的值不一定是数字（acktrig 要写 any / ack）—— 统一在这里翻译成数值，
// 这样 planParamApply 仍然只有一套数值校验。
static float planParamValue(const String &k, const String &v) {
  if (k == "acktrig") {
    String s = v;
    s.toLowerCase();
    if (s == "any") return 0.0f;
    if (s == "ack") return 1.0f;
  }
  return v.toFloat();
}

// 只读 params.txt 里的 rxbuf（**必须在 Serial1.begin() 之前**跑，所以单独一个函数：
// 这时 planParamsLoad() 还没执行、摄像头/模型都没起来，能用的只有 SD / LittleFS）
static int planParamEarlyRxbufKB() {
  static char buf[256];
  int n = -1;
  if (sdMount(false)) {
    File f = SD_MMC.open(PLAN_PARAM_PATH_SD, FILE_READ);
    if (f) { n = (int)f.read((uint8_t *)buf, sizeof(buf) - 1); f.close(); }
  }
  if (n <= 0) {
    File f = LittleFS.open(PLAN_PARAM_PATH_LFS, FILE_READ);
    if (f) { n = (int)f.read((uint8_t *)buf, sizeof(buf) - 1); f.close(); }
  }
  if (n <= 0) return -1;
  buf[n] = 0;
  char *save = nullptr;
  for (char *ln = strtok_r(buf, "\\r\\n", &save); ln; ln = strtok_r(nullptr, "\\r\\n", &save)) {
    if (ln[0] == '#' || ln[0] == 0) continue;
    char k[24] = {0};
    int v = 0;
    if (sscanf(ln, "%23s %d", k, &v) == 2 && !strcmp(k, "rxbuf")) return v;
  }
  return -1;
}

// 0 = 已应用；1 = 未知参数；2 = 数值超范围。'''


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args(argv)

    raw = INO.read_bytes()
    text = raw.decode("utf-8", "strict")
    crlf = text.count("\r\n")
    if crlf == 0 or crlf != text.count("\n"):
        raise SystemExit("[ack7] ✗ 不是纯 CRLF")
    lines = text.split("\r\n")

    def find_one(pat: str, what: str) -> int:
        hits = [i for i, ln in enumerate(lines) if pat in ln]
        if len(hits) != 1:
            raise SystemExit(f"[ack7] ✗ {what!r} 命中 {len(hits)} 次：{pat!r}")
        return hits[0]

    # ---- 1) 整块替换 §5.1.1 + stsTask ----
    i = find_one("// 5.1.1 上行 $ACK（动作完成回执）", "§5.1.1 起点")
    while i > 0 and lines[i - 1].startswith("// ====="):
        i -= 1
    j = find_one('// 主循环把这批"已发出"的指令写进 cmd_*.jsonl', "§5.1.1 终点")
    j -= 1                                     # 保留它上面的空行
    newb = NEW_BLOCK.split("\n")
    if newb and newb[-1] == "":
        newb.pop()
    for ln in newb:
        if "\r" in ln:
            raise SystemExit("[ack7] ✗ 新块里有 CR")
    lines[i:j + 1] = newb
    t = "\r\n".join(lines)
    print(f"[ack7] ✓ §5.1.1 整块替换：旧 {j - i + 1} 行 → 新 {len(newb)} 行")

    def rep(old: str, new: str, what: str) -> None:
        nonlocal t
        o = old.replace("\n", "\r\n")
        n = new.replace("\n", "\r\n")
        c = t.count(o)
        if c != 1:
            raise SystemExit(f"[ack7] ✗ {what} 锚点命中 {c} 次（必须 1 次）")
        t = t.replace(o, n, 1)
        print(f"[ack7] ✓ {what}")

    # ---- 2) 逐块精确替换 ----
    rep(OLD_PRINT, NEW_PRINT, "planPrintParams")
    rep(OLD_SAVE_FMT, NEW_SAVE_FMT, "paramsSave 格式串")
    rep(OLD_SAVE_ARG, NEW_SAVE_ARG, "paramsSave 参数表")
    rep(OLD_STAT, NEW_STAT, "stat ackx")
    rep(OLD_ACKCMD, NEW_ACKCMD, "ack 命令体")
    rep(OLD_HIT, NEW_HIT, "planExecStep 放行分支")
    rep(OLD_UART, NEW_UART, "Serial1.begin 前设 RX 环缓冲")
    rep(OLD_PARAM_TAG, NEW_PARAM_TAG, "planParamValue + 早读 rxbuf")
    # set 的两处：都是**行内替换**（插行会把字符串字面量/声明拆坏，2026-12 踩过）
    rep("revmax ackmargin ackauto）", "revmax ackmargin ackauto rxbuf acktrig）", "set NG 用法")
    rep("        const int rc = planParamApply(k.c_str(), v.toFloat());",
        "        // set 的值可能是字符串（acktrig any/ack）→ 先翻译成数值再走同一套校验\n"
        "        const int rc = planParamApply(k.c_str(), planParamValue(k, v));",
        "set 调用点")

    # ---- 3) 小的插入（都是唯一行）----
    ins = [
        ('#include "esp_timer.h"',
         ['#include "driver/uart.h"          // uart_set_loopback（$ACK 台架环回注入）'],
         "include"),
        ("  int   ackauto;",
         ["  // ---- 800 条执行证据回传（§5.1.1）：缓冲与触发 ----",
          "  int   rxbuf;     // UART1 RX 环缓冲 KB（set rxbuf；**重启生效**，默认 16）",
          "  int   acktrig;   // 0=any 收到任意合法 $ACK 就放行（默认）1=ack 只认 done=1"],
         "PlanParams 字段"),
        ("  g_pp.ackauto   = 1;",
         ["  g_pp.rxbuf     = 16;              // UART1 RX 环缓冲 KB（重启生效）",
          "  g_pp.acktrig   = 0;               // 0=any 1=ack"],
         "默认值"),
        ('  if (!strcmp(k, "ackauto"))   { if (v >= 0.0f && v <= 1.0f)     { g_pp.ackauto = (int)lroundf(v); return 0; } return 2; }',
         ['  // UART1 RX 环缓冲（KB）：1~64。**重启生效**（setRxBufferSize 必须在 begin 之前）',
          '  if (!strcmp(k, "rxbuf"))    { if (v >= 1.0f && v <= 64.0f)    { g_pp.rxbuf = (int)lroundf(v); return 0; } return 2; }',
          '  // 触发模式：0=any（默认）1=ack',
          '  if (!strcmp(k, "acktrig"))  { if (v >= 0.0f && v <= 1.0f)     { g_pp.acktrig = (int)lroundf(v); return 0; } return 2; }'],
         "planParamApply"),
        ('"rarg|revmax|ackmargin|ackauto> <值>\\n"',
         ['"rarg|revmax|ackmargin|ackauto|rxbuf|acktrig> <值>\\n"',
          '"       acktrig=any（默认，收到任何合法 $ACK 就放行）/ ack（只认 done=1）  "',
          '"       rxbuf=UART1 RX 环缓冲 KB（重启生效）\\n"'],
         "set 用法"),
        ("  g_evidenceOpen = (bool)g_logFh;",
         ["  g_evidenceOpen = (bool)g_logFh;",
          "  ackSnapNow();                     // 本轮上行计数从 0 开始算"],
         "evidenceOpen 快照"),
        ("  if (g_ackFh) { g_ackFh.flush(); g_ackFh.close(); }\n  g_evidenceOpen = false;",
         ["  // ---- 每轮结束打一行：本轮到底收到多少条（和 800 条对不上就一眼看出来）----",
          "  {",
          "    const uint32_t nOk    = g_ack.ok - g_ackSnap.ok;",
          "    const uint32_t nBad   = g_ack.bad - g_ackSnap.bad;",
          "    const uint32_t nUnk   = g_ack.unknown - g_ackSnap.unknown;",
          "    const uint32_t nTrunc = g_ack.trunc - g_ackSnap.trunc;",
          "    const uint32_t nDrop  = g_ack.drops - g_ackSnap.drops;",
          "    const uint32_t nBytes = g_ack.bytes - g_ackSnap.bytes;",
          "    const uint32_t nAll   = nOk + nBad + nUnk + nTrunc;",
          '    Serial.printf("[ack] 本轮收到 %lu 条（%lu B，平均 %.1f B/条）：parsed=%lu bad=%lu "',
          '                  "未知=%lu 超长=%lu 溢出(环满)=%lu timeout=%lu nack=%lu\\n",',
          "                  (unsigned long)nAll, (unsigned long)nBytes,",
          "                  nAll ? (double)nBytes / (double)nAll : 0.0,",
          "                  (unsigned long)nOk, (unsigned long)nBad, (unsigned long)nUnk,",
          "                  (unsigned long)nTrunc, (unsigned long)nDrop,",
          "                  (unsigned long)g_ack.timeout, (unsigned long)g_ack.nack);",
          "    if (nAll > 0 && nAll < 700)",
          '      Serial.printf("[ack] ⚠ 本轮只有 %lu 条（电控缓存最多 800 条）→ 查 rxbuf/KB、"',
          '                    "drop=%lu、trunc=%lu\\n", (unsigned long)nAll,',
          "                    (unsigned long)nDrop, (unsigned long)nTrunc);",
          "  }",
          "  g_evidenceOpen = false;"],
         "evidenceClose 本轮小结"),
        ('ackModeLog(millis(), "启动：还没收到过 $ACK");',
         ['ackModeLog(millis(), "启动：还没收到过 $ACK");',
          '  Serial.printf("[ack] 触发模式=%s（set acktrig any|ack）；上行帧**按原文**落盘到 "',
          '                "%s/logs/ack_NNN.jsonl，每 32 行 flush 一次\\n",',
          "                ackTrigName(), evRoot());"],
         "setup 触发模式"),
    ]
    for anchor, add, what in ins:
        o = anchor.replace("\n", "\r\n")          # 文件是 CRLF，锚点/插入行都要换
        c = t.count(o)
        if c != 1:
            raise SystemExit(f"[ack7] ✗ {what} 锚点命中 {c} 次（必须 1 次）：{anchor!r}")
        block = [ln.replace("\r", "") for ln in add]
        t = t.replace(o, o + "\r\n" + "\r\n".join(block), 1)
        print(f"[ack7] ✓ 插入 {what}")

    out = t.encode("utf-8")
    print(f"[ack7] ✓ 合计 {len(raw)} → {len(out)} B")
    if args.check:
        print("[ack7] --check 通过，未写文件")
        return 0
    bak = INO.with_suffix(".ino.bak_before_ack7")
    if not bak.exists():
        shutil.copy2(INO, bak)
        print(f"[ack7] 备份 → {bak}")
    INO.write_bytes(out)
    print(f"[ack7] 写入 → {INO}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
