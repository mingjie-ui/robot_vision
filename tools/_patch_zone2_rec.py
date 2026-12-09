#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""_patch_zone2_rec.py —— 给 zone2_nav.ino 加 E8 执行日志（$REC/$RECBATCH/$RECDONE）接收侧

做法：读进来（utf-8，保留 CRLF）→ 按**行锚点**改 → 写回去（还是 CRLF、还是 utf-8）。
所有锚点都要求"只命中一次"，否则直接报错退出（绝不猜）。

    python tools\\_patch_zone2_rec.py            # 打补丁
    python tools\\_patch_zone2_rec.py --check    # 只看锚点命中，不写文件
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

INO = Path(r"D:\robot_vision\esp32\zone2_nav\zone2_nav.ino")

# =====================================================================
# ① 新增的一整节：§5.1.4 解析/计数/记录环/落盘/对账（插在 §5.1.2 之前）
# =====================================================================
SEC_A = r'''// =====================================================================
// 5.1.4 E8 执行日志 —— $REC / $RECBATCH / $RECDONE 接收侧（回 $RECACK）
// =====================================================================
//   电控（STM32）把"实际收到的指令"逐条缓存（最多 800 条 × 8 B），分队回传给
//   ESP32，由 ESP32 写 SD 卡并回执。上行帧（ASCII，`\n` 结束，**没有 xor**）：
//     $REC,<i>,<seq>,<cmd>,<arg>,<ms>,<ok|bad>     逐条记录（i 从 0 起、本轮唯一）
//     $RECBATCH,<start_i>,<end_i>,<n>              一批发完的批尾标记（起止都含）
//     $RECDONE,<total>                             本轮所有记录发完（≠ 已存卡）
//   我们回（下行，**也没有 xor**）：
//     $RECACK,<got>,<total>,ok|bad                 bad = 对账失败，触发整批重发
//
//   ★ 四条最容易踩的坑（写在这里免得后人改坏）：
//   ① **这一套没有 xor**。绝不能复用 stsParseLine()/ackParseLine() 里那套 "*XX"
//      校验 —— 那样每一条 $REC 都会被判成"异或校验错"扔掉。
//   ② **300 ms 失联计时只认校验通过的 $CMD**：$REC/$RECBATCH/$RECDONE/$RECACK
//      一律不刷新它（那一侧在 STM32 上实现；我们这边只是别在这些分支里动任何
//      "对面还活着"的标志）。
//   ③ **E 的语义以本协议为准**：$REC 里 cmd=E 只是"一条被记录的指令"，不触发收尾；
//      $RECDONE 才是"发送侧说完了"。$ACK 那套 E 收尾逻辑原样保留、互不干扰。
//   ④ **bad 记录也必须入账**（"ok":false）—— 它是证据链的一部分；只有字段都认不
//      出的输入（字段数不符/非数字/i 超范围/超长）才单独计数、不写卡。
//
//   分工（和 §5.1.1 的证据环同一个套路，SD 句柄**只由主循环碰**）：
//     stsTask(core 0)：拼行 → 解析 → 位图去重（800 位 = 100 B）→ 计数 → 记录进环
//     主循环：drainRec() 逐条写 /logs/rec_<run>.jsonl（**每 32 行** flush）；
//             收到 $RECDONE 后等 recwait ms（默认 1000）→ 对账 → flush → 发 $RECACK
//   ★ 为什么要环：主循环会卡在 1.9 s 推理里，这期间 800 条必须一条不丢地待在
//     PSRAM 里（1024 条 × 12 B = 12 KB），推理结束后一次性落盘。
#define REC_MAX          800                     // 电控缓存上限；$REC 的 i 合法 0..799
#define REC_SEEN_BYTES   ((REC_MAX + 7) / 8)     // 800 位 = 100 字节位图
#define REC_RETRY_MAX    2                       // 对账失败最多要电控整批重发几次
#define REC_LINE_MAX     128                     // 一行原文最长（$REC 实测 ~30 B）

struct RecEv {              // 环里一条：只留落盘要用的字段
  uint32_t ms;
  uint16_t i;
  uint16_t seq;
  uint8_t  cmd;             // 0..5（cmdName 的编号：F/L/R/S/B/E）
  uint8_t  arg;
  uint8_t  ok;              // 1=ok 0=bad
  uint8_t  pad;
};

struct RecState {
  // ---- 计数（stsTask 写，stat / 主循环读）----
  volatile uint32_t frames;      // 收到的 $REC 行数（含重复、不可解析）
  volatile uint32_t got;         // 位图里置位的条数（去重后的"实收"）
  volatile uint32_t total;       // $RECDONE 报的 total
  volatile uint32_t miss;        // 缺号数（按 [0,total) 数）
  volatile uint32_t dup;         // 重复 i 丢弃数
  volatile uint32_t badrec;      // ok|bad = bad 的条数（坏帧也入账）
  volatile uint32_t unparsable;  // 不可解析行数（字段数/非数字/i 超范围/超长）
  volatile uint32_t retry;       // 已发出的 $RECACK,bad 次数（≤ REC_RETRY_MAX）
  volatile uint32_t batches;     // 收到的 $RECBATCH 数
  volatile uint32_t batchGap;    // 批区间里的缺号合计（UART 丢字节的直接证据）
  volatile uint32_t written;     // 已成功写进 rec_*.jsonl 的行数
  volatile uint32_t bytes;       // 已写字节数（对账时和 size() 复核）
  volatile uint32_t drops;       // 记录环满丢掉的条数（溢出可观测）
  volatile uint32_t doneCount;   // 收到几次 $RECDONE
  volatile uint32_t doneMs;      // 最近一次 $RECDONE 的 millis()
  volatile uint32_t ackGot;      // 最近一次 $RECACK 里的 got
  volatile uint32_t ackTotal;    // 最近一次 $RECACK 里的 total
  volatile int32_t  ackState;    // 0=none 1=ok 2=bad（最近一次对账结论）
  volatile int32_t  lastI;       // 最近一条 $REC 的 i（-1 = 还没有）
  volatile bool     wantDone;    // 收到 $RECDONE、还没对账
  volatile bool     confirmed;   // 本轮已对账成功
  volatile bool     gaveUp;      // 重试用完 → 不再来回，标「未确认」
};
static RecState g_rec;
static uint8_t  g_recSeen[REC_SEEN_BYTES];     // 去重位图（i 已入账 = 1）
static RecEv   *g_recRing = nullptr;
static int      g_recRingN = 0;
static bool     g_recRingPsram = false;
static volatile uint16_t g_recHead = 0, g_recTail = 0;
static bool     g_recFileOpen = false;
static uint32_t g_recNoFile = 0;
static TaskHandle_t g_stsTaskH = nullptr;      // stsTask 句柄（只给「rec stall」台架用）

static const char *recAckName() {
  switch ((int)g_rec.ackState) {
    case 1:  return "ok";
    case 2:  return "bad";
    default: return "none";
  }
}

// 统计/位图/环复位（**不动文件**；新一轮开始、手工 rec reset 都走这里）
static void recResetState(const char *why) {
  const uint32_t prevGot = g_rec.got, prevTotal = g_rec.total;
  g_rec.frames = 0; g_rec.got = 0; g_rec.total = 0; g_rec.miss = 0;
  g_rec.dup = 0; g_rec.badrec = 0; g_rec.unparsable = 0; g_rec.retry = 0;
  g_rec.batches = 0; g_rec.batchGap = 0; g_rec.written = 0; g_rec.bytes = 0;
  g_rec.drops = 0; g_rec.doneCount = 0; g_rec.doneMs = 0;
  g_rec.ackGot = 0; g_rec.ackTotal = 0; g_rec.ackState = 0;
  g_rec.lastI = -1;
  g_rec.wantDone = false; g_rec.confirmed = false; g_rec.gaveUp = false;
  memset(g_recSeen, 0, sizeof(g_recSeen));
  // 环下标只在"环是空的"时复位：主循环可能正在抽，硬复位会读到最后一条脏数据
  if (g_recHead == g_recTail) g_recHead = g_recTail = 0;
  if (why)
    Serial.printf("[rec] 状态清零（%s）：上一轮 got=%lu total=%lu\n",
                  why, (unsigned long)prevGot, (unsigned long)prevTotal);
}

static void recStateInit() {
  memset((void *)&g_rec, 0, sizeof(g_rec));
  g_rec.lastI = -1;
  memset(g_recSeen, 0, sizeof(g_recSeen));
  g_recRingN = 1024;                   // ≥ 800：推理期间主循环不抽也不会丢
  g_recRing = (RecEv *)heap_caps_malloc((size_t)sizeof(RecEv) * g_recRingN,
                                       MALLOC_CAP_SPIRAM);
  g_recRingPsram = (g_recRing != nullptr);
  if (!g_recRing) {                    // PSRAM 不可用 → 内部 RAM 兜底
    g_recRingN = 256;
    g_recRing = (RecEv *)heap_caps_malloc((size_t)sizeof(RecEv) * g_recRingN,
                                         MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  }
  if (!g_recRing) {
    g_recRingN = 0;
    Serial.println("[rec] ⚠ 记录环申请失败：$REC 只计数、不落盘");
    return;
  }
  Serial.printf("[rec] 记录环 %d 条 × %u B = %u KB（%s）+ 去重位图 %d B；"
                "800 条突发靠 UART RX 环 + 它两层接住\n",
                g_recRingN, (unsigned)sizeof(RecEv),
                (unsigned)(((size_t)sizeof(RecEv) * (size_t)g_recRingN) / 1024),
                g_recRingPsram ? "PSRAM" : "内部 RAM", (int)sizeof(g_recSeen));
}

// 严格十进制：只认 0..9（sscanf("%u") 会放过 "12abc"/"-1" 这类，不能拿来判"非数字"）
static bool recTokU32(const char *t, uint32_t *out) {
  if (!t || !*t) return false;
  if (strlen(t) > 10) return false;
  uint32_t v = 0;
  for (const char *p = t; *p; ++p) {
    if (*p < '0' || *p > '9') return false;
    const uint32_t d = (uint32_t)(*p - '0');
    if (v > (0xFFFFFFFFu - d) / 10u) return false;
    v = v * 10u + d;
  }
  *out = v;
  return true;
}

// 逗号切分（就地改字符串）。返回字段数；超过 max 个时返回 max+1（= 字段太多）
static int recSplit(char *s, char **out, int max) {
  int n = 0;
  char *p = s;
  for (;;) {
    if (n >= max) return max + 1;
    out[n++] = p;
    char *c = strchr(p, ',');
    if (!c) break;
    *c = 0;
    p = c + 1;
  }
  return n;
}

// 「不可解析」：计数 + 打印（**不写卡**）。坏行成片时别刷屏：前 20 条全打，之后每 50 条打一条
static void recUnparsable(const char *raw, const char *why, bool injected) {
  g_rec.unparsable++;
  const uint32_t n = g_rec.unparsable;
  if (n <= 20 || (n % 50u) == 0u)
    Serial.printf("[rec] ✗ 不可解析（%s）：%s%s\n", why, raw ? raw : "",
                  injected ? "（注入）" : "");
}

static void recPrintStat() {
  Serial.printf("[rec] got=%lu total=%lu miss=%lu dup=%lu bad=%lu retry=%lu ack=%s\n",
                (unsigned long)g_rec.got, (unsigned long)g_rec.total,
                (unsigned long)g_rec.miss, (unsigned long)g_rec.dup,
                (unsigned long)g_rec.badrec, (unsigned long)g_rec.retry,
                recAckName());
  Serial.printf("[rec] rx=%lu unparsable=%lu batches=%lu batchgap=%lu written=%lu "
                "bytes=%lu drops=%lu done=%lu file=%d confirmed=%d gaveup=%d "
                "wantdone=%d recfile=%d recwait=%dms ring=%d psram=%d\n",
                (unsigned long)g_rec.frames, (unsigned long)g_rec.unparsable,
                (unsigned long)g_rec.batches, (unsigned long)g_rec.batchGap,
                (unsigned long)g_rec.written, (unsigned)g_rec.bytes,
                (unsigned long)g_rec.drops, (unsigned long)g_rec.doneCount,
                g_recFileOpen ? 1 : 0, g_rec.confirmed ? 1 : 0, g_rec.gaveUp ? 1 : 0,
                g_rec.wantDone ? 1 : 0, g_pp.recfile, g_pp.recwait, g_recRingN,
                g_recRingPsram ? 1 : 0);
}

// ---------------------------------------------------------------------
// 三个帧的解析（stsTask 调用；台架注入也走这里，保证同一条路径）
// ---------------------------------------------------------------------
// $REC,<i>,<seq>,<cmd>,<arg>,<ms>,<ok|bad> —— 逐条记录（**无 xor**）
static void recLine(const char *line, bool injected) {
  const char *inj = injected ? "（注入）" : "";
  g_rec.frames++;
  char body[REC_LINE_MAX];
  snprintf(body, sizeof(body), "%s", line + 5);          // 跳过 "$REC,"
  char *f[10];
  const int nf = recSplit(body, f, 8);
  uint32_t iv = 0, seqv = 0, argv = 0, msv = 0;
  if (nf != 6) {
    recUnparsable(line, "字段数不是 6（应为 i,seq,cmd,arg,ms,ok|bad）", injected);
    return;
  }
  if (!recTokU32(f[0], &iv) || iv >= REC_MAX) {
    recUnparsable(line, "i 不是数字或超范围（0..799）", injected);
    return;
  }
  if (!recTokU32(f[1], &seqv) || seqv > 65535u) {
    recUnparsable(line, "seq 不是数字或超范围", injected);
    return;
  }
  int8_t cmdidx = -1;
  if (!ackCmdFromToken(f[2], &cmdidx)) {
    recUnparsable(line, "cmd 不是 F/B/L/R/S/E", injected);
    return;
  }
  if (!recTokU32(f[3], &argv) || argv > 100u) {
    recUnparsable(line, "arg 不是数字或超范围（0..100）", injected);
    return;
  }
  if (!recTokU32(f[4], &msv)) {
    recUnparsable(line, "ms 不是数字", injected);
    return;
  }
  bool okv;
  if (!strcmp(f[5], "ok"))       okv = true;
  else if (!strcmp(f[5], "bad")) okv = false;
  else {
    recUnparsable(line, "ok|bad 字段既不是 ok 也不是 bad", injected);
    return;
  }
  // ---- 同一轮里的"新一轮"：上一轮已对账 ok，又从头来一遍 i=0 → 状态清零 ----
  //   ★ 只在 ackState==ok 时清：ackState==bad 的 i=0 是"重发"，必须继续按 i 去重
  if (iv == 0 && g_rec.got > 0 && g_rec.ackState == 1)
    recResetState("又收到 i=0（上一轮已 ok）");
  // ---- 去重：位图（800 位 = 100 B），重复 i 直接丢弃并计数 ----
  const uint32_t by = iv >> 3, bit = 1u << (iv & 7u);
  if (g_recSeen[by] & (uint8_t)bit) {
    g_rec.dup++;
    if (injected)
      Serial.printf("[rec] i=%lu 重复 → 丢弃（dup 累计 %lu）%s\n",
                    (unsigned long)iv, (unsigned long)g_rec.dup, inj);
    return;
  }
  g_recSeen[by] |= (uint8_t)bit;
  g_rec.got++;
  if (!okv) g_rec.badrec++;
  g_rec.lastI = (int32_t)iv;
  // ---- 进环（落盘交给主循环）----
  if (!g_recRing || g_recRingN <= 0) {
    g_rec.written++;                 // 环都没有：只计数，别让对账永远失败
  } else {
    const uint16_t nh = (uint16_t)((g_recHead + 1) % (uint16_t)g_recRingN);
    if (nh == g_recTail) {
      g_rec.drops++;                 // 环满：丢并计数（溢出可观测）
    } else {
      RecEv *e = &g_recRing[g_recHead];
      e->i   = (uint16_t)iv;
      e->seq = (uint16_t)seqv;
      e->cmd = (uint8_t)cmdidx;
      e->arg = (uint8_t)argv;
      e->ms  = msv;
      e->ok  = (uint8_t)(okv ? 1 : 0);
      e->pad = 0;
      g_recHead = nh;
    }
  }
  if (injected)
    Serial.printf("[rec] i=%lu seq=%lu cmd=%s arg=%lu ms=%lu %s → 入账（got=%lu）%s\n",
                  (unsigned long)iv, (unsigned long)seqv, cmdName((int)cmdidx),
                  (unsigned long)argv, (unsigned long)msv, okv ? "ok" : "bad",
                  (unsigned long)g_rec.got, inj);
}

// $RECBATCH,<start_i>,<end_i>,<n> —— 一批发完的批尾标记（起止都含）。
// 用处：① 计数；② **批内缺号检查** —— 一批里的 i 本来连续，缺号就是 UART/RX 环
// 丢字节的直接证据（比等 RECDONE 对账更早、更准）。
static void recBatchLine(const char *line, bool injected) {
  char body[REC_LINE_MAX];
  snprintf(body, sizeof(body), "%s", line + 10);         // 跳过 "$RECBATCH,"
  char *f[5];
  const int nf = recSplit(body, f, 4);
  uint32_t s0 = 0, e0 = 0, n = 0;
  if (nf != 3 || !recTokU32(f[0], &s0) || !recTokU32(f[1], &e0) ||
      !recTokU32(f[2], &n)) {
    recUnparsable(line, "RECBATCH 字段不是 3 个数字", injected);
    return;
  }
  if (s0 >= REC_MAX || e0 >= REC_MAX || s0 > e0 || n != (e0 - s0 + 1)) {
    recUnparsable(line, "RECBATCH 起止/n 不合法", injected);
    return;
  }
  g_rec.batches++;
  uint32_t missIn = 0, firstMiss = 0;
  bool haveFirst = false;
  for (uint32_t k = s0; k <= e0; ++k) {
    if (!(g_recSeen[k >> 3] & (1u << (k & 7u)))) {
      if (!haveFirst) { firstMiss = k; haveFirst = true; }
      missIn++;
    }
  }
  g_rec.batchGap += missIn;
  Serial.printf("[rec] BATCH [%lu..%lu] n=%lu 批内缺=%lu 累计实收=%lu%s\n",
                (unsigned long)s0, (unsigned long)e0, (unsigned long)n,
                (unsigned long)missIn, (unsigned long)g_rec.got,
                injected ? "（注入）" : "");
  if (missIn)
    Serial.printf("[rec] ⚠ 批内缺号 %lu 条（首个 i=%lu）→ UART/RX 环丢了字节，查 rxbuf\n",
                  (unsigned long)missIn, (unsigned long)firstMiss);
}

// $RECDONE,<total> —— 发送侧说完了（**不代表已存卡**）。从这一刻起等 recwait ms：
// 窗口内凑齐就立刻对账，凑不齐就按缺号处理（判在 drainRec 里）。
static void recDoneLine(const char *line, bool injected) {
  const char *p = line + 8;                              // 跳过 "$RECDONE"
  if (*p == ',') ++p;
  char body[REC_LINE_MAX];
  snprintf(body, sizeof(body), "%s", p);
  char *f[4];
  const int nf = recSplit(body, f, 2);
  uint32_t total = 0;
  if (nf != 1 || !recTokU32(f[0], &total) || total > REC_MAX) {
    recUnparsable(line, "RECDONE 的 total 不是 0..800 的数字", injected);
    return;
  }
  g_rec.total = total;
  g_rec.doneCount++;
  g_rec.doneMs = millis();
  g_rec.wantDone = true;
  uint32_t have = 0;
  for (uint32_t k = 0; k < total; ++k)
    if (g_recSeen[k >> 3] & (1u << (k & 7u))) have++;
  g_rec.miss = (total > have) ? (total - have) : 0;
  Serial.printf("[rec] ⏹ RECDONE total=%lu 已收=%lu 缺=%lu（dup=%lu bad=%lu）"
                "→ 等 %d ms 对账%s\n",
                (unsigned long)total, (unsigned long)g_rec.got,
                (unsigned long)g_rec.miss, (unsigned long)g_rec.dup,
                (unsigned long)g_rec.badrec, g_pp.recwait,
                injected ? "（注入）" : "");
}

// 回执（下行，**无 xor**）。★ 调用前必须已经 flush 过 SD（见 recReconcile）
static void recSendAck(uint32_t got, uint32_t total, bool ok) {
  char b[64];
  const int n = snprintf(b, sizeof(b), "$RECACK,%lu,%lu,%s\n",
                         (unsigned long)got, (unsigned long)total,
                         ok ? "ok" : "bad");
  if (n > 0) {
    Serial1.write((const uint8_t *)b, (size_t)n);
    Serial1.flush();               // 115200 下 ~3 ms；别让回执排在后头
  }
  g_rec.ackGot = got;
  g_rec.ackTotal = total;
  Serial.printf("[rec] → $RECACK,%lu,%lu,%s\n",
                (unsigned long)got, (unsigned long)total, ok ? "ok" : "bad");
}

// 对账（**主循环**调，只有它碰 SD 句柄）：
//   ① i 从 0 连续、无缺号（以 total 为准）  ② 实存条数 == total
//   ③ flush + 落盘字节数复核               ④ 全对 → ok / 不对 → bad（触发整批重发）
static void recReconcile(uint32_t waited) {
  g_rec.wantDone = false;
  const uint32_t total = g_rec.total;
  uint32_t have = 0;
  for (uint32_t k = 0; k < total && k < REC_MAX; ++k)
    if (g_recSeen[k >> 3] & (1u << (k & 7u))) have++;
  const uint32_t miss  = (total > have) ? (total - have) : 0;
  const uint32_t extra = (g_rec.got > have) ? (g_rec.got - have) : 0;
  g_rec.miss = miss;

  // ③ flush + 确保真的落盘（行数和字节数都要和盘上 size() 对得上）
  bool diskOk = true;
  uint32_t fsz = 0;
  if (g_recFileOpen) {
    g_recFh.flush();
    fsz = (uint32_t)g_recFh.size();
    diskOk = (g_rec.written == total) && (fsz == g_rec.bytes);
  } else if (g_pp.recfile) {
    diskOk = false;                // 该落盘却没开文件 → 不能报 ok
  }
  const bool ok = (miss == 0) && (extra == 0) && (g_rec.got == total) && diskOk;

  if (ok) {
    g_rec.ackState  = 1;
    g_rec.confirmed = true;
    g_rec.gaveUp    = false;
    Serial.printf("[rec] ok got=%lu total=%lu（行=%lu 字节=%lu 等=%lums）\n",
                  (unsigned long)g_rec.got, (unsigned long)total,
                  (unsigned long)g_rec.written, (unsigned long)fsz,
                  (unsigned long)waited);
    recSendAck(g_rec.got, total, true);
    return;
  }

  g_rec.ackState = 2;
  Serial.printf("[rec] ⚠ 不完整 got=%lu total=%lu 缺=%lu\n",
                (unsigned long)g_rec.got, (unsigned long)total,
                (unsigned long)miss);
  if (miss) {                      // 缺号明细：最多列 8 个 i，方便和电控日志对表
    char gap[128];
    int gl = 0;
    int cnt = 0;
    gap[0] = 0;
    for (uint32_t k = 0; k < total && cnt < 8; ++k) {
      if (!(g_recSeen[k >> 3] & (1u << (k & 7u)))) {
        gl += snprintf(gap + gl, sizeof(gap) - (size_t)gl, "%s%lu",
                       cnt ? "," : "", (unsigned long)k);
        cnt++;
        if (gl >= (int)sizeof(gap) - 8) break;
      }
    }
    Serial.printf("[rec]   缺号明细：%s%s\n", gap, (miss > 8) ? " …" : "");
  }
  if (extra)
    Serial.printf("[rec]   多出 %lu 条（i≥total，或 total 报小了）\n",
                  (unsigned long)extra);
  if (!diskOk)
    Serial.printf("[rec]   落盘不符：行=%lu/%lu 字节=%lu（应为 %lu）file=%d\n",
                  (unsigned long)g_rec.written, (unsigned long)total,
                  (unsigned long)fsz, (unsigned long)g_rec.bytes,
                  g_recFileOpen ? 1 : 0);
  if (g_rec.retry < REC_RETRY_MAX && !g_rec.gaveUp) {
    g_rec.retry++;
    Serial.printf("[rec] → %d ms 窗口内没凑齐，要电控整批重发（第 %lu/%d 次）\n",
                  g_pp.recwait, (unsigned long)g_rec.retry, REC_RETRY_MAX);
    recSendAck(g_rec.got, total, false);
  } else {
    g_rec.gaveUp = true;
    Serial.printf("[rec] ⚠⚠ 重试 %d 次用完 → 不再来回；保留可用记录并标「未确认」"
                  "（got=%lu total=%lu 缺=%lu）\n",
                  REC_RETRY_MAX, (unsigned long)g_rec.got, (unsigned long)total,
                  (unsigned long)miss);
  }
}

// 主循环每圈调（和 drainAckEvidence 并排）：$REC 落盘 + $RECDONE 后的对账。
// ★ 顺序很关键：先把环里剩的记录写进文件，再判要不要对账 —— 这样对账时
//   written/bytes/文件 size() 一定是最新的（"实存条数"才查得准）。
void drainRec() {
  // ---- 1) 落盘：每 32 行 flush 一次，别每条都刷 SD ----
  uint32_t pend = 0;
  while (g_recRing && g_recRingN > 0 && g_recTail != g_recHead) {
    const uint16_t t = g_recTail;
    RecEv *e = &g_recRing[t];
    if (g_recFileOpen) {
      const int n = g_recFh.printf(
          "{\"i\":%u,\"seq\":%u,\"cmd\":\"%s\",\"arg\":%u,\"ms\":%lu,"
          "\"ok\":%s}\n",
          (unsigned)e->i, (unsigned)e->seq, cmdName((int)e->cmd),
          (unsigned)e->arg, (unsigned long)e->ms, e->ok ? "true" : "false");
      if (n > 0) {
        g_rec.written++;
        g_rec.bytes += (uint32_t)n;
      }
      pend++;
      if (pend >= 32) { g_recFh.flush(); pend = 0; }
    } else if (g_pp.recfile) {
      if ((g_recNoFile++ % 200u) == 0u)
        Serial.printf("[rec] ⚠ 没有 rec 文件（本轮没开记录 / SD 打不开）→ 到目前 "
                      "%lu 条没落盘\n", (unsigned long)g_recNoFile);
    }
    g_recTail = (uint16_t)((t + 1) % (uint16_t)g_recRingN);
  }
  if (g_recFileOpen && pend) g_recFh.flush();       // 尾批：环空了再落一次

  // ---- 2) 对账（凑齐了就立刻判；没凑齐就等满 recwait）----
  if (!g_rec.wantDone) return;
  const uint32_t waited = (uint32_t)(millis() - g_rec.doneMs);
  const bool allIn = (g_rec.got >= g_rec.total) && (g_recHead == g_recTail);
  if (!allIn && waited < (uint32_t)g_pp.recwait) return;
  recReconcile(waited);
}

// ---------------------------------------------------------------------
// 台架钩子（只给验收用，比赛绝不调用）
// ---------------------------------------------------------------------
// UART1 打成本地环回 → 把 n 条 $REC 真写进 TX → 从 RX 回来：UART 驱动 + 32 KB RX
// 环 → stsTask → 记录环 → rec_*.jsonl + $RECACK，**整条链路真的走一遍**。
static int  g_recBlastN = 0, g_recBlastSkip = -1, g_recBlastBad = 0;
static int  g_recBlastDup = 1, g_recBlastStallMs = 0;
static bool g_recBlastBusy = false;

static void recBlastTask(void *arg) {
  (void)arg;
  const int n     = g_recBlastN;
  const int skip  = g_recBlastSkip;
  const int badK  = g_recBlastBad;
  const int dupN  = g_recBlastDup;
  const int stall = g_recBlastStallMs;
  uart_set_loop_back(UART_NUM_1, true);
  if (stall > 0 && g_stsTaskH) {
    vTaskSuspend(g_stsTaskH);
    Serial.printf("[rec] 台架：stsTask 已挂起（模拟解析任务被卡住，整批数据只能先落在"
                  " UART RX 环里）\n");
  }
  char buf[96];
  uint32_t sent = 0;
  size_t bytes = 0;
  const uint32_t t0 = millis();
  for (int pass = 0; pass < dupN; ++pass) {
    for (int i = 0; i < n; ++i) {
      if (i == skip) continue;
      const char *cm = "F";
      int arg = 40;
      if (i % 17 == 0)      { cm = "L"; arg = 50; }
      else if (i % 23 == 0) { cm = "R"; arg = 50; }
      else if (i % 31 == 0) { cm = "S"; arg = 0;  }
      if (i == n - 1)       { cm = "E"; arg = 0;  }     // 最后一条是收尾指令 E
      const bool okv = (badK > 0) && (i >= n - badK);   // 末 badK 条标 bad
      const int len = snprintf(buf, sizeof(buf), "$REC,%d,%u,%s,%d,%lu,%s\n",
                               i, (unsigned)(1000u + (unsigned)i), cm, arg,
                               (unsigned long)(1000UL + (unsigned long)i * 13UL),
                               okv ? "ok" : "bad");
      if (len <= 0) continue;
      Serial1.write((const uint8_t *)buf, (size_t)len);
      bytes += (size_t)len;
      ++sent;
      if ((i & 31) == 0) vTaskDelay(1);                 // 别把 TX FIFO 打满卡死
    }
    if (pass + 1 < dupN) vTaskDelay(pdMS_TO_TICKS(30));
  }
  // 批尾：起止都含（dupi 时只发一条，覆盖整批）
  int len = snprintf(buf, sizeof(buf), "$RECBATCH,%d,%d,%d\n", 0, n - 1, n);
  if (len > 0) { Serial1.write((const uint8_t *)buf, (size_t)len); bytes += (size_t)len; }
  // 本轮结束（**必须在关环回之前发**，否则我们自己收不到）
  len = snprintf(buf, sizeof(buf), "$RECDONE,%d\n", n);
  if (len > 0) { Serial1.write((const uint8_t *)buf, (size_t)len); bytes += (size_t)len; }
  Serial1.flush();                                      // 等 TX 真发完（环回 = 已进 RX）
  const uint32_t ms = millis() - t0;
  if (stall > 0 && g_stsTaskH) vTaskDelay(pdMS_TO_TICKS(30));
  uart_set_loop_back(UART_NUM_1, false);
  if (stall > 0 && g_stsTaskH) {
    vTaskResume(g_stsTaskH);
    Serial.printf("[rec] 台架：stsTask 已恢复 → 开始消化 RX 环里积压的 %u B\n",
                  (unsigned)bytes);
  }
  Serial.printf("[rec] 台架：灌完 %lu 条 / %u B，用时 %lu ms（%.0f B/s）\n",
                (unsigned long)sent, (unsigned)bytes, (unsigned long)ms,
                (ms > 0) ? ((double)bytes * 1000.0 / (double)ms) : 0.0);
  vTaskDelay(pdMS_TO_TICKS(3000));                      // 等 stsTask 解析 + 主循环对账
  recPrintStat();
  g_recBlastBusy = false;
  vTaskDelete(nullptr);
}

static void recBlastBegin(int n, int skip, int badK, int dupN, int stallMs) {
  if (g_recBlastBusy) { Serial.println("[rec] 台架：上一批还在灌，等它完"); return; }
  if (n <= 0 || n > REC_MAX) {
    Serial.printf("[rec] 台架：n 只认 1..%d\n", REC_MAX);
    return;
  }
  if (skip >= n) skip = -1;
  if (badK < 0) badK = 0;
  if (badK > n) badK = n;
  if (dupN < 1) dupN = 1;
  g_recBlastN = n; g_recBlastSkip = skip; g_recBlastBad = badK;
  g_recBlastDup = dupN; g_recBlastStallMs = stallMs;
  g_recBlastBusy = true;
  Serial.printf("[rec] 台架：UART1 环回灌 %d 条 × %d 遍（跳过 i=%d，bad=%d）%s\n",
                n, dupN, skip, badK,
                (stallMs > 0) ? "，期间挂起 stsTask（测 RX 环吃不吃得下整批）" : "");
  xTaskCreatePinnedToCore(recBlastTask, "recblast", 4096, nullptr, 1, nullptr, 1);
}

'''

# =====================================================================
# ② 一轮的开始/收尾 + 文件回读复核（插在 evidenceOpen 之前：这里 evOpen 已可见）
# =====================================================================
SEC_B = r'''// ---- 5.1.4 一轮的开始/收尾（**只在主循环里调**，和 evidenceOpen/Close 同处）----
//   ★ 文件句柄只由主循环碰：stsTask 只解析/计数，落盘和收口都在这里。
static void recRoundBegin() {
  recResetState(nullptr);
  if (g_recFileOpen) { g_recFh.close(); g_recFileOpen = false; }
  g_recFh = File();
  if (!g_pp.recfile) {
    Serial.println("[rec] recfile=0 → 本轮 $REC 只计数、不落盘（$RECACK 照发）");
    return;
  }
  char p[80];
  snprintf(p, sizeof(p), "%s/logs/rec_%03d.jsonl", evRoot(), g_runIndex);
  g_recFh = evOpen(p, true);
  g_recFileOpen = (bool)g_recFh;
  if (!g_recFileOpen) {
    Serial.printf("[rec] ⚠ 打不开 %s → 本轮 $REC 只计数、不落盘\n", p);
    return;
  }
  Serial.printf("[rec] 开始记录 → %s（$REC 逐条一行，每 32 行 flush；"
                "$RECDONE 后等 %d ms 对账）\n", p, g_pp.recwait);
}

static void recRoundEnd() {
  if (!g_recFileOpen && g_rec.frames == 0 && g_rec.total == 0) return;   // 本轮没它的事
  uint32_t sz = 0;
  if (g_recFileOpen) {
    g_recFh.flush();
    sz = (uint32_t)g_recFh.size();
    g_recFh.close();
    g_recFileOpen = false;
  }
  g_recFh = File();
  Serial.printf("[rec] 本轮收尾：got=%lu total=%lu miss=%lu dup=%lu bad=%lu "
                "unparsable=%lu retry=%lu ack=%s 落盘=%lu 行/%lu 字节（盘上 %lu）\n",
                (unsigned long)g_rec.got, (unsigned long)g_rec.total,
                (unsigned long)g_rec.miss, (unsigned long)g_rec.dup,
                (unsigned long)g_rec.badrec, (unsigned long)g_rec.unparsable,
                (unsigned long)g_rec.retry, recAckName(),
                (unsigned long)g_rec.written, (unsigned long)g_rec.bytes,
                (unsigned long)sz);
  g_rec.wantDone = false;
}

// 把 rec_<run>.jsonl 从卡上**回读**一遍：行数 / 坏行 / 首行 / 末行（落盘复核）
static void recVerifyFile() {
  if (g_recFileOpen) g_recFh.flush();
  char p[80];
  snprintf(p, sizeof(p), "%s/logs/rec_%03d.jsonl", evRoot(), g_runIndex);
  File f = evOpen(p, false);
  if (!f) {
    Serial.printf("[rec] NG 打不开 %s（没落盘？）\n", p);
    return;
  }
  uint32_t lines = 0, badLines = 0;
  char first[200] = {0}, last[200] = {0}, ln[220];
  while (f.available()) {
    size_t k = f.readBytesUntil('\n', ln, sizeof(ln) - 1);
    if (k == 0) break;
    ln[k] = 0;
    while (k && (ln[k - 1] == '\r')) ln[--k] = 0;
    if (!k) continue;
    ++lines;
    if (strncmp(ln, "{\"i\":", 5) != 0) ++badLines;
    if (lines == 1) snprintf(first, sizeof(first), "%s", ln);
    snprintf(last, sizeof(last), "%s", ln);
  }
  f.close();
  Serial.printf("[rec] 文件 %s %u 字节 行数=%lu 坏行=%lu\n",
                p, (unsigned)f.size(), (unsigned long)lines,
                (unsigned long)badLines);
  Serial.printf("[rec] 首行 %s\n", first);
  Serial.printf("[rec] 末行 %s\n", last);
}

// 打印 rec_<run>.jsonl 的前 n 行原文
static void recPrintHead(int n) {
  if (n <= 0) n = 3;
  if (g_recFileOpen) g_recFh.flush();
  char p[80];
  snprintf(p, sizeof(p), "%s/logs/rec_%03d.jsonl", evRoot(), g_runIndex);
  File f = evOpen(p, false);
  if (!f) { Serial.printf("[rec] NG 打不开 %s\n", p); return; }
  char ln[220];
  int cnt = 0;
  while (f.available() && cnt < n) {
    size_t k = f.readBytesUntil('\n', ln, sizeof(ln) - 1);
    if (k == 0) break;
    ln[k] = 0;
    while (k && (ln[k - 1] == '\r')) ln[--k] = 0;
    if (!k) continue;
    Serial.printf("[rec] L%d %s\n", ++cnt, ln);
  }
  f.close();
}

'''

# =====================================================================
# ③ `rec` 串口命令分支
# =====================================================================
CMD_REC = r'''  } else if (line == "rec" || line.startsWith("rec ")) {
    // E8 执行日志（§5.1.4）：统计 + 台架注入。★ 注入一律走 stsDispatchLine()，
    // 和真 UART 收到时**同一条**解析路径，绝不另写一套。
    String a = line.substring(3);
    a.trim();
    if (a.isEmpty()) {
      recPrintStat();
      Serial.printf("[rec] 用法：rec | rec reset | rec inject <帧> | rec blast [n] | "
                    "rec blast gap <n> <i> | rec blast bad <n> <k> | "
                    "rec blast dup <n> | rec stall [n] | rec file | rec head <n>\n");
    } else if (a == "reset") {
      recResetState("串口 rec reset");
      Serial.println("[rec] 统计/位图/环已清零（rec_*.jsonl 继续追加，已落盘的证据不删）");
    } else if (a.startsWith("inject ")) {
      String s = a.substring(7);
      s.trim();
      Serial.printf("[rec] 注入（测试，不是真 STM32 发来的）：%s\n", s.c_str());
      stsDispatchLine(s.c_str(), true);
    } else if (a == "blast" || a.startsWith("blast ")) {
      String b = a.substring(5);
      b.trim();
      int n = 800, skip = -1, badK = 0, dupN = 1;
      if (b.startsWith("gap ")) {
        n = b.substring(4).toInt();
        const int p1 = b.indexOf(' ', 4);
        skip = (p1 > 0) ? b.substring(p1 + 1).toInt() : -1;
      } else if (b.startsWith("bad ")) {
        n = b.substring(4).toInt();
        const int p1 = b.indexOf(' ', 4);
        badK = (p1 > 0) ? b.substring(p1 + 1).toInt() : 10;
      } else if (b.startsWith("dup ")) {
        n = b.substring(4).toInt();
        dupN = 2;
      } else if (!b.isEmpty()) {
        n = b.toInt();
      }
      recBlastBegin(n, skip, badK, dupN, 0);
    } else if (a == "stall" || a.startsWith("stall ")) {
      String b = a.substring(5);
      b.trim();
      int n = b.isEmpty() ? REC_MAX : b.toInt();
      if (n <= 0 || n > REC_MAX) n = REC_MAX;
      recBlastBegin(n, -1, 0, 1, 2500);      // 挂起 stsTask 直到整批发完
    } else if (a == "file") {
      recVerifyFile();
    } else if (a.startsWith("head ")) {
      recPrintHead(a.substring(5).toInt());
    } else {
      Serial.printf("[rec] NG 未知子命令 '%s'\n", a.c_str());
      recPrintStat();
    }
'''

def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args(argv)

    raw = INO.read_bytes().decode("utf-8")
    assert "\r\n" in raw, "文件不是 CRLF，先别动"
    text = raw.replace("\r\n", "\n")
    lines = text.split("\n")
    n0 = len(lines)
    log: list[str] = []

    def find(sub: str, what: str) -> int:
        hits = [i for i, l in enumerate(lines) if sub in l]
        if len(hits) != 1:
            raise SystemExit(f"[FATAL] 锚点不唯一（{what}）：{sub!r} 命中 {len(hits)} 处 {hits[:6]}")
        return hits[0]

    def sub_line(sub: str, old: str, new: str, what: str) -> None:
        i = find(sub, what)
        if old not in lines[i]:
            raise SystemExit(f"[FATAL] 行内锚点不对（{what}）：{lines[i]!r}")
        lines[i] = lines[i].replace(old, new, 1)
        log.append(f"{what}: L{i+1} 行内替换 {old!r} → {new!r}")

    def insert_after(sub: str, block: str, what: str) -> None:
        i = find(sub, what)
        new = block.rstrip("\n").split("\n")
        lines[i + 1:i + 1] = new
        log.append(f"{what}: L{i+2} 起插入 {len(new)} 行")

    def insert_before(sub: str, block: str, what: str) -> None:
        i = find(sub, what)
        new = block.rstrip("\n").split("\n")
        lines[i:i] = new
        log.append(f"{what}: L{i+1} 前插入 {len(new)} 行")

    def replace_range(sub_start: str, sub_end: str, block: str, what: str) -> None:
        i = find(sub_start, what + "-start")
        j = find(sub_end, what + "-end")
        if j < i:
            raise SystemExit(f"[FATAL] 区间反了（{what}）：{i}..{j}")
        new = block.rstrip("\n").split("\n")
        lines[i:j + 1] = new
        log.append(f"{what}: L{i+1}..L{j+1} 整段替换为 {len(new)} 行")

    # ---------------- E1: 结构体注释里的默认值 16 → 32 ----------------
    sub_line("int   rxbuf;", "默认 16", "默认 32", "E1 rxbuf 注释")

    # ---------------- E2: 结构体新增 recfile / recwait ----------------
    insert_after("int   acktrig;   // 0=any", r'''  // ---- E8 执行日志（$REC/$RECBATCH/$RECDONE，§5.1.4）----
  int   recfile;   // 1=$REC 逐条落盘 /logs/rec_<run>.jsonl（默认） 0=只计数不写卡
  int   recwait;   // 收到 $RECDONE 后等多少 ms 再对账（默认 1000，等补传尾巴）''',
                 "E2 结构体加 recfile/recwait")

    # ---------------- E3: g_pp 静态初始化补齐 ----------------
    replace_range("40, TS_REV_MAX_DEF, TS_VFRAC_DEF, ACK_MARGIN_DEF, 1};",
                  "40, TS_REV_MAX_DEF, TS_VFRAC_DEF, ACK_MARGIN_DEF, 1};",
                  r'''                   40, TS_REV_MAX_DEF, TS_VFRAC_DEF, ACK_MARGIN_DEF, 1,
                   32, 0,      // rxbuf=32 KB（★ 800 条整批突发，原来 16）、acktrig=any
                   1, 1000};   // recfile=1 逐条落盘、recwait=1000 ms（RECDONE 后对账窗口）''',
                  "E3 g_pp 初始化")

    # ---------------- E4: 多一个文件句柄 g_recFh ----------------
    sub_line("File   g_logFh, g_cmdFh, g_ackFh;", "g_ackFh;",
             "g_ackFh, g_recFh;", "E4 加 g_recFh")

    # ---------------- E5: 插入 §5.1.4 整节 ----------------
    i512 = find("5.1.2 上行行分发", "E5 定位 5.1.2")
    if not lines[i512 - 1].startswith("// ===="):
        raise SystemExit("[FATAL] 5.1.2 上面不是分隔线，先别动")
    lines[i512 - 1:i512 - 1] = SEC_A.rstrip("\n").split("\n") + [""]
    log.append(f"E5 §5.1.4 整节：L{i512} 前插入 {len(SEC_A.rstrip(chr(10)).split(chr(10))) + 1} 行")

    # ---------------- E6: 分发里加三个前缀判断 ----------------
    insert_after('if (strncmp(line, "$CMD,", 5) == 0) return;', r'''  // ---- §5.1.4 E8 执行日志：**没有 xor**，绝不能落到下面 $ACK 的异或分支 ----
  //   顺序有讲究：$RECDONE / $RECBATCH 必须先判（$REC 是它们的前缀）
  if (strncmp(line, "$RECACK,", 8) == 0) return;   // 我们自己发的回执（环回测试会回来）
  if (strncmp(line, "$RECDONE", 8) == 0) { recDoneLine(line, injected); return; }
  if (strncmp(line, "$RECBATCH,", 10) == 0) { recBatchLine(line, injected); return; }
  if (strncmp(line, "$REC,", 5) == 0) { recLine(line, injected); return; }''',
                 "E6 分发加 $REC 系列")

    # ---------------- E7: 超长行也算"不可解析" ----------------
    insert_after("        g_ack.trunc++;", r'''        g_rec.unparsable++;          // §5.1.4：超长/截断单独计数，不写卡
        Serial.printf("[rec] ✗ 不可解析（行超长 >%d B，截断丢弃）→ 查 RX 环/波特率\n",
                      (int)sizeof(line) - 2);''', "E7 超长行计数")

    # ---------------- E8: 一轮开始 → rec 文件 ----------------
    insert_after("ackSnapNow();",
                 r'''  recRoundBegin();   // §5.1.4：开 /logs/rec_<run>.jsonl + 位图清零''',
                 "E8 evidenceOpen 挂 recRoundBegin")

    # ---------------- E9: 一轮收尾 → rec 收口 ----------------
    insert_after("void evidenceClose() {",
                 r'''  recRoundEnd();                 // §5.1.4：rec_<run>.jsonl flush+close+本轮统计''',
                 "E9 evidenceClose 挂 recRoundEnd")

    # ---------------- E10: 插入 SEC_B（在 evidenceOpen 之前） ----------------
    iEO = find("void evidenceOpen() {", "E10 定位 evidenceOpen")
    lines[iEO:iEO] = SEC_B.rstrip("\n").split("\n") + [""]
    log.append(f"E10 rec 一轮开始/收尾/回读：L{iEO+1} 前插入 "
               f"{len(SEC_B.rstrip(chr(10)).split(chr(10))) + 1} 行")

    # ---------------- E11: loop 里每圈落盘+对账 ----------------
    insert_after("  drainAckEvidence();",
                 r'''  drainRec();                      // §5.1.4：$REC 落盘 + $RECDONE 后对账/回执''',
                 "E11 loop 挂 drainRec")

    # ---------------- E12: stat 里加 rec 行 ----------------
    insert_before("// 三阶段定位：最近一次解算结果", r'''    // E8 执行日志（§5.1.4）：验收要求的 7 个字段一行看全
    Serial.printf("[stat] rec got=%lu total=%lu miss=%lu dup=%lu bad=%lu retry=%lu ack=%s\n",
                  (unsigned long)g_rec.got, (unsigned long)g_rec.total,
                  (unsigned long)g_rec.miss, (unsigned long)g_rec.dup,
                  (unsigned long)g_rec.badrec, (unsigned long)g_rec.retry,
                  recAckName());
    Serial.printf("[stat] recx rx=%lu unparsable=%lu batches=%lu batchgap=%lu written=%lu "
                  "bytes=%lu drops=%lu done=%lu file=%d confirmed=%d gaveup=%d "
                  "recfile=%d recwait=%dms ring=%d\n",
                  (unsigned long)g_rec.frames, (unsigned long)g_rec.unparsable,
                  (unsigned long)g_rec.batches, (unsigned long)g_rec.batchGap,
                  (unsigned long)g_rec.written, (unsigned)g_rec.bytes,
                  (unsigned long)g_rec.drops, (unsigned long)g_rec.doneCount,
                  g_recFileOpen ? 1 : 0, g_rec.confirmed ? 1 : 0,
                  g_rec.gaveUp ? 1 : 0, g_pp.recfile, g_pp.recwait, g_recRingN);''',
                 "E12 stat 加 rec 行")

    # ---------------- E13: rec 命令分支 ----------------
    iSTS = find('} else if (line == "sts" || line.startsWith("sts ")) {', "E13 定位 sts 分支")
    lines[iSTS:iSTS] = CMD_REC.rstrip("\n").split("\n")
    log.append(f"E13 rec 命令分支：L{iSTS+1} 前插入 "
               f"{len(CMD_REC.rstrip(chr(10)).split(chr(10)))} 行")

    # ---------------- E14: setup 里 RX 环 32 KB + 打印实际值 ----------------
    i_rx = find("const int use = (kb >= 1 && kb <= 64) ? kb : 16;", "E14 定位 rxbuf")
    j_rx = find('use, (kb >= 1) ? "来自 params.txt 的 rxbuf"', "E14 定位 printf 尾")
    new_rx = r'''    const int use = (kb >= 1 && kb <= 64) ? kb : 32;   // ★ 默认 32 KB（原来 16）
    const size_t asked  = (size_t)use * 1024u;       // 800 条 × ~30 B ≈ 24 KB 整批突发
    const size_t actual = Serial1.setRxBufferSize(asked);   // **必须在 begin() 之前**
    Serial.printf("[uart] RX 环缓冲 = %u 字节（请求 %d KB，%s）；800 条 × ~30 B ≈ 24 KB 的"
                  "整批突发靠它 + [rec] 记录环两层接住\n",
                  (unsigned)actual, use,
                  (kb >= 1) ? "来自 params.txt 的 rxbuf" : "默认 32 KB（params.txt 没写）");
    if (actual != asked)
      Serial.printf("[uart] ⚠ setRxBufferSize 没吃下（实际 %u ≠ 请求 %u）—— 大概率是 "
                    "Serial1.begin() 已经跑过了\n", (unsigned)actual, (unsigned)asked);'''
    lines[i_rx:j_rx + 1] = new_rx.split("\n")
    log.append(f"E14 setup RX 环：L{i_rx+1}..L{j_rx+1} 替换为 12 行（默认 32 KB + 打印实际值）")

    # ---------------- E15: 参数默认值 ----------------
    sub_line("  g_pp.rxbuf     = 16;", "16", "32", "E15a planParamsDefault rxbuf=32")
    insert_after("  g_pp.acktrig   = 0;", r'''  g_pp.recfile   = 1;               // $REC 逐条落盘（默认开）
  g_pp.recwait   = 1000;            // $RECDONE 后等 1 s 再对账''',
                 "E15b planParamsDefault 加 recfile/recwait")

    # ---------------- E16: 参数校验 ----------------
    insert_after('if (!strcmp(k, "acktrig"))', r'''  // ---- E8 执行日志（§5.1.4）----
  if (!strcmp(k, "recfile"))   { if (v >= 0.0f && v <= 1.0f)     { g_pp.recfile = (int)lroundf(v); return 0; } return 2; }
  if (!strcmp(k, "recwait"))   { if (v >= 0.0f && v <= 10000.0f) { g_pp.recwait = (int)lroundf(v); return 0; } return 2; }''',
                 "E16 planParamApply 加 recfile/recwait")

    # ---------------- E17: 参数存盘 ----------------
    sub_line('"rxbuf %d\\nacktrig %d\\n",', '"rxbuf %d\\nacktrig %d\\n",',
             '"rxbuf %d\\nacktrig %d\\nrecfile %d\\nrecwait %d\\n",', "E17a 存盘格式串")
    sub_line("g_pp.vfrac, g_pp.ackmargin, g_pp.ackauto, g_pp.rxbuf, g_pp.acktrig);",
             "g_pp.acktrig);", "g_pp.acktrig, g_pp.recfile, g_pp.recwait);",
             "E17b 存盘参数表")
    sub_line("  char buf[800];", "char buf[800];", "char buf[1024];", "E17c 存盘缓冲 1024")

    # ---------------- E18: 参数打印 ----------------
    insert_after('tag, g_pp.ackmargin, g_pp.ackauto, ackTrigName(), g_pp.rxbuf);',
                 r'''  Serial.printf("%s rec recfile=%d（1=$REC 逐条落盘 /logs/rec_<run>.jsonl）"
                " recwait=%dms（$RECDONE 后对账窗口）\n", tag, g_pp.recfile, g_pp.recwait);''',
                 "E18 planPrintParams 加 rec 行")

    # ---------------- E19: 早期读 params 的缓冲要装得下整个文件 ----------------
    sub_line("static char buf[256];", "static char buf[256];",
             "static char buf[1024];", "E19a early rxbuf 缓冲 256→1024")
    sub_line("  char buf[768];", "char buf[768];", "char buf[1024];", "E19b planParamsLoad 缓冲 768→1024")

    # ---------------- E20: set 用法提示 ----------------
    sub_line('"rarg|revmax|ackmargin|ackauto|rxbuf|acktrig> <值>', "rxbuf|acktrig>",
             "rxbuf|acktrig|recfile|recwait>", "E20a set 用法")
    sub_line('"ytarget_y tspitch ubias useyolo rarg revmax ackmargin ackauto rxbuf acktrig）',
             "rxbuf acktrig）", "rxbuf acktrig recfile recwait）", "E20b set NG 提示参数表")

    # ---------------- E21: setup 里申请记录环 ----------------
    insert_after("  ackStateInit();", r'''  recStateInit();               // §5.1.4：$REC 记录环（PSRAM 1024 条）+ 位图''',
                 "E21 setup 调 recStateInit")

    # ---------------- E22: 记住 stsTask 句柄（rec stall 台架要暂停它） ----------------
    sub_line('xTaskCreatePinnedToCore(stsTask, "sts2hz", 3072, nullptr, 1, nullptr, 0);',
             "1, nullptr, 0);", "1, &g_stsTaskH, 0);", "E22 stsTask 句柄")

    out = "\n".join(lines)
    for s in log:
        print("  " + s)
    print(f"[patch] 行数 {n0} → {len(lines)}（+{len(lines)-n0}）")
    # 自检：不能出现裸 \r、不能有 BOM、括号配平粗查
    if "\r" in out:
        raise SystemExit("[FATAL] 输出里有裸 \\r")
    for tok in ("$REC,", "$RECBATCH,", "$RECDONE", "$RECACK,", "drainRec", "recRoundBegin"):
        print(f"[patch] 自检 {tok!r} 出现 {out.count(tok)} 次")
    if args.check:
        print("[patch] --check：不写文件")
        return 0
    INO.write_bytes(out.replace("\n", "\r\n").encode("utf-8"))
    print(f"[patch] 已写回 {INO}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
