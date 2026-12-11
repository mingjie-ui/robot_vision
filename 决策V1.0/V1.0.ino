// ============================================================================
// 决策 V1.0 —— 连续模式（边走边算）
// ----------------------------------------------------------------------------
// 算法复杂度
//   每次决策：O(k)      k = 检测框数（本工程 k ≤ 2，红/蓝两块垫）
//   每 10 Hz 控制拍：O(1)（只做 2 次"段边界比较"）
//   整轮（N 帧，边走边算 N 不固定）：O(N·k)
//   空间：O(1)（状态变量 + 2 段计划，固定大小）
// 来源：esp32/zone2_nav/zone2_nav.ino（共 6522 行；单文件内含 mode 1/2/3 三套决策，
//       靠串口命令 `mode 1|2|3` 切换，上电默认 mode 2）
//
// 本文件内容（按上表行号从源文件原样摘出）：
//   - 段计划执行机构 g_seg[] / segSet()  （原始行 1505–1540）
//   - mode 1 主分支（10Hz 任务里的两段计时）  （原始行 1578–1585）
//   - planTxEndBegin()  原始行 1627–1632
//
// 说明：这是**决策代码的归档摘录**，用于版本对照与阅读；不是完整可编译的 sketch。
//       完整可编译的固件只有一份：esp32/zone2_nav/zone2_nav.ino
// ============================================================================


// ===== 段计划执行机构 g_seg[] / segSet()  原始行 1505–1540 =====
// ---- 两段计划（"小步修正"的执行机构）----
// 主循环每次决策只写这两个段 + 起始时刻，10 Hz 任务按时序自己走：
//   段0（转向/直行，turnMs 或 runMs）→ 段1（直行）→ 剩下的时间一律 S
// 这样即使主循环卡在 2.1 秒的推理里，"转一小下就回直行"仍然精确执行。
// ★ 2026-12：段数从 2 扩到 3 —— mode 3 的"直角侧移"需要 转90° → 走Δx → 转回90°。
//   mode 1 / mode 2 只写 seg[0]/seg[1]，行为一个字没变；seg[2].ms 默认 0。
struct Seg { int8_t cmd; int8_t arg; uint32_t ms; };
volatile Seg      g_seg[3];
volatile uint32_t g_segT0 = 0;
float             g_cycleMs = CYCLE_MS_INIT;   // 决策周期（实测平滑值）

void segSet(int i, int cmd, int arg, uint32_t ms) {
  g_seg[i].cmd = (int8_t)cmd;
  g_seg[i].arg = (int8_t)arg;
  g_seg[i].ms  = ms;
}

// 发送记录：任务写、主循环读后落盘（LittleFS 只由主循环碰，避免并发写坏文件）
struct CmdRec { uint16_t seq; uint8_t cmd; uint8_t arg; uint32_t tMs; };
// 环形缓冲要能覆盖"主循环被推理卡住"的那段时间：离散模式的 S_INFER 有 1.9~2.1 s，
// 10 Hz 就是 ~21 条，16 条会在落盘前被覆盖 → cmd_*.jsonl 缺行。64 条 ≈ 6.4 s 足够。
#define CMD_RING 64
volatile CmdRec g_cmdRing[CMD_RING];
volatile uint8_t g_cmdHead = 0, g_cmdTail = 0;
// 最后一条**已发出**下行帧的 seq：$ACK 的匹配基准（回执 seq 比它新 = 这条动作之后的帧）
volatile uint16_t g_txSeqLast = 0;

// ---- 一轮结束的收尾（协议 v1.1 §2.1 的 E 帧）----
// 顺序写死：连发 E_PRE_STOP_MS 的 S,0（≥3 帧）→ 发**一帧** E,0 → 之后彻底停发。
// 为什么不能"直接停发"：STM32 侧 300 ms 收不到合法帧就判失联停车（赛规硬要求），
// 直接停会让对面记成 fault=1；E 的作用是告诉它"这是正常收尾"（协议 §6）。
// g_txEndPhase：0=正常 → 1=收尾发 S → 2=该发 E → 3=已停发
volatile int      g_txEndPhase = 0;
volatile uint32_t g_txEndT0    = 0;

void cmdTask(void *arg) {

// ===== mode 1 主分支（10Hz 任务里的两段计时）  原始行 1578–1585 =====
    } else {
      // ---- mode 1：老的"两段计划"（边走边算），原样保留做对照 ----
      const uint32_t m0 = g_seg[0].ms;
      const uint32_t m1 = g_seg[1].ms;
      if (t < m0)                     { c = g_seg[0].cmd; a = g_seg[0].arg; }
      else if (t < m0 + m1)           { c = g_seg[1].cmd; a = g_seg[1].arg; }
      else                            { c = 3;             a = 0; }   // 周期剩余 → 停
    }

// ===== planTxEndBegin()  原始行 1627–1632 =====
static void planTxEndBegin() {
  if (g_txEndPhase != 0) return;
  g_txEndT0 = millis();
  g_txEndPhase = 1;
  Serial.println("[tx] 收尾：S,0 ×≥3 帧 → E,0 → 停发");
}
