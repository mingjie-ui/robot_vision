#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""_patch_zone2_discrete.py —— 把 zone2_nav.ino 的决策改成离散模式（mode 2）

为什么用 Python 改 .ino：
  * 文件是 **UTF-8（无 BOM）+ CRLF**，PowerShell 文本往返会改编码/换行（硬约束禁止）；
  * 每一处替换都 assert "锚点唯一"，改错了立刻炸，不会静默改坏。

用法：
    python tools\\_patch_zone2_discrete.py --check   # 只校验锚点，不写文件
    python tools\\_patch_zone2_discrete.py           # 校验 + 写文件（先备份 .bak_before_discrete）

新增内容（对应需求逐条）：
  1. §1.5 常数/参数/阶段枚举/动作闸门（g_planMode / g_motionArmed / g_smPhase）
  2. cmdTask：mode 2 只看 g_motionArmed（S_INFER 期间只可能发 S）+ [tx] 指令流回显
  3. §8.2 离散状态机（S_IDLE/SNAP/INFER/DECIDE/TURN/DRIVE/VERIFY/DONE/FAIL）、
     参数持久化（/sdcard/zone2/params.txt）、[plan] 迁移日志、run jsonl 追加字段、
     仿真台（sim on，只给验收用）
  4. 串口命令：mode / set / plan / tx / sim / hold
  5. setup/loop 接入（默认 mode 2；mode 1 原样保留做对照）
"""

from __future__ import annotations

import argparse
import shutil
import sys
from pathlib import Path

INO = Path(r"D:\robot_vision\esp32\zone2_nav\zone2_nav.ino")
BAK = INO.with_suffix(".ino.bak_before_discrete")

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass


# =====================================================================
# 1) §1.5 常数 / 参数 / 阶段枚举（放在所有使用点之前）
# =====================================================================
OLD_1 = r'''// ---- 串口喂图验证 ----
#define UPLOAD_MAX_BYTES  (96 * 1024)  // 一张 320×240 q30 JPEG 约 10~20 KB
'''

NEW_1 = r'''// ---- 串口喂图验证 ----
#define UPLOAD_MAX_BYTES  (96 * 1024)  // 一张 320×240 q30 JPEG 约 10~20 KB

// =====================================================================
// 1.5 离散模式（mode 2）：拍一张 → 静止推理 → 精确动作 → 停 → 再拍
// =====================================================================
// 实现见 §8.2。老模式（mode 1，"边走边算"）**原样保留**做对照，串口 `mode 1/2` 切换。
// 为什么默认离散：单帧推理 1.9~2.1 s，连续模式里这 2 秒车一直在动，"照片对应的位置"
// 和"发指令时的位置"差半米以上；开环底盘（无航向闭环）上这是硬伤。
#define PLAN_MODE_DEFAULT    2       // 上电默认：2=离散（1=老的连续模式）
#define SINGLE_TURN_MAX_DEG  45.0f   // 单次转角上限（防一次转过头）
#define CUM_TURN_MAX_DEG    180.0f   // 一轮累计转角上限（防原地打转）
#define BLIND_FIX_DEG        90.0f   // 蓝红都看不见 → 左转 90°（单次被截到 SINGLE_TURN_MAX_DEG）
#define RED_ONLY_FIX_DEG     45.0f   // 只见红不见蓝 → 右转 45°
#define BLIND_FIX_MAX           2    // 一轮里 BLIND_FIX 最多几次
#define RED_ONLY_FIX_MAX        3    // 一轮里 RED_ONLY_FIX 最多几次
#define PLAN_MAX_SHOTS          8    // 一轮最多拍几张
#define PRE_MOVE_STOP_MS      200    // 每次动作前先显式发这么久 S
#define POST_STOP_MS          300    // 动作结束后先发这么久 S 再拍照（防拖影/防还在动）
#define SNAP_SETTLE_MS        120    // 进 S_SNAP 后再等这么久才按快门
#define VERIFY_CONFIRM_MS     700    // S_VERIFY 里两次"仍然进入"复核的最小间隔
#define YEST_INVALID_RETRY      2    // yest 无效时最多重拍几次（**绝不盲走**）

// 状态机阶段（10 Hz 任务也要看，所以放在最前面）
enum PlanPhase {
  PH_IDLE = 0, PH_SNAP, PH_INFER, PH_DECIDE, PH_TURN, PH_DRIVE, PH_VERIFY, PH_DONE, PH_FAIL
};

inline const char *phaseName(int p) {
  switch (p) {
    case PH_IDLE:   return "S_IDLE";
    case PH_SNAP:   return "S_SNAP";
    case PH_INFER:  return "S_INFER";
    case PH_DECIDE: return "S_DECIDE";
    case PH_TURN:   return "S_TURN";
    case PH_DRIVE:  return "S_DRIVE";
    case PH_VERIFY: return "S_VERIFY";
    case PH_DONE:   return "S_DONE";
    default:        return "S_FAIL";
  }
}

// 可调参数：串口 set 改，自动存 /sdcard/zone2/params.txt，开机读回
// （硬要求：**不许为了改参数重编译**）
struct PlanParams {
  float degps;     // 满力（arg=100）时每秒转多少度
  float mmps;      // F,100 时每秒走多少 mm
  int   lag;       // 起步延迟 ms。正 = 停指令后还会多走/多转的时长（指令时长扣掉它）；
                   //              负 = 实测是"起步滞后"（指令时长加上它）。
                   //              一个带符号的数就能同时表达"起步滞后"和"停车滑行"两种底盘。
  int   turnarg;   // 转向力度
  int   fwdarg;    // 直行力度
  float align;     // 对准容差 deg
  float gain;      // °/e：横向偏差 e=1 时车头要修多少度
  float ytarget;   // 目标 yest(mm)：让车头越过 y=750 的判别区交界线
};

PlanParams g_pp = {35.0f, 600.0f, 150, 50, 40, 3.0f, 30.0f, 650.0f};

// 模式与动作闸门（10 Hz 任务读，必须 volatile）
volatile int  g_planMode    = PLAN_MODE_DEFAULT;  // 1=连续（老） 2=离散（新）
volatile bool g_motionArmed = false;              // ★ 只有 true 才允许发 F/L/R；推理期间必为 false
volatile int  g_smPhase     = PH_IDLE;            // 当前状态机阶段（[plan]/[tx] 用）
bool          g_txLog       = true;               // 10 Hz 指令流回显（验收证据；tx 0 关掉）
'''


# =====================================================================
# 2) cmdTask：mode 2 的动作闸门 + [tx] 回显
# =====================================================================
OLD_2 = r'''    // 按两段计划取当前该发的指令
    const uint32_t t = millis() - g_segT0;
    const uint32_t m0 = g_seg[0].ms;
    const uint32_t m1 = g_seg[1].ms;
    int c, a;
    if (t < m0)                     { c = g_seg[0].cmd; a = g_seg[0].arg; }
    else if (t < m0 + m1)           { c = g_seg[1].cmd; a = g_seg[1].arg; }
    else                            { c = 3;             a = 0; }   // 周期剩余 → 停
    if (c == 3) a = 0;
'''

NEW_2 = r'''    const uint32_t t = millis() - g_segT0;
    int c, a;
    if (g_planMode == 2) {
      // ---- 离散模式：**只有**状态机把 g_motionArmed 置 1 时才允许发动作 ----
      // 推理（S_INFER）期间 g_motionArmed 一定是 0（planStep 里 planStopMotion()），
      // 所以这一段只可能发出 S —— 这就是"推理期间车必须绝对静止"的唯一保障点。
      // 别再往这里加别的分支：绕过这个闸门 = 车会带着推理延迟乱跑。
      if (!g_motionArmed)          { c = 3; a = 0; }
      else if (t < g_seg[0].ms)    { c = g_seg[0].cmd; a = g_seg[0].arg; }
      else                         { c = 3; a = 0; }        // 动作时长走完 → 立刻停
    } else {
      // ---- mode 1：老的"两段计划"（边走边算），原样保留做对照 ----
      const uint32_t m0 = g_seg[0].ms;
      const uint32_t m1 = g_seg[1].ms;
      if (t < m0)                     { c = g_seg[0].cmd; a = g_seg[0].arg; }
      else if (t < m0 + m1)           { c = g_seg[1].cmd; a = g_seg[1].arg; }
      else                            { c = 3;             a = 0; }   // 周期剩余 → 停
    }
    if (c == 3) a = 0;
'''


OLD_2B = r'''    Serial1.printf("%s*%02X\n", body, x);                    // 真发
'''

NEW_2B = r'''    Serial1.printf("%s*%02X\n", body, x);                    // 真发
    // 指令流回显（USB CDC，独立于给 STM32 的那条 UART）：验收时要证明
    // "S_INFER 期间 10 Hz 全是 S"，靠的就是这一行。tx 0 可关。
    if (g_txLog && g_running) {
      const int32_t dtx = (int32_t)(millis() - g_runStartMs);
      Serial.printf("[tx] %ld %s %s,%d\n", (long)(dtx < 0 ? 0 : dtx),
                    (g_planMode == 2) ? phaseName(g_smPhase) : "CONT", cmdName(c), a);
    }
'''


# =====================================================================
# 3) §8.2 离散状态机（在"串口命令"之前插入）
# =====================================================================
OLD_3 = r'''// =====================================================================
// 8. 串口命令（把证据拷回电脑 / 喂图验证）
// =====================================================================
void dumpFile(const String &path) {
'''

NEW_3 = r'''// =====================================================================
// 8.2 离散模式（mode 2）状态机 —— 拍一张 → 静止推理 → 精确动作 → 停 → 再拍
// =====================================================================
// 用户的核心要求，逐条落到代码里：
//   ① "三张照片是理想情况" —— 每转完一次都回 S_SNAP **重新拍**，第 2 张及以后
//      就是用来再修一次的（现场转多/转少都会被下一张看到）；只有 |Δθ| ≤ align 的
//      **那一张**照片才允许拿去算前进时长（planDecide 的 aligned 分支）。
//   ② "推理期间车必须绝对静止" —— g_motionArmed 是唯一闸门：S_INFER 里清零，10 Hz
//      任务的 mode 2 分支只看它，因此这段时间只可能发 S；进 S_INFER 之前还会把两段
//      计划显式写成 S，防止上一次动作的尾巴漏出去。
//   ③ 预防措施 —— 旋转阶段蓝区消失 → 左转 90°（BLIND_FIX）；只见红不见蓝 → 右转 45°
//      （RED_ONLY_FIX）；两者单次都被截到 SINGLE_TURN_MAX_DEG(45°)。
//   ④ "确认转对角度后要记下相对出发累计转了多少度" —— g_pl.cumDeg（右正左负），
//      每次转向动作**发出时**累加，[plan] / run jsonl / plan 命令里都能看到。
//
// 迁移图（和用户给的图一一对应）：
//   S_IDLE → S_SNAP → S_INFER → S_DECIDE
//     S_DECIDE ├ 蓝区 conf ≥ CONF_MIN_BLUE 且 |Δθ| ≤ align → aligned=1 → S_DRIVE / S_VERIFY
//              ├ 蓝区 conf ≥ CONF_MIN_BLUE 但没对准          → S_TURN(Δθ)
//              ├ 没蓝、有红（conf ≥ CONF_MIN）               → S_TURN(右 45°)
//              └ 蓝红都没有                                  → S_TURN(左 90°)
//     S_TURN / S_DRIVE 时长到 → 强制 S → 回 S_SNAP 再拍
//     S_VERIFY 满足 → S（停稳 STOP_CONFIRM_MS=2s）→ S_DONE；不满足 → 回 S_SNAP
//   超限 → S_FAIL（单次 45° / 累计 ±180° / BLIND≤2 / RED≤3 / 拍照≤8）

// ---- 参数：默认值 / 打印 / 赋值 / 存盘 / 读回 ----
#define PLAN_PARAM_PATH_SD   "/zone2/params.txt"   // SD 上的固定位置（现场换卡也找得到）
#define PLAN_PARAM_PATH_LFS  "/zone2_params.txt"   // SD 不可用时的兜底

static void planParamsDefault() {
  g_pp.degps = 35.0f; g_pp.mmps = 600.0f; g_pp.lag = 150;
  g_pp.align = 3.0f;  g_pp.turnarg = 50;  g_pp.fwdarg = 40;
  g_pp.gain = 30.0f;  g_pp.ytarget = 650.0f;
}

static void planPrintParams(const char *tag) {
  Serial.printf("%s degps=%.2f mmps=%.1f lag=%d align=%.2f turnarg=%d fwdarg=%d "
                "gain=%.2f ytarget=%.1f\n",
                tag, (double)g_pp.degps, (double)g_pp.mmps, g_pp.lag, (double)g_pp.align,
                g_pp.turnarg, g_pp.fwdarg, (double)g_pp.gain, (double)g_pp.ytarget);
  // 折算后的**实际**速率：改完参数一眼能看出"到底会转多快、走多快"
  Serial.printf("%s 实际速率：转 %.2f°/s（= degps %.2f × turnarg %d/100）  "
                "直行 %.1f mm/s（= mmps %.1f × fwdarg %d/100）\n",
                tag, (double)(g_pp.degps * g_pp.turnarg / 100.0f), (double)g_pp.degps,
                g_pp.turnarg, (double)(g_pp.mmps * g_pp.fwdarg / 100.0f),
                (double)g_pp.mmps, g_pp.fwdarg);
}

// 0 = 已应用；1 = 未知参数；2 = 数值超范围。
// 串口 set 与 params.txt 走同一个函数，避免两套解析对不上。
static int planParamApply(const char *k, float v) {
  if (!strcmp(k, "degps"))   { if (v >= 1.0f && v <= 2000.0f)   { g_pp.degps = v; return 0; } return 2; }
  if (!strcmp(k, "mmps"))    { if (v >= 10.0f && v <= 20000.0f) { g_pp.mmps = v; return 0; } return 2; }
  if (!strcmp(k, "lag"))     { if (v >= -2000.0f && v <= 3000.0f) { g_pp.lag = (int)lroundf(v); return 0; } return 2; }
  if (!strcmp(k, "align"))   { if (v >= 0.0f && v <= 90.0f)     { g_pp.align = v; return 0; } return 2; }
  if (!strcmp(k, "turnarg")) { if (v >= 1.0f && v <= 100.0f)    { g_pp.turnarg = (int)lroundf(v); return 0; } return 2; }
  if (!strcmp(k, "fwdarg"))  { if (v >= 1.0f && v <= 100.0f)    { g_pp.fwdarg = (int)lroundf(v); return 0; } return 2; }
  if (!strcmp(k, "gain"))    { if (v >= 1.0f && v <= 200.0f)    { g_pp.gain = v; return 0; } return 2; }
  if (!strcmp(k, "ytarget")) { if (v >= 0.0f && v <= 1500.0f)   { g_pp.ytarget = v; return 0; } return 2; }
  return 1;
}

// 存盘：SD 优先（LittleFS 只有 1 MB，实测常被证据写满，所以只做兜底）。
// 返回 1=SD 2=LittleFS 0=都没写进（只在本机内存里）。
static int planParamsSave(const char *why) {
  char buf[384];
  const int n = snprintf(buf, sizeof(buf),
      "# zone2_nav 离散模式参数（串口 set 自动写这里；删掉即恢复默认）\n"
      "degps %.3f\nmmps %.3f\nlag %d\nalign %.3f\nturnarg %d\nfwdarg %d\ngain %.3f\n"
      "ytarget %.1f\n",
      (double)g_pp.degps, (double)g_pp.mmps, g_pp.lag, (double)g_pp.align,
      g_pp.turnarg, g_pp.fwdarg, (double)g_pp.gain, (double)g_pp.ytarget);
  const char *where = "SD/LittleFS 都写不进（只在本机内存里，重启丢）";
  int whereId = 0;

  if (sdMount(false)) {
    SD_MMC.mkdir("/zone2");
    File f = SD_MMC.open(PLAN_PARAM_PATH_SD, FILE_WRITE);
    if (f) {
      const size_t w = f.print(buf);
      f.flush();
      f.close();
      File chk = SD_MMC.open(PLAN_PARAM_PATH_SD, FILE_READ);
      const size_t sz = chk ? (size_t)chk.size() : 0;
      if (chk) chk.close();
      if (w == (size_t)n && sz == (size_t)n) { where = PLAN_PARAM_PATH_SD "（SD）"; whereId = 1; }
      else Serial.printf("[plan] ⚠ 参数落盘复核不符（写 %u，卡上 %u，应为 %d）\n",
                         (unsigned)w, (unsigned)sz, n);
    }
  }
  if (whereId == 0) {
    // LittleFS 兜底：先看余量，别把分区写死（写死之后连存图都会失败）
    const size_t tot = (size_t)LittleFS.totalBytes(), used = (size_t)LittleFS.usedBytes();
    if (tot > used && (tot - used) > (8u << 10)) {
      File f = LittleFS.open(PLAN_PARAM_PATH_LFS, FILE_WRITE);
      if (f) { f.print(buf); f.flush(); f.close(); where = PLAN_PARAM_PATH_LFS "（LittleFS）"; whereId = 2; }
    }
  }
  Serial.printf("[plan] 参数已保存（%s）→ %s\n", why, where);
  return whereId;
}

// 读回：返回应用了几项；-1 = 没有文件（用默认值）
static int planParamsLoad() {
  char buf[448];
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
  int ok = 0;
  char *save = nullptr;
  for (char *ln = strtok_r(buf, "\r\n", &save); ln; ln = strtok_r(nullptr, "\r\n", &save)) {
    if (ln[0] == '#' || ln[0] == 0) continue;
    char k[24] = {0};
    float v = 0.0f;
    if (sscanf(ln, "%23s %f", k, &v) != 2) continue;
    if (planParamApply(k, v) == 0) ok++;
  }
  return ok;
}

// ---------------------------------------------------------------------
// 8.2.1 仿真台（**只给验收/回归用，比赛绝不打开**）
// ---------------------------------------------------------------------
// 离散模式最关键的几件事（转一次就对准 / 见红不见蓝右转 45° / 全盲左转 90° 且超限
// S_FAIL）都要"车真的转了、画面真的变了"才验得出来。手上没有会动的底盘时画面永远
// 不变，闭环闭合不了，那几条就只能靠嘴说。所以这里做一个**极简被控对象**：
//   * 采集、推理（照跑，耗时还是 1.9 s）、10 Hz 指令、落盘、状态机 —— 全是真的；
//   * 只有"检测框"改成按当前位姿算出来（`sim on` 才生效，默认关）。
// 这点很重要：如果连推理都换成假的，"推理期间是否静止"就没意义了。
struct SimPlant {
  bool    on;
  float   yawDeg;      // 车头（右正）
  float   yMm;         // 车中心在场地 y 上的位置
  float   xMm;         // 横向（0 = 红蓝分界线，红区在左 x<0、蓝区在右 x>0）
  float   turnErrDeg;  // 每次转向的额外误差（模拟"转多了/转少了"）
  uint8_t hide;        // bit0=隐藏蓝区 bit1=隐藏红区
};
static SimPlant g_sim = {false, 0.0f, 0.0f, 0.0f, 0.0f, 0};

// 按当前位姿把两块垫子投成检测框。e / top / btm 的定义与真机完全一致，
// 因此 yest 反推回来正好等于 g_sim.yMm（这条顺带验证"照片→距离"那段算法）。
static int simDets(int w, int h, Det *out, int maxOut) {
  if (!g_sim.on) return 0;
  const float halfW = 0.5f * CAM_FOV_H_DEG * DEG2RAD;
  const float k = ((float)h / (float)w) * 2.0f * tanf(halfW);
  const float tanHalfW = tanf(halfW);
  const float th = g_sim.yawDeg * DEG2RAD;
  int n = 0;
  for (int i = 0; i < 2 && n < maxOut; ++i) {
    if (i == 0 && (g_sim.hide & 1)) continue;          // 蓝
    if (i == 1 && (g_sim.hide & 2)) continue;          // 红
    const float px = (i == 0) ? 375.0f : -375.0f;      // 垫子中心 x
    const float py = 1125.0f;                          // 垫子中心 y（红蓝同 y 范围 750~1500）
    const float dx = px - g_sim.xMm;
    const float dy = py - g_sim.yMm;
    const float fwd   = dy * cosf(th) + dx * sinf(th); // 沿车头方向
    const float right = dx * cosf(th) - dy * sinf(th); // 横向（右正）
    if (fwd < 120.0f) continue;                        // 到身后/脚下了 → 看不见
    const float e = tanf(atan2f(right, fwd)) / tanHalfW;
    if (fabsf(e) > 1.5f) continue;                     // 出视场
    // 纵向：远边 y=1500 / 近边 y=750 各投一次（与 estYFromTop 完全互逆）
    float top = -0.5f, btm = 1.0f;
    if (1500.0f > g_sim.yMm + 60.0f) {
      const float thf = atan2f(CAM_HEIGHT_MM, 1500.0f - g_sim.yMm);
      top = 0.5f + tanf(thf - CAM_PITCH_DEG * DEG2RAD) / k;
    }
    if (750.0f > g_sim.yMm + 60.0f) {
      const float thn = atan2f(CAM_HEIGHT_MM, 750.0f - g_sim.yMm);
      btm = 0.5f + tanf(thn - CAM_PITCH_DEG * DEG2RAD) / k;
    }
    if (btm > 1.0f) btm = 1.0f;
    if (top < -0.5f) top = -0.5f;
    if (btm <= top + 0.02f) continue;                  // 只剩一条线 → 当没看见
    const float span = atanf(375.0f / fwd);            // 垫子半宽张角
    float wr = tanf(span) / tanHalfW;                  // 占画面半宽的比例
    if (wr > 1.6f) wr = 1.6f;
    const float cx = w * 0.5f * (1.0f + e);
    const float hw = w * 0.5f * wr;
    Det d;
    d.cls  = i;
    d.conf = (i == 0) ? 0.80f : 0.60f;
    d.x0 = cx - hw; d.x1 = cx + hw;
    d.y0 = top * h; d.y1 = btm * h;
    out[n++] = d;
  }
  return n;
}

// 动作发出时按参数模型推进被控对象（和固件自己的折算完全一致 → "转一次就对准"可验证；
// turnErrDeg 用来故意制造残余角，验证"第 2 张照片再修一次"）。
static void simApplyTurn(int cmd, uint32_t durMs) {
  if (!g_sim.on) return;
  const float rate = g_pp.degps * (g_pp.turnarg / 100.0f);               // °/s
  const float deg = rate * ((float)durMs + (float)g_pp.lag) / 1000.0f;   // 场景：停指令后还会多转 lag ms
  g_sim.yawDeg += ((cmd == 2) ? deg : -deg) + g_sim.turnErrDeg;
}

static void simApplyDrive(uint32_t durMs) {
  if (!g_sim.on) return;
  const float rate = g_pp.mmps * (g_pp.fwdarg / 100.0f);                 // mm/s
  const float d = rate * ((float)durMs + (float)g_pp.lag) / 1000.0f;
  const float th = g_sim.yawDeg * DEG2RAD;
  g_sim.yMm += d * cosf(th);
  g_sim.xMm += d * sinf(th);
}

static void simPrint() {
  Serial.printf("[sim] %s yaw=%+.1f° y=%.0fmm x=%+.0fmm hide=%d turnErr=%+.1f°"
                "（红区在左 x<0，蓝区在右 x>0）\n",
                g_sim.on ? "ON" : "OFF", (double)g_sim.yawDeg, (double)g_sim.yMm,
                (double)g_sim.xMm, (int)g_sim.hide, (double)g_sim.turnErrDeg);
}

// ---------------------------------------------------------------------
// 8.2.2 状态机本体
// ---------------------------------------------------------------------
struct PlanState {
  int      phase;
  uint32_t tPhase;        // 进入本阶段的 millis
  uint32_t tMotionEnd;    // 动作预计结束时刻
  uint32_t verifyT0;      // S_VERIFY 开始计时的时刻（"连续停稳 2 s"）
  uint32_t tVerify;       // S_VERIFY 里上一次复核的时刻
  bool     motionLive;    // 动作已经发出去了
  bool     terminalLogged;
  int      shots, blindFixes, redFixes, yestNg, snapFail;
  float    cumDeg;        // 带符号累计转角（右正左负）
  bool     aligned;       // 当前这张照片是否已确认对准
  bool     hasBlue, hasRed;
  float    conf, redConf, e, area, top, btm, yest;
  int      shotW, shotH;
  uint32_t decMs;
  float    distMm, durMs, turnDeg, turnReqDeg;
  int      lastCmd, lastArg;
};

static PlanState g_pl;

static void planStateDefaults() {
  memset(&g_pl, 0, sizeof(g_pl));
  g_pl.phase = PH_IDLE;
  g_pl.yest  = -1.0e6f;
  g_pl.shotW = 320;
  g_pl.shotH = 240;
  g_pl.lastCmd = 3;
  g_smPhase = PH_IDLE;
}

// "动作闸门"归零 + 两段计划写成 S。**每一次动作前后都必须调它**
// （动作前：显式发 S 停稳；动作后：强制 S）。
static void planStopMotion() {
  g_motionArmed = false;
  segSet(0, 3, 0, 0xFFFFFFFFu);
  segSet(1, 3, 0, 0);
  g_pl.motionLive = false;
}

// [plan] 迁移行 —— 验收要求"每次状态切换打一行"，字段固定：
//   [plan] <from>-><to> reason=<..> deg=<..> cum=<..> shots=<..>
static void planGo(int to, const char *reason, float deg) {
  const int from = g_pl.phase;
  if (from == to) return;
  g_pl.phase  = to;
  g_pl.tPhase = millis() ? millis() : 1;
  if (to == PH_VERIFY) { g_pl.verifyT0 = 0; g_pl.tVerify = 0; }
  if (to == PH_SNAP)   { g_pl.snapFail = 0; }
  if (to == PH_TURN || to == PH_DRIVE) { g_pl.motionLive = false; }
  g_smPhase = to;
  Serial.printf("[plan] %s->%s reason=%s deg=%+.1f cum=%+.1f shots=%d\n",
                phaseName(from), phaseName(to), reason ? reason : "-",
                (double)deg, (double)g_pl.cumDeg, g_pl.shots);
}

static void planFail(const char *why) {
  Serial.printf("[plan] FAIL reason=%s → 停车（cum=%+.1f° shots=%d blind=%d red=%d）\n",
                why, (double)g_pl.cumDeg, g_pl.shots, g_pl.blindFixes, g_pl.redFixes);
  g_finished = true;
  planStopMotion();
  planGo(PH_FAIL, why, 0);
}

// 把这一张照片的测量算出来（公式与 decide() 完全一致，只是换成离散模式的状态）
static void planMeasure(const Det *dets, int n) {
  g_pl.hasBlue = false;
  g_pl.hasRed  = false;
  g_pl.conf    = 0.0f;
  g_pl.redConf = 0.0f;
  g_pl.e = 0.0f; g_pl.area = 0.0f; g_pl.top = 0.0f; g_pl.btm = 0.0f;
  g_pl.yest = -1.0e6f;
  const Det *blue = nullptr, *red = nullptr;
  float bc = 0.0f, rc = 0.0f;
  for (int i = 0; i < n; ++i) {
    if (dets[i].cls == 0 && dets[i].conf > bc) { bc = dets[i].conf; blue = &dets[i]; }
    if (dets[i].cls == 1 && dets[i].conf > rc) { rc = dets[i].conf; red  = &dets[i]; }
  }
  g_pl.conf    = bc;
  g_pl.redConf = rc;
  g_pl.hasRed  = (red != nullptr && rc >= CONF_MIN);
  if (!blue || bc < CONF_MIN_BLUE) return;
  g_pl.hasBlue = true;
  const int w = g_pl.shotW, h = g_pl.shotH;
  const float cx = (blue->x0 + blue->x1) * 0.5f;
  g_pl.e    = (cx - w * 0.5f) / (w * 0.5f);
  g_pl.area = ((blue->x1 - blue->x0) * (blue->y1 - blue->y0)) / (float)(w * h);
  g_pl.btm  = blue->y1 / (float)h;
  g_pl.top  = blue->y0 / (float)h;
  g_pl.yest = estYFromTop(g_pl.top, w, h);
}

// run_*.jsonl 追一行：**老字段一个不动**，只往后追加离散模式的字段
static void planLogJson(const char *reason) {
  if (!g_evidenceOpen || !g_logFh) return;
  char json[512];
  const int n = g_lastN;
  const Det *dets = g_lastDets;
  int32_t el = (int32_t)(millis() - g_runStartMs);
  if (el < 0) el = 0;
  snprintf(json, sizeof(json),
           "{\"t\":%ld,\"f\":%d,\"n\":%d,\"cls\":%d,\"conf\":%.2f,"
           "\"box\":[%.0f,%.0f,%.0f,%.0f],\"e\":%.2f,\"area\":%.3f,"
           "\"top\":%.3f,\"btm\":%.3f,\"yest\":%.0f,"
           "\"cmd\":\"%s\",\"arg\":%d,\"enter\":%d,\"stop\":%d,\"inf\":1,\"ims\":%lu,"
           "\"phase\":\"%s\",\"cum_deg\":%.1f,\"shots\":%d,\"aligned\":%d,"
           "\"dist_mm\":%.0f,\"dur_ms\":%lu,\"reason\":\"%s\"}",
           (long)el, g_frameSeq, n,
           n > 0 ? dets[0].cls : -1, n > 0 ? dets[0].conf : 0.0f,
           n > 0 ? dets[0].x0 : 0.0f, n > 0 ? dets[0].y0 : 0.0f,
           n > 0 ? dets[0].x1 : 0.0f, n > 0 ? dets[0].y1 : 0.0f,
           (double)g_pl.e, (double)g_pl.area, (double)g_pl.top, (double)g_pl.btm,
           (double)g_pl.yest, cmdName(g_pl.lastCmd), g_pl.lastArg,
           (g_pl.phase == PH_VERIFY || g_pl.phase == PH_DONE) ? 1 : 0,
           (g_pl.phase == PH_DONE) ? 1 : 0,
           (unsigned long)g_lastInferMs, phaseName(g_pl.phase), (double)g_pl.cumDeg,
           g_pl.shots, g_pl.aligned ? 1 : 0, (double)g_pl.distMm,
           (unsigned long)g_pl.durMs, reason ? reason : "-");
  g_logFh.println(json);
  g_logFh.flush();
}

// 转向：请求角 → 截到单次上限 → 查累计上限 → 按 degps×arg/100 算时长（扣 LAG）
static void planTurn(float reqDeg, const char *reason) {
  float d = reqDeg;
  if (d >  SINGLE_TURN_MAX_DEG) d =  SINGLE_TURN_MAX_DEG;
  if (d < -SINGLE_TURN_MAX_DEG) d = -SINGLE_TURN_MAX_DEG;
  if (fabsf(g_pl.cumDeg + d) > CUM_TURN_MAX_DEG) {
    Serial.printf("[plan] NG 累计转角会超 ±%.0f°（现在 %+.1f°，再加 %+.1f°）→ 不转，停车\n",
                  (double)CUM_TURN_MAX_DEG, (double)g_pl.cumDeg, (double)d);
    planFail("cum_limit");
    return;
  }
  const float rate = g_pp.degps * (g_pp.turnarg / 100.0f);      // °/s（按 arg 线性折算）
  float dur = (rate > 0.2f) ? (fabsf(d) / rate * 1000.0f - (float)g_pp.lag) : 0.0f;
  if (dur < 60.0f)   dur = 60.0f;
  if (dur > 6000.0f) dur = 6000.0f;
  g_pl.turnReqDeg = reqDeg;
  g_pl.turnDeg    = d;
  g_pl.durMs      = dur;
  g_pl.lastCmd    = (d > 0.0f) ? 2 : 1;                          // 右=R(2) 左=L(1)
  g_pl.lastArg    = g_pp.turnarg;
  Serial.printf("[plan] 转向请求 %+.1f°（截到 %+.1f°）@%.2f°/s → dur=%.0fms cmd=%s%d\n",
                (double)reqDeg, (double)d, (double)rate, (double)dur,
                cmdName(g_pl.lastCmd), g_pl.lastArg);
  planGo(PH_TURN, reason, d);
}

// 用这一张已经"确认对准"的照片决定下一步
static void planDecide() {
  if (g_pl.hasBlue) {
    // 车头修正角：Δθ = e × gain（gain 默认 30°/e ≈ FOV_H/2 = 32.5°/e）
    const float dTheta = g_pl.e * g_pp.gain;
    if (fabsf(dTheta) > g_pp.align) {
      Serial.printf("[plan] 未对准：e=%+.2f → Δθ=%+.1f°（容差 %.1f°）→ 转一次再看\n",
                    (double)g_pl.e, (double)dTheta, (double)g_pp.align);
      planTurn(dTheta, "align");
      return;
    }
    // ★ 这张照片已确认对准 —— 只有到这一步才允许拿它算前进多少毫秒
    g_pl.aligned = true;
    if (g_pl.yest <= -1.0e5f) {
      Serial.printf("[plan] NG yest 无效（top=%.3f 反推到地平线以上；俯角/框不对）→ 不盲走，原地停\n",
                    (double)g_pl.top);
      g_pl.distMm = 0.0f;
      if (g_pl.yestNg < YEST_INVALID_RETRY) {
        g_pl.yestNg++;
        planGo(PH_SNAP, "yest_invalid_retry", 0);
      } else {
        planFail("yest_invalid");
      }
      return;
    }
    g_pl.distMm = g_pl.yest - g_pp.ytarget;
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
    planGo(PH_DRIVE, "aligned_drive", 0);
    return;
  }

  g_pl.aligned = false;
  if (g_pl.hasRed) {
    // 见红不见蓝 → 说明往左歪了 → 右转 45°
    if (g_pl.redFixes >= RED_ONLY_FIX_MAX) { planFail("red_fix_limit"); return; }
    g_pl.redFixes++;
    Serial.printf("[plan] 见红不见蓝 → 判定往左歪，右转 %.0f°（第 %d/%d 次）\n",
                  (double)RED_ONLY_FIX_DEG, g_pl.redFixes, RED_ONLY_FIX_MAX);
    planTurn(+RED_ONLY_FIX_DEG, "RED_ONLY_FIX");
    return;
  }
  // 蓝红都没有 → 盲区 → 左转 90°（单次被截到 45°）
  if (g_pl.blindFixes >= BLIND_FIX_MAX) { planFail("blind_fix_limit"); return; }
  g_pl.blindFixes++;
  Serial.printf("[plan] 蓝红都没有 → 盲区，左转 %.0f°（第 %d/%d 次，单次截到 %.0f°）\n",
                (double)BLIND_FIX_DEG, g_pl.blindFixes, BLIND_FIX_MAX,
                (double)SINGLE_TURN_MAX_DEG);
  planTurn(-BLIND_FIX_DEG, "BLIND_FIX");
}

// 拍一张（**调用前必须已经停稳**）。成功返回 true，并已经把原帧留证。
static bool planSnap() {
  if (!g_camOk || !g_rgb || !g_infer) return false;
  // fb_count=2 + CAMERA_GRAB_WHEN_EMPTY：直接取会拿到驱动里排队的旧帧（~200 ms 前），
  // 而离散模式的全部前提是"照片 = 当前静止位置"，所以先丢两帧再取新的。
  for (int i = 0; i < 2; ++i) {
    camera_fb_t *old = esp_camera_fb_get();
    if (old) esp_camera_fb_return(old);
  }
  camera_fb_t *fb = nullptr;
  for (int i = 0; i < 3 && !fb; ++i) {
    fb = esp_camera_fb_get();
    if (!fb) delay(40);
  }
  if (!fb) { Serial.println("[plan] NG 取帧失败（esp_camera_fb_get 返回 NULL）"); return false; }
  g_frameSeq++;
  g_pl.shotW = (int)fb->width;
  g_pl.shotH = (int)fb->height;
  const uint32_t td = millis();
  const bool ok = fmt2rgb888(fb->buf, fb->len, fb->format, g_rgb);
  g_pl.decMs = millis() - td;
  if (!ok) {
    esp_camera_fb_return(fb);
    Serial.println("[plan] NG JPEG 解码失败（fmt2rgb888）");
    return false;
  }
  evidenceFrame(fb);                 // 每张都留原帧（一轮最多 8 张，正好是规则要的证据）
  esp_camera_fb_return(fb);          // 先还帧：推理要 ~1.9 s，别占着驱动缓冲
  g_pl.shots++;
  return true;
}

// 推理一张。**调用期间车必须静止**：调用方（S_INFER / S_VERIFY 复核）都已 planStopMotion()。
static void planInferOnce() {
  g_lastN = g_infer ? g_infer->run(g_rgb, g_pl.shotW, g_pl.shotH, g_lastDets, MAX_DET) : 0;
  g_lastInferMs = g_infer ? g_infer->lastMs() : 0;
  g_inferCount++;
  if (g_sim.on) {
    // sim：真推理照跑（耗时/CPU 与正式完全一致），跑完再用仿真框覆盖结果
    g_lastN = simDets(g_pl.shotW, g_pl.shotH, g_lastDets, MAX_DET);
    Serial.printf("[sim] 位姿 yaw=%+.1f° y=%.0fmm x=%+.0fmm hide=%d → 仿真框 %d 个（覆盖真检测）\n",
                  (double)g_sim.yawDeg, (double)g_sim.yMm, (double)g_sim.xMm,
                  (int)g_sim.hide, g_lastN);
  }
  planMeasure(g_lastDets, g_lastN);
  Serial.printf("[plan] shot=%d/%d n=%d infer=%lums decMs=%lu | blue=%d cf=%.2f "
                "red=%d cf=%.2f | e=%+.2f area=%.3f top=%.3f btm=%.3f yest=%+.0f\n",
                g_pl.shots, PLAN_MAX_SHOTS, g_lastN, (unsigned long)g_lastInferMs,
                (unsigned long)g_pl.decMs, g_pl.hasBlue ? 1 : 0, (double)g_pl.conf,
                g_pl.hasRed ? 1 : 0, (double)g_pl.redConf, (double)g_pl.e,
                (double)g_pl.area, (double)g_pl.top, (double)g_pl.btm, (double)g_pl.yest);
  planLogJson("shot");
}

static bool planEnterOk() {
  return g_pl.btm >= ENTER_BOTTOM_MIN && g_pl.area >= ENTER_AREA_MIN &&
         fabsf(g_pl.e) <= ENTER_E_MAX;
}

// 状态机一步（主循环每圈调一次；除推理那 1.9 s 外都不阻塞）
static void planStep() {
  const uint32_t now = millis();
  g_smPhase = g_pl.phase;

  // 60 秒到 / 别处已判结束 → 一律进 S_FAIL（发 S）
  if (g_finished && g_pl.phase != PH_FAIL && g_pl.phase != PH_DONE) {
    planGo(PH_FAIL, "timeout_or_stop", 0);
  }

  switch (g_pl.phase) {
    case PH_IDLE:
      planStopMotion();
      planGo(PH_SNAP, "start", 0);
      return;

    case PH_SNAP:
      planStopMotion();                              // 拍照前必须是停的
      if (now - g_pl.tPhase < (uint32_t)SNAP_SETTLE_MS) return;
      if (g_pl.shots >= PLAN_MAX_SHOTS) { planFail("shot_limit"); return; }
      if (!planSnap()) {
        if (++g_pl.snapFail >= 3) { planFail("snap_fail"); return; }
        g_pl.tPhase = now;                           // 再等一个 SNAP_SETTLE_MS 重试
        return;
      }
      planGo(PH_INFER, "snap_ok", 0);
      return;

    case PH_INFER:
      planStopMotion();                              // ★ 推理期间绝对静止
      planInferOnce();
      planGo(PH_DECIDE, "infer_done", 0);
      return;

    case PH_DECIDE:
      planStopMotion();
      planDecide();
      return;

    case PH_TURN:
    case PH_DRIVE: {
      if (!g_pl.motionLive) {
        planStopMotion();                            // 动作前显式发 S（PRE_MOVE_STOP_MS）
        if (now - g_pl.tPhase < (uint32_t)PRE_MOVE_STOP_MS) return;
        if (g_pl.durMs < 1.0f) { planGo(PH_SNAP, "no_motion", 0); return; }
        g_segT0 = now;
        segSet(0, g_pl.lastCmd, g_pl.lastArg, (uint32_t)g_pl.durMs);
        segSet(1, 3, 0, 0);
        g_pl.tMotionEnd = now + (uint32_t)g_pl.durMs;
        if (g_pl.phase == PH_TURN) {
          g_pl.cumDeg += g_pl.turnDeg;               // ★ 累计角在动作发出时记
          simApplyTurn(g_pl.lastCmd, (uint32_t)g_pl.durMs);
        } else {
          simApplyDrive((uint32_t)g_pl.durMs);
        }
        g_pl.motionLive = true;
        g_motionArmed   = true;
        Serial.printf("[plan] ACT %s arg=%d dur=%lums %s deg=%+.1f cum=%+.1f\n",
                      (g_pl.phase == PH_TURN) ? "TURN" : "FWD", g_pl.lastArg,
                      (unsigned long)g_pl.durMs,
                      (g_pl.phase == PH_TURN) ? (g_pl.lastCmd == 1 ? "L" : "R") : "F",
                      (double)g_pl.turnDeg, (double)g_pl.cumDeg);
        return;
      }
      if ((int32_t)(now - g_pl.tMotionEnd) < 0) return;   // 动作还没走完
      planStopMotion();                              // 动作后强制 S
      if (g_pl.phase == PH_TURN) planGo(PH_SNAP, "turn_done", g_pl.turnDeg);
      else                       planGo(PH_SNAP, "drive_done", 0.0f);
      return;
    }

    case PH_VERIFY: {
      planStopMotion();                              // 确认期间一直停着
      if (g_pl.verifyT0 == 0) {
        // 用"刚刚确认对准的那张照片"做第一次进入判定
        if (!planEnterOk()) {
          Serial.printf("[plan] 未进入蓝区（btm=%.3f<%.2f 或 area=%.3f<%.2f 或 |e|=%.2f>%.2f）→ 回去重拍/微调\n",
                        (double)g_pl.btm, (double)ENTER_BOTTOM_MIN, (double)g_pl.area,
                        (double)ENTER_AREA_MIN, (double)fabsf(g_pl.e), (double)ENTER_E_MAX);
          planGo(PH_SNAP, "verify_not_enter", 0);
          return;
        }
        g_pl.verifyT0 = now ? now : 1;
        g_pl.tVerify  = now;
        Serial.printf("[plan] 进入判定成立（yest=%+.0f area=%.3f btm=%.3f |e|=%.2f）"
                      "→ 停车确认 %d ms\n",
                      (double)g_pl.yest, (double)g_pl.area, (double)g_pl.btm,
                      (double)fabsf(g_pl.e), STOP_CONFIRM_MS);
        planLogJson("verify_enter");
        return;
      }
      if (now - g_pl.tVerify < (uint32_t)VERIFY_CONFIRM_MS) return;
      // 复核：再拍一张 + 推理（仍然是静止的），确认"仍然进入"
      if (g_pl.shots >= PLAN_MAX_SHOTS) { planGo(PH_DONE, "shots_used", 0); return; }
      if (!planSnap()) return;
      planStopMotion();
      planInferOnce();
      g_pl.tVerify = millis();
      if (!planEnterOk()) { planGo(PH_SNAP, "verify_lost", 0); return; }
      if ((int32_t)(millis() - g_pl.verifyT0) >= (int32_t)STOP_CONFIRM_MS) {
        planGo(PH_DONE, "stopped_2s", 0);
        return;
      }
      return;
    }

    case PH_DONE:
    case PH_FAIL:
    default:
      planStopMotion();
      if (!g_pl.terminalLogged) {
        g_pl.terminalLogged = true;
        Serial.printf("[plan] %s 本轮结束：cum=%+.1f° shots=%d aligned=%d blind=%d/%d red=%d/%d\n",
                      (g_pl.phase == PH_DONE) ? "S_DONE（已进入蓝区并停稳 2 s）"
                                               : "S_FAIL（已停车，等人工/下一轮）",
                      (double)g_pl.cumDeg, g_pl.shots, g_pl.aligned ? 1 : 0,
                      g_pl.blindFixes, BLIND_FIX_MAX, g_pl.redFixes, RED_ONLY_FIX_MAX);
        planLogJson((g_pl.phase == PH_DONE) ? "done" : "fail");
        evidenceClose();
      }
      return;
  }
}

// plan 命令：当前阶段 / 累计角 / 已拍张数 / 剩余重试次数
static void planPrintState() {
  const uint32_t now = millis();
  Serial.printf("[plan] state phase=%s mode=%d tInPhase=%lums shots=%d/%d cum=%+.1f°(/±%.0f) aligned=%d\n",
                phaseName(g_pl.phase), (int)g_planMode,
                (unsigned long)(g_pl.tPhase ? (now - g_pl.tPhase) : 0),
                g_pl.shots, PLAN_MAX_SHOTS, (double)g_pl.cumDeg,
                (double)CUM_TURN_MAX_DEG, g_pl.aligned ? 1 : 0);
  Serial.printf("[plan] retry 剩余：BLIND_FIX 用了 %d/%d → 剩 %d；RED_ONLY_FIX 用了 %d/%d → 剩 %d；"
                "拍照 %d/%d → 剩 %d；yest 重拍 %d/%d；重复取帧失败 %d\n",
                g_pl.blindFixes, BLIND_FIX_MAX, BLIND_FIX_MAX - g_pl.blindFixes,
                g_pl.redFixes, RED_ONLY_FIX_MAX, RED_ONLY_FIX_MAX - g_pl.redFixes,
                g_pl.shots, PLAN_MAX_SHOTS, PLAN_MAX_SHOTS - g_pl.shots,
                g_pl.yestNg, YEST_INVALID_RETRY, g_pl.snapFail);
  Serial.printf("[plan] last e=%+.2f area=%.3f top=%.3f btm=%.3f yest=%+.0f blue=%d(cf=%.2f) "
                "red=%d(cf=%.2f) dist=%+.0fmm dur=%lums turn=%+.1f°(请求 %+.1f°) cmd=%s%d armed=%d\n",
                (double)g_pl.e, (double)g_pl.area, (double)g_pl.top, (double)g_pl.btm,
                (double)g_pl.yest, g_pl.hasBlue ? 1 : 0, (double)g_pl.conf,
                g_pl.hasRed ? 1 : 0, (double)g_pl.redConf, (double)g_pl.distMm,
                (unsigned long)g_pl.durMs, (double)g_pl.turnDeg, (double)g_pl.turnReqDeg,
                cmdName(g_pl.lastCmd), g_pl.lastArg, g_motionArmed ? 1 : 0);
  planPrintParams("[plan] params");
  simPrint();
}

static void planReset(const char *why) {
  planStateDefaults();
  planStopMotion();
  g_segT0 = millis();
  Serial.printf("[plan] 状态机复位（%s）：cum=0 shots=0 BLIND=0 RED=0\n", why);
}

// =====================================================================
// 8. 串口命令（把证据拷回电脑 / 喂图验证）
// =====================================================================
void dumpFile(const String &path) {
'''


# =====================================================================
# 4) 串口命令：mode / set / plan / tx / sim / hold
# =====================================================================
OLD_4 = r'''                  (unsigned long)g_lastSeenMs);
  }
}
'''

NEW_4 = r'''                  (unsigned long)g_lastSeenMs);
  } else if (line == "mode" || line.startsWith("mode ")) {
    // mode 1 = 老的连续模式（边走边算，保留做对照）
    // mode 2 = 离散模式（拍一张→静止推理→精确动作→停→再拍），上电默认
    String a = line.substring(4);
    a.trim();
    if (a.isEmpty()) {
      Serial.printf("[mode] 当前 mode=%d（1=连续「边走边算」 2=离散「拍-静止想-动」）；"
                    "用法：mode 1 / mode 2\n", (int)g_planMode);
    } else {
      const int m = a.toInt();
      if (m != 1 && m != 2) {
        Serial.printf("[mode] NG 只认 1 或 2，收到 '%s'\n", a.c_str());
      } else {
        g_planMode = m;
        planStopMotion();
        g_segT0 = millis();
        if (m == 2) planReset("mode 2");
        Serial.printf("[mode] → %d（%s）\n", m, (m == 2)
                      ? "离散：拍一张 → 静止推理 → 精确动作 → 停 → 再拍"
                      : "连续：老的边走边算（对照用）");
      }
    }
  } else if (line == "set" || line.startsWith("set ")) {
    // set <参数> <值> 改参数（自动存 /sdcard/zone2/params.txt，不必重编译）
    // set save / set load / set reset / set show
    String a = line.substring(3);
    a.trim();
    if (a.isEmpty() || a == "show") {
      planPrintParams("[set]");
    } else if (a == "save") {
      planParamsSave("set save");
    } else if (a == "load") {
      const int n = planParamsLoad();
      Serial.printf("[set] 从文件读回 %d 项\n", n < 0 ? 0 : n);
      planPrintParams("[set]");
    } else if (a == "reset") {
      planParamsDefault();
      planParamsSave("set reset");
      planPrintParams("[set]");
    } else {
      const int sep = a.indexOf(' ');
      const String k = (sep < 0) ? a : a.substring(0, sep);
      String v = (sep < 0) ? String("") : a.substring(sep + 1);
      v.trim();
      if (v.isEmpty()) {
        Serial.printf("[set] 用法：set <degps|mmps|lag|align|turnarg|fwdarg|gain|ytarget> <值>\n");
        planPrintParams("[set]");
      } else {
        const int rc = planParamApply(k.c_str(), v.toFloat());
        if (rc == 1) Serial.printf("[set] NG 未知参数 '%s'（可用：degps mmps lag align turnarg "
                                   "fwdarg gain ytarget）\n", k.c_str());
        else if (rc == 2) Serial.printf("[set] NG %s=%s 超范围\n", k.c_str(), v.c_str());
        else { planParamsSave("set"); planPrintParams("[set]"); }
      }
    }
  } else if (line == "plan" || line == "state") {
    planPrintState();
  } else if (line == "tx" || line.startsWith("tx ")) {
    String a = line.substring(2);
    a.trim();
    if (a == "0" || a == "off")      g_txLog = false;
    else if (a == "1" || a == "on")  g_txLog = true;
    else                             g_txLog = !g_txLog;
    Serial.printf("[tx] 10 Hz 指令流回显=%d（格式 [tx] <ms> <phase> <CMD>,<arg>）\n",
                  g_txLog ? 1 : 0);
  } else if (line == "hold") {
    // 挂起：把"发令时刻"推到 1 小时后 → 不再自动开始，等敲 r
    // （摆场地/做验收时用：要先 `sim on` 再让它动，不能一上电就跑）
    g_runStartMs = millis() + 3600000UL;
    planStopMotion();
    Serial.println("[ctl] 已挂起（不会自动开始）→ 摆好后敲 r 开始");
  } else if (line == "sim" || line.startsWith("sim ")) {
    // 仿真台（只给验收/回归用，比赛绝不打开）：真采集/真推理/真 10 Hz 都照跑，
    // 只有"检测框"按位姿算出来。详见 §8.2.1
    String a = line.substring(3);
    a.trim();
    if (a.isEmpty() || a == "show") {
      simPrint();
    } else if (a == "on") {
      g_sim.on = true;
      simPrint();
    } else if (a == "off") {
      g_sim.on = false;
      simPrint();
    } else if (a == "reset") {
      g_sim.yawDeg = 0.0f; g_sim.yMm = 0.0f; g_sim.xMm = 0.0f;
      g_sim.turnErrDeg = 0.0f; g_sim.hide = 0;
      simPrint();
    } else if (a.startsWith("pose ")) {
      float yaw = 0.0f, y = 0.0f, x = 0.0f;
      if (sscanf(a.c_str() + 5, "%f %f %f", &yaw, &y, &x) >= 2) {
        g_sim.yawDeg = yaw; g_sim.yMm = y; g_sim.xMm = x;
        simPrint();
      } else {
        Serial.println("[sim] 用法：sim pose <yaw°> <y_mm> [x_mm]（yaw 右正，y/2 是车位置）");
      }
    } else if (a.startsWith("hide ")) {
      String v = a.substring(5);
      v.trim();
      if (v == "none")      { g_sim.hide = 0; simPrint(); }
      else if (v == "blue") { g_sim.hide = 1; simPrint(); }
      else if (v == "red")  { g_sim.hide = 2; simPrint(); }
      else if (v == "both") { g_sim.hide = 3; simPrint(); }
      else Serial.println("[sim] 用法：sim hide none|blue|red|both");
    } else if (a.startsWith("err ")) {
      g_sim.turnErrDeg = a.substring(4).toFloat();
      simPrint();
    } else {
      Serial.println("[sim] 用法：sim on|off|reset|show|pose <yaw> <y> [x]|hide <none|blue|red|both>|err <deg>");
    }
  }
}
'''


# =====================================================================
# 5) stat 追加一行（参数 + 状态机进度）
# =====================================================================
OLD_5 = r'''    // 决策/标定常数（俯角给机械确认后只需要改 CAM_PITCH_DEG 一个数）
    Serial.printf("[stat] cam h=%.0fmm pitch=%.0f° fov=%.0f° padFar=%.0f | "
'''

NEW_5 = r'''    // 离散模式（mode 2）：模式/阶段/累计角/拍照/重试 + 全部可调参数与折算速率
    Serial.printf("[stat] plan mode=%d phase=%s tx=%d cum=%+.1f° shots=%d/%d aligned=%d "
                  "blind=%d/%d red=%d/%d sim=%d\n",
                  (int)g_planMode, phaseName(g_smPhase), g_txLog ? 1 : 0,
                  (double)g_pl.cumDeg, g_pl.shots, PLAN_MAX_SHOTS, g_pl.aligned ? 1 : 0,
                  g_pl.blindFixes, BLIND_FIX_MAX, g_pl.redFixes, RED_ONLY_FIX_MAX,
                  g_sim.on ? 1 : 0);
    planPrintParams("[stat]");
    // 决策/标定常数（俯角给机械确认后只需要改 CAM_PITCH_DEG 一个数）
    Serial.printf("[stat] cam h=%.0fmm pitch=%.0f° fov=%.0f° padFar=%.0f | "
'''


# =====================================================================
# 6) setup：读回参数 + 打印上限
# =====================================================================
OLD_6 = r'''  Serial.printf("[ctl] 倒计时 %d ms 后开始（串口敲 r 可提前）\n", START_DELAY_MS);
'''

NEW_6 = r'''  // ---- 离散模式参数（mode 2 用）：/sdcard/zone2/params.txt → LittleFS → 默认值 ----
  planStateDefaults();
  {
    const int np = planParamsLoad();
    Serial.printf("[plan] 参数%s（%d 项）mode=%d（上电默认 %d；mode 1=连续 2=离散）\n",
                  (np < 0) ? "没有 params.txt，用默认值" : "从文件读回",
                  (np < 0) ? 0 : np, (int)g_planMode, PLAN_MODE_DEFAULT);
    planPrintParams("[plan]");
    Serial.printf("[plan] 上限：单次 |Δθ|≤%.0f° 累计≤±%.0f° BLIND_FIX≤%d RED_ONLY_FIX≤%d "
                  "拍照≤%d 张 对准容差 %.1f°\n",
                  (double)SINGLE_TURN_MAX_DEG, (double)CUM_TURN_MAX_DEG, BLIND_FIX_MAX,
                  RED_ONLY_FIX_MAX, PLAN_MAX_SHOTS, (double)g_pp.align);
    Serial.println("[plan] 串口：mode 1/2 切模式 | set <参数> <值> 改参数 | plan 看状态 | "
                   "stat 看全部 | tx 0 关指令流回显");
  }

  Serial.printf("[ctl] 倒计时 %d ms 后开始（串口敲 r 可提前）\n", START_DELAY_MS);
'''


# =====================================================================
# 7) loop：run 开始时复位状态机 + mode 2 走离散链路
# =====================================================================
OLD_7 = r'''  if (!g_running) {
    g_running = true;
    evidenceOpen();
    Serial.println("[ctl] 开始计时");
  }
  uint32_t elapsed = now - g_runStartMs;
  if (elapsed > RUN_TIMEOUT_MS && !g_finished) {
    g_finished = true;
    Serial.println("[ctl] 60 秒到，停车");
  }
'''

NEW_7 = r'''  if (!g_running) {
    g_running = true;
    evidenceOpen();
    if (g_planMode == 2) planReset("run start");
    Serial.println("[ctl] 开始计时");
  }
  uint32_t elapsed = now - g_runStartMs;
  if (elapsed > RUN_TIMEOUT_MS && !g_finished) {
    g_finished = true;
    Serial.println("[ctl] 60 秒到，停车");
  }

  // ---- 离散模式（mode 2）：采集/推理/动作/落盘全部交给状态机 ----
  // 老模式（mode 1）继续走下面的连续链路，一个字都没改。
  if (g_planMode == 2) {
    planStep();
    delay(1);
    return;
  }
'''


# =====================================================================
# 8) r 命令：新开一轮（清证据 + 复位状态机）
# =====================================================================
OLD_8 = r'''  } else if (line == "r" || line == "run") {
    g_runStartMs = millis();
    g_running = true;
    g_finished = false;
    Serial.println("[ctl] 手动开始");
'''

NEW_8 = r'''  } else if (line == "r" || line == "run") {
    evidenceClose();                 // 一次 r = 一轮：run_NNN 从 1 开始编号
    g_runStartMs = millis();
    g_running = true;
    g_finished = false;
    planReset("manual r");
    evidenceOpen();
    Serial.println("[ctl] 手动开始");
'''


# =====================================================================
# 9) CMD_RING 加大：离散模式推理 1.9 s 期间主循环不落盘，16 条(1.6 s) 会丢
# =====================================================================
OLD_9 = r'''#define CMD_RING 16
'''

NEW_9 = r'''// 环形缓冲要能覆盖"主循环被推理卡住"的那段时间：离散模式的 S_INFER 有 1.9~2.1 s，
// 10 Hz 就是 ~21 条，16 条会在落盘前被覆盖 → cmd_*.jsonl 缺行。64 条 ≈ 6.4 s 足够。
#define CMD_RING 64
'''


REPLACEMENTS = [
    ("§1.5 常数/参数/阶段枚举", OLD_1, NEW_1),
    ("cmdTask 动作闸门", OLD_2, NEW_2),
    ("cmdTask [tx] 回显", OLD_2B, NEW_2B),
    ("§8.2 离散状态机", OLD_3, NEW_3),
    ("串口命令 mode/set/plan/tx/sim/hold", OLD_4, NEW_4),
    ("stat 追加上限/参数行", OLD_5, NEW_5),
    ("setup 读回参数", OLD_6, NEW_6),
    ("loop 接入 mode 2", OLD_7, NEW_7),
    ("r 命令复位", OLD_8, NEW_8),
    ("CMD_RING 加大", OLD_9, NEW_9),
]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true", help="只校验锚点，不写文件")
    args = ap.parse_args(argv)

    raw = INO.read_bytes()
    try:
        text = raw.decode("utf-8", "strict")
    except UnicodeDecodeError as e:
        raise SystemExit(f"[patch] 文件不是合法 UTF-8：{e}")
    if text.startswith("\ufeff"):
        raise SystemExit("[patch] 文件带 BOM，先去掉（本脚本不处理 BOM）")
    crlf = text.count("\r\n")
    lf_only = text.count("\n") - crlf
    print(f"[patch] {INO}  {len(raw)} B  行={text.count(chr(10))}  CRLF={crlf}  单独LF={lf_only}")
    if crlf and lf_only:
        raise SystemExit("[patch] 混行尾（CRLF+LF），先统一再改")
    eol = "\r\n" if crlf else "\n"

    # 已经打过就不要再打一次（否则状态机会被插两遍）
    if "8.2 离散模式（mode 2）状态机" in text:
        raise SystemExit("[patch] 这个 .ino 里已经有 §8.2 了 → 看起来已经打过补丁，"
                         "要重打请先还原 .bak_before_discrete")

    # 先全部校验（锚点必须唯一），再开始替换 —— 任何一条不匹配就整体不动
    plans = []
    for name, old, new in REPLACEMENTS:
        o = old.replace("\r\n", "\n").replace("\n", eol)
        n = new.replace("\r\n", "\n").replace("\n", eol)
        c = text.count(o)
        if c != 1:
            raise SystemExit(f"[patch] ✗ {name}：锚点出现 {c} 次（必须恰好 1 次）\n"
                             f"---- 锚点前 120 字 ----\n{o[:120]}")
        plans.append((name, o, n))
        print(f"[patch] ✓ {name}：锚点唯一（{len(o)} → {len(n)} 字符）")

    if args.check:
        print("[patch] --check 通过，未写文件")
        return 0

    out = text
    for name, o, n in plans:
        out = out.replace(o, n, 1)
    print(f"[patch] 新文件 {len(out.encode('utf-8'))} B（原 {len(raw)} B，+"
          f"{len(out.encode('utf-8')) - len(raw)} B）")

    shutil.copy2(INO, BAK)
    print(f"[patch] 备份 → {BAK}")
    INO.write_bytes(out.encode("utf-8"))
    print(f"[patch] 写入 → {INO}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
