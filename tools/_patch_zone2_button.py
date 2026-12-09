#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""_patch_zone2_button.py —— 用板载 BOOT 键（GPIO0）作为比赛启动键

为什么：规则 4.6 禁止比赛时依赖电脑/无线，而原来只能串口发 `r` 启动 —— 插电脑发命令
就是违规。改成物理按键启动，串口 `r` 只作调试入口。

实现要点（逐条对应要求）：
  1. GPIO0 + INPUT_PULLUP，**低有效**；上电后先等 BTN_SETTLE_MS(1500) 再开始检测
     （GPIO0 是 strapping 脚：按住上电会进下载模式），到点打印 `[btn] boot 键就绪`；
     软件消抖：电平保持 BTN_DEBOUNCE_MS(60 ≥50) 不变才认。
  2. 按下 → 倒计时 3 s（`[btn] 按下，3 秒后开始` → `[btn] 3/2/1`）→ `[start] trigger=button t=…`；
     倒计时中再按一次 = 中止并回 IDLE。
  3. 串口 `r` 仍可用，日志写 `[start] trigger=serial`。
  4. 出发事件写进 `/logs/run_NNN.jsonl` **第一行**：event/t/trigger/modelCrc/pitch/ytarget/align。
  5. 板子上没有可控状态 LED（正面红灯是电源灯），所以只用串口反馈 —— 如实记录。
  6. `stat` 打印启动状态 IDLE / COUNTDOWN / RUNNING / DONE。

测试钩子（必须有，但要标清楚）：
  BOOT 是**物理按键**，自动化验收按不到。所以加一条串口命令 `btn`：
  把"消抖之后的那次跳变"直接注入，**走和真按键完全同一条代码路径**（倒计时 → [start]
  trigger=button → 出发事件），并在日志里先打一行 `[btn] ⚠ 电平注入（测试，不是真按）`。
  另外 `btn level` 只读 GPIO0 原始电平（真按键按下时应为 0）—— 留给人工复验。

用法：
    python tools\\_patch_zone2_button.py --check
    python tools\\_patch_zone2_button.py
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


# ---------------------------------------------------------------- ① 常数
OLD_1 = r'''#define PLAN_ENTER_Y_MIN    800.0f
'''
NEW_1 = r'''#define PLAN_ENTER_Y_MIN    800.0f

// =====================================================================
// 1.6 启动键：板载 BOOT（GPIO0）—— 规则 4.6 禁止比赛时依赖电脑/无线
// =====================================================================
// GPIO0 是 **strapping 脚**：上电/复位时被按住会进串口下载模式（固件根本不跑）。
// 所以：① 上电后先等 BTN_SETTLE_MS 再开始检测；② 绝不主动拉低它；③ README 写清楚
// "上电时不要按着启动键"。
#define BTN_PIN            0        // 板载 BOOT 键 = GPIO0，低电平有效（INPUT_PULLUP）
#define BTN_SETTLE_MS   1500        // 上电后 1.5 s 内不管按键（避开 strapping 窗口）
#define BTN_DEBOUNCE_MS   60        // 软件消抖（要求 ≥50 ms）：电平稳定这么久才算数
#define BTN_COUNTDOWN_MS 3000       // 按下 → 3 秒倒计时 → 开跑

enum StartState { SS_IDLE = 0, SS_COUNTDOWN, SS_RUNNING, SS_DONE };
volatile int g_startState   = SS_IDLE;
uint32_t     g_countdownT0  = 0;
int          g_cdDigit      = 0;
uint32_t     g_bootMs       = 0;            // setup 里的开机时刻（算 BTN_SETTLE_MS 用）
const char  *g_startTrigger = "boot";       // 最近一次出发信号来源
'''


# ---------------------------------------------------------------- ② 启动闸门（§8.3，放在串口命令之前）
OLD_2 = r'''// =====================================================================
// 8. 串口命令（把证据拷回电脑 / 喂图验证）
// =====================================================================
void dumpFile(const String &path) {
'''
NEW_2 = r'''// =====================================================================
// 8.3 启动闸门：BOOT 键 / 串口 r
// =====================================================================
// 为什么要单独一层：规则 4.6 明确禁止比赛时依赖电脑或无线，所以"发令"必须是**物理动作**。
// 串口 `r` 保留，只作调试入口，但日志里会写清楚是 serial 还是 button（证据要能分辨）。

const char *startStateName(int s) {
  switch (s) {
    case SS_IDLE:      return "IDLE";
    case SS_COUNTDOWN: return "COUNTDOWN";
    case SS_RUNNING:   return "RUNNING";
    default:           return "DONE";
  }
}

// 出发信号写进 /logs/run_NNN.jsonl 的**第一行**（规则要求"保存出发信号时间戳"）。
// 字段：event / t(板子 uptime_ms) / trigger / modelCrc / pitch / ytarget / align
static void startEventLog(const char *trigger) {
  if (!g_evidenceOpen || !g_logFh) return;
  char json[384];
  snprintf(json, sizeof(json),
           "{\"event\":\"start\",\"t\":%lu,\"trigger\":\"%s\",\"modelCrc\":\"0x%08X\","
           "\"pitch\":%.2f,\"ytarget\":%.1f,\"align\":%.2f,\"mode\":%d,\"btnPin\":%d}\n",
           (unsigned long)millis(), trigger,
           (unsigned)(g_infer ? g_infer->modelCrc() : 0u),
           (double)g_pp.pitch, (double)g_pp.ytarget, (double)g_pp.align,
           (int)g_planMode, BTN_PIN);
  g_logFh.print(json);
  g_logFh.flush();
}

// 真正开跑：一次启动 = 一轮（run_NNN 从新编号，出发事件作为第一行）
void startRunNow(const char *trigger) {
  evidenceClose();
  g_runStartMs   = millis();
  g_running      = true;
  g_finished     = false;
  g_startState   = SS_RUNNING;
  g_startTrigger = trigger;
  planReset("run start");
  evidenceOpen();
  Serial.printf("[start] trigger=%s t=%lu\n", trigger, (unsigned long)millis());
  startEventLog(trigger);
  g_cdDigit = 0;
}

// 消抖后确认的一次"按下"（真按键和测试注入都走这里，保证路径完全一样）
static void btnPressed(const char *src) {
  const uint32_t now = millis();
  if (g_startState == SS_COUNTDOWN) {
    g_startState = SS_IDLE;
    g_runStartMs = now + 3600000UL;
    planStopMotion();
    Serial.println("[btn] 再按一次 → 倒计时中止，回到 IDLE");
    return;
  }
  if (g_startState == SS_RUNNING && !g_finished) {
    Serial.println("[btn] 已在跑；要重来请 reboot 或串口 r");
    return;
  }
  g_startState  = SS_COUNTDOWN;
  g_countdownT0 = now;
  g_cdDigit     = 0;
  g_startTrigger = src;
  g_runStartMs  = now + BTN_COUNTDOWN_MS;
  planStopMotion();                       // 倒计时期间只发 S
  if (!strcmp(src, "button")) {
    Serial.println("[btn] 按下，3 秒后开始");
  } else {
    Serial.printf("[btn] 按下，3 秒后开始（来源=%s）\n", src);
  }
}

// 每圈轮询一次；电平保持不变满 BTN_DEBOUNCE_MS 才认，避免抖动误触
static void btnPoll() {
  static bool     ready    = false;
  static int      stable   = HIGH;
  static int      raw      = HIGH;
  static uint32_t rawSince = 0;
  static bool     settled  = false;
  const uint32_t now = millis();

  if (!ready) {                            // 第一次进：初始化引脚，但先不检测
    ready = true;
    pinMode(BTN_PIN, INPUT_PULLUP);
    raw = digitalRead(BTN_PIN);
    rawSince = now;
    stable = raw;
  }
  if (!settled) {
    if (now < g_bootMs + BTN_SETTLE_MS) return;      // strapping 窗口，不管它
    settled = true;
    Serial.printf("[btn] boot 键就绪（GPIO%d 低有效，消抖 %d ms；按下后 %d ms 开跑）\n",
                  BTN_PIN, BTN_DEBOUNCE_MS, BTN_COUNTDOWN_MS);
    Serial.println("[btn] ★ 提醒：上电/复位时不要按着这个键，会被当成下载模式");
    raw = digitalRead(BTN_PIN);
    stable = raw;
    rawSince = now;
    return;
  }

  const int r = digitalRead(BTN_PIN);
  if (r != raw) { raw = r; rawSince = now; return; }        // 还在抖
  if (r == stable) return;                                  // 没变化
  if ((uint32_t)(now - rawSince) < (uint32_t)BTN_DEBOUNCE_MS) return;   // 没稳够
  stable = r;
  if (stable == LOW) btnPressed("button");
}

// =====================================================================
// 8. 串口命令（把证据拷回电脑 / 喂图验证）
// =====================================================================
void dumpFile(const String &path) {
'''


# ---------------------------------------------------------------- ③ setup：引脚 + 不再自动开跑
OLD_3 = r'''  Serial.printf("[ctl] 倒计时 %d ms 后开始（串口敲 r 可提前）\n", START_DELAY_MS);
  g_runStartMs = millis() + START_DELAY_MS;
'''
NEW_3 = r'''  // ---- 启动键（BOOT=GPIO0）：从现在起不再"上电自动开跑" ----
  // 规则 4.6 要求断开电脑/无线仍能跑，而"没人按就自己跑"在赛场上是要命的（裁判还没发令）。
  // 所以默认停在 IDLE，等 BOOT 键或串口 r。
  g_bootMs = millis();
  pinMode(BTN_PIN, INPUT_PULLUP);
  g_runStartMs = millis() + 3600000UL;      // 挂起：等发令
  g_startState = SS_IDLE;
  Serial.printf("[btn] 启动键 = BOOT(GPIO%d) 低有效；上电后 %d ms 才开始检测，"
                "消抖 %d ms，按下后 %d ms 开跑\n",
                BTN_PIN, BTN_SETTLE_MS, BTN_DEBOUNCE_MS, BTN_COUNTDOWN_MS);
  Serial.println("[ctl] 不再上电自动开跑：按 BOOT 键或串口 r 启动（hold 可挂起）");
'''


# ---------------------------------------------------------------- ④ loop：轮询按键 + 倒计时 + 启动闸门
OLD_4 = r'''void loop() {
  handleSerialCommand();
  drainCmdEvidence();
'''
NEW_4 = r'''void loop() {
  handleSerialCommand();
  btnPoll();                       // BOOT 键：消抖 + 倒计时触发（每圈都轮询）
  drainCmdEvidence();
'''


OLD_5 = r'''  uint32_t now = millis();
  if (now < g_runStartMs) {                       // 倒计时阶段：只发停车
    // 摄像头从 init 起就在出图，倒计时这 8 秒不取会一直 FB-OVF
    static uint32_t idleOk = 0, idleNull = 0, lastIdleLog = 0;
    camera_fb_t *idle = esp_camera_fb_get();
    if (idle) { idleOk++; esp_camera_fb_return(idle); } else { idleNull++; }
    if (now - lastIdleLog >= 1000) {
      lastIdleLog = now;
      Serial.printf("[idle] 取到 %u 帧 / 失败 %u 次\n", (unsigned)idleOk, (unsigned)idleNull);
    }
    delay(10);
    return;
  }
  if (!g_running) {
    g_running = true;
    evidenceOpen();
    if (g_planMode == 2) planReset("run start");
    Serial.println("[ctl] 开始计时");
  }
'''
NEW_5 = r'''  uint32_t now = millis();
  if (now < g_runStartMs) {                       // 发令前 / 倒计时：只发停车
    // 摄像头从 init 起就在出图，这段时间不取会一直 FB-OVF
    static uint32_t idleOk = 0, idleNull = 0, lastIdleLog = 0;
    camera_fb_t *idle = esp_camera_fb_get();
    if (idle) { idleOk++; esp_camera_fb_return(idle); } else { idleNull++; }
    if (g_startState == SS_COUNTDOWN) {
      // 按下后的 3 秒：每秒打一个数字（和真按键完全同一个路径）
      const int32_t left = (int32_t)(g_runStartMs - now);
      const int digit = (left > 0) ? (int)((left + 999) / 1000) : 0;
      if (digit >= 1 && digit <= 3 && digit != g_cdDigit) {
        g_cdDigit = digit;
        Serial.printf("[btn] %d\n", digit);
      }
    } else if (now - lastIdleLog >= 3000) {        // IDLE：3 秒一条，别刷屏
      lastIdleLog = now;
      Serial.printf("[idle] 状态=%s 取到 %u 帧 / 失败 %u 次（等 BOOT 键或串口 r）\n",
                    startStateName(g_startState), (unsigned)idleOk, (unsigned)idleNull);
    }
    delay(10);
    return;
  }
  if (!g_running) {
    // 到点了但还没开跑 → 统一由启动闸门开跑（日志里能看出是 button 还是 serial）
    startRunNow(g_startTrigger);
  }
  if (g_finished && g_startState == SS_RUNNING) g_startState = SS_DONE;
'''


# ---------------------------------------------------------------- ⑤ 串口 r → startRunNow("serial")
OLD_6 = r'''  } else if (line == "r" || line == "run") {
    evidenceClose();                 // 一次 r = 一轮：run_NNN 从 1 开始编号
    g_runStartMs = millis();
    g_running = true;
    g_finished = false;
    planReset("manual r");
    evidenceOpen();
    Serial.println("[ctl] 手动开始");
'''
NEW_6 = r'''  } else if (line == "r" || line == "run") {
    // 调试入口（比赛用 BOOT 键；这条路径的出发事件会写 trigger=serial）
    startRunNow("serial");
'''


# ---------------------------------------------------------------- ⑥ stat：启动状态
OLD_7 = r'''    // 离散模式（mode 2）：模式/阶段/累计角/拍照/重试 + 全部可调参数与折算速率
    Serial.printf("[stat] plan mode=%d phase=%s tx=%d cum=%+.1f° shots=%d/%d aligned=%d "
'''
NEW_7 = r'''    // 启动闸门：IDLE / COUNTDOWN / RUNNING / DONE + GPIO0 原始电平（真按键按下时应为 0）
    Serial.printf("[stat] start state=%s trigger=%s t=%lums btnPin=GPIO%d raw=%d "
                  "settle=%dms debounce=%dms countdown=%dms\n",
                  startStateName(g_startState), g_startTrigger, (unsigned long)millis(),
                  BTN_PIN, digitalRead(BTN_PIN), BTN_SETTLE_MS, BTN_DEBOUNCE_MS,
                  BTN_COUNTDOWN_MS);
    // 离散模式（mode 2）：模式/阶段/累计角/拍照/重试 + 全部可调参数与折算速率
    Serial.printf("[stat] plan mode=%d phase=%s tx=%d cum=%+.1f° shots=%d/%d aligned=%d "
'''


# ---------------------------------------------------------------- ⑦ 串口 btn（测试注入）
OLD_8 = r'''  } else if (line == "hold") {
'''
NEW_8 = r'''  } else if (line == "btn" || line == "btn level") {
    // ★ 测试钩子：BOOT 是物理按键，自动化验收按不到。这里把"消抖之后的那次跳变"
    //   直接注入，走的是和真按键**完全同一条**代码路径（倒计时 → [start] trigger=button
    //   → 出发事件），并在日志里先打一行醒目标记，保证"这条不是真按"在证据里看得出来。
    //   `btn level` 只读 GPIO0 原始电平（真按键按下时应为 0），留给人工复验。
    if (line == "btn level") {
      Serial.printf("[btn] GPIO%d 原始电平=%d（%s），状态=%s\n", BTN_PIN, digitalRead(BTN_PIN),
                    digitalRead(BTN_PIN) == LOW ? "LOW=按下" : "HIGH=松开",
                    startStateName(g_startState));
    } else {
      Serial.println("[btn] ⚠ 电平注入（测试，不是真按）→ 走和真按键同一条路径");
      btnPressed("button");
    }
  } else if (line == "hold") {
'''


# ---------------------------------------------------------------- ⑧ hold 也回 IDLE
OLD_9 = r'''    g_runStartMs = millis() + 3600000UL;
    planStopMotion();
    Serial.println("[ctl] 已挂起（不会自动开始）→ 摆好后敲 r 开始");
'''
NEW_9 = r'''    g_runStartMs = millis() + 3600000UL;
    g_startState = SS_IDLE;
    planStopMotion();
    Serial.println("[ctl] 已挂起（不会自动开始）→ 按 BOOT 键或敲 r 开始");
'''


REPLACEMENTS = [
    ("① 常数/enum", OLD_1, NEW_1),
    ("② §8.3 启动闸门", OLD_2, NEW_2),
    ("③ setup 不再自动开跑", OLD_3, NEW_3),
    ("④ loop 轮询按键", OLD_4, NEW_4),
    ("④ loop 倒计时/启动闸门", OLD_5, NEW_5),
    ("⑤ r → serial", OLD_6, NEW_6),
    ("⑥ stat 启动状态", OLD_7, NEW_7),
    ("⑦ btn 注入命令", OLD_8, NEW_8),
    ("⑧ hold → IDLE", OLD_9, NEW_9),
]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args(argv)

    raw = INO.read_bytes()
    text = raw.decode("utf-8", "strict")
    crlf = text.count("\r\n")
    if crlf and (text.count("\n") - crlf):
        raise SystemExit("[btn] 混行尾，先统一")
    eol = "\r\n" if crlf else "\n"

    plans = []
    for name, old, new in REPLACEMENTS:
        o = old.replace("\r\n", "\n").replace("\n", eol)
        n = new.replace("\r\n", "\n").replace("\n", eol)
        c = text.count(o)
        if c != 1:
            raise SystemExit(f"[btn] ✗ {name}：锚点出现 {c} 次（必须恰好 1 次）")
        plans.append((name, o, n))
        print(f"[btn] ✓ {name}（{len(o)} → {len(n)} 字符）")

    if args.check:
        print("[btn] --check 通过，未写文件")
        return 0

    out = text
    for _, o, n in plans:
        out = out.replace(o, n, 1)
    bak = INO.with_suffix(".ino.bak_before_button")
    shutil.copy2(INO, bak)
    print(f"[btn] 备份 → {bak}")
    INO.write_bytes(out.encode("utf-8"))
    print(f"[btn] 写入 → {INO}（{len(raw)} → {len(out.encode('utf-8'))} B）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
