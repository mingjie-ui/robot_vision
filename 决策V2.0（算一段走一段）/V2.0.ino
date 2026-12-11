// ============================================================================
// 决策 V2.0 —— 算一段、走一段（离散三拍）
// ----------------------------------------------------------------------------
// 算法复杂度
//   每次决策：O(k)      k = 检测框数（k ≤ 2）；planMeasure 只遍历检测结果
//   每 10 Hz 控制拍：O(1)
//   整轮（N 次拍照，N ≤ PLAN_MAX_SHOTS = 12，常规 3~5）：O(N·k)
//     每次拍照 = 1 次推理（固定 2.1 s，与决策无关）+ 1 次决策 O(k)
//   空间：O(1)（状态机 + 2 段计划 + 少量标量）
//   注：单次转向封顶 45°、累计 ±180°，所以 N 有硬上界，最坏情况也是常数
// 来源：esp32/zone2_nav/zone2_nav.ino（共 6522 行；单文件内含 mode 1/2/3 三套决策，
//       靠串口命令 `mode 1|2|3` 切换，上电默认 mode 2）
//
// 本文件内容（按上表行号从源文件原样摘出）：
//   - §1.5 离散模式常量与说明            （原始行 287–335）
//   - §8.2 离散模式状态机（主实现）        （原始行 3174–3478）
//   - planMeasure / planDecide / planTurn / planSnap / planInferOnce /
//     planEnterOk / planStep / planPlanOnce（按函数边界摘出，见文件内行号）
//
// 说明：这是**决策代码的归档摘录**，用于版本对照与阅读；不是完整可编译的 sketch。
//       完整可编译的固件只有一份：esp32/zone2_nav/zone2_nav.ino
// ============================================================================


// ===== §1.5 离散模式常量与说明  原始行 287–335 =====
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
// 一轮最多拍几张：60 s ÷ ~5 s/次 = 12 次推理，所以 12 张是"时间允许的上限"。
// （虚拟闭环 fail_turn 场景出现过"车已经在蓝区上、8 张却用完没机会复核"，故 8 → 12）
#define PLAN_MAX_SHOTS         12    // 一轮最多拍几张
#define PRE_MOVE_STOP_MS      200    // 每次动作前先显式发这么久 S
#define POST_STOP_MS          300    // 动作结束后先发这么久 S 再拍照（防拖影/防还在动）
#define SNAP_SETTLE_MS        120    // 进 S_SNAP 后再等这么久才按快门
#define VERIFY_CONFIRM_MS     700    // S_VERIFY 里两次"仍然进入"复核的最小间隔
#define YEST_INVALID_RETRY      2    // yest 无效时最多重拍几次（**绝不盲走**）
// "走到位"的容差(mm)。dist ≤ 这个值就进 S_VERIFY，不再为最后几毫米多拍一张。
// 没有它的话，mmps 只要偏 2% 就会变成"无穷逼近"（870 → 898.5 → 899.9 …），
// 8 张照片先烧光。进没进蓝区由 S_VERIFY 的 yest≥800 守卫 + btm/area/e 决定。
#define PLAN_ARRIVE_TOL_MM   40.0f
// "进区"的物理位置守卫：**车头** yest 必须 ≥ 这个值才算进区。
// ★ 2026-11-25 修正（sim\VIRTUAL_REPORT.md §0.2）：车体是 **400 mm 长**、相机在**车头最前缘**，
//   所以 `yest` = 车头 y，车身 = [yest−400, yest]。规则要"底盘投影 >50% 在蓝区(y≥750)"：
//     车头  900 → 蓝区内 (900−750)/400 = 37.5%  ❌（上一版就是这个值，板上全绿、裁判 0 分）
//     车头 1050 → 75% ✅（真闭环 100%，所以 ytarget=1050）
//     车头 1100 → 87.5%，但真闭环掉到 80%（要开更远、更容易过头）
//   守卫取 1000（车头 ≥1000 ⇒ 至少 (1000−750)/400 = 62.5% 在区内）。
// 注意 ENTER_BOTTOM_MIN/ENTER_AREA_MIN 是**必要条件不是充分条件**：它们在车头 y≈524
// 就成立（近端盲区），单靠它们会在蓝区外宣布成功。
#define PLAN_ENTER_Y_MIN   1000.0f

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

// =====================================================================

// ===== §8.2 离散模式状态机（主实现）  原始行 3174–3478 =====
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
  g_pp.align = 11.0f; g_pp.turnarg = 50; g_pp.fwdarg = 40;
  g_pp.gain = 30.0f;  g_pp.ytarget = 1050.0f; g_pp.pitch = CAM_PITCH_DEG;
  // mode 3
  g_pp.padnear = TS_PAD_NEAR_DEF; g_pp.padfar = TS_PAD_FAR_DEF;
  g_pp.ytx = TS_YTARGET_X_DEF;    g_pp.yty = TS_YTARGET_Y_DEF;
  g_pp.tspitch = TS_PITCH_FIX_DEF; g_pp.ubias = TS_U_BIAS_DEF;
  g_pp.useyolo = 1;
  g_pp.rarg = g_pp.fwdarg;
  g_pp.revmax = TS_REV_MAX_DEF;
  g_pp.vfrac = TS_VFRAC_DEF;
  g_pp.ackmargin = ACK_MARGIN_DEF;
  g_pp.ackauto   = 1;
  g_pp.rxbuf     = 32;              // UART1 RX 环缓冲 KB（重启生效）
  g_pp.acktrig   = 0;               // 0=any 1=ack                 // 1=自适应（默认）0=强制定时
  g_pp.recfile   = 1;               // $REC 逐条落盘（默认开）
  g_pp.recwait   = 1000;            // $RECDONE 后等 1 s 再对账
}

static void planPrintParams(const char *tag) {
  Serial.printf("%s degps=%.2f mmps=%.1f lag=%d align=%.2f turnarg=%d fwdarg=%d "
                "gain=%.2f ytarget=%.1f pitch=%.2f\n",
                tag, (double)g_pp.degps, (double)g_pp.mmps, g_pp.lag, (double)g_pp.align,
                g_pp.turnarg, g_pp.fwdarg, (double)g_pp.gain, (double)g_pp.ytarget,
                (double)g_pp.pitch);
  // 折算后的**实际**速率：改完参数一眼能看出"到底会转多快、走多快"
  // ★ 底盘只会原地转：转向速率 = degps × turnarg/100，转向段不走直线。
  Serial.printf("%s 实际速率：原地转 %.2f°/s（= degps %.2f × turnarg %d/100）  "
                "直行 %.1f mm/s（= mmps %.1f × fwdarg %d/100）\n",
                tag, (double)rotRate((float)g_pp.turnarg), (double)g_pp.degps,
                g_pp.turnarg, (double)fwdRate((float)g_pp.fwdarg),
                (double)g_pp.mmps, g_pp.fwdarg);
  Serial.printf("%s mode3 padnear=%.2f padfar=%.2f ytx=%.0f yty=%.0f "
                "tspitch=%.3f ubias=%.3f useyolo=%d fixes<=%d rarg=%d revmax=%.0f "
                "vfrac=%.2f\n",
                tag, (double)g_pp.padnear, (double)g_pp.padfar,
                (double)g_pp.ytx, (double)g_pp.yty, (double)g_pp.tspitch,
                (double)g_pp.ubias, g_pp.useyolo, TS_MAX_FIXES, g_pp.rarg,
                (double)g_pp.revmax, (double)g_pp.vfrac);
  Serial.printf("%s ack ackmargin=%dms ackauto=%d acktrig=%s rxbuf=%dKB"
                "（acktrig: any=收到任何合法 $ACK 就放行 / ack=只认 done=1）\n",
                tag, g_pp.ackmargin, g_pp.ackauto, ackTrigName(), g_pp.rxbuf);
  Serial.printf("%s rec recfile=%d（1=$REC 逐条落盘 /logs/rec_<run>.jsonl）"
                " recwait=%dms（$RECDONE 后对账窗口）\n", tag, g_pp.recfile, g_pp.recwait);
}

// set 的值不一定是数字（acktrig 要写 any / ack）—— 统一在这里翻译成数值，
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
  static char buf[1024];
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
  for (char *ln = strtok_r(buf, "\r\n", &save); ln; ln = strtok_r(nullptr, "\r\n", &save)) {
    if (ln[0] == '#' || ln[0] == 0) continue;
    char k[24] = {0};
    int v = 0;
    if (sscanf(ln, "%23s %d", k, &v) == 2 && !strcmp(k, "rxbuf")) return v;
  }
  return -1;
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
  // 俯角：允许 5~30°。>30° 蓝区远边会出画面上沿（top 被钳到 0 → yest 偏 +100 mm 以上），
  // 所以这里直接挡住，而不是让人现场试出来（sim\report.md 3.2 的硬上限）。
  if (!strcmp(k, "pitch"))   { if (v >= 5.0f && v <= 30.0f)     { g_pp.pitch = v; return 0; } return 2; }
  // ---- mode 3 ----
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
  // 倒车：力度（z 已实现 'B' fwd=-arg，占空比上限 40% 由电控兜）与最大距离
  if (!strcmp(k, "rarg"))    { if (v >= 1.0f && v <= 100.0f)    { g_pp.rarg = (int)lroundf(v); return 0; } return 2; }
  if (!strcmp(k, "revmax"))  { if (v >= 10.0f && v <= 500.0f)   { g_pp.revmax = v; return 0; } return 2; }
  // 验证拍位置（总行程的百分之几）。0.3 = 车头 y≈510 处，三条线全可见（仿真结论）
  if (!strcmp(k, "vfrac"))   { if (v >= 0.05f && v <= 1.0f)     { g_pp.vfrac = v; return 0; } return 2; }
  // ---- 动作完成回执（$ACK 驱动的流程，§5.1.1）----
  if (!strcmp(k, "ackmargin")) { if (v >= 0.0f && v <= 10000.0f) { g_pp.ackmargin = (int)lroundf(v); return 0; } return 2; }
  if (!strcmp(k, "ackauto"))   { if (v >= 0.0f && v <= 1.0f)     { g_pp.ackauto = (int)lroundf(v); return 0; } return 2; }
  // UART1 RX 环缓冲（KB）：1~64。**重启生效**（setRxBufferSize 必须在 begin 之前）
  if (!strcmp(k, "rxbuf"))    { if (v >= 1.0f && v <= 64.0f)    { g_pp.rxbuf = (int)lroundf(v); return 0; } return 2; }
  // 触发模式：0=any（默认）1=ack
  if (!strcmp(k, "acktrig"))  { if (v >= 0.0f && v <= 1.0f)     { g_pp.acktrig = (int)lroundf(v); return 0; } return 2; }
  // ---- E8 执行日志（§5.1.4）----
  if (!strcmp(k, "recfile"))   { if (v >= 0.0f && v <= 1.0f)     { g_pp.recfile = (int)lroundf(v); return 0; } return 2; }
  if (!strcmp(k, "recwait"))   { if (v >= 0.0f && v <= 10000.0f) { g_pp.recwait = (int)lroundf(v); return 0; } return 2; }
  return 1;
}

// 存盘：SD 优先（LittleFS 只有 1 MB，实测常被证据写满，所以只做兜底）。
// 返回 1=SD 2=LittleFS 0=都没写进（只在本机内存里）。
static int planParamsSave(const char *why) {
  char buf[1024];
  const int n = snprintf(buf, sizeof(buf),
      "# zone2_nav 离散/单拍参数（串口 set 自动写这里；删掉即恢复默认）\n"
      "degps %.3f\nmmps %.3f\nlag %d\nalign %.3f\nturnarg %d\nfwdarg %d\ngain %.3f\n"
      "ytarget %.1f\npitch %.3f\n"
      "padnear %.3f\npadfar %.3f\nytarget_x %.1f\nytarget_y %.1f\n"
      "tspitch %.4f\nubias %.4f\nuseyolo %d\nrarg %d\nrevmax %.1f\nvfrac %.3f\n"
      "ackmargin %d\nackauto %d\n"
      "rxbuf %d\nacktrig %d\nrecfile %d\nrecwait %d\n",
      (double)g_pp.degps, (double)g_pp.mmps, g_pp.lag, (double)g_pp.align,
      g_pp.turnarg, g_pp.fwdarg, (double)g_pp.gain, (double)g_pp.ytarget,
      (double)g_pp.pitch,
      (double)g_pp.padnear, (double)g_pp.padfar,
      (double)g_pp.ytx, (double)g_pp.yty, (double)g_pp.tspitch,
      (double)g_pp.ubias, g_pp.useyolo, g_pp.rarg, (double)g_pp.revmax,
      (double)g_pp.vfrac, g_pp.ackmargin, g_pp.ackauto, g_pp.rxbuf, g_pp.acktrig, g_pp.recfile, g_pp.recwait);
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
  char buf[1024];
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
  float   turnErrDeg;  // 每次转向的**固定**额外误差（度）
  float   turnErrPct;  // 转向角的**比例**误差（%）：实际转 (1+pct/100)×指令角 → 模拟 degps 标定偏了
  float   drvErrPct;   // 直行距离的比例误差（%）：模拟 mmps 标定偏了
  uint8_t hide;        // bit0=隐藏蓝区 bit1=隐藏红区
};
static SimPlant g_sim = {false, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0};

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
    // ★ 可见性按**远边**判，不按垫子中心判：车头走到 y≈1050 时（ytarget 现在就是 1050）
    //   垫子中心只在车前 75 mm，但垫子仍然占满画面下半部分（top≈0.574、btm 被裁到 1.0）。
    //   原来那句 `if (fwd < 120) continue;` 会把这种情况误判成"看不见"。
    if (1500.0f - g_sim.yMm < 150.0f) continue;        // 远边都到身后了 → 真看不见
    float e = tanf(atan2f(right, fwd)) / tanHalfW;
    // 车已经压在垫子上时，远场近似 atan2 会退化成噪声 → 夹住（只影响仿真台判据）
    if (fwd < 250.0f) { if (e > 1.2f) e = 1.2f; if (e < -1.2f) e = -1.2f; }
    if (fabsf(e) > 1.5f) continue;                     // 出视场
    // 纵向：远边 y=1500 / 近边 y=750 各投一次（与 estYFromTop 完全互逆）
    float top = -0.5f, btm = 1.0f;
    if (1500.0f > g_sim.yMm + 60.0f) {
      const float thf = atan2f(CAM_HEIGHT_MM, 1500.0f - g_sim.yMm);
      top = 0.5f + tanf(thf - g_pp.pitch * DEG2RAD) / k;
    }
    if (750.0f > g_sim.yMm + 60.0f) {
      const float thn = atan2f(CAM_HEIGHT_MM, 750.0f - g_sim.yMm);
      btm = 0.5f + tanf(thn - g_pp.pitch * DEG2RAD) / k;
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


// ===== planMeasure()  原始行 3859–3885 =====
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
  // ★ 近边优先（btm<0.97），近边被画面裁掉才回落远边；estYFromTop 原样留着
  g_pl.yest = estYAuto(g_pl.top, g_pl.btm, w, h, &g_pl.yestSrc);
}

// ===== planDecide()  原始行 3947–4027 =====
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
    // ★★ 距离符号（2026-11-25 修正，sim\report.md 6.1）：yest 是相机在场地上的
    //    **绝对** y（见 estYFromTop 的推导），所以要走的距离是 ytarget − yest。
    //    第一版写成 yest − ytarget，起点 yest≈270 < ytarget → dist<0 → 直接进
    //    S_VERIFY → 没进区 → 回 SNAP → 烧完 8 张 → S_FAIL（仿真 100/100 死在这）。
    g_pl.distMm = g_pp.ytarget - g_pl.yest;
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
    const float rate = g_pp.mmps * (g_pp.fwdarg / 100.0f);       // mm/s（按 arg 线性折算）
    // 累计转过 cumDeg 之后车头不一定正对 +y：沿车头走 d，只有 d·cos(yaw) 落在 y 上，
    // 不补就系统性少走（起步 e=0.5 时对准要转 ~15°，约少走 3%；转过 45° 时少走 29%）。
    // 下限 0.5：别在 ±60° 以上把时长放大到离谱（那时蓝区也早不在正前方了）。
    float cy = cosf(g_pl.cumDeg * DEG2RAD);
    if (cy < 0.5f) cy = 0.5f;
    const float travel = g_pl.distMm / cy;                       // 车头方向实际要走的距离
    float dur = (rate > 1.0f) ? (travel / rate * 1000.0f - (float)g_pp.lag) : 60.0f;
    if (dur < 60.0f)   dur = 60.0f;
    if (dur > 8000.0f) dur = 8000.0f;
    g_pl.durMs   = dur;
    g_pl.lastCmd = 0;                                            // F
    g_pl.lastArg = g_pp.fwdarg;
    Serial.printf("[plan] 已对准 → 前进 %.0f mm（yest %+.0f → 目标 %.0f；cum=%+.1f° → "
                  "车头方向 %.0f mm）@%.0fmm/s dur=%.0fms\n",
                  (double)g_pl.distMm, (double)g_pl.yest, (double)g_pp.ytarget,
                  (double)g_pl.cumDeg, (double)travel, (double)rate, (double)dur);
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

// ===== planTurn()  原始行 3920–3944 =====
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
  // ★ 底盘只会原地转：L/R 不前进，只改航向。时长 = |Δθ| / (degps×arg/100) − lag。
  const float rate = rotRate((float)g_pp.turnarg);               // °/s（原地旋转）
  float dur = (rate > 0.2f) ? (fabsf(d) / rate * 1000.0f - (float)g_pp.lag) : 0.0f;
  if (dur < 60.0f)   dur = 60.0f;
  if (dur > 6000.0f) dur = 6000.0f;
  g_pl.turnReqDeg = reqDeg;
  g_pl.turnDeg    = d;
  g_pl.durMs      = dur;
  g_pl.lastCmd    = (d > 0.0f) ? 2 : 1;                          // 右=R(2) 左=L(1)
  g_pl.lastArg    = g_pp.turnarg;
  Serial.printf("[plan] 原地转请求 %+.1f°（截到 %+.1f°）@%.2f°/s → dur=%.0fms cmd=%s%d\n",
                (double)reqDeg, (double)d, (double)rate, (double)dur,
                cmdName(g_pl.lastCmd), g_pl.lastArg);
  planGo(PH_TURN, reason, d);
}

// ===== planSnap()  原始行 4030–4073 =====
static bool planSnap() {
  // ★ 离线/验收路径：SD 上排好图时就用它当"相机帧"（simframe / simseq）。
  //   下游（解算、YOLO 推理、状态机、10 Hz、落盘）一个字都不变 —— 这是
  //   "同一张图 Python 解出什么，C++ 也解出什么"能在**板子上**复验的前提。
  if (g_simFrameN > 0) {
    if (!g_rgb) { Serial.println("[plan] NG RGB 缓冲没准备好"); return false; }
    int sw = 0, sh = 0;
    if (!simFrameGrab(&sw, &sh)) return false;
    g_frameSeq++;
    g_pl.shotW  = sw;
    g_pl.shotH  = sh;
    g_pl.decMs  = 0;
    g_pl.shots++;
    return true;
  }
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

// ===== planInferOnce()  原始行 4076–4096 =====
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
                "red=%d cf=%.2f | e=%+.2f area=%.3f top=%.3f btm=%.3f yest=%+.0f(%s)\n",
                g_pl.shots, PLAN_MAX_SHOTS, g_lastN, (unsigned long)g_lastInferMs,
                (unsigned long)g_pl.decMs, g_pl.hasBlue ? 1 : 0, (double)g_pl.conf,
                g_pl.hasRed ? 1 : 0, (double)g_pl.redConf, (double)g_pl.e,
                (double)g_pl.area, (double)g_pl.top, (double)g_pl.btm, (double)g_pl.yest,
                (g_pl.yestSrc == YEST_SRC_NEAR) ? "near" : "far");
  planLogJson("shot");
}

// ===== planEnterOk()  原始行 4105–4110 =====
static bool planEnterOk() {
  if (!g_pl.hasBlue) return g_pl.verifyT0 != 0;
  if (!(g_pl.yest >= PLAN_ENTER_Y_MIN)) return false;   // yest 无效或还没走到 800 → 不算进
  return g_pl.btm >= ENTER_BOTTOM_MIN && g_pl.area >= ENTER_AREA_MIN &&
         fabsf(g_pl.e) <= ENTER_E_MAX;
}

// ===== planStep()  原始行 4115–4246 =====
static void planStep() {
  if (g_planMode == 3) { planStepSingle(); return; }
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
          simApplyTurn(g_pl.lastCmd, g_pl.lastArg, (uint32_t)g_pl.durMs);
        } else {
          simApplyDrive(g_pl.lastArg, (uint32_t)g_pl.durMs);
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
      if (g_pl.shots >= PLAN_MAX_SHOTS) {
        // 拍照额度用完：不再复核，但"停稳 2 秒"必须真的等满（车一直是停的）
        if ((int32_t)(now - g_pl.verifyT0) >= (int32_t)STOP_CONFIRM_MS) {
          planGo(PH_DONE, "stopped_2s_no_shot_budget", 0);
        }
        return;
      }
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
      // ★ 一轮真的结束了：置 g_finished —— 协议 v1.1 的 E 帧收尾就挂在这个标志的
      //   上升沿上（loop 顶层）。以前只有 planFail 置它，所以 S_DONE 之后永远不发 E。
      g_finished = true;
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

// ===== planPlanOnce()  原始行 4378–4454 =====
static void planPlanOnce() {
  const int argT = g_pp.turnarg;                 // 原地转的角速度百分比
  const int argF = g_pp.fwdarg;                  // 直行的线速度百分比
  const bool correcting = (g_pl.m3Fixes > 0);
  // ★ x 只有阶段 B 才可观（hasX）。不可观时**不参与规划**（也不能拿旧值/0 去算）。
  const float dx = g_pl.hasX ? (g_pp.ytx - g_pl.x0) : 0.0f;

  float dtotal = g_pp.yty - g_pl.y0;             // 总行程（沿 +y）
  if (dtotal < 0.0f) dtotal = 0.0f;
  if (dtotal > TS_MAX_DRIVE_MM) dtotal = TS_MAX_DRIVE_MM;
  g_pl.dtotal = dtotal;
  g_pl.y_start = g_pl.y0;

  // ---- ① 原地转到位（朝向 +y）----
  float th = -g_pl.psi;
  const float limDeg = correcting ? 95.0f : 60.0f;
  if (th >  limDeg) th =  limDeg;
  if (th < -limDeg) th = -limDeg;
  if (fabsf(th) < TS_MIN_TURN_DEG) th = 0.0f;

  // ---- ② 直行：首次只走 vfrac（默认 30%），修正轮按剩余走 ----
  float d1;
  if (correcting) {
    d1 = dtotal;                                 // 修正轮：把剩下的纵深一次走完
    if (g_pl.m3Fixes > 0) { if (d1 > 600.0f) d1 = 600.0f; }
  } else {
    d1 = dtotal * g_pp.vfrac;                    // 首轮：只走 30%，留出验证点
    if (d1 < TS_MIN_DRIVE_MM) d1 = dtotal;       // 总行程本来就短 → 一次走完
  }

  int      c3[3] = {CMD_S, CMD_S, CMD_S};
  int      a3[3] = {0, 0, 0};
  uint32_t m3[3] = {0, 0, 0};
  float    ang3[3] = {0.0f, 0.0f, 0.0f};
  int n = 0;
  if (th != 0.0f) {
    const uint32_t t1 = m3TurnMs(th);
    if (t1 >= 60) { c3[n] = (th > 0.0f) ? 2 : 1; a3[n] = argT; m3[n] = t1; ang3[n] = th; ++n; }
  }
  if (d1 >= TS_MIN_DRIVE_MM) {
    const uint32_t t2 = m3DriveMs(d1);
    if (t2 >= 60) { c3[n] = 0; a3[n] = argF; m3[n] = t2; ++n; }
  }

  // 累计转角保护
  float cumAdd = 0.0f;
  for (int i = 0; i < n; ++i) cumAdd += ang3[i];
  if (fabsf(g_pl.cumDeg + cumAdd) > CUM_TURN_MAX_DEG) { planFail("cum_limit"); return; }

  // 落盘
  uint32_t total = 0;
  for (int i = 0; i < 3; ++i) {
    g_pl.segCmd[i] = c3[i]; g_pl.segArg[i] = a3[i];
    g_pl.segMs[i]  = (i < n) ? m3[i] : 0;
    segSet(i, c3[i], a3[i], g_pl.segMs[i]);
    total += g_pl.segMs[i];
  }
  g_pl.nseg    = n;
  g_pl.cumDeg += cumAdd;
  g_pl.dtheta  = th;
  g_pl.dist    = d1;
  g_pl.d0cmd   = d1;                              // 这一段指令走了多远（给重标用）
  g_pl.durMs   = (float)total;
  g_pl.turnMs3  = (n > 0 && (c3[0] == 1 || c3[0] == 2)) ? (float)m3[0] : 0.0f;
  g_pl.driveMs3 = (n > 1 && c3[1] == 0) ? (float)m3[1]
                : ((n > 0 && c3[0] == 0) ? (float)m3[0] : 0.0f);
  g_pl.lastCmd = (n > 0) ? c3[0] : CMD_S;
  g_pl.lastArg = (n > 0) ? a3[0] : 0;

  Serial.printf("[plan] m3 规划(初) Δθ=%+.1f°（ψ=%+.2f°）转 %lums；直行 %.0fmm（总行程 %.0f × "
                "%.0f%%）%lums；段数=%d 合计 %lums；目标 (%.0f,%.0f)%s\n",
                (double)th, (double)g_pl.psi, (unsigned long)(uint32_t)g_pl.turnMs3,
                (double)d1, (double)dtotal, (double)(g_pp.vfrac * 100.0f),
                (unsigned long)(uint32_t)g_pl.driveMs3, n, (unsigned long)total,
                (double)g_pp.ytx, (double)g_pp.yty,
                (!g_pl.hasX) ? "（x 不可观，不修横向）" : "");
}
