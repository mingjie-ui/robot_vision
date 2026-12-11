// ============================================================================
// 决策 V3.0 —— 一张照片规划全程（单拍规划）
// ----------------------------------------------------------------------------
// 算法复杂度
//   单张解算（三阶段定位，见 ts_port.cpp）：O(W·H) = 76,800 像素（320×240，
//     行投影 + 列投影各扫一遍，单遍无迭代）
//   规划 / 重规划 / 验证判据：O(1)（闭式解，无迭代、无搜索）
//   整轮：固定 3 张照片（起点 / 30% 验证点 / 终点）→ O(W·H)，与场地大小无关
//   空间：O(W·H)（一张掩码缓冲，76.8 KB）；状态机本身 O(1)
//   对比 V2：V2 是 O(N·k) 且 N 随失败次数增长；V3 把 N 固定成 3，且不再靠迭代纠偏
// 来源：esp32/zone2_nav/zone2_nav.ino（共 6522 行；单文件内含 mode 1/2/3 三套决策，
//       靠串口命令 `mode 1|2|3` 切换，上电默认 mode 2）
//
// 本文件内容（按上表行号从源文件原样摘出）：
//   - §1.5.2 单拍规划 mode 3 常量          （原始行 336–391）
//   - mode 3 阶段枚举 PH_*                 （原始行 412–420）
//   - mode 3 主分支                        （原始行 1559–1569）
//   - planStepSingle / planReplan / planVerifyOk / planSolveOnce / planExecStep
//
// 说明：这是**决策代码的归档摘录**，用于版本对照与阅读；不是完整可编译的 sketch。
//       完整可编译的固件只有一份：esp32/zone2_nav/zone2_nav.ino
// ============================================================================


// ===== §1.5.2 单拍规划 mode 3 常量  原始行 336–391 =====
// 1.5.2 单拍规划（mode 3）+ 协议 v1.1 的常量
// =====================================================================
// 协议 v1.1（docs 里 Z 给的文档，2026-12-02）补齐了三件事：
//   ① E 帧：一轮结束时先 S,0 再 E,0 然后停发（cmdTask 里实现）
//   ② 上行 $STS 2 Hz：STM32 回执，固件解析后进 stat，online=0/fault≠0 高亮
//   ③ L/R 的真实语义是"边走边转"（弧线），转向分量 = k×arg（默认 k=0.7）
#define PLAN_MODE_SINGLE      3     // mode 3 = 单拍规划 + 一气呵成 + 一次验证
// ★ 底盘**只会原地转**（电控 2026-12 确认）：L/R 不前进，只改航向。
//   曾按"边走边转"（协议 v1.1 §4 的 ARC_K=0.7、R≈1403 mm）实现过一版，
//   2026-12 按要求**整段删除**（连宏一起）—— 留两套语义以后一定有人误用。
// 下行命令编号。★ CMD_S 必须是 3：全文件有十几处 c==3 的判断（静止闸门、
// segSet(0,3,..)、cmdTask 的停车分支……），改它就等于把整个安全链路改了。
//   0=F 1=L 2=R **3=S** 4=B 5=E
// B（倒车）按需求给 4；E（结束帧）挪到 5 —— E 是本次新加的，挪它不破坏历史语义，
// 而且下行帧里是**文本** "B"/"E"，STM32 侧按字符收，编号只影响本固件的日志/证据。
// 电控 uart_cmd.c 已实现：'F' fwd=+arg、'B' fwd=-arg、'L' turn=-arg、'R' turn=+arg。
#define CMD_S                 3     // 停车（等于老固件里的字面量 3，不能改！）
#define CMD_B                 4     // 倒车（fwd = -arg，只用于修正"走过头"）
#define CMD_E                 5     // 结束帧（协议 v1.1 §2.1）
#define E_PRE_STOP_MS       300     // 收尾：先连发这么久 S,0（≥3 帧），再发一帧 E,0

// ---- 动作完成回执 $ACK（§5.1.1）：把"定时开环"改成"等回执，超时兜底" ----
// 改动前：S_EXEC/S_EXEC2 只是"发动作 → 按算好的时长等 → 发 S → 拍下一张"，
// **根本不知道 STM32 到底做完了没有**。有 $ACK 就按回执走，没有就退回原来的定时行为。
#define ACK_MARGIN_DEF      500     // 回执超时余量 ms（预期时长 + 它 = 兜底时刻；set ackmargin 改）
#define ACK_FRESH_MS       3000     // 最近这么久内收到过合法 $ACK → 用"等回执"模式

// ---- mode 3 的动作保护（原地转 + 直行）----
#define TS_MAX_FIXES          2     // 一轮最多修正几次（用户要求"不得超过 2 次"）
#define TS_MIN_TURN_DEG     1.5f    // 小于这个角度不值得单独发一段转
#define TS_MIN_DRIVE_MM    15.0f    // 小于这个距离不值得单独发一段走
#define TS_MAX_DRIVE_MM  1400.0f    // 单段直行上限（场地只有 1500）
#define TS_SHIFT_MAX_MM   400.0f    // 直角侧移的单次上限（再大就不该用侧移，直接重规划）
// ---- 倒车保护（B 只用于修正"走过头"，绝不用在主阶段）----
#define TS_REV_MAX_DEF    150.0f    // 单次最大倒车距离 mm（保守值，可用 set revmax 改）
#define TS_REAR_MIN_Y      20.0f    // 倒完之后车尾 y 必须 > 这个值（车长 400，不能出场）
// ★ 验证拍放在总行程的百分之几（默认 0.30）。为什么不是 1.0（走到终点再验）：
//   终点处相机 y≈1050~1325，近边 H750 掉进 206 mm 盲区、V750 出画，三阶段只剩
//   H1500 一条线，实测**可用率 46%**；30% 处（车头 y≈510）三条线全在，可测率 100%。
#define TS_VFRAC_DEF        0.30f
#define TS_FIELD_X_MIN    150.0f    // 侧移后车头 x 必须留在这个范围里（车身 380 宽）
#define TS_FIELD_X_MAX   1350.0f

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
#define SD_FILE_MAX_BYTES  (512u << 10)   // wf 写文件的上限（一张 QVGA jpg 才 10~40 KB）

// =====================================================================

// ===== mode 3 阶段枚举 PH_*  原始行 412–420 =====
  // ---- mode 3（单拍规划）----
  PH_SOLVE,   // 三阶段解算起点位姿（x0,y0,φ,ψ）
  PH_PLAN,    // 位姿 → 段计划（原地转 Δθ + 直行 vfrac·d_total）
  PH_EXEC,    // 执行"转 + 走 30%"
  PH_SNAP2,   // ★ 验证点再拍一张（行程 30%，三条线都还看得见）
  PH_SOLVE2,  // 解验证点位姿
  PH_REPLAN,  // ★ 在线重标 mmps + 重算剩余行程（或选修正基元）
  PH_EXEC2    // 执行剩余行程 / 修正动作
};

// ===== mode 3 主分支（最多三段 转→走→转回）  原始行 1559–1569 =====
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

// ===== planStepSingle()  原始行 4823–5002 =====
static void planStepSingle() {
  const uint32_t now = millis();
  g_smPhase = g_pl.phase;
  if (g_finished && g_pl.phase != PH_FAIL && g_pl.phase != PH_DONE)
    planGo(PH_FAIL, "timeout_or_stop", 0);

  switch (g_pl.phase) {
    case PH_IDLE:
      g_pl.verifyShotDone = false;
      g_pl.m3Fixes = 0;
      g_pl.mmpsScale = 1.0f;
      g_pl.d0cmd = 0.0f;
      g_pl.y_start = 0.0f;
      planStopMotion();
      planGo(PH_SNAP, "start", 0);
      return;

    case PH_SNAP:
      planStopMotion();
      if (now - g_pl.tPhase < (uint32_t)SNAP_SETTLE_MS) return;
      if (g_pl.shots >= PLAN_MAX_SHOTS) { planFail("shot_limit"); return; }
      if (!planSnap()) {
        if (++g_pl.snapFail >= 3) { planFail("snap_fail"); return; }
        g_pl.tPhase = now;
        return;
      }
      g_pl.verifyShotDone = false;
      planGo(PH_SOLVE, "snap_ok", 0);
      return;

    case PH_SOLVE:
      planStopMotion();
      planSolveOnce();
      planLog3("S_SOLVE");
      if (!g_pl.poseOk) Serial.println("[plan] m3 NG 三阶段没解出位姿（色垫不可见/只剩一条线）");
      planGo(PH_PLAN, "solve_done", 0);
      return;

    case PH_PLAN:
      planStopMotion();
      if (!g_pl.poseOk || !g_pl.hasY) { planFail("no_pose_y"); return; }
      planPlanOnce();
      planLog3("S_PLAN");
      if (g_pl.durMs < 60.0f) {
        Serial.println("[plan] m3 已经很近（段时长≈0）→ 直接去验证拍");
        planGo(PH_SNAP2, "too_close", 0);
        return;
      }
      planGo(PH_EXEC, "planned", 0);
      return;

    case PH_EXEC:
      planExecStep(now, PH_SNAP2, "run30_done");
      return;

    // ---- 验证点：拍第 2 张（三条线都还看得见、可测率 100%）----
    case PH_SNAP2:
      planStopMotion();
      if (now - g_pl.tPhase < (uint32_t)SNAP_SETTLE_MS) return;
      if (g_pl.shots >= PLAN_MAX_SHOTS) { planFail("shot_limit"); return; }
      if (!planSnap()) {
        if (++g_pl.snapFail >= 3) { planFail("snap_fail"); return; }
        g_pl.tPhase = now;
        return;
      }
      g_pl.verifyShotDone = false;
      planGo(PH_SOLVE2, "snap2_ok", 0);
      return;

    case PH_SOLVE2:
      planStopMotion();
      planSolveOnce();
      planLog3("S_SOLVE2");
      planGo(PH_REPLAN, "solve2_done", 0);
      return;

    case PH_REPLAN:
      planStopMotion();
      if (!g_pl.poseOk || !g_pl.hasY) { planFail("no_pose_y2"); return; }
      planReplan();
      planLog3("S_REPLAN");
      if (g_pl.durMs < 60.0f) {
        Serial.println("[plan] m3 重规划后段时长≈0 → 直接验证");
        planGo(PH_VERIFY, "no_more_motion", 0);
        return;
      }
      planGo(PH_EXEC2, "replanned", 0);
      return;

    case PH_EXEC2:
      planExecStep(now, PH_VERIFY, "exec2_done");
      return;

    case PH_VERIFY: {
      planStopMotion();
      if (!g_pl.verifyShotDone) {
        if (g_pl.shots >= PLAN_MAX_SHOTS) { planFail("shot_limit"); return; }
        if (!planSnap()) {
          if (++g_pl.snapFail >= 3) { planFail("snap_fail"); return; }
          g_pl.tPhase = now;
          return;
        }
        planStopMotion();
        planSolveOnce();
        g_pl.verifyOk = planVerifyOk();
        g_pl.verifyShotDone = true;
        g_pl.tVerify = millis();
        planLog3("S_VERIFY");
        return;
      }
      if (g_pl.verifyOk) {
        if (g_pl.verifyT0 == 0) {
          g_pl.verifyT0 = now ? now : 1;
          char sx[40], sy[24];
          if (g_pl.hasX)
            snprintf(sx, sizeof(sx), "x=%.1f/%.1f Δ=%+.0fmm", (double)g_pl.x0,
                     (double)g_pp.ytx, (double)(g_pl.x0 - g_pp.ytx));
          else
            snprintf(sx, sizeof(sx), "x=nan（阶段 B 不可观，不判）");
          if (g_pl.hasY)
            snprintf(sy, sizeof(sy), "y=%.1f/%.1f Δ=%+.0fmm", (double)g_pl.y0,
                     (double)g_pp.yty, (double)(g_pl.y0 - g_pp.yty));
          else
            snprintf(sy, sizeof(sy), "y=nan");
          Serial.printf("[plan] m3 ✓ 验证通过（%s，%s，ψ=%+.2f°；容差 %.0fmm / %.0f°）"
                        "→ 发 S 停 %d ms → S_DONE\n",
                        sx, sy, (double)g_pl.psi, (double)TS_VERIFY_TOL_MM,
                        (double)TS_VERIFY_TOL_PHI, STOP_CONFIRM_MS);
          return;
        }
        if ((int32_t)(now - g_pl.verifyT0) >= (int32_t)STOP_CONFIRM_MS)
          planGo(PH_DONE, "verified", 0);
        return;
      }
      // 不达标 → 按基元修（P3 纵深 > P1 重瞄 > P2 横移），最多 TS_MAX_FIXES 次
      if (g_pl.m3Fixes < TS_MAX_FIXES) {
        g_pl.m3Fixes++;
        g_pl.verifyShotDone = false;
        g_pl.verifyT0 = 0;
        const float de = g_pl.hasX ? (g_pp.ytx - g_pl.x0) : 0.0f;
        const float dn = g_pp.yty - g_pl.y0;
        const char *plan = (fabsf(dn) > TS_VERIFY_TOL_MM)
                           ? ((dn > 0.0f) ? "P3 补纵深（F 前进）"
                                          : "P3 补纵深（B 倒车，短距离）")
                           : (!g_pl.verifyPsiOk ? "P1 重瞄（原地转一次）"
                                                : "P2 横移（转90°→走Δx→转回）");
        Serial.printf("[plan] m3 ✗ 验证不达标（Δx=%+.0f %s；Δy=%+.0f %s；ψ=%+.2f° %s）"
                      "→ 第 %d/%d 次修正，基元 = %s\n",
                      (double)de, g_pl.verifyXOk ? "OK" : "NG",
                      (double)dn, g_pl.verifyYOk ? "OK" : "NG",
                      (double)g_pl.psi, g_pl.verifyPsiOk ? "OK" : "NG",
                      g_pl.m3Fixes, TS_MAX_FIXES, plan);
        planGo(PH_REPLAN, "correct", 0);
        return;
      }
      Serial.printf("[plan] m3 NG 修正 %d 次仍不达标 → S_FAIL 停车\n", g_pl.m3Fixes);
      planFail("verify_fail_after_fix");
      return;
    }

    case PH_DONE:
    case PH_FAIL:
    default:
      planStopMotion();
      // ★ 终态必须置 g_finished，否则 E 帧收尾不会触发（实测踩到）
      g_finished = true;
      if (!g_pl.terminalLogged) {
        g_pl.terminalLogged = true;
        Serial.printf("[plan3] %s 本轮结束：shots=%d 修正=%d x0=%.1f y0=%.1f ψ=%+.2f° "
                      "verify_ok=%d mmpsScale=%.3f\n",
                      (g_pl.phase == PH_DONE) ? "S_DONE（已验证到位并停稳 2 s）"
                                              : "S_FAIL（已停车）",
                      g_pl.shots, g_pl.m3Fixes, (double)g_pl.x0, (double)g_pl.y0,
                      (double)g_pl.psi, g_pl.verifyOk ? 1 : 0, (double)g_pl.mmpsScale);
        planLog3((g_pl.phase == PH_DONE) ? "S_DONE" : "S_FAIL");
        evidenceClose();
      }
      return;
  }
}

// ===== planReplan()  原始行 4460–4603 =====
static void planReplan() {
  const int argT = g_pp.turnarg, argF = g_pp.fwdarg;
  const bool correcting = (g_pl.m3Fixes > 0);

  // ---- ① 在线重标 mmps ----
  if (!correcting && g_pl.hasY && (g_pl.d0cmd >= TS_MIN_DRIVE_MM)) {
    const float meas = g_pl.y0 - g_pl.y_start;          // 实测沿 +y 走了多少
    float ratio = (g_pl.d0cmd > 1.0f) ? (meas / g_pl.d0cmd) : 1.0f;
    if (ratio < 0.5f) ratio = 0.5f;
    if (ratio > 2.0f) ratio = 2.0f;
    const float mmpsOld = g_pp.mmps * g_pl.mmpsScale;
    const float mmpsNew = g_pp.mmps * ratio;
    g_pl.mmpsScale = ratio;
    Serial.printf("[plan] m3 recal 指令 %.0fmm 实测 %.0fmm → 比例 %.3f；"
                  "mmps %.1f → %.1f mm/s（这一步在仿真里值 +13 个点）\n",
                  (double)g_pl.d0cmd, (double)meas, (double)ratio,
                  (double)mmpsOld, (double)mmpsNew);
  }
  const float mmpsEff = g_pp.mmps * g_pl.mmpsScale;
  const float vF = mmpsEff * (float)argF / 100.0f;      // 重标后的直行速度

  const float dx = g_pl.hasX ? (g_pp.ytx - g_pl.x0) : 0.0f;
  const float dy = g_pp.yty - g_pl.y0;

  int      c3[3] = {CMD_S, CMD_S, CMD_S};
  int      a3[3] = {0, 0, 0};
  uint32_t m3[3] = {0, 0, 0};
  float    ang3[3] = {0.0f, 0.0f, 0.0f};
  int      n = 0;
  float    dtheta = 0.0f, dist = 0.0f;
  const char *kind = "none";

  const bool needDep = (fabsf(dy) > TS_VERIFY_TOL_MM);
  const bool needPsi = g_pl.hasPsi && (fabsf(g_pl.psi) > TS_VERIFY_TOL_PHI);
  const bool needLat = g_pl.hasX && (fabsf(dx) > TS_VERIFY_TOL_MM);

  if (needDep) {
    // ---- P3 补纵深（92.5%，首选）：还不够就 F，走过头就 B（≤ revmax）----
    if (dy > 0.0f) {
      // 前进：顺带把朝向修一下（转向→直行）
      float th = -g_pl.psi;
      if (th > 95.0f) th = 95.0f;
      if (th < -95.0f) th = -95.0f;
      if (fabsf(th) < TS_MIN_TURN_DEG) th = 0.0f;
      if (th != 0.0f) {
        const uint32_t t1 = m3TurnMs(th);
        if (t1 >= 60) { c3[n] = (th > 0) ? 2 : 1; a3[n] = argT; m3[n] = t1; ang3[n] = th; ++n; }
      }
      float d = dy;
      if (d > TS_MAX_DRIVE_MM) d = TS_MAX_DRIVE_MM;
      uint32_t t2 = (vF > 1.0f) ? (uint32_t)(d / vF * 1000.0f - (float)g_pp.lag) : 0u;
      if (t2 < 60u) t2 = 0u;
      if (t2 > 12000u) t2 = 12000u;
      if (t2) { c3[n] = 0; a3[n] = argF; m3[n] = t2; ++n; }
      dtheta = th; dist = d; kind = "P3_depth_fwd";
    } else {
      // 走过头 → 短距离倒车（B）。仿真明确：大范围回退（P4）比不动还差，不要做。
      float back = -dy;
      if (back > g_pp.revmax) { planFail("reverse_too_far"); return; }
      const float rearY = g_pl.y0 - 400.0f - back;
      if (rearY < TS_REAR_MIN_Y) { planFail("reverse_no_space"); return; }
      float th = -g_pl.psi;
      if (th > 95.0f) th = 95.0f;
      if (th < -95.0f) th = -95.0f;
      if (fabsf(th) < TS_MIN_TURN_DEG) th = 0.0f;
      if (th != 0.0f) {
        const uint32_t t1 = m3TurnMs(th);
        if (t1 >= 60) { c3[n] = (th > 0) ? 2 : 1; a3[n] = argT; m3[n] = t1; ang3[n] = th; ++n; }
      }
      const uint32_t t2 = m3ReverseMs(back);
      if (t2 >= 60) { c3[n] = CMD_B; a3[n] = g_pp.rarg; m3[n] = t2; ++n; }
      dtheta = th; dist = -back; kind = "P3_depth_rev";
      Serial.printf("[plan] reverse dx=%+.0f dist=%.0f dur=%lums reason=overshoot"
                    "（车头 y=%.0f > 目标 %.0f+%.0f；身后余量 %.0f mm；rarg=%d）\n",
                    (double)dx, (double)back, (unsigned long)t2, (double)g_pl.y0,
                    (double)g_pp.yty, (double)TS_VERIFY_TOL_MM,
                    (double)(rearY - TS_REAR_MIN_Y), g_pp.rarg);
    }
  } else if (needPsi) {
    // ---- P1 重瞄（64.5%）：纵深已经对了，只差朝向 ----
    float th = -g_pl.psi;
    if (th > 95.0f) th = 95.0f;
    if (th < -95.0f) th = -95.0f;
    if (fabsf(th) < TS_MIN_TURN_DEG) th = 0.0f;
    if (th != 0.0f) {
      const uint32_t t1 = m3TurnMs(th);
      if (t1 >= 60) { c3[n] = (th > 0) ? 2 : 1; a3[n] = argT; m3[n] = t1; ang3[n] = th; ++n; }
    }
    dtheta = th; kind = "P1_reaim";
  } else if (needLat) {
    // ---- P2 横移（66.0%）：转 ±90° → 走 |Δx| → 转回 ----
    if (fabsf(dx) > TS_SHIFT_MAX_MM) { planFail("shift_too_far"); return; }
    const float xt = g_pl.x0 + dx;
    if (xt < TS_FIELD_X_MIN || xt > TS_FIELD_X_MAX) { planFail("shift_no_space"); return; }
    const float th = (dx > 0.0f) ? 90.0f : -90.0f;
    const uint32_t t1 = m3TurnMs(th);
    const uint32_t t2 = m3DriveMs(fabsf(dx));
    if (t1 < 60 || t2 < 60) { planFail("shift_too_short"); return; }
    c3[0] = (th > 0.0f) ? 2 : 1; a3[0] = argT; m3[0] = t1; ang3[0] = th;
    c3[1] = 0;                   a3[1] = argF; m3[1] = t2;
    c3[2] = (th > 0.0f) ? 1 : 2; a3[2] = argT; m3[2] = t1; ang3[2] = -th;
    n = 3; dtheta = th; dist = fabsf(dx); kind = "P2_lateral";
  } else {
    // 三项都在容差内 —— 不该走到这里（调用方先判过），保底直接去验证
    kind = "none";
  }

  // 累计转角保护
  float cumAdd = 0.0f;
  for (int i = 0; i < n; ++i) cumAdd += ang3[i];
  if (fabsf(g_pl.cumDeg + cumAdd) > CUM_TURN_MAX_DEG) {
    Serial.printf("[plan] NG 累计转角会超 ±%.0f°（现在 %+.1f°，这次 %+.1f°）→ 不动作，停车\n",
                  (double)CUM_TURN_MAX_DEG, (double)g_pl.cumDeg, (double)cumAdd);
    planFail("cum_limit");
    return;
  }

  uint32_t total = 0;
  for (int i = 0; i < 3; ++i) {
    g_pl.segCmd[i] = c3[i]; g_pl.segArg[i] = a3[i];
    g_pl.segMs[i]  = (i < n) ? m3[i] : 0;
    segSet(i, c3[i], a3[i], g_pl.segMs[i]);
    total += g_pl.segMs[i];
  }
  g_pl.nseg    = n;
  g_pl.cumDeg += cumAdd;
  g_pl.dtheta  = dtheta;
  g_pl.dist    = dist;
  g_pl.durMs   = (float)total;
  g_pl.turnMs3  = (n > 0 && (c3[0] == 1 || c3[0] == 2)) ? (float)m3[0] : 0.0f;
  g_pl.driveMs3 = (n > 1 && (c3[1] == 0 || c3[1] == CMD_B)) ? (float)m3[1]
                : ((n > 0 && (c3[0] == 0 || c3[0] == CMD_B)) ? (float)m3[0] : 0.0f);
  g_pl.lastCmd = (n > 0) ? c3[0] : CMD_S;
  g_pl.lastArg = (n > 0) ? a3[0] : 0;

  Serial.printf("[plan] m3 规划(重) kind=%s Δθ=%+.1f° 转 %lums；纵向 %+.0fmm 走 %lums；"
                "横向 Δx=%+.0fmm；段数=%d 合计 %lums；mmpsEff=%.0f 目标 (%.0f,%.0f)%s\n",
                kind, (double)dtheta, (unsigned long)(uint32_t)g_pl.turnMs3,
                (double)((kind[1] == '2') ? 0.0f : dist),
                (unsigned long)(uint32_t)g_pl.driveMs3, (double)dx, n,
                (unsigned long)total, (double)mmpsEff,
                (double)g_pp.ytx, (double)g_pp.yty,
                (!g_pl.hasX) ? "（x 不可观，不修横向）" : "");
}

// ===== planVerifyOk()  原始行 4606–4617 =====
static bool planVerifyOk() {
  g_pl.verify_x = g_pl.x0;
  g_pl.verify_y = g_pl.y0;
  if (g_pl.poseOk && g_pl.hasY) {
    g_pl.verifyXOk   = !g_pl.hasX   || (fabsf(g_pl.x0 - g_pp.ytx) <= TS_VERIFY_TOL_MM);
    g_pl.verifyYOk   = (fabsf(g_pl.y0 - g_pp.yty) <= TS_VERIFY_TOL_MM);
    g_pl.verifyPsiOk = !g_pl.hasPsi || (fabsf(g_pl.psi) <= TS_VERIFY_TOL_PHI);
    // ★ 三阶段是**可信**的：它说超差就是超差，不许被 YOLO 的 btm/area 翻案。
    return (g_pl.verifyXOk && g_pl.verifyYOk && g_pl.verifyPsiOk);
  }
  return planEnterOk();
}

// ===== planSolveOnce()  原始行 4666–4702 =====
static void planSolveOnce() {
  g_pl.poseOk = false;
  g_pl.verifyOk = false;
  g_pl.hasX = g_pl.hasY = g_pl.hasPsi = false;
  g_pl.tsDetUs = g_pl.tsSolveUs = 0;
  TsPose pose;
  if (tsRunOnRgb(g_pl.shotW, g_pl.shotH, &pose, "m3")) {
    g_pl.poseOk = true;
    g_pl.hasX   = pose.has_x;
    g_pl.hasY   = pose.has_y;
    g_pl.hasPsi = pose.has_psi;
    if (pose.has_x)   g_pl.x0 = pose.x;
    if (pose.has_y)   g_pl.y0 = pose.y;
    g_pl.phi = pose.has_phi ? pose.phi : g_pp.tspitch;
    g_pl.psi = pose.has_psi ? pose.psi : 0.0f;
    snprintf(g_pl.stage, sizeof(g_pl.stage), "%s", pose.stage);
    g_pl.tsDetUs = g_tsDetUs;
    g_pl.tsSolveUs = g_tsSolveUs;
  }
  if (g_pp.useyolo && g_infer) {
    g_lastN = g_infer->run(g_rgb, g_pl.shotW, g_pl.shotH, g_lastDets, MAX_DET);
    g_lastInferMs = g_infer->lastMs();
    g_inferCount++;
    if (g_sim.on) g_lastN = simDets(g_pl.shotW, g_pl.shotH, g_lastDets, MAX_DET);
    planMeasure(g_lastDets, g_lastN);
    Serial.printf("[plan3] YOLO n=%d infer=%lums | blue=%d cf=%.2f red=%d cf=%.2f | "
                  "e=%+.2f area=%.3f top=%.3f btm=%.3f yest=%+.0f\n",
                  g_lastN, (unsigned long)g_lastInferMs, g_pl.hasBlue ? 1 : 0,
                  (double)g_pl.conf, g_pl.hasRed ? 1 : 0, (double)g_pl.redConf,
                  (double)g_pl.e, (double)g_pl.area, (double)g_pl.top,
                  (double)g_pl.btm, (double)g_pl.yest);
  } else {
    g_lastN = 0;
    planMeasure(g_lastDets, 0);
  }
  planLogJson("m3_shot");
}

// ===== planExecStep()  原始行 4705–4821 =====
static void planExecStep(uint32_t now, int nextPhase, const char *nextReason) {
  if (!g_pl.motionLive) {
    planStopMotion();                              // 动作前先显式发一会儿 S
    if (now - g_pl.tPhase < (uint32_t)PRE_MOVE_STOP_MS) return;
    g_segT0 = now;
    // ★★ 必须**重新写一遍**段计划：上面那句 planStopMotion() 已经把 g_seg[] 全写成 S 了，
    //    漏了这一句，S_EXEC/S_EXEC2 窗口里 10 Hz 发的全是 S,0 —— 车根本不动，STM32 也
    //    永远没有"动作完成"可回执，$ACK 这条链路等于白接（2026-12 板端实测：整轮 120 帧
    //    一条 F 都没有，日志却写着 armed=1）。mode 2 的 PH_TURN/PH_DRIVE 分支里本来就有
    //    这两句 segSet，mode 3 是搬代码时漏的。
    for (int i = 0; i < 3; ++i) segSet(i, g_pl.segCmd[i], g_pl.segArg[i], g_pl.segMs[i]);
    g_pl.tMotionEnd = now + (uint32_t)g_pl.durMs;
    if (g_sim.on) {                                // 仿真台按同一顺序回放
      for (int i = 0; i < g_pl.nseg; ++i) {
        if (g_pl.segMs[i] < 20) continue;
        if (g_pl.segCmd[i] == 0)          simApplyDrive(g_pl.segArg[i], g_pl.segMs[i], +1);
        else if (g_pl.segCmd[i] == CMD_B) simApplyDrive(g_pl.segArg[i], g_pl.segMs[i], -1);
        else                              simApplyTurn(g_pl.segCmd[i], g_pl.segArg[i],
                                                        g_pl.segMs[i]);
      }
      simPrint();
    }
    g_pl.motionLive = true;
    g_motionArmed   = true;                        // ★ 只有这里放开闸门
    // ★ 开"等回执"闸门：只有**最后一段**的回执才算"整段动作做完了"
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
    char ecb[8];
    if (g_ack.expCmd < 0) snprintf(ecb, sizeof(ecb), "-");
    else snprintf(ecb, sizeof(ecb), "%s%d", cmdName((int)g_ack.expCmd), (int)g_ack.expArg);
    Serial.printf("[ack] 本次动作 armed：最后一段 %s、预期 %lums、seq>%u；模式=%s"
                  "（等回执 / 兜底 = 预期+%dms）\n",
                  ecb, (unsigned long)g_ack.expectMs, (unsigned)g_ack.armSeq,
                  ackModeName(now), (int)g_pp.ackmargin);
    Serial.printf("[plan] m3 ACT %d 段：", g_pl.nseg);
    for (int i = 0; i < g_pl.nseg; ++i)
      Serial.printf(" [%d]%s%d %lums", i, cmdName(g_pl.segCmd[i]), g_pl.segArg[i],
                    (unsigned long)g_pl.segMs[i]);
    Serial.printf("（合计 %lums）armed=1\n", (unsigned long)(uint32_t)g_pl.durMs);
    return;
  }
  // ---- 动作已发出：先看"这次动作"的回执 ----
  // ★ 自适应模式在**这里**算一次：set ackauto 0（强制定时）时整段回执逻辑不生效，
  //   行为和改动前完全一致 —— "有回执也当没有"。
  const bool ackMode = ackModeOn(now);
  if (ackMode && g_ack.hit) {
    const bool     done1 = (g_ack.hitDone == 1);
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
                    "定时预期 %lums → 提前 %ldms 进 %s（dist=%ldmm）\n",
                    (unsigned)hseq, (int)g_ack.hitDone, (unsigned long)used,
                    (unsigned long)g_ack.expectMs, (long)early, phaseName(nextPhase),
                    (long)hdist);
      planGo(nextPhase, "ack_any", 0.0f);
    } else if (done1) {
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
}
