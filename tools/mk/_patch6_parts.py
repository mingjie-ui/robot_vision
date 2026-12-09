# -*- coding: utf-8 -*-
"""_patch6_parts.py —— patch_zone2_newarch_6.py 的第二批替换（原地转版的日志/执行/验证）

单独放一个文件是为了让 patch6 好读：patch6 负责"删弧线 + 重写规划器"，
这里负责 [plan] 日志字段、PH_EXEC 的三段执行、PH_VERIFY 的两次修正上限。
"""
from __future__ import annotations

import io

P = r"D:\robot_vision\tools\mk\patch_zone2_newarch_6.py"
s = io.open(P, encoding="utf-8").read()

EXTRA = r'''
# ---------------------------------------------------------------------
# 14. planVerifyOk：把每一项判据都存下来（日志要能看出"哪一项没过"）
# ---------------------------------------------------------------------
VOK_OLD = """  if (g_pl.poseOk && g_pl.hasY) {
    const bool xOk = !g_pl.hasX   || (fabsf(g_pl.x0 - g_pp.ytx) <= TS_VERIFY_TOL_MM);
    const bool yOk = (fabsf(g_pl.y0 - g_pp.yty) <= TS_VERIFY_TOL_MM);
    const bool pOk = !g_pl.hasPsi || (fabsf(g_pl.psi) <= TS_VERIFY_TOL_PHI);
    if (xOk && yOk && pOk) return true;
  }
"""
VOK_NEW = """  g_pl.verify_x = g_pl.x0;
  g_pl.verify_y = g_pl.y0;
  if (g_pl.poseOk && g_pl.hasY) {
    g_pl.verifyXOk   = !g_pl.hasX   || (fabsf(g_pl.x0 - g_pp.ytx) <= TS_VERIFY_TOL_MM);
    g_pl.verifyYOk   = (fabsf(g_pl.y0 - g_pp.yty) <= TS_VERIFY_TOL_MM);
    g_pl.verifyPsiOk = !g_pl.hasPsi || (fabsf(g_pl.psi) <= TS_VERIFY_TOL_PHI);
    if (g_pl.verifyXOk && g_pl.verifyYOk && g_pl.verifyPsiOk) return true;
  }
"""

# ---------------------------------------------------------------------
# 15. planLog3：字段按用户要求 dtheta / turn_ms / dist / drive_ms / verify_x / verify_y / verify_ok
# ---------------------------------------------------------------------
PL3_OLD = """  Serial.printf("[plan3] phase=%s stage=%s x0=%s y0=%s phi=%s psi=%s dtheta=%+.1f "
                "dist=%+.0f durA=%lu durF=%lu dur=%lu verify_ok=%d fix=%d shots=%d/%d "
                "det=%.1fms solve=%.2fms armed=%d\\n",
                ph, g_pl.poseOk ? g_pl.stage : "-", bx, by, bph, bps,
                (double)g_pl.dtheta, (double)g_pl.dist,
                (unsigned long)(uint32_t)g_pl.durA, (unsigned long)(uint32_t)g_pl.durF,
                (unsigned long)(uint32_t)(g_pl.durA + g_pl.durF),
                g_pl.verifyOk ? 1 : 0, g_pl.m3Fixes, g_pl.shots, PLAN_MAX_SHOTS,
                (double)g_pl.tsDetUs / 1000.0, (double)g_pl.tsSolveUs / 1000.0,
                g_motionArmed ? 1 : 0);
"""
PL3_NEW = """  char bvx[16], bvy[16];
  tsNum(bvx, sizeof(bvx), g_pl.verifyShotDone && g_pl.hasX, g_pl.verify_x, 1);
  tsNum(bvy, sizeof(bvy), g_pl.verifyShotDone && g_pl.hasY, g_pl.verify_y, 1);
  // ★ 一次把验收要的字段全打出来（原地转口径）：
  //   dtheta/turn_ms = 转了多少度、转多久；dist/drive_ms = 走多远、走多久；
  //   verify_x/verify_y/verify_ok = 验证那张解出来在哪、判过没判过。
  Serial.printf("[plan] m3 phase=%s stage=%s x0=%s y0=%s phi=%s psi=%s "
                "dtheta=%+.1f turn_ms=%lu dist=%+.0f drive_ms=%lu "
                "verify_x=%s verify_y=%s verify_ok=%d fix=%d seg=%d shots=%d/%d "
                "det=%.1fms solve=%.2fms armed=%d\\n",
                ph, g_pl.poseOk ? g_pl.stage : "-", bx, by, bph, bps,
                (double)g_pl.dtheta, (unsigned long)(uint32_t)g_pl.turnMs3,
                (double)g_pl.dist, (unsigned long)(uint32_t)g_pl.driveMs3,
                bvx, bvy, g_pl.verifyOk ? 1 : 0, g_pl.m3Fixes, g_pl.nseg,
                g_pl.shots, PLAN_MAX_SHOTS,
                (double)g_pl.tsDetUs / 1000.0, (double)g_pl.tsSolveUs / 1000.0,
                g_motionArmed ? 1 : 0);
"""
PL3J_OLD = """             "\\"dtheta\\":%.1f,\\"dist\\":%.0f,\\"durA\\":%lu,\\"durF\\":%lu,"
             "\\"verify_ok\\":%d,\\"fix\\":%d,\\"shots\\":%d,\\"det_us\\":%lu,"
             "\\"solve_us\\":%lu,\\"pose_ok\\":%d,\\"has_x\\":%d,\\"has_y\\":%d,\\"has_psi\\":%d}",
             (long)el, ph, g_pl.poseOk ? g_pl.stage : "-",
             (double)g_pl.x0, (double)g_pl.y0, (double)g_pl.phi, (double)g_pl.psi,
             (double)g_pl.dtheta, (double)g_pl.dist,
             (unsigned long)(uint32_t)g_pl.durA, (unsigned long)(uint32_t)g_pl.durF,
             g_pl.verifyOk ? 1 : 0, g_pl.m3Fixes, g_pl.shots,
"""
PL3J_NEW = """             "\\"dtheta\\":%.1f,\\"dist\\":%.0f,\\"turn_ms\\":%lu,\\"drive_ms\\":%lu,"
             "\\"verify_x\\":%.1f,\\"verify_y\\":%.1f,"
             "\\"verify_ok\\":%d,\\"fix\\":%d,\\"shots\\":%d,\\"det_us\\":%lu,"
             "\\"solve_us\\":%lu,\\"pose_ok\\":%d,\\"has_x\\":%d,\\"has_y\\":%d,\\"has_psi\\":%d}",
             (long)el, ph, g_pl.poseOk ? g_pl.stage : "-",
             (double)g_pl.x0, (double)g_pl.y0, (double)g_pl.phi, (double)g_pl.psi,
             (double)g_pl.dtheta, (double)g_pl.dist,
             (unsigned long)(uint32_t)g_pl.turnMs3, (unsigned long)(uint32_t)g_pl.driveMs3,
             (double)g_pl.verify_x, (double)g_pl.verify_y,
             g_pl.verifyOk ? 1 : 0, g_pl.m3Fixes, g_pl.shots,
"""

# ---------------------------------------------------------------------
# 16. PH_EXEC：三段执行 + 仿真台按段回放
# ---------------------------------------------------------------------
EX_OLD = """    case PH_EXEC: {
      if (!g_pl.motionLive) {
        planStopMotion();                        // 动作前先显式发一会儿 S
        if (now - g_pl.tPhase < (uint32_t)PRE_MOVE_STOP_MS) return;
        g_segT0 = now;
        g_pl.tMotionEnd = now + (uint32_t)g_pl.durMs;
        // 仿真台：按同一套模型推进被控对象（两段，顺序和真车一致）
        if (g_sim.on) {
          if (g_pl.durA >= 20.0f)
            simApplyTurn((g_pl.dtheta > 0) ? 2 : 1, g_pl.argA, (uint32_t)g_pl.durA);
          if (g_pl.durF >= 20.0f) simApplyDrive(g_pl.argF, (uint32_t)g_pl.durF);
          simPrint();
        }
        g_pl.motionLive = true;
        g_motionArmed   = true;                  // ★ 只有这里放开闸门
        Serial.printf("[plan3] ACT ARC=%s%d %lums → F%d %lums（合计 %lums）armed=1\\n",
                      (g_pl.dtheta > 0) ? "R" : "L", g_pl.argA,
                      (unsigned long)(uint32_t)g_pl.durA, g_pl.argF,
                      (unsigned long)(uint32_t)g_pl.durF,
                      (unsigned long)(uint32_t)(g_pl.durA + g_pl.durF));
        return;
      }
"""
EX_NEW = """    case PH_EXEC: {
      if (!g_pl.motionLive) {
        planStopMotion();                        // 动作前先显式发一会儿 S
        if (now - g_pl.tPhase < (uint32_t)PRE_MOVE_STOP_MS) return;
        g_segT0 = now;
        g_pl.tMotionEnd = now + (uint32_t)g_pl.durMs;
        // 仿真台：按**同一顺序**回放这一次的段计划（转/走/转回），耗时也照抄
        if (g_sim.on) {
          for (int i = 0; i < g_pl.nseg; ++i) {
            if (g_pl.segMs[i] < 20) continue;
            if (g_pl.segCmd[i] == 0) simApplyDrive(g_pl.segArg[i], g_pl.segMs[i]);
            else                     simApplyTurn(g_pl.segCmd[i], g_pl.segArg[i], g_pl.segMs[i]);
          }
          simPrint();
        }
        g_pl.motionLive = true;
        g_motionArmed   = true;                  // ★ 只有这里放开闸门
        Serial.printf("[plan] m3 ACT %d 段：", g_pl.nseg);
        for (int i = 0; i < g_pl.nseg; ++i)
          Serial.printf(" [%d]%s%d %lums", i, cmdName(g_pl.segCmd[i]), g_pl.segArg[i],
                        (unsigned long)g_pl.segMs[i]);
        Serial.printf("（合计 %lums）armed=1\\n", (unsigned long)(uint32_t)g_pl.durMs);
        return;
      }
"""

# ---------------------------------------------------------------------
# 17. PH_VERIFY：修正上限 TS_MAX_FIXES（2 次），并说清楚修哪一轴
# ---------------------------------------------------------------------
VF_OLD = """      // 不达标 → 修正**一次**（用刚拍的这张照片的位姿重算两段）
      if (g_pl.m3Fixes == 0) {
        g_pl.m3Fixes = 1;
        g_pl.verifyShotDone = false;
        g_pl.verifyT0 = 0;
        Serial.printf("[plan3] ✗ 验证不达标（x=%.1f/%.1f y=%.1f/%.1f ψ=%+.2f°）→ "
                      "修正一次（同一张照片重算两段）\\n",
                      (double)g_pl.x0, (double)g_pp.ytx, (double)g_pl.y0,
                      (double)g_pp.yty, (double)g_pl.psi);
        planGo(PH_PLAN, "correct_once", 0);
        return;
      }
      planFail("verify_fail_after_fix");
      return;
"""
VF_NEW = """      // 不达标 → 修正（用**刚拍的这张**照片的位姿重算段计划），最多 TS_MAX_FIXES 次
      if (g_pl.m3Fixes < TS_MAX_FIXES) {
        g_pl.m3Fixes++;
        g_pl.verifyShotDone = false;
        g_pl.verifyT0 = 0;
        const bool lat = g_pl.hasX && (fabsf(g_pp.ytx - g_pl.x0) > TS_VERIFY_TOL_MM) &&
                         (fabsf(g_pp.ytx - g_pl.x0) >= fabsf(g_pp.yty - g_pl.y0));
        Serial.printf("[plan] m3 ✗ 验证不达标（x=%.1f/%.1f Δx=%+.0f %s；y=%.1f/%.1f "
                      "Δy=%+.0f %s；ψ=%+.2f° %s）→ 第 %d/%d 次修正，本轮修%s\\n",
                      (double)g_pl.x0, (double)g_pp.ytx, (double)(g_pp.ytx - g_pl.x0),
                      g_pl.verifyXOk ? "OK" : "NG",
                      (double)g_pl.y0, (double)g_pp.yty, (double)(g_pp.yty - g_pl.y0),
                      g_pl.verifyYOk ? "OK" : "NG",
                      (double)g_pl.psi, g_pl.verifyPsiOk ? "OK" : "NG",
                      g_pl.m3Fixes, TS_MAX_FIXES, lat ? "横向（直角侧移）" : "纵深/朝向");
        planGo(PH_PLAN, "correct", 0);
        return;
      }
      Serial.printf("[plan] m3 NG 修正 %d 次仍不达标 → S_FAIL 停车\\n", g_pl.m3Fixes);
      planFail("verify_fail_after_fix");
      return;
"""

# ---------------------------------------------------------------------
# 18. §8.2.5 头注释：弧线 → 原地转
# ---------------------------------------------------------------------
H_OLD = """//     ③ S_PLAN   按 degps/mmps/ARC_K 换成**两段时长**：弧线 ARC（L/R）+ 直行 F
//     ④ S_EXEC   一口气执行完（中间不拍、不推理、不决策）
//     ⑤ S_VERIFY 再拍**一张**：达标 → 显式发 S 停 2 s → S_DONE
//                            不达标 → 用这张的位姿修正一次 → 再验 → 还不达标 → S_FAIL
//
// 静止铁律（和 mode 2 同一条）：S_SOLVE / S_PLAN 里 g_motionArmed 一定是 0，
// 10 Hz 任务只看它，所以推理那 1.9 s 里发出去的一定全是 S。
//
// 位姿 → 两段时长的推导（arc 模型见 §5.2）
//   目标：车头走到 (ytx,yty) 且朝向 +y（默认 1125 / 1050）
//   弧线段：航向从 ψ 转到 0，Δθ = −ψ
//           ω = degps·k·argA/100 [°/s]    → durA = |Δθ|/ω·1000 − lag
//           同时按半径 R = mmps/(degps·k·0.01745) 前进/横移：
//             dxA = R(cos ψ − cos(ψ+Δθ))、dyA = R(sin(ψ+Δθ) − sin ψ)
//   直行段：朝向已经是 +y，所以只剩 y 差：dist = yty − (y0+dyA)
//           durF = dist/(mmps·argF/100)·1000 − lag
//   x 差这一段**修不了**：弧半径只由底盘参数决定，arg 改不了它（v 和 ω 同比例）。
//   所以横向误差交给 S_VERIFY 判、由"修正一次"补 —— 这也是"一次验证"必须存在的原因。
"""
H_NEW = """//     ③ S_PLAN   按 degps/mmps 换成**两段时长**：原地转 Δθ + 直行 d
//     ④ S_EXEC   一口气执行完（中间不拍、不推理、不决策）
//     ⑤ S_VERIFY 再拍**一张**：达标 → 显式发 S 停 2 s → S_DONE
//                            不达标 → 用这张的位姿修正 → 再验 → 还不达标 → S_FAIL
//
// 静止铁律（和 mode 2 同一条）：S_SOLVE / S_PLAN 里 g_motionArmed 一定是 0，
// 10 Hz 任务只看它，所以推理那 1.9 s 里发出去的一定全是 S。
//
// ★ 底盘**只会原地转**（电控确认），所以规划是"纯旋转 + 纯平移"解耦的：
//   ① Δθ = 目标朝向 − 当前朝向 = −ψ      → 转向段时长 = |Δθ| / (degps×turnarg/100)
//   ② d  = 目标距离（沿 +y）= yty − y0    → 直行段时长 = d / (mmps×fwdarg/100)
//   ③ 横向偏差 Δx：首轮不修（走过去让 S_VERIFY 用新照片判）；
//      修正轮用"转 ±90° → 直行 |Δx| → 转回 ∓90°"的直角侧移，**朝向保持不变**。
//      能原地转 ⇒ 横向真的能修，这是这一版和"弧线版"最大的区别。
//   保护：修正 ≤ TS_MAX_FIXES(2) 次、累计转角 ≤ ±180°、侧移 ≤ 400 mm 且不出场地。
"""
'''

anchor = "\ndef main(argv=None) -> int:"
assert s.count(anchor) == 1
s = s.replace(anchor, EXTRA + anchor, 1)

regs = '''    p.rep(VOK_OLD, VOK_NEW, "planVerifyOk 存判据")
    p.rep(PL3_OLD, PL3_NEW, "planLog3 字段")
    p.rep(PL3J_OLD, PL3J_NEW, "jsonl 字段")
    p.rep(EX_OLD, EX_NEW, "PH_EXEC 三段")
    p.rep(VF_OLD, VF_NEW, "PH_VERIFY 修正上限")
    p.rep(H_OLD, H_NEW, "§8.2.5 头注释")
'''
old_reg = '    p.rep(old_plan, new_plan, "planPlanOnce 重写")\n'
assert s.count(old_reg) == 1
s = s.replace(old_reg, old_reg + regs, 1)

io.open(P, "w", encoding="utf-8", newline="").write(s)
print("[ok] patch6 追加 6 处替换")
