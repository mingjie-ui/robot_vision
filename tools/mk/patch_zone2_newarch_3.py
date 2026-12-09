# -*- coding: utf-8 -*-
"""patch_zone2_newarch_3.py —— mode 3 的"可观性"处理（hasX/hasY/hasPsi）

为什么必须补这一版
------------------
三阶段里 x 只有**阶段 B**（看到 V750 红蓝分界）才可观。车开到蓝区深处
（实例：x=1150,y=1050）色垫铺满画面、V750 已经出视场，只能解出阶段 C 的 y。
第一版 mode 3 不看这一点：x0 留着上一张的旧值，验证时 |x0−ytx| 永远超差 →
"明明到了却判失败"，然后在修正轮里空转到 S_FAIL。

正确做法（和 sim\\THREE_STAGE_REPORT 的"降级链"一致）：
    哪个量可观就判哪个 —— x 不可观就不拿 x 判，psi 不可观就不拿 psi 判，
    y 是任何阶段都有的（A/B/C 都给 y），所以 y 是**唯一**的硬指标。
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


class Patcher:
    def __init__(self, src: str, dry: bool):
        self.src, self.dry, self.n, self.log = src, dry, 0, []

    def rep(self, old: str, new: str, tag: str) -> None:
        c = self.src.count(old)
        if c != 1:
            raise SystemExit("[FAIL] %s：命中 %d 次（应为 1）\n---\n%s\n---" % (tag, c, old[:300]))
        trial = self.src.replace(old, new, 1)
        if not self.dry:
            self.src = trial
        self.log.append("%-24s -> 行 %d" % (tag, trial[:trial.find(new)].count("\n") + 1))
        self.n += 1


A1_OLD = """  uint32_t tsDetUs, tsSolveUs;   // 三阶段检测/解算耗时
};
"""
A1_NEW = """  uint32_t tsDetUs, tsSolveUs;   // 三阶段检测/解算耗时
  // ---- 可观性（哪条线看得见，才谈得上判哪个量）----
  bool     hasX, hasY, hasPsi;   // x 只有阶段 B 可观；psi 只有 V750 在时才有；y 恒有
};
"""

A2_OLD = """  g_pl.poseOk = false;
  g_pl.verifyOk = false;
  g_pl.tsDetUs = g_pl.tsSolveUs = 0;
  TsPose pose;
  if (tsRunOnRgb(g_pl.shotW, g_pl.shotH, &pose, "m3")) {
    g_pl.poseOk = true;
    if (pose.has_x)   g_pl.x0 = pose.x;
"""
A2_NEW = """  g_pl.poseOk = false;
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
"""

A3_OLD = """  if (g_pl.poseOk) {
    const float ex = g_pl.x0 - g_pp.ytx;
    const float ey = g_pl.y0 - g_pp.yty;
    if (fabsf(ex) <= TS_VERIFY_TOL_MM && fabsf(ey) <= TS_VERIFY_TOL_MM &&
        fabsf(g_pl.psi) <= TS_VERIFY_TOL_PHI) return true;
  }
"""
A3_NEW = """  // ★ 只判**可观**的量：x 要阶段 B（V750 在视场里）才有，psi 也一样；
  //   y 是 A/B/C 三个阶段都给，所以 y 是唯一的硬指标。
  //   不做这个区分的话，车开进蓝区深处（只剩 H1500）会永远判失败（实测踩过）。
  if (g_pl.poseOk && g_pl.hasY) {
    const bool xOk = !g_pl.hasX   || (fabsf(g_pl.x0 - g_pp.ytx) <= TS_VERIFY_TOL_MM);
    const bool yOk = (fabsf(g_pl.y0 - g_pp.yty) <= TS_VERIFY_TOL_MM);
    const bool pOk = !g_pl.hasPsi || (fabsf(g_pl.psi) <= TS_VERIFY_TOL_PHI);
    if (xOk && yOk && pOk) return true;
  }
"""

A4_OLD = """      if (!g_pl.poseOk) { planFail("no_pose"); return; }
"""
A4_NEW = """      // y 必须有（A/B/C 任一阶段都给 y）；连 y 都没有 = 色垫完全不可见，别瞎走
      if (!g_pl.poseOk || !g_pl.hasY) { planFail("no_pose_y"); return; }
"""

A5_OLD = """  tsNum(bx, sizeof(bx), g_pl.poseOk, g_pl.x0, 1);
  tsNum(by, sizeof(by), g_pl.poseOk, g_pl.y0, 1);
  tsNum(bph, sizeof(bph), g_pl.poseOk, g_pl.phi, 3);
  tsNum(bps, sizeof(bps), g_pl.poseOk, g_pl.psi, 2);
"""
A5_NEW = """  // 不可观就印 nan（不是印旧值）：看日志的人要能一眼分清"没解出来"和"解出来等于 0"
  tsNum(bx, sizeof(bx), g_pl.poseOk && g_pl.hasX, g_pl.x0, 1);
  tsNum(by, sizeof(by), g_pl.poseOk && g_pl.hasY, g_pl.y0, 1);
  tsNum(bph, sizeof(bph), g_pl.poseOk, g_pl.phi, 3);
  tsNum(bps, sizeof(bps), g_pl.poseOk && g_pl.hasPsi, g_pl.psi, 2);
"""

A6_OLD = """             "\\"verify_ok\\":%d,\\"fix\\":%d,\\"shots\\":%d,\\"det_us\\":%lu,"
             "\\"solve_us\\":%lu,\\"pose_ok\\":%d}",
             (long)el, ph, g_pl.poseOk ? g_pl.stage : "-",
             (double)g_pl.x0, (double)g_pl.y0, (double)g_pl.phi, (double)g_pl.psi,"""
A6_NEW = """             "\\"verify_ok\\":%d,\\"fix\\":%d,\\"shots\\":%d,\\"det_us\\":%lu,"
             "\\"solve_us\\":%lu,\\"pose_ok\\":%d,\\"has_x\\":%d,\\"has_y\\":%d,\\"has_psi\\":%d}",
             (long)el, ph, g_pl.poseOk ? g_pl.stage : "-",
             (double)g_pl.x0, (double)g_pl.y0, (double)g_pl.phi, (double)g_pl.psi,"""
A6B_OLD = """             (unsigned long)g_pl.tsDetUs, (unsigned long)g_pl.tsSolveUs,
             g_pl.poseOk ? 1 : 0);
"""
A6B_NEW = """             (unsigned long)g_pl.tsDetUs, (unsigned long)g_pl.tsSolveUs,
             g_pl.poseOk ? 1 : 0, g_pl.hasX ? 1 : 0, g_pl.hasY ? 1 : 0,
             g_pl.hasPsi ? 1 : 0);
"""

A7_OLD = """  g_pl.poseOk = g_pl.verifyOk = g_pl.verifyShotDone = false;
"""
A7_NEW = """  g_pl.poseOk = g_pl.verifyOk = g_pl.verifyShotDone = false;
  g_pl.hasX = g_pl.hasY = g_pl.hasPsi = false;
"""


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry", action="store_true")
    args = ap.parse_args(argv)
    src = load()
    if "hasX" in src:
        print("[skip] 已经打过 newarch_3")
        return 0
    p = Patcher(src, args.dry)
    p.rep(A1_OLD, A1_NEW, "PlanState hasX/Y/Psi")
    p.rep(A2_OLD, A2_NEW, "planSolveOnce 置位")
    p.rep(A3_OLD, A3_NEW, "planVerifyOk 只看可观量")
    p.rep(A4_OLD, A4_NEW, "PH_PLAN 需要 y")
    p.rep(A5_OLD, A5_NEW, "planLog3 nan")
    p.rep(A6_OLD, A6_NEW, "jsonl 加 has_*")
    p.rep(A6B_OLD, A6B_NEW, "jsonl 加 has_* 实参")
    p.rep(A7_OLD, A7_NEW, "planStateDefaults")
    if not args.dry:
        save(p.src)
    print("[ok] %d 处替换%s" % (p.n, "（dry-run）" if args.dry else ""))
    for ln in p.log:
        print("   " + ln)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
