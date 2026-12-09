# -*- coding: utf-8 -*-
"""patch_zone2_newarch_9.py —— 性能 + 日志两处收尾

1) **三阶段还是太慢**（实测 det=82~137 ms，目标 ≤50 ms）。热点在 `_robust_line`：
   斜率网格 214 个点 × 每个点 2 次中位数，而中位数用的是 `qsort`（每次调用都有
   函数指针开销）。`_fit_edge` 一次就要跑 42 个 robust_line（2 条线 × 21 列），
   光中位数调用就 ~1.8 万次。
   修法：n ≤ 64 时改用**插入排序**（结果与 qsort 完全一致，只是常数小一个量级）。
   算法/数值一个字节都没变，所以"和 Python 对齐"不受影响。

2) **x 不可观时日志打了假数**：`planPlanOnce` 里 `dx = ytx − x0`，而 hasX=false 时
   x0 还是 0 → 日志出现 `Δx=+1125`、"预计到位 (0,1050)"；验证通过那行也印了
   `x=0.0/1125.0 Δ=1125mm`。改成：不入规划、日志印 nan。
"""
from __future__ import annotations

import argparse
import io
from pathlib import Path

INO = Path(r"D:\robot_vision\esp32\zone2_nav\zone2_nav.ino")
TSC = Path(r"D:\robot_vision\esp32\zone2_nav\ts_port.cpp")


def load(p: Path) -> str:
    return io.open(p, "r", encoding="utf-8", newline="").read().replace("\r\n", "\n")


def save(p: Path, s: str) -> None:
    io.open(p, "w", encoding="utf-8", newline="").write(s.replace("\n", "\r\n"))


def rep(s: str, old: str, new: str, tag: str) -> str:
    c = s.count(old)
    if c != 1:
        raise SystemExit("[FAIL] %s：命中 %d 次\n---\n%s\n---" % (tag, c, old[:300]))
    print("   %-26s ok" % tag)
    return s.replace(old, new, 1)


# ---------------------------------------------------------------------
# 1. ts_port.cpp：中位数改成插入排序
# ---------------------------------------------------------------------
MED_OLD = """// numpy.median：排序后取中间；偶数个取两中点的平均
static float ts_median(const float *src, int n, float *scratch) {
  if (n <= 0) return 0.0f;
  memcpy(scratch, src, (size_t)n * sizeof(float));
  qsort(scratch, (size_t)n, sizeof(float), ts_cmpf);
  if (n & 1) return scratch[n / 2];
  return 0.5f * (scratch[n / 2 - 1] + scratch[n / 2]);
}
"""
MED_NEW = """// numpy.median：排序后取中间；偶数个取两中点的平均
// ★ 性能：n 很小（列边沿 21、行 240），qsort 的调用开销比排序本身还大。
//   实测 _fit_edge 一次要跑 42 个 _robust_line，每个 214 个网格点 × 2 次中位数
//   ≈ 1.8 万次排序 → 用 qsort 时整个三阶段被它拖到 100 ms 量级。
//   改成 n ≤ 64 走插入排序（结果与 qsort 完全相同，只是常数小一个量级）。
static void ts_isort(float *a, int n) {
  for (int i = 1; i < n; ++i) {
    const float v = a[i];
    int j = i - 1;
    while (j >= 0 && a[j] > v) { a[j + 1] = a[j]; --j; }
    a[j + 1] = v;
  }
}

static float ts_median(const float *src, int n, float *scratch) {
  if (n <= 0) return 0.0f;
  memcpy(scratch, src, (size_t)n * sizeof(float));
  if (n <= 64) ts_isort(scratch, n);
  else         qsort(scratch, (size_t)n, sizeof(float), ts_cmpf);
  if (n & 1) return scratch[n / 2];
  return 0.5f * (scratch[n / 2 - 1] + scratch[n / 2]);
}
"""

# ---------------------------------------------------------------------
# 2. .ino：x 不可观时不参与规划
# ---------------------------------------------------------------------
DX_OLD = """  const float dx = g_pp.ytx - g_pl.x0;           // 横向偏差（右正）
"""
DX_NEW = """  // ★ x 只有阶段 B 才可观（hasX）。不可观时**不参与规划**（也不能拿旧值/0 去算），
  //   否则日志会出现"Δx=+1125、预计到位 (0,1050)"这种假数（实测踩到）。
  const float dx = g_pl.hasX ? (g_pp.ytx - g_pl.x0) : 0.0f;   // 横向偏差（右正）
"""

VMSG_OLD = """          Serial.printf("[plan3] ✓ 验证通过（x=%.1f/%.1f Δ=%.0fmm，y=%.1f/%.1f Δ=%.0fmm，"
                        "ψ=%+.2f°，容差 %.0fmm / %.0f°）→ 发 S 停 %d ms → S_DONE\\n",
                        (double)g_pl.x0, (double)g_pp.ytx, (double)fabsf(g_pl.x0 - g_pp.ytx),
                        (double)g_pl.y0, (double)g_pp.yty, (double)fabsf(g_pl.y0 - g_pp.yty),
                        (double)g_pl.psi, (double)TS_VERIFY_TOL_MM, (double)TS_VERIFY_TOL_PHI,
                        STOP_CONFIRM_MS);
"""
VMSG_NEW = """          char sx[24], sy[24];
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
                        "→ 发 S 停 %d ms → S_DONE\\n",
                        sx, sy, (double)g_pl.psi, (double)TS_VERIFY_TOL_MM,
                        (double)TS_VERIFY_TOL_PHI, STOP_CONFIRM_MS);
"""


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry", action="store_true")
    args = ap.parse_args(argv)
    ino = load(INO)
    tsc = load(TSC)
    if "ts_isort" in tsc:
        print("[skip] 已经打过 newarch_9")
        return 0
    ino = rep(ino, DX_OLD, DX_NEW, "dx 只在 hasX 时算")
    ino = rep(ino, VMSG_OLD, VMSG_NEW, "验证通过日志 nan")
    tsc = rep(tsc, MED_OLD, MED_NEW, "中位数改插入排序")
    if not args.dry:
        save(INO, ino)
        save(TSC, tsc)
    print("[ok] 3 处改完%s" % ("（dry-run）" if args.dry else ""))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
