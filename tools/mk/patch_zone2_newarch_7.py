# -*- coding: utf-8 -*-
"""patch_zone2_newarch_7.py —— 三个实测发现的问题

1) **E 帧发不出去**：`g_finished` 在 S_DONE 路径上从来没被置 1（只有 planFail 置），
   而收尾序列（S,0×3 → E,0 → 停发）是挂在 loop 里 `g_finished` 的上升沿上的。
   实测场景 A 跑到 S_DONE 之后一路 `S,0` 就是不发 E。修法：终态分支里显式置 1。

2) **验证被 YOLO 兜底"放水"**：`planVerifyOk()` 里三阶段判失败后会掉进
   `planEnterOk()`（YOLO 的 btm/area/yest 判据）。实测场景 C：三阶段解出
   x=1011（目标 1125，差 114 mm，超差 60）却因为 YOLO 的 btm=0.996/area=0.402
   全绿而被判"通过"—— 那正是这条判据**不该**说话的时候（三阶段是可信的）。
   修法：只有三阶段**解不出 y** 时才退回 YOLO 判据。

3) **三阶段太慢**：实测 det=112~166 ms/帧（目标 ≤50 ms）。两处开销：
   * 掩码缓冲放在 PSRAM（每帧被扫 4~5 遍，PSRAM 只有 ~19 MB/s）→ 改**内部 SRAM 优先**；
   * 对比度 c_in 又把 230 KB 的 RGB 从 PSRAM 重读了一遍 → 合进 classify 的那一趟里算。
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
    print("   %-24s ok" % tag)
    return s.replace(old, new, 1)


# ---------------------------------------------------------------------
# 1. 终态置 g_finished（mode 2 与 mode 3 都要，E 帧才会发）
# ---------------------------------------------------------------------
FIN2_OLD = """    case PH_DONE:
    case PH_FAIL:
    default:
      planStopMotion();
      if (!g_pl.terminalLogged) {
        g_pl.terminalLogged = true;
        Serial.printf("[plan] %s 本轮结束：cum=%+.1f° shots=%d aligned=%d blind=%d/%d red=%d/%d\\n",
"""
FIN2_NEW = """    case PH_DONE:
    case PH_FAIL:
    default:
      planStopMotion();
      // ★ 一轮真的结束了：置 g_finished —— 协议 v1.1 的 E 帧收尾就挂在这个标志的
      //   上升沿上（loop 顶层）。以前只有 planFail 置它，所以 S_DONE 之后永远不发 E。
      g_finished = true;
      if (!g_pl.terminalLogged) {
        g_pl.terminalLogged = true;
        Serial.printf("[plan] %s 本轮结束：cum=%+.1f° shots=%d aligned=%d blind=%d/%d red=%d/%d\\n",
"""

FIN3_OLD = """    case PH_DONE:
    case PH_FAIL:
    default:
      planStopMotion();
      if (!g_pl.terminalLogged) {
        g_pl.terminalLogged = true;
        Serial.printf("[plan3] %s 本轮结束：shots=%d 修正=%d x0=%.1f y0=%.1f ψ=%+.2f° "
"""
FIN3_NEW = """    case PH_DONE:
    case PH_FAIL:
    default:
      planStopMotion();
      // ★ 同上：终态必须置 g_finished，否则 E 帧收尾不会触发（实测场景 A 踩到）
      g_finished = true;
      if (!g_pl.terminalLogged) {
        g_pl.terminalLogged = true;
        Serial.printf("[plan3] %s 本轮结束：shots=%d 修正=%d x0=%.1f y0=%.1f ψ=%+.2f° "
"""

# ---------------------------------------------------------------------
# 2. planVerifyOk：YOLO 兜底只允许"三阶段解不出来"时说话
# ---------------------------------------------------------------------
VOK_OLD = """    if (g_pl.verifyXOk && g_pl.verifyYOk && g_pl.verifyPsiOk) return true;
  }
  // 三阶段没解出来（色垫铺满画面、只剩一条线，或标定跑偏）→ 退回 mode 2 的进区判据
  return planEnterOk();
}
"""
VOK_NEW = """    // ★ 三阶段是**可信**的：它说超差就是超差，不许被 YOLO 的 btm/area 翻案。
    //   实测踩到：x 差 114 mm（超差 60）却因为 btm=0.996/area=0.402 全绿被判"通过"，
    //   于是横向一次都没修就 S_DONE 了 —— 那正是这条兜底**不该**说话的时候。
    return (g_pl.verifyXOk && g_pl.verifyYOk && g_pl.verifyPsiOk);
  }
  // 只有三阶段**解不出 y**（色垫完全不可见/只剩地平线）才退回 YOLO 的进区判据
  return planEnterOk();
}
"""

# ---------------------------------------------------------------------
# 3a. 掩码缓冲改内部 SRAM 优先
# ---------------------------------------------------------------------
MEM_OLD = """  g_tsWork = (uint8_t *)heap_caps_malloc(TS_DET_WORK_BYTES, MALLOC_CAP_SPIRAM);
  if (!g_tsWork) {
    Serial.println("[ts] PSRAM 申请失败，改从内部 RAM 申请掩码缓冲");
    g_tsWork = (uint8_t *)malloc(TS_DET_WORK_BYTES);
  }
"""
MEM_NEW = """  // ★ 内部 SRAM **优先**：这块掩码每帧要被横扫 4~5 遍（行投影/列投影/列边沿/band_uc），
  //   放 PSRAM 时实测 det=112~166 ms（PSRAM 只有 ~19 MB/s，带宽全耗在这上面）；
  //   内部 SRAM 的读写是 ~1 GB/s 量级，同样代码能掉到几十毫秒以内。
  g_tsWork = (uint8_t *)heap_caps_malloc(TS_DET_WORK_BYTES,
                                         MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (!g_tsWork) {
    Serial.println("[ts] 内部 RAM 装不下掩码缓冲，退回 PSRAM（三阶段会变慢）");
    g_tsWork = (uint8_t *)heap_caps_malloc(TS_DET_WORK_BYTES, MALLOC_CAP_SPIRAM);
  }
  if (!g_tsWork) g_tsWork = (uint8_t *)malloc(TS_DET_WORK_BYTES);
"""

# ---------------------------------------------------------------------
# 4. ts_port.cpp：对比度合进 classify（少读一遍 230 KB RGB）
# ---------------------------------------------------------------------
C_OLD = """static void ts_classify(const uint8_t *rgb, int w, int h, const TsParams *p, uint8_t *mask) {
  const int n = w * h;
  const float cr = p->c_red, cb = p->c_blue, lmin = p->lmin;
  for (int i = 0; i < n; ++i) {
    const float R = rgb[i * 3 + 0], G = rgb[i * 3 + 1], B = rgb[i * 3 + 2];
    const float L = (R + G + B) / 3.0f;
    uint8_t m = 0;
    if (L > lmin) {
      if ((R - B) > cr * L) m |= 1;
      if ((B - R) > cb * L) m |= 2;
    }
    mask[i] = m;
  }
}
"""
C_NEW = """// ★ 顺便把"带内色度对比 c_in"一起算出来：Python 那边是单独一趟
//   np.mean(|R-B|/L)（three_stage.py 的 _chroma(pad)），这里合进同一趟循环，
//   **像素顺序、公式、累加顺序都和 Python 完全一致**，但省掉一次 230 KB 的
//   PSRAM 重读（实测那一趟单独要 ~12 ms）。
static float ts_classify(const uint8_t *rgb, int w, int h, const TsParams *p,
                        uint8_t *mask) {
  const int n = w * h;
  const float cr = p->c_red, cb = p->c_blue, lmin = p->lmin;
  float sum = 0.0f;
  int   cnt = 0;
  for (int i = 0; i < n; ++i) {
    const int o = i * 3;
    const float R = rgb[o + 0], G = rgb[o + 1], B = rgb[o + 2];
    const float L = (R + G + B) / 3.0f;
    uint8_t m = 0;
    if (L > lmin) {
      if ((R - B) > cr * L) m |= 1;
      if ((B - R) > cb * L) m |= 2;
    }
    mask[i] = m;
    if (m & 3) { sum += fabsf(R - B) / (L + 1e-9f); ++cnt; }
  }
  return cnt ? (sum / (float)cnt) : 0.0f;
}
"""

CALL_OLD = """  const int W = w, H = h;
  ts_classify(rgb, W, H, p, work);
"""
CALL_NEW = """  const int W = w, H = h;
  const float c_in = ts_classify(rgb, W, H, p, work);   // 顺带算出带内色度对比
"""

CHROMA_OLD = """  // 对比度：带内色垫像素的平均 |R−B|/L（0..1 归一）
  {
    float sum = 0.0f; int cnt = 0;
    for (int v = 0; v < H; ++v) {
      const uint8_t *row = work + (size_t)v * W;
      for (int u = 0; u < W; ++u) {
        if (!(row[u] & 3)) continue;
        const int i = (v * W + u) * 3;
        const float R = rgb[i], B = rgb[i + 2];
        const float L = (R + rgb[i + 1] + B) / 3.0f + 1e-9f;
        sum += fabsf(R - B) / L; ++cnt;
      }
    }
    out->plateau = plateau;
    // c_in 存到 contrast 字段（Python 里 contrast = c_in）
    const float c_in = cnt ? sum / (float)cnt : 0.0f;
    const float rowspan = (float)(i1 - i0 + 1);
"""
CHROMA_NEW = """  // 对比度 c_in 已经在 ts_classify 里算好了（省一趟 RGB 重读），这里只做归一与置信度
  {
    out->plateau = plateau;
    const float rowspan = (float)(i1 - i0 + 1);
"""


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry", action="store_true")
    args = ap.parse_args(argv)

    ino = load(INO)
    if "顺带算出带内色度对比" in load(TSC):
        print("[skip] 已经打过 newarch_7")
        return 0
    ino = rep(ino, FIN2_OLD, FIN2_NEW, "mode2 终态 g_finished")
    ino = rep(ino, FIN3_OLD, FIN3_NEW, "mode3 终态 g_finished")
    ino = rep(ino, VOK_OLD, VOK_NEW, "verify 兜底收紧")
    ino = rep(ino, MEM_OLD, MEM_NEW, "掩码改内部 SRAM")
    if not args.dry:
        save(INO, ino)

    tsc = load(TSC)
    tsc = rep(tsc, C_OLD, C_NEW, "classify 合入 c_in")
    tsc = rep(tsc, CALL_OLD, CALL_NEW, "classify 调用")
    tsc = rep(tsc, CHROMA_OLD, CHROMA_NEW, "去掉重复的对比度扫描")
    if not args.dry:
        save(TSC, tsc)
    print("[ok] 7 处改完%s" % ("（dry-run）" if args.dry else ""))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
