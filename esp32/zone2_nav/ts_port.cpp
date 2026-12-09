/*
 * ts_port.cpp —— 三阶段视觉定位（sim\three_stage.py 的 C++ 移植）
 *
 * 逐函数对照表（Python 行号见 sim\three_stage.py）：
 *   classify          ↔ ts_classify           (201)
 *   _smooth3          ↔ ts_smooth3            (261)
 *   _robust_line      ↔ ts_robust_line        (268)
 *   _half_cross       ↔ ts_half_cross         (307)
 *   _find_band        ↔ ts_find_band          (321)
 *   detect            ↔ tsDetect              (348)
 *   dy_of_row         ↔ ts_dy_of_row          (93)
 *   ground_from_pixel ↔ ts_ground_from_pixel  (138)
 *   stage_a           ↔ ts_stage_a  (内部复用 twoline_calib.solve_two_line)
 *   stage_b           ↔ ts_stage_b            (162)
 *   stage_c           ↔ ts_stage_c            (186)
 *   solve_detection   ↔ tsSolve               (522)
 *
 * ⚠ 这个文件**不依赖 Arduino**（见 ts_port.h 的说明）。改算法时两边必须一起改，
 *   然后跑 sim\ts_host\ 的对照程序确认"同一张图逐张差 <1%"。
 *
 * ⚠ 所有工作数组都是**文件级静态**，不放在栈上：loopTask 只有 8 KB 栈，
 *   而 _robust_line 一次要 5 个 (H+8) 长的 float 数组。tsDetect/tsSolve 只在
 *   主循环里单线程调用，所以静态复用是安全的（也不许在别的任务里调）。
 */
#include "ts_port.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define TS_D2R 0.017453292519943295f
#define TS_R2D 57.29577951308232f
#define TS_MIN_BAND_ROWS 4
#define TS_MIN_LINE_SPAN 6
#define TS_NS (TS_MAX_H + 8)

// 工作区（全部静态，见文件头的说明）
static float g_prof[TS_NS];
static float g_profs[TS_NS];
static float g_scratch[TS_NS];
static float g_rl_tmp[TS_NS], g_rl_absv[TS_NS];
static float g_rl_kx[TS_NS], g_rl_ky[TS_NS], g_rl_rp[TS_NS];
static uint8_t g_rl_keep[TS_NS];
static float g_vs[TS_NS], g_cs[TS_NS], g_ws[TS_NS], g_ws2[TS_NS], g_r2[TS_NS];
static uint8_t g_kp[TS_NS];
// 掩码暂存：正常由调用方传进来（固件传 PSRAM 缓冲）；这里是 host 侧/兜底用，
// **不占静态内存**（320x240 要 76.8 KB，静态吃掉内部 SRAM 不值得）。
static uint8_t *g_mask_static = nullptr;
static int      g_mask_cap    = 0;

// ---------------------------------------------------------------------------
// 小工具
// ---------------------------------------------------------------------------
static inline float ts_clip01(float v) { return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v); }

static int ts_cmpf(const void *a, const void *b) {
  const float x = *(const float *)a, y = *(const float *)b;
  return (x < y) ? -1 : (x > y ? 1 : 0);
}

// numpy.median：排序后取中间；偶数个取两中点的平均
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

// numpy.polyfit(x, y, 1) 的最小二乘闭式
static void ts_polyfit1(const float *x, const float *y, int n, float *m, float *b) {
  if (n < 2) { *m = 0.0f; *b = 0.0f; return; }
  double sx = 0, sy = 0, sxx = 0, sxy = 0;
  for (int i = 0; i < n; ++i) {
    sx += x[i]; sy += y[i];
    sxx += (double)x[i] * x[i];
    sxy += (double)x[i] * y[i];
  }
  const double den = (double)n * sxx - sx * sx;
  if (fabs(den) < 1e-12) { *m = 0.0f; *b = (float)(sy / n); return; }
  const double mm = ((double)n * sxy - sx * sy) / den;
  *m = (float)mm;
  *b = (float)((sy - mm * sx) / n);
}

void tsParamsDefault(TsParams *p) {
  // fx=fy=(W/2)/tan(FOV/2)=251.15（W=320、FOV=65°），cx=160、cy=120
  p->fx = 251.15f; p->fy = 251.15f;
  p->cx = 160.0f;  p->cy = 120.0f;
  p->h = 250.0f;
  p->c_red = TS_C_RED; p->c_blue = TS_C_BLUE; p->lmin = TS_C_LMIN;
  p->edge_near = TS_PAD_NEAR_DEF; p->edge_far = TS_PAD_FAR_DEF;
  p->u_bias = TS_U_BIAS_DEF;
}

// ---------------------------------------------------------------------------
// classify：曝光不变式色度比（红 (R−B)/L > 0.62、蓝 (B−R)/L > 0.18，L=(R+G+B)/3）
// mask：bit0=红 bit1=蓝
// ---------------------------------------------------------------------------
// ★ 顺便把"带内色度对比 c_in"一起算出来：Python 那边是单独一趟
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

// _smooth3：b[0]=a[0]、b[-1]=a[-1]、b[1:-1] = 0.25a[:-2]+0.5a[1:-1]+0.25a[2:]
static void ts_smooth3(const float *a, int n, float *b) {
  if (n <= 0) return;
  memcpy(b, a, (size_t)n * sizeof(float));
  for (int i = 1; i < n - 1; ++i)
    b[i] = 0.25f * a[i - 1] + 0.5f * a[i] + 0.25f * a[i + 1];
}

// _half_cross：从带内 i_in 出发朝 direction 走到剖面跌破半高，线性插值出亚像素交叉点
static bool ts_half_cross(const float *prof, int i_in, int direction, float half, int n,
                          float *out) {
  int i = i_in;
  while (0 <= i && i < n && prof[i] > half) i += direction;
  if (!(0 <= i && i < n)) return false;        // 走出画面 = 该边被裁掉
  const int i1 = i - direction, i2 = i;
  const float p1 = prof[i1], p2 = prof[i2];
  if (p1 <= p2) { *out = (float)i2; return true; }
  *out = (float)i1 + (p1 - half) / (p1 - p2) * (float)(i2 - i1);
  return true;
}

// _find_band：在行剖面里找"色垫带"（最长的一段 prof>=thr）
static bool ts_find_band(const float *prof, int n, int *i0, int *i1, float *plateau,
                         float *thr) {
  float mx = prof[0];
  for (int i = 1; i < n; ++i) if (prof[i] > mx) mx = prof[i];
  if (mx <= 0.05f) return false;
  const float t = fmaxf(0.30f * mx, 0.06f);
  int b0 = -1, b1 = -1;
  int i = 0;
  while (i < n) {
    if (!(prof[i] >= t)) { ++i; continue; }
    int j = i;
    while (j + 1 < n && prof[j + 1] >= t) ++j;
    if (b0 < 0 || (j - i) > (b1 - b0)) { b0 = i; b1 = j; }
    i = j + 1;
  }
  if (b0 < 0 || (b1 - b0 + 1) < TS_MIN_BAND_ROWS) return false;
  *i0 = b0; *i1 = b1;
  *plateau = ts_median(prof + b0, b1 - b0 + 1, g_scratch);
  *thr = t;
  return true;
}

// _robust_line：最小中位残差（LMS）直线拟合 v = m*u + b
static bool ts_robust_line(const float *uu, const float *vv, int n, float mmax, float mstep,
                           float *m_out, float *b_out, float *resid_out, int *nin_out) {
  if (n < 5 || n > TS_NS) return false;
  float *tmp = g_rl_tmp, *absv = g_rl_absv;

  float best_s = 0.0f, best_m = 0.0f, best_b = 0.0f;
  bool have = false;

  // 粗搜：m ∈ [-mmax, mmax]，步长 0.02（含两端，等价 np.arange(-mmax, mmax+1e-12, 0.02)）
  const int ncoarse = (int)floor((double)(2.0f * mmax) / 0.02 + 1e-9) + 1;
  for (int k = 0; k < ncoarse; ++k) {
    const float m = -mmax + (float)k * 0.02f;
    for (int i = 0; i < n; ++i) tmp[i] = vv[i] - m * uu[i];
    const float b = ts_median(tmp, n, absv);
    for (int i = 0; i < n; ++i) tmp[i] = fabsf(vv[i] - (m * uu[i] + b));
    const float s = ts_median(tmp, n, absv);
    if (!have || s < best_s) { best_s = s; best_m = m; best_b = b; have = true; }
  }
  // 细化：m ∈ [m0-0.025, m0+0.025]，步长 mstep（13 个点，等价 np.arange(...,0.004)）
  const float m0 = best_m;
  const int nfine = (int)floor(0.05 / (double)mstep + 1e-9) + 1;
  for (int k = 0; k < nfine; ++k) {
    const float m = m0 - 0.025f + (float)k * mstep;
    for (int i = 0; i < n; ++i) tmp[i] = vv[i] - m * uu[i];
    const float b = ts_median(tmp, n, absv);
    for (int i = 0; i < n; ++i) tmp[i] = fabsf(vv[i] - (m * uu[i] + b));
    const float s = ts_median(tmp, n, absv);
    if (s < best_s) { best_s = s; best_m = m; best_b = b; }
  }
  float m = best_m, b = best_b;

  uint8_t *keep = g_rl_keep;
  int nkeep = 0;
  float lim = fmaxf(1.0f, 2.0f * best_s);
  for (int i = 0; i < n; ++i) {
    const bool k = fabsf(vv[i] - (m * uu[i] + b)) <= lim;
    keep[i] = k ? 1 : 0; if (k) ++nkeep;
  }
  if (nkeep < 4) {
    lim = fmaxf(2.0f, 3.0f * best_s);
    nkeep = 0;
    for (int i = 0; i < n; ++i) {
      const bool k = fabsf(vv[i] - (m * uu[i] + b)) <= lim;
      keep[i] = k ? 1 : 0; if (k) ++nkeep;
    }
  }
  if (nkeep < 4) return false;

  float *kx = g_rl_kx, *ky = g_rl_ky;
  int nk = 0;
  for (int i = 0; i < n; ++i) if (keep[i]) { kx[nk] = uu[i]; ky[nk] = vv[i]; ++nk; }
  ts_polyfit1(kx, ky, nk, &m, &b);

  // 第二轮：阈值用"上一轮内点的残差中位数"
  float *rprev = g_rl_rp;
  int rp = 0;
  for (int i = 0; i < n; ++i) if (keep[i]) rprev[rp++] = fabsf(vv[i] - (m * uu[i] + b));
  const float medprev = ts_median(rprev, rp, absv);
  lim = fmaxf(1.2f, 3.0f * medprev);
  nkeep = 0;
  for (int i = 0; i < n; ++i) {
    const bool k = fabsf(vv[i] - (m * uu[i] + b)) <= lim;
    keep[i] = k ? 1 : 0; if (k) ++nkeep;
  }
  if (nkeep >= 4) {
    nk = 0;
    for (int i = 0; i < n; ++i) if (keep[i]) { kx[nk] = uu[i]; ky[nk] = vv[i]; ++nk; }
    ts_polyfit1(kx, ky, nk, &m, &b);
  }
  float rsum = 0.0f;
  int rn = 0;
  for (int i = 0; i < n; ++i) {
    if (!keep[i]) continue;
    const float r = vv[i] - (m * uu[i] + b);
    rsum += r * r; ++rn;
  }
  *m_out = m; *b_out = b;
  *resid_out = rn ? sqrtf(rsum / (float)rn) : 9.9f;
  *nin_out = nkeep;
  return true;
}

// ---------------------------------------------------------------------------
// tsDetect：一张 320x240 RGB → TsDet
// ---------------------------------------------------------------------------
void tsDetect(const uint8_t *rgb, int w, int h, const TsParams *p, TsDet *out,
              uint8_t *work, float *colbuf, float *rowbuf) {
  *out = TsDet();
  if (w <= 0 || h <= 0 || w > TS_MAX_W || h > TS_MAX_H) { out->note = "bad_size"; return; }
  if (!work) {
    if (g_mask_cap < w * h) {
      if (g_mask_static) { free(g_mask_static); g_mask_static = nullptr; g_mask_cap = 0; }
      g_mask_static = (uint8_t *)malloc((size_t)w * h);
      g_mask_cap = g_mask_static ? w * h : 0;
    }
    work = g_mask_static;
    if (!work) { out->note = "no_work"; return; }
  }
  if (!colbuf) colbuf = g_prof;
  if (!rowbuf) rowbuf = g_profs;
  const int W = w, H = h;
  const float c_in = ts_classify(rgb, W, H, p, work);   // 顺带算出带内色度对比

  // ---------- 行投影 → 色垫带 ----------
  for (int v = 0; v < H; ++v) {
    int c = 0;
    const uint8_t *row = work + (size_t)v * W;
    for (int u = 0; u < W; ++u) if (row[u] & 3) ++c;
    colbuf[v] = (float)c / (float)W;
  }
  ts_smooth3(colbuf, H, rowbuf);
  const float *prof = rowbuf;

  int i0 = 0, i1 = 0; float plateau = 0.0f, thr = 0.0f;
  if (!ts_find_band(prof, H, &i0, &i1, &plateau, &thr)) {
    out->note = "no_band";
    return;
  }
  out->has_band = true;
  out->band_top = (float)i0;
  out->band_bot = (float)i1;
  out->plateau = plateau;
  const float half = 0.5f * plateau;

  float v_far = 0.0f, v_near = 0.0f;
  const bool ok_far = ts_half_cross(prof, i0, -1, half, H, &v_far);
  const bool ok_near = ts_half_cross(prof, i1, +1, half, H, &v_near);

  // 对比度 c_in 已经在 ts_classify 里算好了（省一趟 RGB 重读），这里只做归一与置信度
  {
    out->plateau = plateau;
    const float rowspan = (float)(i1 - i0 + 1);
    const float conf_h = ts_clip01(plateau) *
                         ts_clip01((float)(i1 - i0) / 12.0f) *
                         ts_clip01(c_in / 0.25f);
    if (ok_far && !(i0 <= 0)) {
      out->h1500.ok = true;
      out->h1500.pos = v_far;
      out->h1500.span = rowspan;
      out->h1500.contrast = c_in;
      out->h1500.clipped = (i0 <= 0);
      out->h1500.conf = conf_h;
    }
    if (ok_near && !(i1 >= H - 1)) {
      out->h750.ok = true;
      out->h750.pos = v_near;
      out->h750.span = rowspan;
      out->h750.contrast = c_in;
      out->h750.clipped = (i1 >= H - 1);
      out->h750.conf = conf_h;
    }
  }

  // ---------- 竖线 V750：逐行"红最右 / 蓝最左"的中点 ----------
  {
    int nv = 0;
    const int v0 = (i0 + 1 > 0) ? (i0 + 1) : 0;
    const int v1 = (i1 + 1 < H) ? (i1 + 1) : H;
    for (int v = v0; v < v1; ++v) {
      const uint8_t *row = work + (size_t)v * W;
      int ur = -1, ul = -1;
      for (int u = 0; u < W; ++u) if (row[u] & 1) ur = u;              // 红最右
      for (int u = 0; u < W; ++u) if (row[u] & 2) { ul = u; break; }   // 蓝最左
      if (ur < 0 || ul < 0) continue;
      if (ul - ur - 1 < 0 || ul - ur > (int)(0.55f * (float)W)) continue;
      g_vs[nv] = (float)v;
      g_cs[nv] = 0.5f * (float)(ur + ul);
      g_ws[nv] = (float)(ul - ur - 1);
      ++nv;
    }
    if (nv >= TS_MIN_LINE_SPAN) {
      float m, b, resid; int nin;
      if (!ts_robust_line(g_vs, g_cs, nv, 2.0f, 0.004f, &m, &b, &resid, &nin)) {
        out->note = "vline_fail";
        return;                     // ★ 与 Python 一致：直接 return，band_uc 保持 0
      }
      int nk = 0;
      for (int i = 0; i < nv; ++i) g_r2[i] = fabsf(g_cs[i] - (m * g_vs[i] + b));
      const float med = ts_median(g_r2, nv, g_scratch);
      const float lim = fmaxf(1.5f, 3.0f * med);
      for (int i = 0; i < nv; ++i) { g_kp[i] = (g_r2[i] <= lim) ? 1 : 0; if (g_kp[i]) ++nk; }
      const float v_ref = fminf(fmaxf(out->band_top, 0.0f), (float)(H - 1));
      const float u_at = m * v_ref + b;
      float gap = 0.0f;
      if (nk > 0) {
        int ng = 0;
        for (int i = 0; i < nv; ++i) if (g_kp[i]) g_ws2[ng++] = g_ws[i];
        gap = ts_median(g_ws2, ng, g_scratch);
      }
      out->v750.ok = true;
      out->v750.pos = u_at;
      out->v750.span = (float)nin;
      out->v750.contrast = gap;
      out->v750.resid = resid;
      out->v750.tilt = m;
      out->v750.v_ref = v_ref;
      out->v750.b = b;
      out->v750.conf = ts_clip01((float)nin / 20.0f) * ts_clip01(1.0f - resid / 3.0f) *
                       ts_clip01(0.25f + gap / 8.0f);
    }
  }

  // ---------- band_uc：带内色垫像素的平均列号 ----------
  {
    double sumu = 0.0;
    long cnt = 0;
    for (int v = i0; v <= i1 && v < H; ++v) {
      const uint8_t *row = work + (size_t)v * W;
      for (int u = 0; u < W; ++u) if (row[u] & 3) { sumu += (double)u; ++cnt; }
    }
    out->band_uc = cnt ? (float)(sumu / (double)cnt) : p->cx;
  }

  // ---------- 两条横线的图像倾斜（逐列找边沿 + LMS 一元线性拟合）----------
  {
    // numpy: np.linspace(3, W-4, 21).astype(int)（向下取整）→ 用 double 算，和 numpy 一致
    int cols[21];
    for (int k = 0; k < 21; ++k) {
      const double t = (double)k / 20.0;
      const double v = 3.0 + t * ((double)(W - 4) - 3.0);
      cols[k] = (int)v;
    }
    float uu[21], vv[21];
    for (int dir = 0; dir < 2; ++dir) {
      const int direction = (dir == 0) ? -1 : +1;   // 0 = 上沿(H1500)，1 = 下沿(H750)
      if (dir == 0 && !out->h1500.ok) continue;
      if (dir == 1 && !out->h750.ok) continue;
      int nn = 0;
      for (int k = 0; k < 21; ++k) {
        const int u = cols[k];
        for (int v = 0; v < H; ++v) {
          const uint8_t *row = work + (size_t)v * W;
          int lo = u - 1; if (lo < 0) lo = 0;
          int hi = u + 2; if (hi > W) hi = W;
          float s = 0.0f; int c = 0;
          for (int x = lo; x < hi; ++x) { s += (row[x] & 3) ? 1.0f : 0.0f; ++c; }
          colbuf[v] = c ? s / (float)c : 0.0f;
        }
        ts_smooth3(colbuf, H, rowbuf);
        int first = -1, last = -1;
        for (int v = 0; v < H; ++v)
          if (rowbuf[v] >= 0.5f) { if (first < 0) first = v; last = v; }
        if (first < 0) continue;
        if (last - first + 1 < 3) continue;
        float vv1;
        if (direction < 0) {
          const int j = first;
          if (j <= 0) continue;
          const float p1 = rowbuf[j], p2 = rowbuf[j - 1];
          if (p1 <= p2) continue;
          vv1 = (float)j - (p1 - 0.5f) / (p1 - p2);
        } else {
          const int j = last;
          if (j >= H - 1) continue;
          const float p1 = rowbuf[j], p2 = rowbuf[j + 1];
          if (p1 <= p2) continue;
          vv1 = (float)j + (p1 - 0.5f) / (p1 - p2);
        }
        uu[nn] = (float)u; vv[nn] = vv1; ++nn;
      }
      float m, b, resid; int nin;
      if (ts_robust_line(uu, vv, nn, 1.0f, 0.004f, &m, &b, &resid, &nin)) {
        if (dir == 0) out->h1500.tilt = m; else out->h750.tilt = m;
      }
    }
  }
  out->note = "ok";
}

// ---------------------------------------------------------------------------
// 1. 数学核心
// ---------------------------------------------------------------------------
// 行号 → 地面前向距离 dy(mm)；视线在地平线以上返回 false
static bool ts_dy_of_row(float v, float pitch_deg, float hh, float fy, float cy, float *out) {
  const float t = tanf(pitch_deg * TS_D2R);
  const float a = (v - cy) / fy;
  const float den = a + t;
  if (den <= 1e-9f) return false;
  const float dy = hh * (1.0f - a * t) / den;
  if (dy <= 0.0f) return false;
  *out = dy;
  return true;
}

// 针孔逆投影：图像点 → 视线与地面 z=0 的交点（相机系 fwd/rgt，mm）
static bool ts_ground_from_pixel(float u, float v, float pitch_deg, float hh,
                                 float fx, float fy, float cx, float cy,
                                 float *fwd_out, float *rgt_out) {
  const float t = tanf(pitch_deg * TS_D2R);
  const float al = (u - cx) / fx;
  const float be = (v - cy) / fy;
  const float den = be + t;
  if (den <= 1e-6f) return false;
  const float fwd = hh * (1.0f - be * t) / den;
  if (fwd <= 0.0f) return false;
  const float zc = fwd * cosf(pitch_deg * TS_D2R) + hh * sinf(pitch_deg * TS_D2R);
  *fwd_out = fwd;
  *rgt_out = al * zc;
  return true;
}

// 阶段 A：两条横线 → (φ, 车 y)。等价 twoline_calib.solve_two_line 的闭式二次解。
static bool ts_stage_a(float v_near, float v_far, float hh, float fy, float cy,
                       float edge_near, float edge_far, float yaw_deg,
                       float *phi_out, float *y_out, const char **st_out) {
  if (v_near <= v_far) { *st_out = "order"; return false; }
  float d_lines = edge_far - edge_near;
  if (fabsf(yaw_deg) > 1e-9f) d_lines /= cosf(yaw_deg * TS_D2R);
  const float a1 = (v_near - cy) / fy;
  const float a2 = (v_far - cy) / fy;
  const float A = d_lines - hh * (a1 - a2);
  const float B = d_lines * (a1 + a2);
  const float C = d_lines * a1 * a2 - hh * (a1 - a2);
  if (fabsf(A) < 1e-12f) { *st_out = "degenerate"; return false; }
  const float disc = B * B - 4.0f * A * C;
  if (disc < 0.0f) { *st_out = "noroot"; return false; }
  const float sq = sqrtf(disc);
  const float roots[2] = {(-B + sq) / (2.0f * A), (-B - sq) / (2.0f * A)};
  float ct[2], cp[2], cyv[2];
  int nc = 0;
  for (int i = 0; i < 2; ++i) {
    const float cand = roots[i];
    if (!(cand > 1.0e-4f)) continue;
    const float phi = atanf(cand) * TS_R2D;
    if (!(phi >= 2.0f && phi <= 60.0f)) continue;
    const float den = a1 + cand;
    if (fabsf(den) < 1e-9f) continue;
    const float dy1 = hh * (1.0f - a1 * cand) / den;
    const float car_y = edge_near - dy1;
    if (dy1 <= 0.0f) continue;
    if (!(car_y >= -600.0f && car_y <= 1700.0f)) continue;
    ct[nc] = cand; cp[nc] = phi; cyv[nc] = car_y; ++nc;
  }
  if (nc == 0) { *st_out = "noroot_physical"; return false; }
  int best = 0;
  for (int i = 1; i < nc; ++i) if (ct[i] > ct[best]) best = i;
  *phi_out = cp[best];
  *y_out = cyv[best];
  if (fabsf(yaw_deg) > 1e-9f) {
    float dy1;
    if (ts_dy_of_row(v_near, cp[best], hh, fy, cy, &dy1))
      *y_out = edge_near - dy1 * cosf(yaw_deg * TS_D2R);
  }
  *st_out = (nc == 1) ? "ok" : "ambiguous";
  return true;
}

// 阶段 B：横线 + 竖线的交点（世界已知点 P=(lx,ly)）→ 相机 (x, y)
static bool ts_stage_b(float u_c, float v_c, float pitch_deg, float lx, float ly,
                       float yaw_deg, float hh, float fx, float fy, float cx, float cy,
                       float *x_out, float *y_out) {
  float fwd, rgt;
  if (!ts_ground_from_pixel(u_c, v_c, pitch_deg, hh, fx, fy, cx, cy, &fwd, &rgt))
    return false;
  const float a = yaw_deg * TS_D2R;
  const float ca = cosf(a), sa = sinf(a);
  *x_out = lx - (fwd * sa + rgt * ca);
  *y_out = ly - (fwd * ca - rgt * sa);
  return true;
}

// 阶段 C（退化）：只有 H1500 + 已知 φ → y；x 不可观
static bool ts_stage_c(float v_far, float pitch_deg, float edge_far, float yaw_deg,
                       float hh, float fy, float cy, float *y_out) {
  float dy;
  if (!ts_dy_of_row(v_far, pitch_deg, hh, fy, cy, &dy)) return false;
  *y_out = edge_far - dy * cosf(yaw_deg * TS_D2R);
  return true;
}

// ---------------------------------------------------------------------------
// 2. 三阶段解算（把检测结果拼成位姿）
// ---------------------------------------------------------------------------
void tsSolve(const TsDet *d, const TsParams *p, float pitch_fixed, float yaw_deg,
             TsPose *out) {
  *out = TsPose();
  const float yaw = yaw_deg;
  const bool has_near = d->h750.ok;
  const bool has_far = d->h1500.ok;
  const bool has_v = d->v750.ok;

  const float du_c = p->cx - d->band_uc;
  const float v_far = has_far ? (d->h1500.pos + d->h1500.tilt * du_c) : 0.0f;
  const float v_near = has_near ? (d->h750.pos + d->h750.tilt * du_c) : 0.0f;
  out->v_far_c = v_far;
  out->v_near_c = v_near;

  bool phi_a_ok = false;
  float phi_a = 0.0f, y_a = 0.0f;
  const char *st_a = "";
  if (has_near && has_far) {
    phi_a_ok = ts_stage_a(v_near, v_far, p->h, p->fy, p->cy, p->edge_near, p->edge_far,
                          yaw, &phi_a, &y_a, &st_a);
  }
  bool has_phi = false;
  float phi = 0.0f;
  if (phi_a_ok) { phi = phi_a; has_phi = true; }
  else if (has_far) { phi = pitch_fixed; has_phi = true; }

  // --- 阶段 B：交点 = 两条直线方程联立 ---
  bool b_ok = false;
  float bx = 0.0f, by = 0.0f;
  if (has_far && has_v && has_phi) {
    const float m_h = d->h1500.tilt;
    const float m_v = d->v750.tilt;
    const float b_v = d->v750.b;
    const float den = 1.0f - m_h * m_v;
    float v_c, u_c;
    if (fabsf(den) < 0.25f) {
      v_c = v_far + m_h * (d->v750.pos - p->cx);
      u_c = d->v750.pos;
    } else {
      v_c = (v_far + m_h * (b_v - p->cx)) / den;
      u_c = m_v * v_c + b_v;
    }
    u_c += p->u_bias;                       // 与 Python 的 cfg.u_bias 一致
    out->corner_u = u_c;
    out->corner_v = v_c;
    b_ok = ts_stage_b(u_c, v_c, phi, 750.0f, p->edge_far, yaw,
                      p->h, p->fx, p->fy, p->cx, p->cy, &bx, &by);
  }

  if (phi_a_ok) {
    out->y = y_a; out->has_y = true; out->ysrc = "A";
    out->stage = b_ok ? "A+B" : "A";
  } else if (has_far) {
    if (b_ok) {
      out->y = by; out->has_y = true; out->ysrc = "B"; out->stage = "B";
    } else {
      float y_c;
      if (ts_stage_c(v_far, phi, p->edge_far, yaw, p->h, p->fy, p->cy, &y_c)) {
        out->y = y_c; out->has_y = true; out->ysrc = "C"; out->stage = "C";
      }
    }
  }
  if (has_phi) { out->phi = phi; out->has_phi = true; }
  if (b_ok) { out->x = bx; out->has_x = true; out->xsrc = "B"; }

  // --- 物理门限：解出来必须落在场地上，否则宁可不给 ---
  const char *bad = "";
  if (out->has_phi && !(out->phi >= 5.0f && out->phi <= 55.0f)) bad = "phi";
  if (out->has_y && !(out->y >= -400.0f && out->y <= 1900.0f)) bad = "y";
  if (out->has_x && !(out->x >= -400.0f && out->x <= 1900.0f)) bad = "x";
  if (bad[0]) {
    out->stage = "REJECT";
    out->reject = bad;
    out->has_phi = out->has_x = out->has_y = false;
    out->ysrc = out->xsrc = "-";
  }
  const char s0 = out->stage[0];
  out->ok = ((s0 == 'A' || s0 == 'B' || s0 == 'C') && (out->has_y || out->has_x));
}

// ---------------------------------------------------------------------------
// 3. 从 V750 的倾斜自估 yaw（three_stage.yaw_from_vline，报告 §5）
// ---------------------------------------------------------------------------
bool tsYawFromVline(const TsDet *d, const TsParams *p, float pitch_deg, float *psi) {
  if (!d->v750.ok) return false;
  const float m = d->v750.tilt;
  const float b = d->v750.pos - m * d->v750.v_ref;
  const float v_vp = p->cy - p->fy * tanf(pitch_deg * TS_D2R);
  const float u_vp = m * v_vp + b;
  const float tan_psi = (p->cx - u_vp) * cosf(pitch_deg * TS_D2R) / p->fx;
  *psi = atanf(tan_psi) * TS_R2D;
  return true;
}

// ---------------------------------------------------------------------------
// 4. 两遍解算（固件用这个，不是 tsSolve）
// ---------------------------------------------------------------------------
void tsSolveAuto(const TsDet *d, const TsParams *p, float pitch_fixed, TsPose *out) {
  tsSolve(d, p, pitch_fixed, 0.0f, out);
  const float pitch = out->has_phi ? out->phi : pitch_fixed;
  float psi = 0.0f;
  if (!tsYawFromVline(d, p, pitch, &psi)) { out->has_psi = false; return; }
  out->psi = psi;
  out->has_psi = true;
  if (fabsf(psi) < 0.5f) return;          // 航向几乎正对 +y，第二遍结果不变
  TsPose o2;
  tsSolve(d, p, pitch_fixed, psi, &o2);
  o2.psi = psi;
  o2.has_psi = true;
  *out = o2;
}
