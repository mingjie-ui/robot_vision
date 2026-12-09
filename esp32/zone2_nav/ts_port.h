/*
 * ts_port.h —— 三阶段视觉定位（sim\three_stage.py 的 C++ 移植，块设备端用）
 *
 * 设计约束（必须遵守，否则和 Python 对不上）：
 *   1. 本文件 + ts_port.cpp **不许依赖 Arduino / ESP-IDF**，只用 <math.h>/<string.h>。
 *      原因：同一份 .cpp 要能在 PC 上用 MSVC 编成 host 程序，逐张图和 Python 对表
 *      （sim\ts_host\host.cpp）。上板时它又作为 sketch 目录里的 .cpp 一起编进去。
 *   2. 所有浮点都用 float（ESP32-S3 只有单精度 FPU；double 是软件模拟，慢且无必要）。
 *      唯一例外：_fit_edge 的列位置用 double 算，和 numpy 的 linspace 取整完全一致。
 *   3. 算法逐行照抄 three_stage.py：classify → 行投影找带 → 亚像素半高交叉 →
 *      列投影找红蓝分界 → LMS 拟合 → 三阶段解算。**不要"顺手优化"**，
 *      任何一处改了都会让"同一张图 Python 和 C++ 差 <1%"这条验收失效。
 *
 * 世界几何（与 sim/geometry.py 同构）
 *   * 场地 1500x1500；入口白区 y∈[0,750]，判别区 y∈[750,1500]；红 x∈[0,750]，蓝 x∈[750,1500]
 *   * 三条线：H750 = y=750（白↔色垫）、H1500 = y=1500（色垫↔场外）、V750 = x=750（红↔蓝）
 *   * 相机：车头最前缘、离地 h=250 mm、光轴下倾 φ、水平 FOV 65°、320x240
 *
 * 坐标：u∈[0,W) 向右，v∈[0,H) 向下；内参 fx=fy=251.15、cx=160、cy=120
 */
#ifndef TS_PORT_H
#define TS_PORT_H

#include <stdint.h>

#define TS_MAX_W 320
#define TS_MAX_H 240

// 色垫"可见彩色边界"的实测位置（sim\THREE_STAGE_REPORT.md §3.2 / calib.json）：
// 名义 750 → 实际 762.05（内缩 +12.0），名义 1500 → 实际 1482.50（内缩 −17.5）。
// 不标定时 y 有 5~18 mm 系统偏置。固件里这两个数是运行期参数（set padnear/padfar）。
#define TS_PAD_NEAR_DEF 762.05f
#define TS_PAD_FAR_DEF  1482.50f
// 标定出来的"阶段 B/C 用的固定俯角"和"竖线像素偏置"（calib.json: phi_cal / u_bias）
#define TS_PITCH_FIX_DEF 25.120954f
#define TS_U_BIAS_DEF    0.738508f

// 曝光不变式色度比阈值（实测 recall 0.912 / 0.929、假阳 2e-4）
#define TS_C_RED   0.62f
#define TS_C_BLUE  0.18f
#define TS_C_LMIN  25.0f

struct TsParams {
  float fx, fy, cx, cy;      // 内参
  float h;                   // 相机离地 mm
  float c_red, c_blue, lmin; // 色度阈值
  float edge_near, edge_far; // 色垫边界（标定值）
  float u_bias;              // 竖线像素偏置（红/蓝判别不对称，calib.json 的 u_bias）
};

struct TsLine {
  bool  ok = false;
  float pos = 0;        // 水平线=行号 v；竖线=V750 在 v_ref 处的列号 u
  float conf = 0;
  float span = 0;       // 参与拟合的列数/行数
  float contrast = 0;   // 跨边沿的色度对比（0..1 归一）
  float resid = 0;      // 拟合 RMS（px）
  bool  clipped = false;
  float tilt = 0;       // 水平线 dv/du；竖线 du/dv
  float v_ref = 0;
  float b = 0;          // 竖线：u = tilt*v + b（阶段 B 联立要用）
};

struct TsDet {
  bool  has_band = false;
  float band_top = 0, band_bot = 0, band_uc = 0, plateau = 0;
  TsLine h750, h1500, v750;
  const char *note = "";
};

struct TsPose {
  const char *stage = "FAIL";   // A+B / A / B / C / REJECT / FAIL
  bool  ok = false;
  float phi = 0;  bool has_phi = false;
  float x = 0;    bool has_x = false;
  float y = 0;    bool has_y = false;
  float psi = 0;  bool has_psi = false;   // 航向 deg（V750 自估，右正；0 = 正对 +y）
  const char *ysrc = "-";
  const char *xsrc = "-";
  float v_far_c = 0, v_near_c = 0;   // 推到中心列之后的行号
  const char *reject = "";
  float corner_u = 0, corner_v = 0;  // 阶段 B 用的交点
};

// 默认参数（内参 + 标定边界 + 色度阈值）
void tsParamsDefault(TsParams *p);

// 检测：一张 RGB888（w*h*3，行内 RGB 顺序）→ TsDet。
// work 为可选的暂存区（w*h 字节，掩码用）；传 NULL 则用文件内静态缓冲。
void tsDetect(const uint8_t *rgb, int w, int h, const TsParams *p, TsDet *out,
              uint8_t *work, float *colbuf, float *rowbuf);

// 解算：TsDet → 位姿。pitch_fixed 是"只有 H1500 时"沿用的已标定俯角；
// yaw_deg 通常 0（相机装在车头正中、不偏航）。
void tsSolve(const TsDet *d, const TsParams *p, float pitch_fixed, float yaw_deg,
             TsPose *out);

// 从 V750 的倾斜自估 yaw（three_stage.yaw_from_vline）。
// V750 沿世界 +y 方向 → 投到图像上必然过 +y 方向的消失点：
//     u_vp = cx - fx*tanψ/cosφ ,  v_vp = cy - fy*tanφ
// 把拟合到的 V750 直线外推到 v_vp 得 u_vp → tanψ = (cx-u_vp)*cosφ/fx。
// 这条是**白送**的航向：只用一条竖线 + 已知 φ，实测误差 <0.4°（±20° 全量程）。
bool tsYawFromVline(const TsDet *d, const TsParams *p, float pitch_deg, float *psi);

// 固件用的**两遍解算**：先按 yaw=0 解一次 → V750 自估 ψ → 再解一次。
// 为什么必须两遍：yaw≠0 时阶段 B 的 (x,y) 偏得离谱（实测 ψ=−20° 时 x 偏 −460 mm），
// 第二遍能收回到 ±10 mm。|ψ|<0.5° 时跳过第二遍（省一次，结果不变）。
void tsSolveAuto(const TsDet *d, const TsParams *p, float pitch_fixed, TsPose *out);

#endif  // TS_PORT_H
