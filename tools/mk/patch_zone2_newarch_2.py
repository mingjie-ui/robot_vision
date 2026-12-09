# -*- coding: utf-8 -*-
"""patch_zone2_newarch_2.py —— 三阶段定位接线 + mode 3（单拍规划）+ 新串口命令

依赖 _1.py（协议 v1.1 / 弧线模型 / 新参数）已经打过。
每条替换 assert 命中 == 1；幂等（已打过就跳过）。
"""
from __future__ import annotations

import argparse
import io
from pathlib import Path

INO = Path(r"D:\robot_vision\esp32\zone2_nav\zone2_nav.ino")
BACKUP_SUFFIX = ".bak_before_newarch2"


def load() -> str:
    s = io.open(INO, "r", encoding="utf-8", newline="").read()
    return s.replace("\r\n", "\n")


def save(s: str) -> None:
    io.open(INO, "w", encoding="utf-8", newline="").write(s.replace("\n", "\r\n"))


class Patcher:
    def __init__(self, src: str, dry: bool):
        self.src = src
        self.dry = dry
        self.n = 0
        self.log: list[str] = []

    def rep(self, old: str, new: str, tag: str) -> None:
        c = self.src.count(old)
        if c != 1:
            raise SystemExit("[FAIL] %s：锚点命中 %d 次（应为 1）\n---\n%s\n---"
                             % (tag, c, old[:400]))
        trial = self.src.replace(old, new, 1)
        if not self.dry:
            self.src = trial
        idx = trial.find(new)
        line = trial[:idx].count("\n") + 1
        self.log.append("%-26s -> 行 %d" % (tag, line))
        self.n += 1


CMDD_OLD = """#define E_PRE_STOP_MS       300     // 收尾：先连发这么久 S,0（≥3 帧），再发一帧 E,0
"""
CMDD_NEW = """// 下行命令编号（协议 v1.1 §2）。★ CMD_S 必须是 3：全文件有十几处 c==3 的判断（静止闸门、segSet(0,3,..)、
// cmdTask 的停车分支……），改它就等于把整个安全链路改了。E 只能新增到 4。
#define CMD_S                 3     // 停车（等于老固件里的字面量 3，不能改！）
#define CMD_E                 4     // 结束帧（协议 v1.1 §2.1）
#define E_PRE_STOP_MS       300     // 收尾：先连发这么久 S,0（≥3 帧），再发一帧 E,0
"""

# =====================================================================
# A. PlanPhase：加 S_SOLVE / S_PLAN / S_EXEC
# =====================================================================
PH_OLD = """enum PlanPhase {
  PH_IDLE = 0, PH_SNAP, PH_INFER, PH_DECIDE, PH_TURN, PH_DRIVE, PH_VERIFY, PH_DONE, PH_FAIL
};
"""
PH_NEW = """enum PlanPhase {
  PH_IDLE = 0, PH_SNAP, PH_INFER, PH_DECIDE, PH_TURN, PH_DRIVE, PH_VERIFY, PH_DONE, PH_FAIL,
  // ---- mode 3（单拍规划）新增三段 ----
  PH_SOLVE,   // 三阶段解算起点位姿（x0,y0,φ,ψ）
  PH_PLAN,    // 位姿 → 两段时长（弧线 ARC + 直行 F）
  PH_EXEC     // 一气呵成执行两段（中间不拍不推理）
};
"""

PHN_OLD = """    case PH_VERIFY: return "S_VERIFY";
    case PH_DONE:   return "S_DONE";
    default:        return "S_FAIL";
"""
PHN_NEW = """    case PH_VERIFY: return "S_VERIFY";
    case PH_DONE:   return "S_DONE";
    case PH_SOLVE:  return "S_SOLVE";
    case PH_PLAN:   return "S_PLAN";
    case PH_EXEC:   return "S_EXEC";
    default:        return "S_FAIL";
"""

# =====================================================================
# B. PlanState：加 mode 3 的字段
# =====================================================================
PS_OLD = """  uint32_t decMs;
  float    distMm, durMs, turnDeg, turnReqDeg;
  int      lastCmd, lastArg;
};
"""
PS_NEW = """  uint32_t decMs;
  float    distMm, durMs, turnDeg, turnReqDeg;
  int      lastCmd, lastArg;

  // ---- mode 3（单拍规划）----
  bool     poseOk;        // 这张照片的三阶段解算是否可用
  char     stage[8];      // 解算阶段名：A+B / A / B / C / REJECT / FAIL
  float    x0, y0;        // 车头（=相机）场地位置 mm
  float    phi;           // 相机俯角 deg（阶段 A 解出来；解不出时用 tspitch）
  float    psi;           // 航向 deg（V750 自估，右正；0 = 正对 +y）
  float    dtheta;        // 规划的转向角（右正）
  float    dist;          // 规划的直行距离 mm
  float    durA, durF;    // 两段时长 ms
  int      argA, argF;
  bool     verifyShotDone;   // 本轮验证照片已经拍完
  bool     verifyOk;         // 验证结果
  int      m3Fixes;          // 已修正次数（0/1）
  uint32_t tsDetUs, tsSolveUs;   // 三阶段检测/解算耗时
};
"""

# =====================================================================
# C. 三阶段接线（插在 §8.2.2 状态机本体之前）
# =====================================================================
TS_OLD = """// ---------------------------------------------------------------------
// 8.2.2 状态机本体
// ---------------------------------------------------------------------
"""
TS_NEW = """// ---------------------------------------------------------------------
// 8.1.9 三阶段定位（ts_port）在固件里的接线
// ---------------------------------------------------------------------
// 算法本体在 ts_port.cpp（sim\\three_stage.py 的逐行移植）。PC 上用同一份 .cpp
// 和 Python 逐张对过（sim\\ts_host\\ALIGN_REPORT.md：φ 差 <0.03°、x 差 <0.9 mm、
// y 差 <4 mm，980 张里阶段判定 0 张不一致），这里只做四件事：
//   ① 把运行期参数（padnear/padfar/tspitch/ubias）灌进 TsParams
//   ② 在 g_rgb 上跑 detect+solve 并计时（目标 ≤50 ms/帧）
//   ③ 支持从 SD 读 jpg 当"相机帧"（simframe/simseq），离线复验 + mode 3 全流程用
//   ④ 打印统一格式的 [ts] 行，PC 侧脚本按这一行和 Python 对表
//
// ⚠ jpegDims 的实现远在 §8.0 之后，这里必须先声明（Arduino 会自动生成函数原型，
//   但显式声明不依赖那个机制，出问题的时候好查）。
bool jpegDims(const uint8_t *b, int n, int *w, int *h);

#define SIMFRAME_MAX      12     // 一次最多排 12 张（正好等于 PLAN_MAX_SHOTS）
#define SIMFRAME_PATH_MAX 72

static char  g_simFrames[SIMFRAME_MAX][SIMFRAME_PATH_MAX];
static int   g_simFrameN    = 0;
static int   g_simFrameIdx  = 0;
static bool  g_simFrameLoop = false;     // 用完是否回到第一张
static uint8_t *g_tsWork    = nullptr;   // 320x240 掩码暂存（PSRAM 里申请）

static TsDet    g_tsDet;
static TsPose   g_tsPose;     // 最近一次三阶段解算结果（stat / ts 命令看它）
static uint32_t g_tsDetUs = 0, g_tsSolveUs = 0;

// 运行期参数 → TsParams。内参跟着 FOV 走（fx=fy=(W/2)/tan(FOV/2)，与 Python 完全一致）。
static void tsFillParams(TsParams *p) {
  tsParamsDefault(p);
  p->fx = p->fy = (320.0f * 0.5f) / tanf(0.5f * CAM_FOV_H_DEG * DEG2RAD);
  p->cx = 160.0f; p->cy = 120.0f;
  p->h = CAM_HEIGHT_MM;
  p->edge_near = g_pp.padnear;      // 标定值 762.05（不是名义 750）
  p->edge_far  = g_pp.padfar;       // 标定值 1482.50（不是名义 1500）
  p->u_bias    = g_pp.ubias;
}

static const char *tsNum(char *buf, int n, bool has, float v, int nd) {
  if (has) snprintf(buf, n, "%.*f", nd, (double)v);
  else     snprintf(buf, n, "nan");
  return buf;
}

// 在 g_rgb 上跑一次三阶段（两遍解算：先 yaw=0，再用 V750 自估的 ψ 重解一次）。
// 返回 true = 解出了可用位姿。**调用方必须保证车是静止的**（不静止 = 拖影 = 线歪）。
static bool tsRunOnRgb(int w, int h, TsPose *out, const char *tag) {
  if (!g_rgb || w != 320 || h != 240) {
    Serial.printf("[ts] NG 帧尺寸 %dx%d（三阶段只吃 320x240）\\n", w, h);
    return false;
  }
  TsParams p;
  tsFillParams(&p);
  const uint32_t t0 = micros();
  tsDetect(g_rgb, w, h, &p, &g_tsDet, g_tsWork, nullptr, nullptr);
  const uint32_t t1 = micros();
  tsSolveAuto(&g_tsDet, &p, g_pp.tspitch, out);
  const uint32_t t2 = micros();
  g_tsDetUs = t1 - t0;
  g_tsSolveUs = t2 - t1;

  char bphi[20], bx[20], by[20], bpsi[20];
  Serial.printf("[ts] %s stage=%s note=%s phi=%s x=%s y=%s psi=%s ysrc=%s xsrc=%s "
                "h750=%s h1500=%s v750=%s tilt750=%+.4f tilt1500=%+.4f uc=%.2f "
                "det=%.1fms solve=%.2fms（%.2fms/帧）\\n",
                (tag && tag[0]) ? tag : "-", out->stage, g_tsDet.note,
                tsNum(bphi, sizeof(bphi), out->has_phi, out->phi, 3),
                tsNum(bx, sizeof(bx), out->has_x, out->x, 1),
                tsNum(by, sizeof(by), out->has_y, out->y, 1),
                tsNum(bpsi, sizeof(bpsi), out->has_psi, out->psi, 2),
                out->ysrc, out->xsrc,
                tsNum(bphi, sizeof(bphi), g_tsDet.h750.ok, g_tsDet.h750.pos, 2),
                tsNum(bx, sizeof(bx), g_tsDet.h1500.ok, g_tsDet.h1500.pos, 2),
                tsNum(by, sizeof(by), g_tsDet.v750.ok, g_tsDet.v750.pos, 2),
                (double)g_tsDet.h750.tilt, (double)g_tsDet.h1500.tilt,
                (double)g_tsDet.band_uc,
                (double)g_tsDetUs / 1000.0, (double)g_tsSolveUs / 1000.0,
                (double)(g_tsDetUs + g_tsSolveUs) / 1000.0);
  return out->ok;
}

// ---- 从 SD 读 jpg 当"相机帧" ----
static void simFrameClear() {
  g_simFrameN = 0;
  g_simFrameIdx = 0;
  g_simFrameLoop = false;
}

static bool simFrameAdd(const char *path) {
  if (g_simFrameN >= SIMFRAME_MAX) return false;
  snprintf(g_simFrames[g_simFrameN], SIMFRAME_PATH_MAX, "%s", path);
  g_simFrameN++;
  return true;
}

static void simFramePrint() {
  Serial.printf("[simf] %d 张，下一张 #%d，loop=%d\\n",
                g_simFrameN, g_simFrameIdx, g_simFrameLoop ? 1 : 0);
  for (int i = 0; i < g_simFrameN; ++i)
    Serial.printf("[simf]   #%d %s%s\\n", i, g_simFrames[i],
                  (i == g_simFrameIdx) ? "  ← 下一张" : "");
  if (g_simFrameN == 0)
    Serial.println("[simf] 用法：simframe <sd 上的 jpg 路径> | simseq <目录> | "
                   "simframe loop on|off | simframe clear");
}

// 取下一张：读 SD 上的 jpg → 解码进 g_rgb（和摄像头帧完全同一条下游路径）
static bool simFrameGrab(int *outW, int *outH) {
  if (g_simFrameN <= 0) return false;
  if (g_simFrameIdx >= g_simFrameN) {
    if (!g_simFrameLoop) {
      Serial.printf("[simf] 序列用完（%d 张）—— 不再有帧\\n", g_simFrameN);
      return false;
    }
    g_simFrameIdx = 0;
  }
  if (!g_upBuf) { Serial.println("[simf] NG 上传缓冲没准备好"); return false; }
  if (!sdMount(false)) { Serial.println("[simf] NG SD 没挂上"); return false; }
  const char *path = g_simFrames[g_simFrameIdx];
  File f = SD_MMC.open(path, FILE_READ);
  if (!f) { Serial.printf("[simf] NG 打不开 %s\\n", path); return false; }
  const size_t n = (size_t)f.size();
  if (n == 0 || n > UPLOAD_MAX_BYTES) {
    f.close();
    Serial.printf("[simf] NG %s 大小 %u 不合法（上限 %u）\\n", path, (unsigned)n,
                  (unsigned)UPLOAD_MAX_BYTES);
    return false;
  }
  const size_t got = f.read(g_upBuf, n);
  f.close();
  if (got != n) { Serial.printf("[simf] NG 只读到 %u/%u B\\n", (unsigned)got, (unsigned)n); return false; }
  int w = 0, h = 0;
  if (!jpegDims(g_upBuf, (int)n, &w, &h)) {
    Serial.printf("[simf] NG 不是合法 JPEG：%s\\n", path);
    return false;
  }
  if (w != 320 || h != 240) {
    Serial.printf("[simf] NG 尺寸 %dx%d（只吃 320x240）：%s\\n", w, h, path);
    return false;
  }
  const uint32_t t0 = millis();
  if (!fmt2rgb888(g_upBuf, n, PIXFORMAT_JPEG, g_rgb)) {
    Serial.printf("[simf] NG JPEG 解码失败：%s\\n", path);
    return false;
  }
  Serial.printf("[simf] #%d %s → %dx%d %u B（解码 %lums，当相机帧用）\\n",
                g_simFrameIdx, path, w, h, (unsigned)n, (unsigned long)(millis() - t0));
  g_simFrameIdx++;
  *outW = w; *outH = h;
  return true;
}

// 列 SD 目录里所有 .jpg（按名字排序 = 位姿字典序），填进序列
static int simFrameScanDir(const char *dir) {
  if (!sdMount(false)) { Serial.println("[simf] NG SD 没挂上"); return 0; }
  File d = SD_MMC.open(dir);
  if (!d || !d.isDirectory()) {
    Serial.printf("[simf] NG 目录打不开：%s\\n", dir);
    if (d) d.close();
    return 0;
  }
  String names[SIMFRAME_MAX * 4];
  int nn = 0;
  File e = d.openNextFile();
  while (e && nn < SIMFRAME_MAX * 4) {
    if (!e.isDirectory()) {
      String nm = e.name();
      String low = nm; low.toLowerCase();
      if (low.endsWith(".jpg") || low.endsWith(".jpeg")) names[nn++] = nm;
    }
    e = d.openNextFile();
  }
  d.close();
  // 名字排序（字典序；位姿库里 x0620_y0100_yaw-20 会排在 yaw-10 前面）
  for (int i = 0; i < nn; ++i)
    for (int j = i + 1; j < nn; ++j)
      if (names[j] < names[i]) { String t = names[i]; names[i] = names[j]; names[j] = t; }
  simFrameClear();
  for (int i = 0; i < nn && g_simFrameN < SIMFRAME_MAX; ++i) {
    char full[SIMFRAME_PATH_MAX];
    if (names[i].startsWith("/")) snprintf(full, sizeof(full), "%s", names[i].c_str());
    else snprintf(full, sizeof(full), "%s/%s", dir, names[i].c_str());
    simFrameAdd(full);
  }
  Serial.printf("[simf] 从 %s 收到 %d 张 jpg（最多排 %d 张）\\n", dir, g_simFrameN, SIMFRAME_MAX);
  simFramePrint();
  return g_simFrameN;
}

// ---------------------------------------------------------------------
// 8.2.2 状态机本体
// ---------------------------------------------------------------------
"""

# =====================================================================
# D. simApplyDrive：arg 参数化（mode 3 的两段要用不同的 arg）
# =====================================================================
SAD_OLD = """static void simApplyDrive(uint32_t durMs) {
  if (!g_sim.on) return;
  const float rate = g_pp.mmps * (g_pp.fwdarg / 100.0f);                 // mm/s
  const float d = rate * ((float)durMs + (float)g_pp.lag) / 1000.0f *
                  (1.0f + g_sim.drvErrPct / 100.0f);                     // mmps 标定偏了
"""
SAD_NEW = """static void simApplyDrive(int arg, uint32_t durMs) {
  if (!g_sim.on) return;
  const float rate = arcFwdRate((float)arg);                             // mm/s
  const float d = rate * ((float)durMs + (float)g_pp.lag) / 1000.0f *
                  (1.0f + g_sim.drvErrPct / 100.0f);                     // mmps 标定偏了
"""

# mode 2 里两处调用（planStep 的 PH_TURN/PH_DRIVE）
M2A_OLD = """          simApplyTurn(g_pl.lastCmd, (uint32_t)g_pl.durMs);
        } else {
          simApplyDrive((uint32_t)g_pl.durMs);
        }
"""
M2A_NEW = """          simApplyTurn(g_pl.lastCmd, g_pl.lastArg, (uint32_t)g_pl.durMs);
        } else {
          simApplyDrive(g_pl.lastArg, (uint32_t)g_pl.durMs);
        }
"""

# =====================================================================
# E. planSnap：支持"SD 图当相机帧"
# =====================================================================
SNAP_OLD = """static bool planSnap() {
  if (!g_camOk || !g_rgb || !g_infer) return false;
"""
SNAP_NEW = """static bool planSnap() {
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
"""

# =====================================================================
# F. planStep：mode 3 分派
# =====================================================================
STEP_OLD = """static void planStep() {
  const uint32_t now = millis();
  g_smPhase = g_pl.phase;
"""
STEP_NEW = """static void planStepSingle();     // 实现在 §8.2.5（mode 3）

static void planStep() {
  if (g_planMode == 3) { planStepSingle(); return; }
  const uint32_t now = millis();
  g_smPhase = g_pl.phase;
"""

# =====================================================================
# G. mode 3 状态机本体（插在 §8.3 启动闸门之前）
# =====================================================================
M3_OLD = """// =====================================================================
// 8.3 启动闸门：BOOT 键 / 串口 r
// =====================================================================
"""
M3_NEW = """// =====================================================================
// 8.2.5 单拍规划（mode 3）：一拍 → 解算 → 一次规划 → 一气呵成 → 一次验证
// =====================================================================
// 为什么要有 mode 3（和 mode 2 的分工）
//   mode 2 是"拍一张挪一小步再拍"，一轮 6~10 张照片、十几秒：每一小步都在用
//   新照片补开环底盘的误差。它稳，但慢，而且大部分照片只是补丁。
//   mode 3 承认底盘开环，但把误差**一次性算完**：
//     ① S_SNAP   起点拍**一张**（车必须已停稳）
//     ② S_SOLVE  三阶段解出车头位姿 (x0,y0) + 俯角 φ + 航向 ψ（V750 自估）
//     ③ S_PLAN   按 degps/mmps/ARC_K 换成**两段时长**：弧线 ARC（L/R）+ 直行 F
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
static void planPlanOnce() {
  const int argA = g_pp.turnarg;
  const int argF = g_pp.fwdarg;
  float dtheta = -g_pl.psi;                     // 右正；目标朝向 = +y（ψ=0）
  // 修正轮要更保守：只允许"一小段"（任务要求"修正一次（一张 + 一小段）"）
  const float limDeg = (g_pl.m3Fixes > 0) ? 25.0f : 60.0f;
  if (dtheta >  limDeg) dtheta =  limDeg;
  if (dtheta < -limDeg) dtheta = -limDeg;

  const float wyaw = arcYawRate((float)argA);
  float durA = (wyaw > 0.2f) ? (fabsf(dtheta) / wyaw * 1000.0f - (float)g_pp.lag) : 0.0f;
  int   cmdA = (dtheta > 0.5f) ? 2 : ((dtheta < -0.5f) ? 1 : 3);   // 3 = 不转
  if (cmdA == 3 || fabsf(dtheta) < 2.0f) { dtheta = 0.0f; cmdA = 3; durA = 0.0f; }
  if (durA < 60.0f && cmdA != 3) durA = 60.0f;
  if (durA > 4000.0f) durA = 4000.0f;

  // 弧线位移（世界系）：θ0 = ψ → θ1 = ψ + Δθ = 0（转完正对 +y）
  const float R   = arcRadiusMm();
  const float th0 = g_pl.psi * DEG2RAD;
  const float th1 = th0 + dtheta * DEG2RAD;
  const float dxA = R * (cosf(th0) - cosf(th1));
  const float dyA = R * (sinf(th1) - sinf(th0));
  const float xA  = g_pl.x0 + dxA;
  const float yA  = g_pl.y0 + dyA;

  float dist = g_pp.yty - yA;                   // 沿 +y 还要走多少
  if (g_pl.m3Fixes > 0) {
    if (dist >  600.0f) dist =  600.0f;         // 修正轮封顶，不许一口气再冲一大段
    if (dist < -600.0f) dist = -600.0f;
  }
  if (dist >  1500.0f) dist =  1500.0f;
  if (dist < -1500.0f) dist = -1500.0f;
  const float vfwd = arcFwdRate((float)argF);
  float durF = (vfwd > 1.0f) ? (dist / vfwd * 1000.0f - (float)g_pp.lag) : 0.0f;
  int   cmdF = 0;
  if (durF < 60.0f) { durF = 0.0f; cmdF = 3; }        // 已经到位（或过头了不倒退）
  if (durF > 12000.0f) durF = 12000.0f;

  g_pl.dtheta = dtheta;
  g_pl.dist   = dist;
  g_pl.durA   = durA;
  g_pl.durF   = durF;
  g_pl.argA   = argA;
  g_pl.argF   = argF;
  g_pl.durMs  = durA + durF;
  g_pl.lastCmd = (cmdA != 3) ? cmdA : cmdF;
  g_pl.lastArg = (cmdA != 3) ? argA : argF;

  // 写两段计划（cmdTask 的 mode 3 分支按时序自己走）
  segSet(0, (cmdA != 3) ? cmdA : 3, (cmdA != 3) ? argA : 0, (uint32_t)durA);
  segSet(1, (cmdF != 3) ? cmdF : 3, (cmdF != 3) ? argF : 0, (uint32_t)durF);
  // 不转的时候 ARC 段长度为 0，F 段自然从 t=0 开始（seg[0].ms=0）

  Serial.printf("[plan3] 规划：Δθ=%+.1f°（ψ=%+.2f° → 0）ARC=%s%d %lums 走 %.0fmm；"
                "F%d %lums 走 %.0fmm；预计到位 (%.0f,%.0f) 目标 (%.0f,%.0f)\\n",
                (double)dtheta, (double)g_pl.psi,
                (cmdA == 1) ? "L" : (cmdA == 2) ? "R" : "-", (cmdA != 3) ? argA : 0,
                (unsigned long)((cmdA != 3) ? (uint32_t)durA : 0u),
                (double)((cmdA != 3) ? (R * fabsf(dtheta) * DEG2RAD) : 0.0f),
                (cmdF != 3) ? argF : 0, (unsigned long)((cmdF != 3) ? (uint32_t)durF : 0u),
                (double)((cmdF != 3) ? dist : 0.0f), (double)xA, (double)yA,
                (double)g_pp.ytx, (double)g_pp.yty);
}

// 验证判据：三阶段优先（位置 + 朝向），解不出来时用 YOLO 的 btm/area 兜底
static bool planVerifyOk() {
  if (g_pl.poseOk) {
    const float ex = g_pl.x0 - g_pp.ytx;
    const float ey = g_pl.y0 - g_pp.yty;
    if (fabsf(ex) <= TS_VERIFY_TOL_MM && fabsf(ey) <= TS_VERIFY_TOL_MM &&
        fabsf(g_pl.psi) <= TS_VERIFY_TOL_PHI) return true;
  }
  // 三阶段没解出来（色垫铺满画面、只剩一条线，或标定跑偏）→ 退回 mode 2 的进区判据
  return planEnterOk();
}

// 一行日志把验收要的字段全带上：phase/x0/y0/phi/dtheta/dist/dur/verify_ok
static void planLog3(const char *ph) {
  char bx[16], by[16], bph[16], bps[16];
  tsNum(bx, sizeof(bx), g_pl.poseOk, g_pl.x0, 1);
  tsNum(by, sizeof(by), g_pl.poseOk, g_pl.y0, 1);
  tsNum(bph, sizeof(bph), g_pl.poseOk, g_pl.phi, 3);
  tsNum(bps, sizeof(bps), g_pl.poseOk, g_pl.psi, 2);
  Serial.printf("[plan3] phase=%s stage=%s x0=%s y0=%s phi=%s psi=%s dtheta=%+.1f "
                "dist=%+.0f durA=%lu durF=%lu dur=%lu verify_ok=%d fix=%d shots=%d/%d "
                "det=%.1fms solve=%.2fms armed=%d %s\\n",
                ph, g_pl.poseOk ? g_pl.stage : "-", bx, by, bph, bps,
                (double)g_pl.dtheta, (double)g_pl.dist,
                (unsigned long)(uint32_t)g_pl.durA, (unsigned long)(uint32_t)g_pl.durF,
                (unsigned long)(uint32_t)(g_pl.durA + g_pl.durF),
                g_pl.verifyOk ? 1 : 0, g_pl.m3Fixes, g_pl.shots, PLAN_MAX_SHOTS,
                (double)g_pl.tsDetUs / 1000.0, (double)g_pl.tsSolveUs / 1000.0,
                g_motionArmed ? 1 : 0);
  // jsonl 里也留一份（老字段一个不动，mode 3 另起一行 "k":"m3"）
  if (g_evidenceOpen && g_logFh) {
    char json[384];
    int32_t el = (int32_t)(millis() - g_runStartMs);
    if (el < 0) el = 0;
    snprintf(json, sizeof(json),
             "{\\"t\\":%ld,\\"k\\":\\"m3\\",\\"phase\\":\\"%s\\",\\"stage\\":\\"%s\\","
             "\\"x0\\":%.1f,\\"y0\\":%.1f,\\"phi\\":%.3f,\\"psi\\":%.2f,"
             "\\"dtheta\\":%.1f,\\"dist\\":%.0f,\\"durA\\":%lu,\\"durF\\":%lu,"
             "\\"verify_ok\\":%d,\\"fix\\":%d,\\"shots\\":%d,\\"det_us\\":%lu,"
             "\\"solve_us\\":%lu,\\"pose_ok\\":%d}",
             (long)el, ph, g_pl.poseOk ? g_pl.stage : "-",
             (double)g_pl.x0, (double)g_pl.y0, (double)g_pl.phi, (double)g_pl.psi,
             (double)g_pl.dtheta, (double)g_pl.dist,
             (unsigned long)(uint32_t)g_pl.durA, (unsigned long)(uint32_t)g_pl.durF,
             g_pl.verifyOk ? 1 : 0, g_pl.m3Fixes, g_pl.shots,
             (unsigned long)g_pl.tsDetUs, (unsigned long)g_pl.tsSolveUs,
             g_pl.poseOk ? 1 : 0);
    g_logFh.println(json);
    g_logFh.flush();
  }
}

// 解算一张（三阶段 + 可选 YOLO）。**调用方已 planStopMotion()**：推理期间必须静止。
static void planSolveOnce() {
  g_pl.poseOk = false;
  g_pl.verifyOk = false;
  g_pl.tsDetUs = g_pl.tsSolveUs = 0;
  TsPose pose;
  if (tsRunOnRgb(g_pl.shotW, g_pl.shotH, &pose, "m3")) {
    g_pl.poseOk = true;
    if (pose.has_x)   g_pl.x0 = pose.x;
    if (pose.has_y)   g_pl.y0 = pose.y;
    g_pl.phi = pose.has_phi ? pose.phi : g_pp.tspitch;
    g_pl.psi = pose.has_psi ? pose.psi : 0.0f;
    snprintf(g_pl.stage, sizeof(g_pl.stage), "%s", pose.stage);
    g_pl.tsDetUs = g_tsDetUs;
    g_pl.tsSolveUs = g_tsSolveUs;
  }
  // YOLO（可关：set useyolo 0）：给 btm/area/e 兜底 + 比赛要求的板端 YOLO 证据
  if (g_pp.useyolo && g_infer) {
    g_lastN = g_infer->run(g_rgb, g_pl.shotW, g_pl.shotH, g_lastDets, MAX_DET);
    g_lastInferMs = g_infer->lastMs();
    g_inferCount++;
    if (g_sim.on) g_lastN = simDets(g_pl.shotW, g_pl.shotH, g_lastDets, MAX_DET);
    planMeasure(g_lastDets, g_lastN);
    Serial.printf("[plan3] YOLO n=%d infer=%lums | blue=%d cf=%.2f red=%d cf=%.2f | "
                  "e=%+.2f area=%.3f top=%.3f btm=%.3f yest=%+.0f\\n",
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

static void planStepSingle() {
  const uint32_t now = millis();
  g_smPhase = g_pl.phase;
  if (g_finished && g_pl.phase != PH_FAIL && g_pl.phase != PH_DONE)
    planGo(PH_FAIL, "timeout_or_stop", 0);

  switch (g_pl.phase) {
    case PH_IDLE:
      g_pl.verifyShotDone = false;
      g_pl.m3Fixes = 0;
      planStopMotion();
      planGo(PH_SNAP, "start", 0);
      return;

    case PH_SNAP:
      planStopMotion();                          // 拍照前必须是停的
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
      planStopMotion();                          // ★ 解算/推理期间绝对静止
      planSolveOnce();
      planLog3("S_SOLVE");
      if (!g_pl.poseOk) {
        Serial.println("[plan3] NG 三阶段没解出位姿（色垫不可见/只剩一条线/标定跑偏）");
      }
      planGo(PH_PLAN, "solve_done", 0);
      return;

    case PH_PLAN:
      planStopMotion();
      if (!g_pl.poseOk) { planFail("no_pose"); return; }
      planPlanOnce();
      planLog3("S_PLAN");
      if (g_pl.durMs < 60.0f) {
        Serial.println("[plan3] 已经在目标点上（两段时长≈0）→ 直接验证");
        planGo(PH_VERIFY, "already_there", 0);
        return;
      }
      planGo(PH_EXEC, "planned", 0);
      return;

    case PH_EXEC: {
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
      if ((int32_t)(now - g_pl.tMotionEnd) < 0) return;   // 还在走
      planStopMotion();                          // 走完立刻停（动作后强制 S）
      planGo(PH_VERIFY, "exec_done", 0);
      return;
    }

    case PH_VERIFY: {
      planStopMotion();                          // 验证期间一直停着
      if (!g_pl.verifyShotDone) {
        // 拍第二张（车静止）→ 解算 → 判定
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
          Serial.printf("[plan3] ✓ 验证通过（x=%.1f/%.1f Δ=%.0fmm，y=%.1f/%.1f Δ=%.0fmm，"
                        "ψ=%+.2f°，容差 %.0fmm / %.0f°）→ 发 S 停 %d ms → S_DONE\\n",
                        (double)g_pl.x0, (double)g_pp.ytx, (double)fabsf(g_pl.x0 - g_pp.ytx),
                        (double)g_pl.y0, (double)g_pp.yty, (double)fabsf(g_pl.y0 - g_pp.yty),
                        (double)g_pl.psi, (double)TS_VERIFY_TOL_MM, (double)TS_VERIFY_TOL_PHI,
                        STOP_CONFIRM_MS);
          return;
        }
        if ((int32_t)(now - g_pl.verifyT0) >= (int32_t)STOP_CONFIRM_MS)
          planGo(PH_DONE, "verified", 0);
        return;
      }
      // 不达标 → 修正**一次**（用刚拍的这张照片的位姿重算两段）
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
    }

    case PH_DONE:
    case PH_FAIL:
    default:
      planStopMotion();
      if (!g_pl.terminalLogged) {
        g_pl.terminalLogged = true;
        Serial.printf("[plan3] %s 本轮结束：shots=%d 修正=%d x0=%.1f y0=%.1f ψ=%+.2f° "
                      "verify_ok=%d\\n",
                      (g_pl.phase == PH_DONE) ? "S_DONE（已验证到位并停稳 2 s）"
                                              : "S_FAIL（已停车）",
                      g_pl.shots, g_pl.m3Fixes, (double)g_pl.x0, (double)g_pl.y0,
                      (double)g_pl.psi, g_pl.verifyOk ? 1 : 0);
        planLog3((g_pl.phase == PH_DONE) ? "S_DONE" : "S_FAIL");
        evidenceClose();
      }
      return;
  }
}

// =====================================================================
// 8.3 启动闸门：BOOT 键 / 串口 r
// =====================================================================
"""

# =====================================================================
# H. planStateDefaults：清 mode 3 的字段
# =====================================================================
PSD_OLD = """  g_pl.lastCmd = 3;
  g_smPhase = PH_IDLE;
}
"""
PSD_NEW = """  g_pl.lastCmd = 3;
  g_pl.stage[0] = 0;
  g_pl.phi = CAM_PITCH_DEG;
  g_pl.poseOk = g_pl.verifyOk = g_pl.verifyShotDone = false;
  g_pl.m3Fixes = 0;
  g_smPhase = PH_IDLE;
}
"""

# =====================================================================
# I. mode 命令：支持 3
# =====================================================================
MODE_OLD = """      const int m = a.toInt();
      if (m != 1 && m != 2) {
        Serial.printf("[mode] NG 只认 1 或 2，收到 '%s'\\n", a.c_str());
      } else {
        g_planMode = m;
        planStopMotion();
        g_segT0 = millis();
        if (m == 2) planReset("mode 2");
        Serial.printf("[mode] → %d（%s）\\n", m, (m == 2)
                      ? "离散：拍一张 → 静止推理 → 精确动作 → 停 → 再拍"
                      : "连续：老的边走边算（对照用）");
      }
"""
MODE_NEW = """      const int m = a.toInt();
      if (m != 1 && m != 2 && m != 3) {
        Serial.printf("[mode] NG 只认 1/2/3，收到 '%s'\\n", a.c_str());
      } else {
        g_planMode = m;
        planStopMotion();
        g_segT0 = millis();
        if (m == 2 || m == 3) planReset("mode 切到新档");
        Serial.printf("[mode] → %d（%s）\\n", m,
                      (m == 3) ? "单拍规划：拍一张 → 解算 → 一次规划 → 一气呵成 → 一次验证"
                               : (m == 2)
                      ? "离散：拍一张 → 静止推理 → 精确动作 → 停 → 再拍"
                      : "连续：老的边走边算（对照用）");
      }
"""

# =====================================================================
# J. 新命令：ts / simframe / simseq / sts
# =====================================================================
CMDADD_OLD = """  } else if (line == "sim" || line.startsWith("sim ")) {
"""
CMDADD_NEW = """  } else if (line == "ts" || line.startsWith("ts ")) {
    // ts <sd 上的 jpg>：只做"读图 → 三阶段解算 → 打印"，不动车、不跑 YOLO。
    // 验收就是靠这条命令逐张和 Python 对表（同一张图，两边解出来的 φ/x/y 要一样）。
    String a = line.substring(2);
    a.trim();
    if (a.isEmpty()) {
      Serial.println("[ts] 用法：ts <SD 上的 jpg 路径>，例：ts /zone2/sim/x0620_y0100_yaw+00.jpg");
      Serial.printf("[ts] 上次：stage=%s phi=%.3f x=%.1f y=%.1f psi=%.2f det=%.1fms solve=%.2fms\\n",
                    g_tsPose.stage, (double)g_tsPose.phi, (double)g_tsPose.x,
                    (double)g_tsPose.y, (double)g_tsPose.psi,
                    (double)g_tsDetUs / 1000.0, (double)g_tsSolveUs / 1000.0);
    } else if (!g_rgb) {
      Serial.println("[ts] NG RGB 缓冲没准备好");
    } else if (!sdMount(false)) {
      Serial.println("[ts] NG SD 没挂上");
    } else if (!g_upBuf) {
      Serial.println("[ts] NG 上传缓冲没准备好");
    } else {
      File f = SD_MMC.open(a.c_str(), FILE_READ);
      if (!f) {
        Serial.printf("[ts] NG 打不开 %s\\n", a.c_str());
      } else {
        const size_t n = (size_t)f.size();
        if (n == 0 || n > UPLOAD_MAX_BYTES) {
          Serial.printf("[ts] NG 大小 %u 不合法\\n", (unsigned)n);
        } else if (f.read(g_upBuf, n) != n) {
          Serial.println("[ts] NG 读取不完整");
        } else {
          int w = 0, h = 0;
          if (!jpegDims(g_upBuf, (int)n, &w, &h) || w != 320 || h != 240) {
            Serial.printf("[ts] NG 不是 320x240 JPEG（%dx%d）\\n", w, h);
          } else if (!fmt2rgb888(g_upBuf, n, PIXFORMAT_JPEG, g_rgb)) {
            Serial.println("[ts] NG JPEG 解码失败");
          } else {
            Serial.printf("[ts] file=%s %dx%d %u B\\n", a.c_str(), w, h, (unsigned)n);
            tsRunOnRgb(w, h, &g_tsPose, a.c_str());
            Serial.println("[ts] END");
          }
        }
        f.close();
      }
    }
  } else if (line == "simframe" || line.startsWith("simframe ") ||
             line == "simseq" || line.startsWith("simseq ")) {
    // 从 SD 读 jpg 当"相机帧"（离线复验三阶段 / mode 3 全流程不用摆场地）
    String a = line.startsWith("simseq") ? line.substring(6) : line.substring(8);
    a.trim();
    if (a.isEmpty() || a == "show") {
      simFramePrint();
    } else if (a == "clear" || a == "off") {
      simFrameClear();
      Serial.println("[simf] 已清空（回到用摄像头取帧）");
      simFramePrint();
    } else if (a == "loop on") {
      g_simFrameLoop = true; simFramePrint();
    } else if (a == "loop off") {
      g_simFrameLoop = false; simFramePrint();
    } else if (a == "reset") {
      g_simFrameIdx = 0; simFramePrint();
    } else if (line.startsWith("simseq")) {
      simFrameScanDir(a.c_str());
    } else {
      simFrameClear();
      if (simFrameAdd(a.c_str())) { Serial.printf("[simf] 加入 %s\\n", a.c_str()); }
      simFramePrint();
    }
  } else if (line == "sts" || line.startsWith("sts ")) {
    // sts               → 打印当前 $STS 统计
    // sts inject <帧>   → 把一行 $STS **走同一个解析器**（没有 STM32 硬件时验解析用）
    String a = line.substring(3);
    a.trim();
    if (a.startsWith("inject ")) {
      String s = a.substring(7);
      s.trim();
      Serial.printf("[sts] 注入（测试，不是真 STM32 发来的）：%s\\n", s.c_str());
      const int rc = stsParseLine(s.c_str(), true);
      Serial.printf("[sts] 解析结果 rc=%d（1=合法 2=异或错 3=格式错）\\n", rc);
    } else {
      Serial.printf("[sts] have=%d rx=%lu xerr=%lu seq=%lu online=%lu fault=%lu "
                    "ok=%lu bad=%lu drop=%lu 距今=%lums\\n",
                    g_sts.have ? 1 : 0, (unsigned long)g_sts.frames,
                    (unsigned long)g_sts.xerr, (unsigned long)g_sts.seq,
                    (unsigned long)g_sts.online, (unsigned long)g_sts.fault,
                    (unsigned long)g_sts.ok, (unsigned long)g_sts.bad,
                    (unsigned long)g_sts.drop,
                    g_sts.have ? (unsigned long)(millis() - g_sts.lastMs) : 0UL);
      if (g_sts.have) Serial.printf("[sts] last=%s\\n", g_sts.last);
      Serial.printf("[sts] 用法：sts | sts inject $STS,1,1,0,10,0,0*XX\\n");
    }
  } else if (line == "sim" || line.startsWith("sim ")) {
"""

# =====================================================================
# K. set 命令：帮助文本带上新参数
# =====================================================================
SET_OLD = """        Serial.printf("[set] 用法：set <degps|mmps|lag|align|turnarg|fwdarg|gain|ytarget> <值>\\n");
"""
SET_NEW = """        Serial.printf("[set] 用法：set <degps|mmps|lag|align|turnarg|fwdarg|gain|ytarget|"
                      "pitch|k|padnear|padfar|ytarget_x|ytarget_y|tspitch|ubias|useyolo> <值>\\n");
"""

SETNG_OLD = """        if (rc == 1) Serial.printf("[set] NG 未知参数 '%s'（可用：degps mmps lag align turnarg "
                                   "fwdarg gain ytarget）\\n", k.c_str());
"""
SETNG_NEW = """        if (rc == 1) Serial.printf("[set] NG 未知参数 '%s'（可用：degps mmps lag align turnarg "
                                   "fwdarg gain ytarget pitch k padnear padfar ytarget_x "
                                   "ytarget_y tspitch ubias useyolo）\\n", k.c_str());
"""

# =====================================================================
# L. stat：加 $STS 与三阶段两行
# =====================================================================
STAT_OLD = """    planPrintParams("[stat]");
"""
STAT_NEW = """    // 协议 v1.1 上行回执：ok/bad/drop + online/fault 一行看全（fault 非 0 会另起告警行）
    Serial.printf("[stat] sts ok=%lu bad=%lu drop=%lu online=%lu fault=%lu rx=%lu xerr=%lu%s\\n",
                  (unsigned long)g_sts.ok, (unsigned long)g_sts.bad,
                  (unsigned long)g_sts.drop, (unsigned long)g_sts.online,
                  (unsigned long)g_sts.fault, (unsigned long)g_sts.frames,
                  (unsigned long)g_sts.xerr, g_sts.have ? "" : "（还没收到过 $STS）");
    // 三阶段定位：最近一次解算结果 + 耗时（mode 3 的 S_SOLVE 每次都更新）
    {
      char b1[16], b2[16], b3[16], b4[16];
      Serial.printf("[stat] ts stage=%s phi=%s x=%s y=%s psi=%s det=%.1fms solve=%.2fms "
                    "padnear=%.2f padfar=%.2f tspitch=%.3f simframes=%d/%d\\n",
                    g_tsPose.stage,
                    tsNum(b1, sizeof(b1), g_tsPose.has_phi, g_tsPose.phi, 2),
                    tsNum(b2, sizeof(b2), g_tsPose.has_x, g_tsPose.x, 1),
                    tsNum(b3, sizeof(b3), g_tsPose.has_y, g_tsPose.y, 1),
                    tsNum(b4, sizeof(b4), g_tsPose.has_psi, g_tsPose.psi, 2),
                    (double)g_tsDetUs / 1000.0, (double)g_tsSolveUs / 1000.0,
                    (double)g_pp.padnear, (double)g_pp.padfar, (double)g_pp.tspitch,
                    g_simFrameIdx, g_simFrameN);
    }
    planPrintParams("[stat]");
"""

# =====================================================================
# M. loop：mode 3 分派 + g_finished 上升沿触发 E 帧收尾
# =====================================================================
LOOP1_OLD = """void loop() {
  handleSerialCommand();
  btnPoll();                       // BOOT 键：消抖 + 倒计时触发（每圈都轮询）
  drainCmdEvidence();
"""
LOOP1_NEW = """void loop() {
  handleSerialCommand();
  btnPoll();                       // BOOT 键：消抖 + 倒计时触发（每圈都轮询）
  drainCmdEvidence();
  // ---- 一轮结束 → 协议 v1.1 的收尾（S,0 连发 ≥3 帧 → E,0 → 停发）----
  // 挂在这里而不是各个终态分支里：mode 1/2/3 的终态（超时 / S_DONE / S_FAIL）最后
  // 都会把 g_finished 置 1，一处收尾就不会漏。
  {
    static bool finPrev = false;
    if (g_finished && !finPrev) planTxEndBegin();
    finPrev = g_finished;
  }
"""

LOOP2_OLD = """  // ---- 离散模式（mode 2）：采集/推理/动作/落盘全部交给状态机 ----
  // 老模式（mode 1）继续走下面的连续链路，一个字都没改。
  if (g_planMode == 2) {
    planStep();
    delay(1);
    return;
  }
"""
LOOP2_NEW = """  // ---- 离散（mode 2）/ 单拍规划（mode 3）：采集、解算、动作、落盘全交给状态机 ----
  // 老模式（mode 1）继续走下面的连续链路，一个字都没改。
  if (g_planMode == 2 || g_planMode == 3) {
    planStep();
    delay(1);
    return;
  }
"""

# =====================================================================
# N. startRunNow：新一轮要清掉上一轮的 E 收尾状态
# =====================================================================
RUN_OLD = """  planReset("run start");
  evidenceOpen();
"""
RUN_NEW = """  planReset("run start");
  g_txEndPhase = 0;             // 新一轮：恢复 10 Hz 下行（上一轮的 E 收尾清掉）
  evidenceOpen();
"""

# =====================================================================
# O. setup：申请三阶段掩码缓冲 + 起 $STS 任务 + 打印
# =====================================================================
SETUP_OLD = """  // 10 Hz 指令任务放到 core 0，主循环（core 1）卡在推理里也不影响发指令
  xTaskCreatePinnedToCore(cmdTask, "cmd10hz", 4096, nullptr, 2, nullptr, 0);
"""
SETUP_NEW = """  // 三阶段定位的掩码暂存（320x240=76.8 KB）。放 PSRAM：内部 SRAM 已经被
  // arena/rgb 挤得很紧，而这块缓冲每帧只读写两遍，PSRAM 的带宽足够（实测总耗时见 [ts]）。
  g_tsWork = (uint8_t *)heap_caps_malloc(TS_DET_WORK_BYTES, MALLOC_CAP_SPIRAM);
  if (!g_tsWork) {
    Serial.println("[ts] PSRAM 申请失败，改从内部 RAM 申请掩码缓冲");
    g_tsWork = (uint8_t *)malloc(TS_DET_WORK_BYTES);
  }
  if (!g_tsWork) Serial.println("[ts] 致命：三阶段掩码缓冲申请失败（mode 3 不可用）");
  {
    TsParams tp;
    tsFillParams(&tp);
    Serial.printf("[ts] 三阶段定位就绪：fx=fy=%.2f cx=%.0f cy=%.0f h=%.1f "
                  "edge_near=%.2f edge_far=%.2f ubias=%.3f tspitch=%.3f "
                  "色度阈值 red>%.2f blue>%.2f L>%.1f\\n",
                  (double)tp.fx, (double)tp.cx, (double)tp.cy, (double)tp.h,
                  (double)tp.edge_near, (double)tp.edge_far, (double)tp.u_bias,
                  (double)g_pp.tspitch, (double)tp.c_red, (double)tp.c_blue, (double)tp.lmin);
  }

  // 10 Hz 指令任务放到 core 0，主循环（core 1）卡在推理里也不影响发指令
  xTaskCreatePinnedToCore(cmdTask, "cmd10hz", 4096, nullptr, 2, nullptr, 0);
  // $STS 上行解析任务（协议 v1.1 §5）：2 Hz 的帧不能指望主循环去收（它会卡在推理里）
  xTaskCreatePinnedToCore(stsTask, "sts2hz", 3072, nullptr, 1, nullptr, 0);
  Serial.printf("[sts] 上行 $STS 解析任务已起（core 0，20 ms 轮询）；"
                "online=0 或 fault≠0 会打告警行\\n");
"""

DW_OLD = """#define TS_DET_WORK_BYTES  (320 * 240)   // 掩码暂存（PSRAM）
"""
DW_NEW = """#define TS_DET_WORK_BYTES  (320 * 240)   // 掩码暂存（PSRAM）
#define SD_FILE_MAX_BYTES  (512u << 10)   // wf 写文件的上限（一张 QVGA jpg 才 10~40 KB）
"""

# =====================================================================
# P. wf：把任意文件写进 SD（现场塞 pose_lib 图 / 参数 / 脚本）
# =====================================================================
WF_OLD = """void handleSerialCommand() {
  if (!Serial.available()) return;
"""
WF_NEW = """// =====================================================================
// 8.9  wf <SD 路径> <字节数>：把任意文件写进 SD
// =====================================================================
// 为什么需要它：mode 3 / 三阶段验收要拿 sim\\pose_lib 的渲染图当"相机帧"，
// 但卡在板子上、电脑这边没有读卡器。`w` 只会写模型（/zone2/model.tflite），
// 所以这里补一条通用的文件写入，沿用 `w` 的**逐块 ACK v2** 流控（见 §8.1）：
//     主机: wf /zone2/sim/a.jpg 23145
//     板子: [wf] READY 23145 block=4096
//     主机: 4096 字节 → 板子 [wf] A 4096 → ……
//     板子: [wf] OK size=23145 crc32=0x…（并回读复核大小）
// 失败一律 [wf] FAIL <原因>，绝不留下半截文件（半截 jpg 会让三阶段解出垃圾）。
void handleSdFileWrite(const char *path, int n) {
  drainSerial(60);
  if (!path || path[0] != '/') { Serial.println("[wf] FAIL 路径要以 / 开头"); return; }
  if (n <= 0 || n > (int)SD_FILE_MAX_BYTES) {
    Serial.printf("[wf] FAIL 尺寸非法 %d（上限 %u）\\n", n, (unsigned)SD_FILE_MAX_BYTES);
    return;
  }
  if (!sdMount(true)) {
    Serial.printf("[wf] FAIL SD 不可用（阶段 %d：%s）\\n", g_sdFailAt, sdFailName(g_sdFailAt));
    return;
  }
  // 建父目录（只支持一层：/zone2/xxx.jpg 这种）
  const char *slash = strrchr(path, '/');
  if (slash && slash != path) {
    char dir[64];
    const int len = (int)(slash - path);
    if (len < (int)sizeof(dir)) {
      memcpy(dir, path, (size_t)len);
      dir[len] = 0;
      SD_MMC.mkdir(dir);
    }
  }
  File f = SD_MMC.open(path, FILE_WRITE);
  if (!f) { Serial.printf("[wf] FAIL 打不开 %s\\n", path); return; }

  Serial.printf("[wf] READY %d block=%d\\n", n, SD_UP_BLOCK);
  static uint8_t blk[SD_UP_BLOCK];
  int got = 0;
  uint32_t crc = 0;
  uint32_t t0 = millis();
  bool failed = false;
  const char *why = "";
  while (got < n) {
    int want = n - got;
    if (want > SD_UP_BLOCK) want = SD_UP_BLOCK;
    const int r = readSerialBlock(blk, want, SD_UP_IDLE_MS);
    if (r != want) { failed = true; why = "块超时（3s 无新字节）"; break; }
    if (f.write(blk, r) != (size_t)r) { failed = true; why = "写卡失败"; break; }
    crc = esp_rom_crc32_le(crc, blk, (uint32_t)r);
    got += r;
    Serial.printf("[wf] A %d\\n", got);
    if (millis() - t0 > SD_UP_TOTAL_MS) { failed = true; why = "总时长超限"; break; }
  }
  if (!failed) f.flush();
  f.close();
  if (!failed) {                      // 落盘复核：重新打开量真实大小（FAT 目录项可能没更新）
    File chk = SD_MMC.open(path, FILE_READ);
    const size_t sz = chk ? (size_t)chk.size() : 0;
    if (chk) chk.close();
    if (sz != (size_t)n) {
      failed = true;
      why = "落盘后大小不符";
      Serial.printf("[wf] 复核：卡上是 %u B，应为 %d B\\n", (unsigned)sz, n);
    }
  }
  if (failed) {
    SD_MMC.remove(path);              // 回滚：绝不留半截文件
    Serial.printf("[wf] FAIL %s got=%d/%d 已删除半截文件\\n", why, got, n);
    drainSerial();
    return;
  }
  Serial.printf("[wf] OK size=%d crc32=0x%08X path=%s（%.1f s）\\n",
                got, (unsigned)crc, path, (double)(millis() - t0) / 1000.0);
  drainSerial();
}

void handleSerialCommand() {
  if (!Serial.available()) return;
"""

WFR_OLD = """  } else if (line.startsWith("w ")) {
"""
WFR_NEW = """  } else if (line.startsWith("wf ")) {
    // wf <SD 路径> <字节数>：把任意文件写到 SD（塞 pose_lib 图 / 参数 / 脚本用）
    String a = line.substring(3);
    a.trim();
    const int sep = a.lastIndexOf(' ');
    if (sep <= 0) {
      Serial.println("[wf] 用法：wf <SD 路径> <字节数>，例：wf /zone2/sim/a.jpg 23145");
    } else {
      handleSdFileWrite(a.substring(0, sep).c_str(), a.substring(sep + 1).toInt());
    }
  } else if (line.startsWith("w ")) {
"""


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry", action="store_true")
    args = ap.parse_args(argv)

    src = load()
    if "planStepSingle" in src and "8.2.5" in src:
        print("[skip] 已经打过 newarch_2")
        return 0
    if not args.dry:
        io.open(str(INO) + BACKUP_SUFFIX, "w", encoding="utf-8", newline="").write(
            io.open(INO, "r", encoding="utf-8", newline="").read())

    p = Patcher(src, args.dry)
    p.rep(CMDD_OLD, CMDD_NEW, "CMD_S/CMD_E 宏")
    p.rep(PH_OLD, PH_NEW, "PlanPhase 加三段")
    p.rep(PHN_OLD, PHN_NEW, "phaseName 加三段")
    p.rep(PS_OLD, PS_NEW, "PlanState 新字段")
    p.rep(TS_OLD, TS_NEW, "三阶段接线 §8.1.9")
    p.rep(SAD_OLD, SAD_NEW, "simApplyDrive(arg)")
    p.rep(M2A_OLD, M2A_NEW, "mode2 sim 调用")
    p.rep(SNAP_OLD, SNAP_NEW, "planSnap 支持 SD 帧")
    p.rep(STEP_OLD, STEP_NEW, "planStep mode3 分派")
    p.rep(M3_OLD, M3_NEW, "mode3 状态机 §8.2.5")
    p.rep(PSD_OLD, PSD_NEW, "planStateDefaults")
    p.rep(MODE_OLD, MODE_NEW, "mode 命令支持 3")
    p.rep(CMDADD_OLD, CMDADD_NEW, "ts/simframe/simseq/sts")
    p.rep(SET_OLD, SET_NEW, "set 帮助")
    p.rep(SETNG_OLD, SETNG_NEW, "set NG 帮助")
    p.rep(STAT_OLD, STAT_NEW, "stat 加 sts/ts")
    p.rep(LOOP1_OLD, LOOP1_NEW, "loop 收尾上升沿")
    p.rep(LOOP2_OLD, LOOP2_NEW, "loop mode3 分派")
    p.rep(RUN_OLD, RUN_NEW, "startRunNow 清收尾")
    p.rep(SETUP_OLD, SETUP_NEW, "setup ts/sts 任务")
    p.rep(DW_OLD, DW_NEW, "SD_FILE_MAX_BYTES")
    p.rep(WF_OLD, WF_NEW, "wf 写文件函数")
    p.rep(WFR_OLD, WFR_NEW, "wf 命令注册")

    if not args.dry:
        save(p.src)
    print("[ok] %d 处替换%s" % (p.n, "（dry-run，未写盘）" if args.dry else ""))
    for ln in p.log:
        print("   " + ln)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
