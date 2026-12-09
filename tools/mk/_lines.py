# -*- coding: utf-8 -*-
"""_lines.py —— 把报告里要引用的关键代码位置（行号）打出来。"""
import io
import re
import sys

try:
    sys.stdout.reconfigure(encoding="utf-8")
except Exception:
    pass

P = r"D:\robot_vision\esp32\zone2_nav\zone2_nav.ino"
C = r"D:\robot_vision\esp32\zone2_nav\ts_port.cpp"
H = r"D:\robot_vision\esp32\zone2_nav\ts_port.h"

KEYS_INO = [
    ("#include \"ts_port.h\"", "include ts_port.h"),
    ("#define PLAN_MODE_SINGLE", "常量块 1.5.2"),
    ("#define CMD_S ", "命令编号 CMD_S/CMD_B/CMD_E"),
    ("const char *cmdName(int c)", "cmdName（F/L/R/S/B/E）"),
    ("struct PlanParams {", "PlanParams"),
    ("struct Seg {", "g_seg[3]"),
    ("volatile int      g_txEndPhase", "E 帧收尾状态"),
    ("void cmdTask(void *arg)", "cmdTask（10Hz + E 帧）"),
    ("static void planTxEndBegin()", "planTxEndBegin"),
    ("struct StsState {", "$STS 状态结构"),
    ("static int stsParseLine", "$STS 解析器"),
    ("static void stsTask", "$STS 读串口任务"),
    ("static inline float rotRate", "rotRate/fwdRate（原地转）"),
    ("static void simApplyTurn", "simApplyTurn（原地转）"),
    ("static void simApplyDrive", "simApplyDrive（+/− 倒退）"),
    ("// 8.1.9 三阶段定位", "三阶段接线 §8.1.9"),
    ("static bool tsRunOnRgb", "tsRunOnRgb（两遍解算）"),
    ("static bool simFrameGrab", "simFrameGrab（SD 图当帧）"),
    ("static bool planSnap()", "planSnap（SD 帧分支）"),
    ("static void planPlanOnce()", "planPlanOnce（初始规划）"),
    ("static void planReplan()", "planReplan（重标+剩余/基元）"),
    ("static bool planVerifyOk()", "planVerifyOk"),
    ("static void planLog3", "planLog3（[plan] m3 字段）"),
    ("static void planSolveOnce()", "planSolveOnce"),
    ("static void planExecStep", "planExecStep（执行段）"),
    ("static void planStepSingle()", "planStepSingle（mode 3 状态机）"),
    ("void handleSdFileWrite", "wf 写任意文件到 SD"),
    ("} else if (line == \"ts\"", "命令 ts"),
    ("} else if (line == \"simframe\"", "命令 simframe/simseq"),
    ("} else if (line == \"sts\"", "命令 sts"),
    ("    Serial.printf(\"[ts] %s stage=", "[ts] 打印"),
]
KEYS_CPP = [
    ("static float ts_classify", "classify（含 c_in）"),
    ("static float ts_median", "median（插入排序）"),
    ("static bool ts_robust_line", "_robust_line（LMS）"),
    ("static bool ts_half_cross", "_half_cross"),
    ("static bool ts_find_band", "_find_band"),
    ("void tsDetect", "tsDetect"),
    ("static bool ts_stage_a", "stage_a"),
    ("static bool ts_stage_b", "stage_b"),
    ("static bool ts_stage_c", "stage_c"),
    ("void tsSolve(", "tsSolve"),
    ("bool tsYawFromVline", "yaw_from_vline"),
    ("void tsSolveAuto", "tsSolveAuto（两遍）"),
]

src = io.open(P, encoding="utf-8").read().split("\n")
cpp = io.open(C, encoding="utf-8").read().split("\n")
hh = io.open(H, encoding="utf-8").read().split("\n")
print("zone2_nav.ino  共 %d 行" % len(src))
for pat, tag in KEYS_INO:
    for i, l in enumerate(src):
        if pat in l:
            print("  %-28s L%d" % (tag, i + 1))
            break
print("ts_port.cpp    共 %d 行" % len(cpp))
for pat, tag in KEYS_CPP:
    for i, l in enumerate(cpp):
        if pat in l:
            print("  %-28s L%d" % (tag, i + 1))
            break
print("ts_port.h      共 %d 行" % len(hh))
