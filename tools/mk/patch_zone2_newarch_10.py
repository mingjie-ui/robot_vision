# -*- coding: utf-8 -*-
"""patch_zone2_newarch_10.py —— mode 3 改版：验证拍挪到行程 30% + 在线重标 mmps + 基元修正

依据（用户给的仿真结论，2026-12）：正确运动模型（原地转 + 直行）下
  * 未标定：单拍开环 64.8% → 加"验证拍 + 一次修正" 92.2%（+27pt）
  * 但**验证拍不能在终点**：车头 y≈1325 已过 1290 退化线、近边掉进 206 mm 盲区，
    可用率只有 46%；**行程 30%（车头 y≈510）时三条线全可见，可测率 100%**
  * "在线重标 mmps"单独值 +13pt
  * 修正基元成功率：P3 补纵深 92.5% ≫ P2 横移 66.0% > P1 重瞄 64.5% ≫ P4 转180°倒车 51.7%
    → P4 **不实现**

流程改成：
  S_SNAP → 拍1 → S_SOLVE → S_PLAN（转 Δθ + 走 30%）→ S_EXEC
  → S_SNAP2 → 拍2 → S_SOLVE2 → S_REPLAN（重标 mmps + 剩余行程）
  → S_EXEC2 → S_VERIFY → 拍3 → 达标 S_DONE / 不达标按基元修

本补丁做的事：
  ① PlanPhase 加 PH_SNAP2 / PH_SOLVE2 / PH_REPLAN / PH_EXEC2（S_SOLVE2 复用 PH_SOLVE2）
  ② phaseName 加对应名字
  ③ PlanState 加 y_start / d0cmd / dtotal / mmpsScale
  ④ PlanParams 加 vfrac（验证拍位置，默认 0.3）+ set vfrac
  ⑤ 整段替换 §8.2.5（planPlanOnce..planStepSingle）
"""
from __future__ import annotations

import argparse
import io
from pathlib import Path

INO = Path(r"D:\robot_vision\esp32\zone2_nav\zone2_nav.ino")
BLOCK = Path(r"D:\robot_vision\tools\mk\_m3_block2.txt")


def load() -> str:
    return io.open(INO, "r", encoding="utf-8", newline="").read().replace("\r\n", "\n")


def save(s: str) -> None:
    io.open(INO, "w", encoding="utf-8", newline="").write(s.replace("\n", "\r\n"))


def rep(s: str, old: str, new: str, tag: str) -> str:
    c = s.count(old)
    if c != 1:
        raise SystemExit("[FAIL] %s：命中 %d 次\n---\n%s\n---" % (tag, c, old[:300]))
    print("   %-26s ok" % tag)
    return s.replace(old, new, 1)


# ---------------------------------------------------------------------
# 1. 阶段枚举
# ---------------------------------------------------------------------
PH_OLD = """  // ---- mode 3（单拍规划）新增三段 ----
  PH_SOLVE,   // 三阶段解算起点位姿（x0,y0,φ,ψ）
  PH_PLAN,    // 位姿 → 两段时长（弧线 ARC + 直行 F）
  PH_EXEC     // 一气呵成执行两段（中间不拍不推理）
};
"""
PH_NEW = """  // ---- mode 3（单拍规划）----
  PH_SOLVE,   // 三阶段解算起点位姿（x0,y0,φ,ψ）
  PH_PLAN,    // 位姿 → 段计划（原地转 Δθ + 直行 vfrac·d_total）
  PH_EXEC,    // 执行"转 + 走 30%"
  PH_SNAP2,   // ★ 验证点再拍一张（行程 30%，三条线都还看得见）
  PH_SOLVE2,  // 解验证点位姿
  PH_REPLAN,  // ★ 在线重标 mmps + 重算剩余行程（或选修正基元）
  PH_EXEC2    // 执行剩余行程 / 修正动作
};
"""

PHN_OLD = """    case PH_SOLVE:  return "S_SOLVE";
    case PH_PLAN:   return "S_PLAN";
    case PH_EXEC:   return "S_EXEC";
"""
PHN_NEW = """    case PH_SOLVE:  return "S_SOLVE";
    case PH_PLAN:   return "S_PLAN";
    case PH_EXEC:   return "S_EXEC";
    case PH_SNAP2:  return "S_SNAP2";
    case PH_SOLVE2: return "S_SOLVE2";
    case PH_REPLAN: return "S_REPLAN";
    case PH_EXEC2:  return "S_EXEC2";
"""

# ---------------------------------------------------------------------
# 2. PlanState 追加字段
# ---------------------------------------------------------------------
PS_OLD = """  float    verify_x, verify_y;   // 验证那张解出来的位置（看差多少）
  bool     verifyXOk, verifyYOk, verifyPsiOk;
};
"""
PS_NEW = """  float    verify_x, verify_y;   // 验证那张解出来的位置（看差多少）
  bool     verifyXOk, verifyYOk, verifyPsiOk;
  // ---- 30% 验证点 + 在线重标 ----
  float    y_start;              // 第一张解出来的车头 y（重标的基准）
  float    d0cmd;                // 上一段直行的**指令**距离 mm
  float    dtotal;               // 本次从起点到目标的总行程 mm
  float    mmpsScale;            // 在线标定出来的 mmps 比例（实测/指令）
};
"""

# ---------------------------------------------------------------------
# 3. PlanParams: vfrac
# ---------------------------------------------------------------------
PP_OLD = """  int   rarg;     // 倒车力度（B 帧的 arg）。默认与 fwdarg 相同，set rarg 可改
  float revmax;   // 单次最大倒车距离 mm（默认 150；超过就放弃修正判 S_FAIL）
};
"""
PP_NEW = """  int   rarg;     // 倒车力度（B 帧的 arg）。默认与 fwdarg 相同，set rarg 可改
  float revmax;   // 单次最大倒车距离 mm（默认 150；超过就放弃修正判 S_FAIL）
  float vfrac;    // ★ 验证拍放在总行程的百分之几（默认 0.30：三条线都还看得见）
};
"""

PPI_OLD = """                   40, TS_REV_MAX_DEF};
"""
PPI_NEW = """                   40, TS_REV_MAX_DEF, TS_VFRAC_DEF};
"""

PD_OLD = """  g_pp.rarg = g_pp.fwdarg;
  g_pp.revmax = TS_REV_MAX_DEF;
}
"""
PD_NEW = """  g_pp.rarg = g_pp.fwdarg;
  g_pp.revmax = TS_REV_MAX_DEF;
  g_pp.vfrac = TS_VFRAC_DEF;
}
"""

PA_OLD = """  if (!strcmp(k, "revmax"))  { if (v >= 10.0f && v <= 500.0f)   { g_pp.revmax = v; return 0; } return 2; }
"""
PA_NEW = """  if (!strcmp(k, "revmax"))  { if (v >= 10.0f && v <= 500.0f)   { g_pp.revmax = v; return 0; } return 2; }
  // 验证拍位置（总行程的百分之几）。0.3 = 车头 y≈510 处，三条线全可见（仿真结论）
  if (!strcmp(k, "vfrac"))   { if (v >= 0.05f && v <= 1.0f)     { g_pp.vfrac = v; return 0; } return 2; }
"""

PSAVE_OLD = """      "tspitch %.4f\\nubias %.4f\\nuseyolo %d\\nrarg %d\\nrevmax %.1f\\n",
"""
PSAVE_NEW = """      "tspitch %.4f\\nubias %.4f\\nuseyolo %d\\nrarg %d\\nrevmax %.1f\\nvfrac %.3f\\n",
"""

PSAVEA_OLD = """      (double)g_pp.ubias, g_pp.useyolo, g_pp.rarg, (double)g_pp.revmax);
"""
PSAVEA_NEW = """      (double)g_pp.ubias, g_pp.useyolo, g_pp.rarg, (double)g_pp.revmax,
      (double)g_pp.vfrac);
"""

PPR_OLD = """                "tspitch=%.3f ubias=%.3f useyolo=%d fixes<=%d rarg=%d revmax=%.0f\\n",
                tag, (double)g_pp.padnear, (double)g_pp.padfar,
                (double)g_pp.ytx, (double)g_pp.yty, (double)g_pp.tspitch,
                (double)g_pp.ubias, g_pp.useyolo, TS_MAX_FIXES, g_pp.rarg,
                (double)g_pp.revmax);
"""
PPR_NEW = """                "tspitch=%.3f ubias=%.3f useyolo=%d fixes<=%d rarg=%d revmax=%.0f "
                "vfrac=%.2f\\n",
                tag, (double)g_pp.padnear, (double)g_pp.padfar,
                (double)g_pp.ytx, (double)g_pp.yty, (double)g_pp.tspitch,
                (double)g_pp.ubias, g_pp.useyolo, TS_MAX_FIXES, g_pp.rarg,
                (double)g_pp.revmax, (double)g_pp.vfrac);
"""

# ---------------------------------------------------------------------
# 4. 常量：TS_VFRAC_DEF
# ---------------------------------------------------------------------
K_OLD = """#define TS_REAR_MIN_Y      20.0f    // 倒完之后车尾 y 必须 > 这个值（车长 400，不能出场）
"""
K_NEW = """#define TS_REAR_MIN_Y      20.0f    // 倒完之后车尾 y 必须 > 这个值（车长 400，不能出场）
// ★ 验证拍放在总行程的百分之几（默认 0.30）。为什么不是 1.0（走到终点再验）：
//   终点处相机 y≈1050~1325，近边 H750 掉进 206 mm 盲区、V750 出画，三阶段只剩
//   H1500 一条线，实测**可用率 46%**；30% 处（车头 y≈510）三条线全在，可测率 100%。
#define TS_VFRAC_DEF        0.30f
"""


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry", action="store_true")
    args = ap.parse_args(argv)
    s = load()
    if "PH_SNAP2" in s:
        print("[skip] 已经打过 newarch_10")
        return 0

    # 整段替换 §8.2.5：从 planPlanOnce 到 §8.3 之前
    i = s.find("static void planPlanOnce() {")
    j = s.find("// =====================================================================\n"
               "// 8.3 启动闸门")
    if i < 0 or j < 0 or j <= i:
        raise SystemExit("[FAIL] 找不到 §8.2.5 的边界 (%d, %d)" % (i, j))
    old_block = s[i:j]
    new_block = io.open(BLOCK, "r", encoding="utf-8").read().replace("\r\n", "\n")
    if not new_block.endswith("\n\n"):
        new_block = new_block.rstrip("\n") + "\n\n"

    s = rep(s, PH_OLD, PH_NEW, "PlanPhase 新四段")
    s = rep(s, PHN_OLD, PHN_NEW, "phaseName 新四段")
    s = rep(s, PS_OLD, PS_NEW, "PlanState 重标字段")
    s = rep(s, PP_OLD, PP_NEW, "PlanParams vfrac")
    s = rep(s, PPI_OLD, PPI_NEW, "初始化 vfrac")
    s = rep(s, PD_OLD, PD_NEW, "planParamsDefault vfrac")
    s = rep(s, PA_OLD, PA_NEW, "set vfrac")
    s = rep(s, PSAVE_OLD, PSAVE_NEW, "存盘 vfrac")
    s = rep(s, PSAVEA_OLD, PSAVEA_NEW, "存盘 vfrac 实参")
    s = rep(s, PPR_OLD, PPR_NEW, "打印 vfrac")
    s = rep(s, K_OLD, K_NEW, "TS_VFRAC_DEF")
    s = rep(s, old_block, new_block, "§8.2.5 整段重写")
    if not args.dry:
        save(s)
    print("[ok] 12 处替换%s" % ("（dry-run）" if args.dry else ""))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
