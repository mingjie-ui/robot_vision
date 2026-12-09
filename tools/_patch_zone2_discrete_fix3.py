#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""_patch_zone2_discrete_fix3.py —— 仿真台加"执行机构标定误差"（百分比）

为什么需要它：
  验收第 2 条要证明「转一次就确认对准」，第 ① 条设计目标要证明「第 2 张照片是
  用来再修一次的」。在仿真台里，如果被控对象和固件用**同一套** degps/mmps 折算，
  一次转向必然精确落在目标角上 —— 第二张永远不需要修，这条要求就没法演示。
  真实底盘一定带标定误差（sim\\report.md：degps 偏低 40% → 每张只消掉 60% 的残差），
  所以加两个百分比旋钮，专门用来"故意把底盘调歪"：

      sim turnerr <pct>   转向角 × (1+pct/100)     —— 模拟 degps 标定误差
      sim drverr  <pct>   直行距离 × (1+pct/100)   —— 模拟 mmps 标定误差

  sim turnerr -60 就是"转向只有标定值的 40%"，此时每次转向只消掉 40% 的残差，
  必须靠第 2、第 3 张照片继续修 —— 这正是要验收的行为。

用法：
    python tools\\_patch_zone2_discrete_fix3.py --check
    python tools\\_patch_zone2_discrete_fix3.py
"""

from __future__ import annotations

import argparse
import shutil
import sys
from pathlib import Path

INO = Path(r"D:\robot_vision\esp32\zone2_nav\zone2_nav.ino")

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass


OLD_1 = r'''  float   turnErrDeg;  // 每次转向的额外误差（模拟"转多了/转少了"）
  uint8_t hide;        // bit0=隐藏蓝区 bit1=隐藏红区
};
static SimPlant g_sim = {false, 0.0f, 0.0f, 0.0f, 0.0f, 0};
'''
NEW_1 = r'''  float   turnErrDeg;  // 每次转向的**固定**额外误差（度）
  float   turnErrPct;  // 转向角的**比例**误差（%）：实际转 (1+pct/100)×指令角 → 模拟 degps 标定偏了
  float   drvErrPct;   // 直行距离的比例误差（%）：模拟 mmps 标定偏了
  uint8_t hide;        // bit0=隐藏蓝区 bit1=隐藏红区
};
static SimPlant g_sim = {false, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0};
'''


OLD_2 = r'''static void simApplyTurn(int cmd, uint32_t durMs) {
  if (!g_sim.on) return;
  const float rate = g_pp.degps * (g_pp.turnarg / 100.0f);               // °/s
  const float deg = rate * ((float)durMs + (float)g_pp.lag) / 1000.0f;   // 场景：停指令后还会多转 lag ms
  g_sim.yawDeg += ((cmd == 2) ? deg : -deg) + g_sim.turnErrDeg;
}
'''
NEW_2 = r'''static void simApplyTurn(int cmd, uint32_t durMs) {
  if (!g_sim.on) return;
  const float rate = g_pp.degps * (g_pp.turnarg / 100.0f);               // °/s
  const float deg = rate * ((float)durMs + (float)g_pp.lag) / 1000.0f;   // 场景：停指令后还会多转 lag ms
  // 比例误差 = 底盘 degps 标定偏了（例如 -60 = 实际只有 40% 转速）→ 转向永远转不够，
  // 只能靠下一张照片继续修，这正是"第 2 张不只是备胎"要演示的场景。
  const float real = deg * (1.0f + g_sim.turnErrPct / 100.0f) + g_sim.turnErrDeg;
  g_sim.yawDeg += (cmd == 2) ? real : -real;
}
'''


OLD_3 = r'''static void simApplyDrive(uint32_t durMs) {
  if (!g_sim.on) return;
  const float rate = g_pp.mmps * (g_pp.fwdarg / 100.0f);                 // mm/s
  const float d = rate * ((float)durMs + (float)g_pp.lag) / 1000.0f;
  const float th = g_sim.yawDeg * DEG2RAD;
  g_sim.yMm += d * cosf(th);
  g_sim.xMm += d * sinf(th);
}
'''
NEW_3 = r'''static void simApplyDrive(uint32_t durMs) {
  if (!g_sim.on) return;
  const float rate = g_pp.mmps * (g_pp.fwdarg / 100.0f);                 // mm/s
  const float d = rate * ((float)durMs + (float)g_pp.lag) / 1000.0f *
                  (1.0f + g_sim.drvErrPct / 100.0f);                     // mmps 标定偏了
  const float th = g_sim.yawDeg * DEG2RAD;
  g_sim.yMm += d * cosf(th);
  g_sim.xMm += d * sinf(th);
}
'''


OLD_4 = r'''static void simPrint() {
  Serial.printf("[sim] %s yaw=%+.1f° y=%.0fmm x=%+.0fmm hide=%d turnErr=%+.1f°"
                "（红区在左 x<0，蓝区在右 x>0）\n",
                g_sim.on ? "ON" : "OFF", (double)g_sim.yawDeg, (double)g_sim.yMm,
                (double)g_sim.xMm, (int)g_sim.hide, (double)g_sim.turnErrDeg);
}
'''
NEW_4 = r'''static void simPrint() {
  Serial.printf("[sim] %s yaw=%+.1f° y=%.0fmm x=%+.0fmm hide=%d turnErr=%+.1f° "
                "turnErrPct=%+.0f%% drvErrPct=%+.0f%%（红区在左 x<0，蓝区在右 x>0）\n",
                g_sim.on ? "ON" : "OFF", (double)g_sim.yawDeg, (double)g_sim.yMm,
                (double)g_sim.xMm, (int)g_sim.hide, (double)g_sim.turnErrDeg,
                (double)g_sim.turnErrPct, (double)g_sim.drvErrPct);
}
'''


OLD_5 = r'''    } else if (a == "reset") {
      g_sim.yawDeg = 0.0f; g_sim.yMm = 0.0f; g_sim.xMm = 0.0f;
      g_sim.turnErrDeg = 0.0f; g_sim.hide = 0;
      simPrint();
'''
NEW_5 = r'''    } else if (a == "reset") {
      g_sim.yawDeg = 0.0f; g_sim.yMm = 0.0f; g_sim.xMm = 0.0f;
      g_sim.turnErrDeg = 0.0f; g_sim.turnErrPct = 0.0f; g_sim.drvErrPct = 0.0f;
      g_sim.hide = 0;
      simPrint();
'''


OLD_6 = r'''    } else if (a.startsWith("err ")) {
      g_sim.turnErrDeg = a.substring(4).toFloat();
      simPrint();
    } else {
      Serial.println("[sim] 用法：sim on|off|reset|show|pose <yaw> <y> [x]|hide <none|blue|red|both>|err <deg>");
    }
'''
NEW_6 = r'''    } else if (a.startsWith("err ")) {
      g_sim.turnErrDeg = a.substring(4).toFloat();
      simPrint();
    } else if (a.startsWith("turnerr ")) {
      // 转向角的比例误差（%）：-60 = 实际只转指令角的 40%（模拟 degps 标定偏低）
      g_sim.turnErrPct = a.substring(8).toFloat();
      simPrint();
    } else if (a.startsWith("drverr ")) {
      // 直行距离的比例误差（%）：-40 = 实际只走指令距离的 60%（模拟 mmps 标定偏低）
      g_sim.drvErrPct = a.substring(7).toFloat();
      simPrint();
    } else {
      Serial.println("[sim] 用法：sim on|off|reset|show|pose <yaw> <y> [x]|"
                     "hide <none|blue|red|both>|err <deg>|turnerr <pct>|drverr <pct>");
    }
'''


REPLACEMENTS = [
    ("sim 结构体加两个百分比", OLD_1, NEW_1),
    ("simApplyTurn 百分比", OLD_2, NEW_2),
    ("simApplyDrive 百分比", OLD_3, NEW_3),
    ("simPrint", OLD_4, NEW_4),
    ("sim reset", OLD_5, NEW_5),
    ("sim 命令 turnerr/drverr", OLD_6, NEW_6),
]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args(argv)

    raw = INO.read_bytes()
    text = raw.decode("utf-8", "strict")
    crlf = text.count("\r\n")
    if crlf and (text.count("\n") - crlf):
        raise SystemExit("[fix3] 混行尾，先统一")
    eol = "\r\n" if crlf else "\n"

    plans = []
    for name, old, new in REPLACEMENTS:
        o = old.replace("\r\n", "\n").replace("\n", eol)
        n = new.replace("\r\n", "\n").replace("\n", eol)
        c = text.count(o)
        if c != 1:
            raise SystemExit(f"[fix3] ✗ {name}：锚点出现 {c} 次（必须恰好 1 次）")
        plans.append((name, o, n))
        print(f"[fix3] ✓ {name}（{len(o)} → {len(n)} 字符）")

    if args.check:
        print("[fix3] --check 通过，未写文件")
        return 0

    out = text
    for _, o, n in plans:
        out = out.replace(o, n, 1)
    bak = INO.with_suffix(".ino.bak_discrete_pre_fix3")
    shutil.copy2(INO, bak)
    print(f"[fix3] 备份 → {bak}")
    INO.write_bytes(out.encode("utf-8"))
    print(f"[fix3] 写入 → {INO}（{len(raw)} → {len(out.encode('utf-8'))} B）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
