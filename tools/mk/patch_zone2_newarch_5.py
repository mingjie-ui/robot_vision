# -*- coding: utf-8 -*-
"""patch_zone2_newarch_5.py —— 修 [ts] 打印里的"同一个缓冲区复用"bug

问题（自己 review 抓到，编译不报错、日志看着也"有数"）：
    char bphi[20], bx[20], by[20], bpsi[20];
    Serial.printf(..., tsNum(bphi, ...phi), tsNum(bx, ...x), tsNum(by, ...y),
                  tsNum(bpsi, ...psi), ...,
                  tsNum(bphi, ... h750), tsNum(bx, ... h1500), tsNum(by, ... v750), ...)
bphi/bx/by 在同一句里被写了两次，而 C 的**实参求值顺序未定义** → 打印出来的
φ/x/y 有可能变成 h750/h1500/v750 的值（也可能反过来）。这种 bug 不会崩、也不会警告，
但会让"板端 φ/x/y 和 Python 对表"直接对到错位的数据上。
修法：每个字段一个独立缓冲区。
"""
from __future__ import annotations

import argparse
import io
from pathlib import Path

INO = Path(r"D:\robot_vision\esp32\zone2_nav\zone2_nav.ino")

OLD = """  char bphi[20], bx[20], by[20], bpsi[20];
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
"""

NEW = """  // ★ 每个字段一个**独立**缓冲区：C 的实参求值顺序未定义，同一个 buffer 用两次
  //   会打印出错位的数据（第一版就踩了：φ/x/y 被 h750/h1500/v750 覆盖）。
  char b_phi[20], b_x[20], b_y[20], b_psi[20];
  char b_h7[20], b_h15[20], b_v7[20];
  Serial.printf("[ts] %s stage=%s note=%s phi=%s x=%s y=%s psi=%s ysrc=%s xsrc=%s "
                "h750=%s h1500=%s v750=%s tilt750=%+.4f tilt1500=%+.4f uc=%.2f "
                "det=%.1fms solve=%.2fms（%.2fms/帧）\\n",
                (tag && tag[0]) ? tag : "-", out->stage, g_tsDet.note,
                tsNum(b_phi, sizeof(b_phi), out->has_phi, out->phi, 3),
                tsNum(b_x, sizeof(b_x), out->has_x, out->x, 1),
                tsNum(b_y, sizeof(b_y), out->has_y, out->y, 1),
                tsNum(b_psi, sizeof(b_psi), out->has_psi, out->psi, 2),
                out->ysrc, out->xsrc,
                tsNum(b_h7, sizeof(b_h7), g_tsDet.h750.ok, g_tsDet.h750.pos, 2),
                tsNum(b_h15, sizeof(b_h15), g_tsDet.h1500.ok, g_tsDet.h1500.pos, 2),
                tsNum(b_v7, sizeof(b_v7), g_tsDet.v750.ok, g_tsDet.v750.pos, 2),
"""


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry", action="store_true")
    args = ap.parse_args(argv)
    s = io.open(INO, "r", encoding="utf-8", newline="").read().replace("\r\n", "\n")
    if "b_h15" in s:
        print("[skip] 已经打过 newarch_5")
        return 0
    c = s.count(OLD)
    if c != 1:
        raise SystemExit("[FAIL] 锚点命中 %d 次\n---\n%s\n---" % (c, OLD))
    trial = s.replace(OLD, NEW, 1)
    if not args.dry:
        io.open(INO, "w", encoding="utf-8", newline="").write(trial.replace("\n", "\r\n"))
    print("[ok] [ts] 缓冲区分离 -> 行 %d" % (trial[:trial.find(NEW)].count("\n") + 1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
