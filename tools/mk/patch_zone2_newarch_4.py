# -*- coding: utf-8 -*-
"""patch_zone2_newarch_4.py —— [tx] 回显改成"逐字节打印真正发出去的那一帧"

为什么：协议 v1.1 的 E 帧（一轮最后先 S,0 再 E,0）要给**真实抓包**。
板子只有一根 USB CDC 能看，而真正的下行在 Serial1(UART1) 上，电脑这边没有第二根线。
原来 [tx] 只打印 "S,0"（没有 $CMD 头和 xor），无法证明"最后那一帧是 E,0"。
改成直接打印 body+xor（就是 Serial1.printf 的同一份字节），抓包即可逐字节对表。
"""
from __future__ import annotations

import argparse
import io
from pathlib import Path

INO = Path(r"D:\robot_vision\esp32\zone2_nav\zone2_nav.ino")

OLD = """    if (g_txLog && g_running) {
      const int32_t dtx = (int32_t)(millis() - g_runStartMs);
      Serial.printf("[tx] %ld %s %s,%d\\n", (long)(dtx < 0 ? 0 : dtx),
                    (g_planMode == 2) ? phaseName(g_smPhase) : "CONT", cmdName(c), a);
    }
"""
NEW = """    if (g_txLog && g_running) {
      const int32_t dtx = (int32_t)(millis() - g_runStartMs);
      // ★ 逐字节回显**真正发出去的那一帧**（body + '*' + xor，和 Serial1.printf 同一份字节）。
      //   这样"一轮结束时先 S,0 再 E,0 然后停发"在 USB CDC 上就能直接抓包对表，
      //   不需要额外的 UART 抓包硬件；也顺带让"$CMD 的 xor 算得对不对"可复核。
      Serial.printf("[tx] %ld %s %s*%02X\\n", (long)(dtx < 0 ? 0 : dtx),
                    (g_planMode == 2 || g_planMode == 3) ? phaseName(g_smPhase) : "CONT",
                    body, x);
    }
"""


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry", action="store_true")
    args = ap.parse_args(argv)
    s = io.open(INO, "r", encoding="utf-8", newline="").read().replace("\r\n", "\n")
    if "[tx] %ld %s %s*%02X" in s:
        print("[skip] 已经打过 newarch_4")
        return 0
    c = s.count(OLD)
    if c != 1:
        raise SystemExit("[FAIL] 锚点命中 %d 次\n---\n%s\n---" % (c, OLD))
    trial = s.replace(OLD, NEW, 1)
    if not args.dry:
        io.open(INO, "w", encoding="utf-8", newline="").write(trial.replace("\n", "\r\n"))
    print("[ok] [tx] 逐字节回显 -> 行 %d" % (trial[:trial.find(NEW)].count("\n") + 1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
