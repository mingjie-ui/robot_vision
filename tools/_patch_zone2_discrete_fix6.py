#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""_patch_zone2_discrete_fix6.py —— 修 `p <path>` 取文件时丢字节（HEX 行被打散）

现象（2026-11-25 实测，板端日志文件取回来发现少了整整 96 字节一块）：
    {"t":11055,"f":3,...,"yest":900,"cmd,"aligned":1,...}
    ^^^ 中间少掉的正好是 96 字节 = dumpFile() 一次 f.read() 的长度

根因两条，都在 dumpFile()：
  ① 每个字节都单独 Serial.printf("%02x") —— 一行 96 字节 = 96 次写，
     中间有巨大的窗口被别的任务插进来；
  ② 10 Hz 指令流回显（[tx]，跑在 core 0）此刻还在打，正好插进 HEX 行中间
     → 电脑侧 bytes.fromhex() 失败 → 整块丢掉（而且是静默丢）。
所以这次：
  * 一行只写一次（先在本地拼好 hex 字符串）；
  * dump 期间临时关掉 [tx] 回显，dump 完恢复。

用法：
    python tools\\_patch_zone2_discrete_fix6.py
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


OLD = r'''  if (!f) { Serial.printf("[cmd] 打不开 %s\n", path.c_str()); return; }
  Serial.printf("=== BEGIN %s (%u bytes) ===\n", path.c_str(), (unsigned)f.size());
  uint8_t buf[96];
  while (f.available()) {
    size_t n = f.read(buf, sizeof(buf));
    if (!n) break;
    Serial.print("HEX ");
    for (size_t i = 0; i < n; ++i) Serial.printf("%02x", buf[i]);
    Serial.println();
  }
  Serial.printf("=== END %s ===\n", path.c_str());
  f.close();
}
'''

NEW = r'''  if (!f) { Serial.printf("[cmd] 打不开 %s\n", path.c_str()); return; }
  Serial.printf("=== BEGIN %s (%u bytes) ===\n", path.c_str(), (unsigned)f.size());
  // ★★ 2026-11-25 实测事故：原来每个字节单独 Serial.printf("%02x")，一行 96 字节 = 96 次写，
  //    而 10 Hz 指令流回显（[tx]，跑在 core 0）此刻还在打 → 插进 HEX 行中间 →
  //    电脑侧 bytes.fromhex() 失败 → **静默丢掉整整 96 字节**（取回来的 run_*.jsonl
  //    中间少了一块，JSON 里能看到 "cmd," 后面直接跳字段）。
  //    修法：一行只写一次（本地先拼好），并且 dump 期间临时关掉 [tx] 回显。
  const bool txWasOn = g_txLog;
  g_txLog = false;
  uint8_t buf[96];
  char hex[sizeof(buf) * 2 + 8];
  while (f.available()) {
    size_t n = f.read(buf, sizeof(buf));
    if (!n) break;
    for (size_t i = 0; i < n; ++i) snprintf(hex + i * 2, 3, "%02x", buf[i]);
    hex[n * 2] = 0;
    Serial.printf("HEX %s\n", hex);
  }
  Serial.printf("=== END %s ===\n", path.c_str());
  f.close();
  g_txLog = txWasOn;
}
'''


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args(argv)

    raw = INO.read_bytes()
    text = raw.decode("utf-8", "strict")
    crlf = text.count("\r\n")
    if crlf and (text.count("\n") - crlf):
        raise SystemExit("[fix6] 混行尾，先统一")
    eol = "\r\n" if crlf else "\n"

    o = OLD.replace("\r\n", "\n").replace("\n", eol)
    n = NEW.replace("\r\n", "\n").replace("\n", eol)
    c = text.count(o)
    if c != 1:
        raise SystemExit(f"[fix6] ✗ 锚点出现 {c} 次（必须恰好 1 次）")
    print(f"[fix6] ✓ 锚点唯一（{len(o)} → {len(n)} 字符）")
    if args.check:
        print("[fix6] --check 通过，未写文件")
        return 0

    out = text.replace(o, n, 1)
    bak = INO.with_suffix(".ino.bak_discrete_pre_fix6")
    shutil.copy2(INO, bak)
    print(f"[fix6] 备份 → {bak}")
    INO.write_bytes(out.encode("utf-8"))
    print(f"[fix6] 写入 → {INO}（{len(raw)} → {len(out.encode('utf-8'))} B）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
