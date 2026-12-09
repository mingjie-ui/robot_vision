#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""_fix_zone2_rec.py —— 修两个 E8 台的 bug（不改结构，只改两处）

1) 台架生成器 `okv` 写错：badK=0 时把整批都标成了 bad（T1 里 bad=800）
2) recVerifyFile() 在 f.close() 之后才取 f.size() → 永远打印 0 字节
"""
from __future__ import annotations

from pathlib import Path

INO = Path(r"D:\robot_vision\esp32\zone2_nav\zone2_nav.ino")

PAIRS = [
    # 1) okv 取反
    ("      const bool okv = (badK > 0) && (i >= n - badK);   // 末 badK 条标 bad\n",
     "      const bool okv = !((badK > 0) && (i >= n - badK));  // 末 badK 条标 bad，其余 ok\n"),
    # 2) 先取 size 再 close（recVerifyFile）
    ("  f.close();\n  Serial.printf(\"[rec] 文件 %s %u 字节 行数=%lu 坏行=%lu\\n\",\n"
     "                p, (unsigned)f.size(), (unsigned long)lines,\n",
     "  const unsigned fsz = (unsigned)f.size();\n  f.close();\n"
     "  Serial.printf(\"[rec] 文件 %s %u 字节 行数=%lu 坏行=%lu\\n\",\n"
     "                p, fsz, (unsigned long)lines,\n"),
]


def main() -> int:
    raw = INO.read_bytes().decode("utf-8")
    text = raw.replace("\r\n", "\n")
    for old, new in PAIRS:
        n = text.count(old)
        if n != 1:
            raise SystemExit(f"[FATAL] 锚点命中 {n} 次：{old[:60]!r}")
        text = text.replace(old, new, 1)
        print(f"[fix] {old.splitlines()[0][:70]!r} → ok")
    INO.write_bytes(text.replace("\n", "\r\n").encode("utf-8"))
    print("[fix] 已写回", INO)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
