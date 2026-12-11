#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""_set_conf_thr.py —— 改固件里的蓝类门限（只动 CONF_MIN_BLUE / CONF_MIN 两行）

用法：
    python tools\\_set_conf_thr.py --blue 0.25          # 把 CONF_MIN_BLUE 全改成 0.25
    python tools\\_set_conf_thr.py --blue 0.35 --red 0.45   # 同时指定红类门

为什么用脚本而不是手改：文件里 CONF_MIN_BLUE 出现**两次**（§1 与 §1 后半段的重复定义，
后者生效）。只改一处会出现"以为改了、其实被后面覆盖"的假象，所以这里一次性改全部，
并回显改完的每一行。写文件用 Python + encoding='utf-8'。
"""
from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

INO = Path(r"D:\robot_vision\esp32\zone2_nav\zone2_nav.ino")


def set_macro(src: str, name: str, value: float) -> tuple[str, list[str]]:
    pat = re.compile(rf"(#define\s+{name}\s+)([\d.]+)(f)")
    hits = []

    def repl(m):
        hits.append(f"{m.group(1)}{value}{m.group(3)}")
        return f"{m.group(1)}{value}{m.group(3)}"

    return pat.sub(repl, src), hits


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--blue", type=float, default=None, help="CONF_MIN_BLUE（蓝类门）")
    ap.add_argument("--red", type=float, default=None, help="CONF_MIN（红类/转向门）")
    args = ap.parse_args(argv)
    if args.blue is None and args.red is None:
        raise SystemExit("至少给 --blue 或 --red")

    src = INO.read_text(encoding="utf-8")
    before = src
    if args.blue is not None:
        src, hits = set_macro(src, "CONF_MIN_BLUE", args.blue)
        print(f"[set] CONF_MIN_BLUE -> {args.blue}  改了 {len(hits)} 处")
        for h in hits:
            print("       ", h.strip())
        if not hits:
            raise SystemExit("没找到 CONF_MIN_BLUE 定义")
    if args.red is not None:
        src, hits = set_macro(src, "CONF_MIN", args.red)
        print(f"[set] CONF_MIN -> {args.red}  改了 {len(hits)} 处")
        for h in hits:
            print("       ", h.strip())
    if src != before:
        INO.write_text(src, encoding="utf-8", newline="\n")
    # 回显当前生效值
    for i, ln in enumerate(src.splitlines(), 1):
        if re.match(r"#define\s+(CONF_MIN|CONF_MIN_BLUE|CONF_MIN_ENTER)\s", ln):
            print(f"[now] L{i}: {ln.strip()}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
