#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""_ack_params_dump.py —— upload + 会话绑一起，把板上的 /zone2/params.txt 取回来打印

用途：确认 `set ackmargin / set ackauto` 真的进了 params.txt，开机又能读回来。
（这块板 USB CDC 会话关一次就废，所以必须 upload + 会话在同一次运行里，见 board.py 文件头。）

用法：python tools\\mk\\_ack_params_dump.py [--no-upload]
"""
from __future__ import annotations

import argparse
import importlib.util
import sys
import time
from pathlib import Path

RV = Path(r"D:\robot_vision")

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass


def load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)          # type: ignore[union-attr]
    return mod


def do_upload_wrap(aa) -> bool:
    """板子这块 USB CDC：upload + 会话必须绑在一次运行里（见 board.py 文件头）"""
    return bool(aa.do_upload())


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-upload", action="store_true")
    ap.add_argument("--pre", nargs="*", default=[],
                    help="dump 前先发的命令（例：--pre \"set ackmargin 500\"）")
    args = ap.parse_args(argv)

    aa = load("aa", RV / "tools" / "mk" / "_ack_accept.py")
    if not args.no_upload:
        if not do_upload_wrap(aa):
            return 2
        time.sleep(0.6)

    bd = aa.Board()
    try:
        if not bd.wait_ready():
            print("[warn] 没等到启动标记，仍然继续", flush=True)
        bd.pump(0.5)
        for c in args.pre:
            print("  [send] %s" % c, flush=True)
            bd.write(c)
            bd.pump(0.6)
        bd.write("stat")
        bd.pump(1.2)
        bd.write("tx 0")
        bd.pump(0.3)
        bd.dump_done = False
        bd.hex_data = bytearray()
        bd.expect = -1
        bd.write("p /sdcard/zone2/params.txt")
        end = time.time() + 20
        while time.time() < end and not bd.dump_done:
            bd.pump(0.2, show=False)
        raw = bytes(bd.hex_data)
        print("\n==== /sdcard/zone2/params.txt（%d/%d B）====" % (len(raw), bd.expect), flush=True)
        print(raw.decode("utf-8", "replace"), flush=True)
        lines = [ln for ln in raw.decode("utf-8", "replace").splitlines()
                 if ln.strip() and not ln.lstrip().startswith("#")]
        print("有效参数行 = %d" % len(lines), flush=True)
        print("含 ackmargin : %s" % any(ln.startswith("ackmargin") for ln in lines), flush=True)
        print("含 ackauto   : %s" % any(ln.startswith("ackauto") for ln in lines), flush=True)
    finally:
        bd.close()
        time.sleep(0.2)
    import os
    sys.stdout.flush()
    os._exit(0)


if __name__ == "__main__":
    raise SystemExit(main())
