#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""_zone2_cmd.py —— 只开一次串口，等板子启动完，再按时序发命令并抓回显

为什么有这个脚本（两个踩过的坑）
--------------------------------
1. **命令必须带换行**：固件用 `Serial.readStringUntil('\\n')`，发 "m" 收不到
   （serial_capture.py 的 --send 不补换行，第一次排查就是这么白等的）。
2. **开串口会复位板子**：这块板是原生 USB CDC（CDCOnBoot=cdc），pyserial 一 open
   就拉 DTR/RTS → S3 收到 USB_UART_CHIP_RESET → 复位、重新枚举、boot 日志刷进来。
   所以不能"打开就发"，必须先等 `[ctl] 倒计时` 这类启动标记出现再发；
   复位窗口里 write 会抛 SerialTimeoutException，要重试。

用法
----
    # 看模型/SD 状态 + stat（等启动完再发）
    python tools\\_zone2_cmd.py --secs 8 --send "0.2:m" "2:stat"

    # 抓 20 秒，第 1 秒发 r 开始、第 3 秒发 plan、第 6 秒发 stat
    python tools\\_zone2_cmd.py --secs 20 --send "1:r" "3:plan" "6:stat" \\
        --grep "No more free space" --out runs\\x.txt

    # 不等启动标记（板子已经在跑、不想复位时用 --no-wait）
    python tools\\_zone2_cmd.py --no-wait --secs 6 --send "0.2:stat"
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import serial

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass

READY_MARK = "[ctl] 倒计时"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM4")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--secs", type=float, default=6.0, help="等到启动标记之后抓多久")
    ap.add_argument("--send", nargs="*", default=[], metavar="SEC:CMD")
    ap.add_argument("--grep", nargs="*", default=[], metavar="SUBSTR",
                    help="丢弃包含这些子串的行（排除 LittleFS 刷屏）")
    ap.add_argument("--out", default="")
    ap.add_argument("--no-newline", action="store_true", help="不发换行（调试用）")
    ap.add_argument("--no-wait", action="store_true", help="不等启动标记，立刻开始")
    ap.add_argument("--ready", default=READY_MARK, help="启动标记（子串）")
    ap.add_argument("--wait-timeout", type=float, default=25.0)
    args = ap.parse_args(argv)

    sends = []
    for spec in args.send:
        if ":" not in spec:
            raise SystemExit(f"--send 格式应为 SEC:CMD，收到 {spec!r}")
        sec, cmd = spec.split(":", 1)
        sends.append((float(sec), cmd.replace("\\n", "\n")))
    sends.sort()

    sp = serial.Serial(args.port, args.baud, timeout=0.2, write_timeout=1.0)
    try:
        sp.dtr = False
        sp.rts = False
    except Exception:
        pass
    sp.reset_input_buffer()

    out_lines: list[str] = []
    raw_buf = b""

    def pump(deadline: float, sink=None) -> str:
        """读到 deadline，逐行打印+收集；返回这段时间收到的文本（用于找标记）。"""
        nonlocal raw_buf
        seen: list[str] = []
        while time.time() < deadline:
            try:
                chunk = sp.read(4096)
            except Exception:
                time.sleep(0.05)
                continue
            if not chunk:
                continue
            raw_buf += chunk
            while b"\n" in raw_buf:
                raw, raw_buf = raw_buf.split(b"\n", 1)
                txt = raw.decode("utf-8", errors="replace").rstrip("\r")
                if not txt:
                    continue
                if any(g in txt for g in args.grep):
                    continue
                seen.append(txt)
                out_lines.append(txt)
                print(txt, flush=True)
                if sink:
                    sink(txt)
        return "\n".join(seen)

    def printer(txt: str) -> None:
        pass  # 打印已经在 pump 里做了，保留参数位

    try:
        # ---- 1) 等启动标记（开串口会把板子复位，boot 日志就是从这里来的）----
        ready_at = time.time()
        if not args.no_wait:
            deadline = time.time() + args.wait_timeout
            got = ""
            while time.time() < deadline:
                got = pump(min(deadline, time.time() + 0.5))
                if args.ready in got or args.ready in raw_buf.decode("utf-8", "replace"):
                    break
            ready_at = time.time()
            if args.ready not in got and args.ready not in raw_buf.decode("utf-8", "replace"):
                print(f"[warn] {args.wait_timeout:.0f}s 内没等到 {args.ready!r}，照常继续", flush=True)

        # ---- 2) 按时间表发命令 ----
        si = 0
        end = ready_at + args.secs
        while time.time() < end:
            el = time.time() - ready_at
            while si < len(sends) and el >= sends[si][0]:
                c = sends[si][1]
                payload = c if args.no_newline else (c + "\n")
                ok = False
                for _try in range(20):
                    try:
                        sp.write(payload.encode("utf-8"))
                        ok = True
                        break
                    except Exception:
                        time.sleep(0.15)
                print(f"[send t={el:.2f}s ok={int(ok)}] {c!r}", flush=True)
                si += 1
            pump(min(end, time.time() + 0.25))
    finally:
        sp.close()

    if args.out:
        p = Path(args.out)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text("\n".join(out_lines) + "\n", encoding="utf-8")
        print(f"[cap] {len(out_lines)} 行 → {p}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
