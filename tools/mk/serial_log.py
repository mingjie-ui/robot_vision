# -*- coding: utf-8 -*-
"""读 COM4 的日志（只当"串口示波器"，不做编译/烧录）。

★ 两个实测踩过的坑，别再改回去：
 1) 打开 COM4 后必须 `rts=False; dtr=False`：pyserial 默认把 RTS/DTR 拉低，
    对 ESP32-S3 原生 USB CDC 就是 RTS→EN 一直按住复位，板子只吐 158 字节 ROM 头。
 2) 串口 I/O 放在**守护线程**里，主线程到点无条件 `os._exit` —— 实测
    write/flush/close 都有卡死的可能（Windows CDC 驱动），不能指望主流程走到结尾。

用法:
    python serial_log.py --sec 20 --out log.txt
    python serial_log.py --sec 8 --cmd "stat"
    python serial_log.py --sec 25 --send-file cmds.txt --gap 800
    python serial_log.py --sec 40 --send-file cmds.txt --raw uart.bin
"""
import argparse
import os
import sys
import threading
import time

import serial


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM4")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--sec", type=float, default=10.0)
    ap.add_argument("--out", default=None)
    ap.add_argument("--raw", default=None)
    ap.add_argument("--cmd", action="append", default=[])
    ap.add_argument("--send-file", default=None)
    ap.add_argument("--gap", type=int, default=600, help="命令之间间隔 ms")
    ap.add_argument("--boot-wait", type=float, default=3.5, help="开端口后等多久再发第一条命令 s")
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args()

    cmds = list(args.cmd)
    if args.send_file:
        with open(args.send_file, "r", encoding="utf-8") as f:
            cmds += [ln.rstrip("\r\n") for ln in f if ln.strip() and not ln.startswith("#")]

    state = {"n": 0}

    def worker():
        try:
            ser = serial.Serial(args.port, args.baud, timeout=0.05, write_timeout=2.0)
            ser.rts = False
            ser.dtr = False
            ser.reset_input_buffer()
        except Exception as e:  # 端口被占/不存在 → 立刻报出来，不要静默
            sys.stderr.write("[serial_log] OPEN FAIL: %r\n" % (e,))
            sys.stderr.flush()
            return
        out = open(args.out, "wb") if args.out else None
        raw = open(args.raw, "wb") if args.raw else None
        t0 = time.time()
        next_cmd = 0
        t_cmd = t0 + args.boot_wait
        try:
            while time.time() - t0 < args.sec:
                now = time.time()
                if next_cmd < len(cmds) and now >= t_cmd:
                    ser.write(cmds[next_cmd].encode("utf-8") + b"\r\n")
                    ser.flush()
                    if not args.quiet:
                        sys.stdout.write("\n>>> SEND: %s\n" % cmds[next_cmd])
                        sys.stdout.flush()
                    next_cmd += 1
                    t_cmd = now + args.gap / 1000.0
                n = ser.in_waiting
                if n:
                    d = ser.read(n)
                    state["n"] += len(d)
                    for fh in (out, raw):
                        if fh:
                            fh.write(d)
                            fh.flush()
                    if not args.quiet:
                        sys.stdout.write(d.decode("utf-8", "replace"))
                        sys.stdout.flush()
                else:
                    time.sleep(0.01)
        except Exception as e:
            sys.stderr.write("[serial_log] LOOP ERROR: %r\n" % (e,))
        finally:
            for fh in (out, raw):
                if fh:
                    try:
                        fh.close()
                    except Exception:
                        pass
            try:
                ser.close()
            except Exception:
                pass

    th = threading.Thread(target=worker, daemon=True)
    th.start()
    deadline = time.time() + args.sec + 2.0
    while time.time() < deadline and th.is_alive():
        time.sleep(0.05)
    if args.out:
        sys.stderr.write("[serial_log] %d bytes -> %s\n" % (state["n"], args.out))
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(0)


if __name__ == "__main__":
    main()
