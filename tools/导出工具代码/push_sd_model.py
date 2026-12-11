#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""push_sd_model.py —— 把 tflite 写进板子的 SD 卡 `/zone2/model.tflite`（固件 `w` 命令）

为什么需要它（本轮实测的关键发现）
----------------------------------
固件 `TflmInfer::begin()` 会**优先用 SD 上的 `/zone2/model.tflite`**，找不到才退回内置 flash。
所以只要 SD 里躺着一个旧模型，**你怎么替换 `zone2_model_data.cpp` 都不会生效** ——
本轮就踩了：板子一直在跑 SD 上的 B2（`[model] 来源=SD ... crc32=0x236FA081`），
而我以为在测内置的新模型。判据只有启动日志那行 `[model] 来源=`。

协议（和 `tools\\push_model.ps1` 一样，只是改成"只开一次串口 + 等 ready 再写"）：
    host: "w <nbytes>\\n"
    board: "[w] READY <n>"
    host: <n> 个原始字节（这里 1 KB 一块、块间 2 ms）
    board: "[w] 写好 <n> B -> /zone2/model.tflite"

用法
----
    python tools\\push_sd_model.py --model weights\\zone2_site.tflite --reboot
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


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", required=True)
    ap.add_argument("--port", default="COM4")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--chunk", type=int, default=1024)
    ap.add_argument("--gap", type=float, default=0.002)
    ap.add_argument("--reboot", action="store_true")
    ap.add_argument("--boot-wait", type=float, default=25.0)
    args = ap.parse_args(argv)

    data = Path(args.model).read_bytes()
    print(f"[push] {args.model}  {len(data)} B", flush=True)

    sp = serial.Serial(args.port, args.baud, timeout=0.3, write_timeout=30.0)
    try:
        # ---- 等板子就绪（绝不能在启动窗口里写，会把 CDC 接收 FIFO 卡死）----
        buf, t0 = b"", time.time()
        while time.time() - t0 < args.boot_wait:
            d = sp.read(8192)
            if not d:
                continue
            buf += d
            if b"yolo ready" in buf or b"[run]" in buf or b"[idle]" in buf:
                break
        sp.reset_input_buffer()

        sp.write(b"w %d\n" % len(data))
        buf, t0, ready = b"", time.time(), False
        while time.time() - t0 < 30:
            d = sp.read(8192)
            if not d:
                continue
            buf += d
            if b"[w] READY" in buf:
                ready = True
                break
        if not ready:
            print("[push] 没等到 [w] READY：", buf.decode("utf-8", "replace")[-300:])
            return 1

        t1 = time.time()
        sent = 0
        while sent < len(data):
            n = min(args.chunk, len(data) - sent)
            sp.write(data[sent:sent + n])
            sent += n
            time.sleep(args.gap)
            if sent % (args.chunk * 64) == 0:
                print(f"[push] {sent}/{len(data)}  {sent / 1024 / (time.time() - t1 + 1e-6):.0f} KB/s",
                      flush=True)
        sp.flush()
        print(f"[push] 发完 {len(data)} B，用时 {time.time() - t1:.1f}s", flush=True)

        buf, t0 = b"", time.time()
        while time.time() - t0 < 60:
            d = sp.read(8192)
            if not d:
                continue
            buf += d
            if "[w] 写好".encode() in buf or "[w] 写失败".encode() in buf:
                break
        for line in buf.decode("utf-8", "replace").splitlines():
            if line.startswith("[w]"):
                print(line, flush=True)

        if args.reboot:
            sp.write(b"reboot\n")
            print("[push] 已发 reboot", flush=True)
            time.sleep(0.5)
            buf, t0 = b"", time.time()
            while time.time() - t0 < 10:
                d = sp.read(8192)
                if not d:
                    continue
                buf += d
            for line in buf.decode("utf-8", "replace").splitlines():
                if "[model]" in line or "yolo ready" in line or "[sd]" in line:
                    print(line, flush=True)
    finally:
        sp.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
