# -*- coding: utf-8 -*-
"""board.py —— 一块板子的"会话驱动器"：先 upload 复位，再一次开串口按时间表发命令抓回显。

为什么必须**先 upload**（2026-12 实测，别省这一步）
---------------------------------------------------
这块板是 ESP32-S3 原生 USB CDC（CDCOnBoot=cdc，`Serial` = HWCDC / USB-Serial-JTAG）。
实测现象：**上一次会话关掉 COM4 之后，主机→板子方向的 bulk OUT 会永久卡死**
（pyserial 抛 SerialTimeoutException('Write timeout')，PowerShell 的 SerialPort.WriteLine
同样卡住，任何 DTR/RTS 组合都救不回来）。只有让 esptool 走一遍
"进下载模式 → 烧完 → 复位"，从 ROM 重新初始化 USB 外设之后，写才恢复。
所以本脚本把 upload 和"发命令"绑在一次操作里：不 upload，就收不到任何命令。

另外两个坑（沿用 tools\\_zone2_cmd.py 的经验）：
  * 命令必须带 `\\n`（固件用 Serial.readStringUntil('\\n')）；
  * 打开串口要**先设 dtr/rts=False 再 open**（tools\\shutter.py 的做法），
    否则 open 那一刻的电平跳变就是一次复位，会撞上启动窗口。

用法
----
    # 烧当前 .ino，然后 stat
    python tools\\mk\\board.py --upload --secs 4 --send "0.5:stat" --out logs\\a.txt

    # 用脚本文件（每行 "秒|命令"，命令里的空格原样保留）
    python tools\\mk\\board.py --upload --secs 40 --script cmds.txt --out logs\\b.txt

    # 不烧，只开会话（板子刚 upload 过、且没人动过串口时才行）
    python tools\\mk\\board.py --secs 4 --send "0.5:stat"
"""
from __future__ import annotations

import argparse
import os
import subprocess
import sys
import time
from pathlib import Path

import serial

FQBN = ("esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi,"
        "PartitionScheme=custom,CDCOnBoot=cdc")
ARDUINO_CLI = r"C:\arduino-cli\arduino-cli.exe"
RV = Path(r"D:\robot_vision")
SKETCH = RV / "esp32" / "zone2_nav"
BUILD = RV / "esp32" / "build_sd_own"

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass


def do_upload() -> bool:
    cmd = [ARDUINO_CLI, "upload", "--fqbn", FQBN, "-p", "COM4",
           "--input-dir", str(BUILD), str(SKETCH)]
    p = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    print("[upload] rc=%d  %s" % (p.returncode, (p.stdout or "").strip().splitlines()[-1:]), flush=True)
    if p.returncode != 0:
        print((p.stdout or "")[-2000:], file=sys.stderr)
        print((p.stderr or "")[-2000:], file=sys.stderr)
    return p.returncode == 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--upload", action="store_true")
    ap.add_argument("--port", default="COM4")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--secs", type=float, default=6.0, help="等到 ready 之后抓多久")
    ap.add_argument("--send", nargs="*", default=[], metavar="SEC:CMD")
    ap.add_argument("--script", default="", help="每行 '秒|命令'")
    ap.add_argument("--out", default="")
    ap.add_argument("--ready", default="[ctl] 推理节奏", help="启动完成标记")
    ap.add_argument("--wait-timeout", type=float, default=30.0)
    ap.add_argument("--no-wait", action="store_true")
    args = ap.parse_args(argv)

    if args.upload:
        if not do_upload():
            return 2
        time.sleep(0.6)

    sends = []
    for spec in args.send:
        sec, cmd = spec.split(":", 1)
        sends.append((float(sec), cmd))
    if args.script:
        for ln in Path(args.script).read_text(encoding="utf-8").splitlines():
            ln = ln.rstrip("\r\n")
            if not ln.strip() or ln.lstrip().startswith("#"):
                continue
            sec, cmd = ln.split("|", 1)
            sends.append((float(sec), cmd))
    sends.sort(key=lambda x: x[0])

    sp = serial.Serial()
    sp.port = args.port
    sp.baudrate = args.baud
    sp.timeout = 0.2
    sp.write_timeout = 3.0
    sp.dtr = False            # 必须先设再 open（见文件头）
    sp.rts = False
    sp.open()
    sp.reset_input_buffer()

    raw = b""
    lines: list[str] = []

    def pump(deadline: float) -> None:
        nonlocal raw
        while time.time() < deadline:
            try:
                chunk = sp.read(4096)
            except Exception:
                time.sleep(0.05)
                continue
            if not chunk:
                continue
            raw += chunk
            while b"\n" in raw:
                one, raw = raw.split(b"\n", 1)
                txt = one.decode("utf-8", "replace").rstrip("\r")
                if not txt:
                    continue
                lines.append(txt)
                print(txt, flush=True)

    try:
        if not args.no_wait:
            deadline = time.time() + args.wait_timeout
            while time.time() < deadline:
                pump(min(deadline, time.time() + 0.5))
                if any(args.ready in l for l in lines[-200:]):
                    break
            if not any(args.ready in l for l in lines[-400:]):
                print("[warn] %.0fs 内没等到 %r，照常继续" % (args.wait_timeout, args.ready),
                      file=sys.stderr, flush=True)
        ready_at = time.time()
        si = 0
        end = ready_at + args.secs
        while time.time() < end:
            el = time.time() - ready_at
            while si < len(sends) and el >= sends[si][0]:
                c = sends[si][1]
                ok = False
                err = ""
                for _ in range(30):
                    try:
                        sp.write((c + "\n").encode("utf-8"))
                        sp.flush()
                        ok = True
                        break
                    except Exception as e:
                        err = repr(e)
                        time.sleep(0.2)
                print("[send t=%.2fs ok=%d%s] %r" % (el, int(ok), ("" if ok else " " + err), c),
                      flush=True)
                si += 1
            pump(min(end, time.time() + 0.25))
    finally:
        try:
            sp.close()
        except Exception:
            pass

    if args.out:
        p = Path(args.out)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text("\n".join(lines) + "\n", encoding="utf-8")
        print("[cap] %d 行 -> %s" % (len(lines), p), file=sys.stderr, flush=True)
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(0)


if __name__ == "__main__":
    raise SystemExit(main())
