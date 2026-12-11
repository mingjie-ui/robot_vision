#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""board_accept.py —— 板端逐图验收（走固件自带的图片上传路径 `u <n>`，和 push_image.ps1 同一协议）

为什么不用 tools\\push_image.ps1 逐张跑
--------------------------------------
push_image.ps1 每次调用都**开关一次串口**，而这块板子（CDCOnBoot=cdc，原生 USB CDC）
在串口打开瞬间会收到一次 DTR/RTS 电平变化 → **ESP32-S3 复位**。复位期间写字节会报
`The semaphore timeout period has expired`（实测：第一张就失败，11 张全空）。
本工具改成**只开一次串口**，在同一个会话里把所有图依次喂完，协议逐字节照抄
push_image.ps1：

    host: "u <nbytes>\\n"
    board: "[u] READY <n>"
    host: <n> 个原始字节，128 字节一块、块间 12 ms
    board: "[u] result n=<k> dec=<ms> infer=<ms>"
           "[u] det <cls> <conf> <x0> <y0> <x1> <y1>"   ← 320x240 像素坐标
           "[u] dec c=... e=... area=... ... cf=..."
           "[u] END"

用法
----
    python tools\\board_accept.py --out runs\\board_accept_new_A.txt \\
        --images runs\\camera_proof.jpg runs\\infer_test.jpg ...

输出
----
    * 屏幕上逐图打印
    * --out 写一份原始日志（Python 写文件，encoding='utf-8'，硬约束）
    * --json 写一份结构化结果（给报告/对照表用）
"""

from __future__ import annotations

import argparse
import json
import re
import sys
import time
from pathlib import Path

import serial

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass

CLS = {0: "blue", 1: "red"}
DET_RE = re.compile(rb"\[u\] det (\d) ([\d.]+) (-?[\d.]+) (-?[\d.]+) (-?[\d.]+) (-?[\d.]+)")
RES_RE = re.compile(rb"\[u\] result n=(\d+) dec=(\d+)ms infer=(\d+)ms")
DEC_RE = re.compile(rb"\[u\] dec c=(\S+) e=([+\-][\d.]+) area=([\d.]+) top=([\d.]+) "
                    rb"btm=([\d.]+) yest=([+\-][\d.]+) cf=([\d.]+)")


def wait_ready(sp, deadline_s: float) -> bool:
    """等板子把 yolo 初始化完（看到 [infer] yolo ready 或 [infer] 首次推理即可）。"""
    t0 = time.time()
    buf = b""
    while time.time() - t0 < deadline_s:
        chunk = sp.read(4096)
        if not chunk:
            continue
        buf += chunk
        if b"yolo ready" in buf or b"[run]" in buf or b"[idle]" in buf:
            return True
    return False


def push_one(sp, path: Path, timeout_s: float = 90.0):
    """喂一张 320x240 JPEG，返回 (dets, result, dec, raw_lines)。"""
    data = path.read_bytes()
    sp.reset_input_buffer()
    sp.write(b"u %d\n" % len(data))

    # ---- 等 READY ----
    buf = b""
    t0 = time.time()
    ready = False
    while time.time() - t0 < 30.0:
        chunk = sp.read(4096)
        if not chunk:
            continue
        buf += chunk
        if b"[u] READY" in buf:
            ready = True
            break
        if b"[u] " in buf and (b"abort" in buf or b"END" in buf):
            break
    lines = [l for l in buf.decode("utf-8", "replace").splitlines() if l.startswith("[u]")]
    if not ready:
        return None, None, None, lines + ["[!] 没有等到 READY"]

    # ---- 推字节（和 push_image.ps1 一致：128 字节 / 12 ms）----
    chunk = 128
    for i in range(0, len(data), chunk):
        sp.write(data[i:i + chunk])
        time.sleep(0.012)
    sp.flush()

    # ---- 收结果 ----
    buf = b""
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        ch = sp.read(4096)
        if not ch:
            continue
        buf += ch
        if b"[u] END" in buf:
            break
    txt = buf.decode("utf-8", "replace")
    dets, res, dec = [], None, None
    for ln in txt.splitlines():
        if not ln.startswith("[u]"):
            continue
        lines.append(ln)
        m = DET_RE.match(ln.encode("utf-8", "replace"))
        if m:
            dets.append(dict(cls=int(m.group(1)), conf=float(m.group(2)),
                             box=[float(m.group(i)) for i in range(3, 7)]))
        m = RES_RE.match(ln.encode("utf-8", "replace"))
        if m:
            res = dict(n=int(m.group(1)), dec_ms=int(m.group(2)), infer_ms=int(m.group(3)))
        m = DEC_RE.match(ln.encode("utf-8", "replace"))
        if m:
            dec = dict(cmd=m.group(1).decode(), e=float(m.group(2)), area=float(m.group(3)),
                       top=float(m.group(4)), btm=float(m.group(5)), yest=float(m.group(6)),
                       cf=float(m.group(7)))
    return dets, res, dec, lines


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM4")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--images", nargs="+", required=True)
    ap.add_argument("--out", default="")
    ap.add_argument("--json", default="")
    ap.add_argument("--tag", default="")
    ap.add_argument("--boot-wait", type=float, default=25.0)
    args = ap.parse_args(argv)

    paths = [Path(p) for p in args.images]
    for p in paths:
        if not p.exists():
            raise SystemExit(f"图不存在：{p}")

    # 先用一次开会话把板子从复位里等出来：DTR 拉低避免反复复位
    sp = serial.Serial(args.port, args.baud, timeout=0.3, write_timeout=8.0)
    try:
        sp.dtr = False
        sp.rts = False
    except Exception:
        pass
    log: list[str] = [f"# board_accept tag={args.tag} port={args.port} "
                      f"{time.strftime('%Y-%m-%d %H:%M:%S')}"]
    rows = []
    try:
        if not wait_ready(sp, args.boot_wait):
            print("[warn] 没看到 yolo ready，仍然继续尝试")
        for p in paths:
            dets, res, dec, lines = push_one(sp, p)
            log += [f"=== {p.name} ==="] + lines + [""]
            rec = dict(image=p.name, dets=dets or [], result=res, dec=dec)
            rows.append(rec)
            if dets is None:
                print(f"[{p.name}] 失败：{lines}")
                continue
            # 只保留置信度最高的每类
            best = {}
            for d in dets:
                k = CLS[d["cls"]]
                if k not in best or d["conf"] > best[k]["conf"]:
                    best[k] = d
            rec["best"] = {k: round(v["conf"], 3) for k, v in best.items()}
            rec["best_box"] = {k: [round(x, 1) for x in v["box"]] for k, v in best.items()}
            s = " ".join(f"{k}={v['conf']:.3f}" for k, v in best.items()) or "无框"
            print(f"[{p.name:22s}] n={res['n'] if res else '?'} {s}"
                  f"{('  cf=' + str(dec['cf'])) if dec else ''}", flush=True)
            time.sleep(0.35)
    finally:
        sp.close()

    if args.out:
        Path(args.out).write_text("\n".join(log) + "\n", encoding="utf-8")
        print(f"[out] {args.out}")
    if args.json:
        Path(args.json).write_text(json.dumps(rows, ensure_ascii=False, indent=2),
                                   encoding="utf-8")
        print(f"[json] {args.json}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
