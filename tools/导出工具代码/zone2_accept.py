#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""zone2_accept.py —— 离散模式（mode 2）板端验收一键跑

为什么要这个脚本（而不是手敲命令）：
  * 这块板是原生 USB CDC，**每次 open 都会把 S3 复位**（DTR/RTS → USB_UART_CHIP_RESET），
    所以每个场景都得「开一次串口 → 等启动标记 → 一次把命令发完 → 抓够时间 → 取文件」，
    中途不能开关串口；
  * 验收要看的是**同一轮**里的 [tx] 指令流 + [plan] 迁移 + run jsonl，必须自己对齐时间轴。

场景（--scenario，可多个；每个场景独立复位一次板子）：
    t1_static   真摄像头，什么都不改：跑一轮，看 S_INFER 期间 10 Hz 是否全是 S
    t2_align    sim 起点(0,300)（蓝区在 24° 外，Δθ≈21°）：验证「转一次 → 再拍 → 确认对准 → 才前进」
    t2b_align2  再叠 `sim turnerr -60`（转向只有标定值 40%）：验证「第 2 张照片再修一次」
    t3_red      只见红不见蓝（sim hide blue）：验证右转 45°
    t4_blind    蓝红都看不见（sim hide both）：验证左转 90°（截 45°）且超限 S_FAIL
    t5_params   set/stat/plan 参数打印与存盘样例（不跑状态机）
    t6_persist  复位后看参数是否从 params.txt 读回（跟在 t5 后面跑）

用法：
    python tools\\zone2_accept.py --scenario t1_static
    python tools\\zone2_accept.py --scenario t2_align t2b_align2 t3_red t4_blind

产物（runs\\zone2_discrete_accept\\）：
    <scenario>.txt          串口原始日志（UTF-8，Python 写文件，硬约束）
    <scenario>.run.jsonl    板子上的 /sdcard/logs/run_001.jsonl（决策证据，含 phase/cum_deg/…）
    <scenario>.cmd.jsonl    板子上的 /sdcard/logs/cmd_001.jsonl（10 Hz 实际发出去的指令）
"""

from __future__ import annotations

import argparse
import re
import time
from pathlib import Path

import serial

OUTDIR = Path(r"D:\robot_vision\runs\zone2_discrete_accept")
READY_MARK = "[ctl] 倒计时"

# 每个场景：(启动后立刻发的命令, 发完 setup 后等多久, 抓多久, 是否取 jsonl)
SCEN = {
    "t1_static": dict(
        setup=["hold", "mode 2", "tx 1"],
        warmup=1.0, secs=34.0, fetch=True,
        note="真摄像头：跑一轮，证明 S_INFER 期间 10 Hz 全是 S"),

    "t2_align": dict(
        setup=["hold", "mode 2", "tx 1", "sim on", "sim reset", "sim pose 0 300"],
        warmup=1.0, secs=44.0, fetch=True,
        note="sim 起点(0,300)：蓝区中心在 24.4° 外 → Δθ≈21° → 应转一次就确认对准再前进"),

    "t2b_align2": dict(
        setup=["hold", "mode 2", "tx 1", "sim on", "sim reset", "sim turnerr -60",
               "sim pose 0 300"],
        warmup=1.0, secs=52.0, fetch=True,
        note="转向只有标定值的 40%（degps 偏低 60%）：第 2 张照片必须再修一次"),

    "t3_red": dict(
        setup=["hold", "mode 2", "tx 1", "sim on", "sim reset", "sim hide blue"],
        warmup=1.0, secs=36.0, fetch=True,
        note="只见红不见蓝：应 RED_ONLY_FIX 右转 45°"),

    "t4_blind": dict(
        setup=["hold", "mode 2", "tx 1", "sim on", "sim reset", "sim hide both"],
        warmup=1.0, secs=44.0, fetch=True,
        note="蓝红都没有：应 BLIND_FIX 左转 90°(截 45°)，2 次后 S_FAIL 停车"),

    "t5_params": dict(
        setup=["hold", "mode 2", "stat", "set pitch 24.5", "set degps 40", "set mmps 640",
               "set lag 170", "set align 10", "set turnarg 52", "set fwdarg 42",
               "set gain 32", "set ytarget 900", "set save", "stat", "plan"],
        warmup=0.5, secs=9.0, fetch=False,
        note="参数 print/存盘样例（stat/plan 输出）"),

    "t6_persist": dict(
        # 只开串口（开串口=复位一次），看启动日志里"参数从文件读回" + stat 打印的值
        setup=["hold", "stat"],
        warmup=0.5, secs=6.0, fetch=False,
        note="重启后参数是否从 /sdcard/zone2/params.txt 读回（t5 存的那套）"),
}


class Board:
    def __init__(self, port: str, baud: int = 115200):
        self.sp = serial.Serial(port, baud, timeout=0.2, write_timeout=1.0)
        try:
            self.sp.dtr = False
            self.sp.rts = False
        except Exception:
            pass
        self.sp.reset_input_buffer()
        self.buf = b""
        self.lines: list[str] = []
        self.hex_data = bytearray()
        self.in_dump = False
        self.dump_done = False
        self.expect = -1

    def close(self):
        try:
            self.sp.close()
        except Exception:
            pass

    def write(self, cmd: str) -> bool:
        for _ in range(20):
            try:
                self.sp.write((cmd + "\n").encode("utf-8"))
                self.sp.flush()
                print(f"  [send] {cmd}", flush=True)
                return True
            except Exception:
                time.sleep(0.15)
        print(f"  [send] FAIL {cmd}", flush=True)
        return False

    def pump(self, secs: float, show: bool = True):
        end = time.time() + secs
        while time.time() < end:
            try:
                chunk = self.sp.read(4096)
            except Exception:
                time.sleep(0.05)
                continue
            if not chunk:
                continue
            self.buf += chunk
            while b"\n" in self.buf:
                raw, self.buf = self.buf.split(b"\n", 1)
                txt = raw.decode("utf-8", errors="replace").rstrip("\r")
                if not txt:
                    continue
                self.lines.append(txt)
                if txt.startswith("=== BEGIN"):
                    self.in_dump = True
                    self.hex_data = bytearray()
                    mm = re.search(r"\((\d+) bytes\)", txt)
                    self.expect = int(mm.group(1)) if mm else -1
                    continue
                if txt.startswith("HEX ") and self.in_dump:
                    try:
                        self.hex_data += bytes.fromhex(txt[4:].strip())
                    except ValueError:
                        pass
                    continue
                if "=== END" in txt and self.in_dump:
                    self.in_dump = False
                    self.dump_done = True
                    continue
                if show:
                    print(txt, flush=True)

    def wait_ready(self, timeout: float = 25.0) -> bool:
        end = time.time() + timeout
        while time.time() < end:
            self.pump(0.4)
            if any(READY_MARK in ln for ln in self.lines[-60:]):
                return True
        return False

    def fetch(self, path: str, out: Path, secs: float = 45.0) -> int:
        """用固件 `p <path>` 的 HEX 协议把文件取回来（带尺寸复核 + 重试）。

        2026-11-25 踩过的坑：dump 期间 10 Hz 回显（[tx]）插进 HEX 行 → 静默丢 96 B 一块。
        固件侧已改成"一行只写一次 + dump 期间关回显"，这里再做一次**尺寸对账**：
        BEGIN 行报了 n 字节，收到的不等于 n 就重取，避免把坏证据写进报告。
        """
        for attempt in range(1, 4):
            self.dump_done = False
            self.hex_data = bytearray()
            self.expect = -1
            self.write(f"p {path}")
            end = time.time() + secs
            while time.time() < end:
                self.pump(0.3, show=False)
                if self.dump_done:
                    break
            got, want = len(self.hex_data), self.expect
            if self.dump_done and (want < 0 or got == want):
                out.parent.mkdir(parents=True, exist_ok=True)
                out.write_bytes(bytes(self.hex_data))
                print(f"  [fetch] {path} → {out.name} {got}/{want} B  (第 {attempt} 次)",
                      flush=True)
                return got
            print(f"  [fetch] {path} 第 {attempt} 次不完整 {got}/{want} B → 重取", flush=True)
            time.sleep(0.4)
        if self.hex_data:
            out.write_bytes(bytes(self.hex_data))
        return 0


def run_scenario(port: str, name: str) -> None:
    cfg = SCEN[name]
    OUTDIR.mkdir(parents=True, exist_ok=True)
    print(f"\n===== 场景 {name}：{cfg['note']} =====", flush=True)
    bd = Board(port)
    try:
        if not bd.wait_ready():
            print("  [warn] 没等到启动标记，仍然继续", flush=True)
        for c in cfg["setup"]:
            bd.write(c)
            bd.pump(0.35)
        bd.pump(cfg["warmup"])
        print("  ---- 敲 r 开始一轮 ----", flush=True)
        bd.write("r")
        bd.pump(cfg["secs"])
        print("  ---- 收尾：plan / stat ----", flush=True)
        bd.write("plan")
        bd.pump(1.6)
        bd.write("stat")
        bd.pump(2.6)
        if cfg["fetch"]:
            # 取文件前后把 10 Hz 回显关掉：dump 期间 [tx] 插进 HEX 行会静默丢字节
            # （固件侧 dumpFile() 也做了保护，这里是双保险）
            bd.write("tx 0")
            bd.pump(0.5)
            for src, suffix in (("/sdcard/logs/run_001.jsonl", "run"),
                                ("/sdcard/logs/cmd_001.jsonl", "cmd")):
                bd.fetch(src, OUTDIR / f"{name}.{suffix}.jsonl")
            bd.write("tx 1")
            bd.pump(0.3)
    finally:
        bd.close()

    log = OUTDIR / f"{name}.txt"
    log.write_text("\n".join(bd.lines) + "\n", encoding="utf-8")
    print(f"  [log] → {log}（{len(bd.lines)} 行）", flush=True)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM4")
    ap.add_argument("--scenario", nargs="+", required=True, choices=sorted(SCEN))
    args = ap.parse_args(argv)
    for name in args.scenario:
        run_scenario(args.port, name)
    print(f"\n[accept] 全部场景跑完 → {OUTDIR}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
