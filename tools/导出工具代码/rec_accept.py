#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""rec_accept.py —— E8 执行日志（$REC/$RECBATCH/$RECDONE/$RECACK）板端验收

★ 一条铁规矩（上一轮踩过，别再改）：
  **upload 和串口会话必须在同一个进程里连着做**。这块板是原生 USB CDC
  （CDCOnBoot=cdc），会话一关，板子的 RX 会永久卡死（只能重新 upload 或拔插 USB 恢复）。
  所以这个脚本：arduino-cli upload → 等 ready → **一次会话**把 7 个场景全跑完 → 取文件。

用法
----
    # 先烧录（用已经编译好的 esp32\\zone2_nav\\build），再一口气跑完 7 个场景
    python tools\\rec_accept.py --upload

    # 板子已经在跑：只开一次会话跑场景
    python tools\\rec_accept.py

    # 只跑某几个
    python tools\\rec_accept.py --only t1 t3

产物（runs\\rec_accept\\）
------------------------
    session.log          整场串口原始日志（UTF-8）
    t1_rec.jsonl ...     从板子 /sdcard/logs/rec_0NN.jsonl 取回来的真文件
    summary.txt          每个场景的判定 + 关键计数
"""

from __future__ import annotations

import argparse
import re
import subprocess
import sys
import time
from pathlib import Path

import serial

ARDUINO_CLI = r"C:\arduino-cli\arduino-cli.exe"
FQBN = "esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi,PartitionScheme=custom,CDCOnBoot=cdc"
SKETCH = r"D:\robot_vision\esp32\zone2_nav"
BUILD = r"D:\robot_vision\esp32\zone2_nav\build"
OUTDIR = Path(r"D:\robot_vision\runs\rec_accept")

READY = "[ctl] 推理节奏"      # setup 的最后一行

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass


# ---------------------------------------------------------------- 一次会话
class Board:
    """一个串口会话：写命令、收行、按子串等。**全程只开一次**。"""

    def __init__(self, port: str, baud: int, echo: bool = True):
        self.sp = serial.Serial(port, baud, timeout=0.2, write_timeout=5.0)
        try:
            self.sp.dtr = False
            self.sp.rts = False
        except Exception:
            pass
        self.sp.reset_input_buffer()
        self.buf = b""
        self.lines: list[str] = []
        self.echo = echo

    def pump(self, secs: float) -> None:
        end = time.time() + secs
        while time.time() < end:
            try:
                ch = self.sp.read(8192)
            except Exception:
                time.sleep(0.05)
                continue
            if not ch:
                continue
            self.buf += ch
            while b"\n" in self.buf:
                raw, self.buf = self.buf.split(b"\n", 1)
                t = raw.decode("utf-8", errors="replace").rstrip("\r")
                if not t:
                    continue
                self.lines.append(t)
                if self.echo:
                    print(t, flush=True)

    def find(self, mark: int, pat: str, timeout: float) -> int:
        """从 mark 开始找含 pat 的行，返回下标（找不到 -1）。"""
        end = time.time() + timeout
        while True:
            for i in range(mark, len(self.lines)):
                if pat in self.lines[i]:
                    return i
            if time.time() >= end:
                return -1
            self.pump(0.2)

    def cmd(self, s: str, wait: float = 0.35) -> int:
        mark = len(self.lines)
        print(f">>> {s}", flush=True)
        try:
            self.sp.write((s + "\n").encode("utf-8"))
        except Exception as e:
            print(f"[warn] 写串口失败：{e}", flush=True)
        self.pump(wait)
        return mark

    def write_cmd(self, s: str) -> None:
        self.sp.write((s + "\n").encode("utf-8"))

    def wait_ready(self, timeout: float = 45.0) -> bool:
        return self.find(0, READY, timeout) >= 0

    def close(self) -> None:
        self.sp.close()


# ---------------------------------------------------------------- 取文件
def fetch_file(b: Board, path: str, out: Path) -> int:
    """p <path> → HEX 行 → 字节。返回字节数。"""
    mark = b.cmd(f"p {path}", wait=0.1)
    if b.find(mark, "=== BEGIN", 15.0) < 0:
        print(f"[fetch] {path} 没有 BEGIN（文件不存在？）", flush=True)
        return -1
    end = b.find(mark, "=== END", 120.0)
    data = bytearray()
    ok = end if end > 0 else len(b.lines)
    for ln in b.lines[mark:ok]:
        if ln.startswith("HEX "):
            try:
                data += bytes.fromhex(ln[4:].strip())
            except ValueError:
                pass
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_bytes(bytes(data))
    print(f"[fetch] {path} → {out} ({len(data)} B)", flush=True)
    return len(data)


def rec_path_of(b: Board, mark: int) -> str:
    """从 [rec] 开始记录 → <path> 里拿到本轮 rec 文件路径。"""
    i = b.find(mark, "[rec] 开始记录 →", 3.0)
    if i < 0:
        return ""
    m = re.search(r"→ (\S+)（", b.lines[i])
    return m.group(1) if m else ""


def cnt(line: str, key: str) -> int:
    m = re.search(rf"\b{key}=(-?\d+)", line)
    return int(m.group(1)) if m else -1


def stat_rec(b: Board) -> str:
    """发 stat，返回 '[stat] rec got=...' + '[stat] recx ...' 两行拼起来。

    ★ 两组计数分在两行（第一行是验收要求的 7 个字段，第二行是细节），
      所以这里拼一起，后面的 cnt() 才能一次查全。
    """
    mark = b.cmd("stat", wait=0.1)
    i = b.find(mark, "[stat] rec got=", 6.0)
    if i < 0:
        return ""
    j = b.find(mark, "[stat] recx ", 3.0)
    return b.lines[i] + (" " + b.lines[j] if j >= 0 else "")


# ---------------------------------------------------------------- 场景
def new_round(b: Board, hold: bool = True) -> tuple[int, str]:
    """开一轮（新 rec 文件）。hold=True 时把状态机挂起（测试期间不跑车）。"""
    mark = b.cmd("r", wait=0.15)
    if hold:
        b.cmd("hold", wait=0.15)
    i = b.find(mark, "[rec] 开始记录 →", 5.0)
    if i < 0:
        return mark, ""
    m = re.search(r"→ (\S+)（", b.lines[i])
    return mark, (m.group(1) if m else "")


def t1_normal(b: Board, res: list) -> None:
    print("\n===== T1 正常一轮：0..799 共 800 条 + RECBATCH + RECDONE =====", flush=True)
    mark, path = new_round(b)
    b.cmd("rec blast 800", wait=0.2)
    ok = b.find(mark, "$RECACK,800,800,ok", 40.0) >= 0
    b.pump(0.5)
    b.cmd("rec file", wait=1.0)
    s = stat_rec(b)
    b.cmd("rec head 3", wait=1.0)
    n = fetch_file(b, path, OUTDIR / "t1_rec.jsonl") if path else -1
    txt = (OUTDIR / "t1_rec.jsonl").read_text("utf-8") if n > 0 else ""
    got, total, miss, dup = cnt(s, "got"), cnt(s, "total"), cnt(s, "miss"), cnt(s, "dup")
    nlines, ntrue = txt.count(chr(10)), txt.count('"ok":true')
    res.append(("T1 正常800", ok and got == 800 and total == 800 and nlines == 800
                and ntrue == 800,
                f"RECACK ok={ok} stat: got={got} total={total} miss={miss} dup={dup} "
                f"文件 {nlines} 行/{n}B，其中 ok:true {ntrue} 条"))


def t2_gap(b: Board, res: list) -> None:
    print("\n===== T2 缺号：少发 i=500 → bad → 整批重发 → ok =====", flush=True)
    mark, path = new_round(b)
    b.cmd("rec blast gap 800 500", wait=0.2)
    bad = b.find(mark, "$RECACK,799,800,bad", 40.0) >= 0
    b.pump(0.4)
    mark2 = len(b.lines)
    b.cmd("rec blast 800", wait=0.2)          # 电控侧"整批重发"
    ok = b.find(mark2, "$RECACK,800,800,ok", 40.0) >= 0
    b.pump(0.4)
    s = stat_rec(b)
    n_ack = sum(1 for l in b.lines[mark:] if l.startswith("[rec] → $RECACK"))
    n = fetch_file(b, path, OUTDIR / "t2_rec.jsonl") if path else -1
    lines = (OUTDIR / "t2_rec.jsonl").read_text("utf-8").count("\n") if n > 0 else -1
    res.append(("T2 缺号", bad and ok and lines == 800,
                f"第一条 bad={bad} 重发后 ok={ok} 共 {n_ack} 个 RECACK 文件行数={lines} {s}"))


def t3_dup(b: Board, res: list) -> None:
    print("\n===== T3 重复 i：同一批发两遍 → dup 增加、文件仍 800 行、结果 ok =====", flush=True)
    mark, path = new_round(b)
    b.cmd("rec blast dup 800", wait=0.2)
    ok = b.find(mark, "$RECACK,800,800,ok", 60.0) >= 0
    b.pump(0.5)
    s = stat_rec(b)
    n = fetch_file(b, path, OUTDIR / "t3_rec.jsonl") if path else -1
    lines = (OUTDIR / "t3_rec.jsonl").read_text("utf-8").count("\n") if n > 0 else -1
    dup = cnt(s, "dup")
    res.append(("T3 重复i", ok and dup >= 700 and lines == 800,
                f"ok={ok} dup={dup} 文件行数={lines}"))


def t4_badrec(b: Board, res: list) -> None:
    print("\n===== T4 bad 记录：10 条全 bad → 文件里 \"ok\":false，bad 计数=10 =====", flush=True)
    mark, path = new_round(b)
    b.cmd("rec blast bad 20 10", wait=0.2)
    ok = b.find(mark, "$RECACK,20,20,ok", 20.0) >= 0
    b.pump(0.4)
    s = stat_rec(b)
    n = fetch_file(b, path, OUTDIR / "t4_rec.jsonl") if path else -1
    txt = (OUTDIR / "t4_rec.jsonl").read_text("utf-8") if n > 0 else ""
    nfalse = txt.count('"ok":false')
    nlines = txt.count("\n")
    bad = cnt(s, "bad")
    res.append(("T4 bad记录", ok and nfalse == 10 and bad == 10 and nlines == 20,
                f"ok={ok} bad={bad} 文件 {nlines} 行 / \"ok\":false {nfalse} 个"))


def t5_junk(b: Board, res: list) -> None:
    print("\n===== T5 不可解析：$REC,abc,... → 计数、不写卡、不影响后续 =====", flush=True)
    mark, path = new_round(b)
    b.cmd("rec inject $REC,abc,1,F,40,100,ok", wait=0.3)
    b.cmd("rec inject $REC,5,1,X,40,100,ok", wait=0.3)          # cmd 非法
    b.cmd("rec inject $REC,5,1,F,140,100,ok", wait=0.3)         # arg 超范围
    b.cmd("rec inject $REC,5,1,F,40", wait=0.3)                 # 字段数不够
    b.cmd("rec inject $REC,900,1,F,40,100,ok", wait=0.3)        # i 超范围
    b.cmd("rec blast 10", wait=0.2)                             # 之后还能正常收
    ok = b.find(mark, "$RECACK,10,10,ok", 20.0) >= 0
    b.pump(0.4)
    s = stat_rec(b)
    n = fetch_file(b, path, OUTDIR / "t5_rec.jsonl") if path else -1
    txt = (OUTDIR / "t5_rec.jsonl").read_text("utf-8") if n > 0 else ""
    un = cnt(s, "unparsable")
    res.append(("T5 不可解析", ok and un == 5 and txt.count("\n") == 10,
                f"unparsable={un} 之后仍 ok={ok} 文件行数={txt.count(chr(10))}（应为 10，坏行没写卡）"))


def t6_incomplete(b: Board, res: list) -> None:
    print("\n===== T6 RECDONE 后 1 s 不给齐 → 不完整 + 重试用完 → 未确认 =====", flush=True)
    mark, path = new_round(b)
    b.cmd("rec blast gap 800 500", wait=0.2)
    a1 = b.find(mark, "$RECACK,799,800,bad", 40.0) >= 0
    b.pump(0.4)
    m2 = len(b.lines)
    b.cmd("rec blast gap 800 500", wait=0.2)
    a2 = b.find(m2, "$RECACK,799,800,bad", 40.0) >= 0
    b.pump(0.4)
    m3 = len(b.lines)
    b.cmd("rec blast gap 800 500", wait=0.2)
    gaveup = b.find(m3, "标「未确认」", 40.0) >= 0
    b.pump(0.4)
    s = stat_rec(b)
    incomplete = any("不完整 got=799 total=800 缺=1" in l for l in b.lines[mark:])
    retry = cnt(s, "retry")
    n_ack = sum(1 for l in b.lines[mark:] if l.startswith("[rec] → $RECACK"))
    res.append(("T6 不完整", a1 and a2 and gaveup and incomplete and n_ack == 2,
                f"bad×{n_ack} 不完整行={incomplete} 未确认={gaveup} retry={retry}"))


def t7_burst(b: Board, res: list) -> None:
    print("\n===== T7 吞吐：推理期间整批 800 条（挂起 stsTask，只能靠 RX 环） =====", flush=True)
    mark = b.cmd("r", wait=0.15)          # 不 hold：让状态机真的在拍照+推理
    i = b.find(mark, "[rec] 开始记录 →", 5.0)
    path = ""
    if i >= 0:
        m = re.search(r"→ (\S+)（", b.lines[i])
        path = m.group(1) if m else ""
    b.pump(1.0)                            # 让它进 S_INFER（推理 ~1.9 s）
    b.cmd("rec stall 800", wait=0.2)       # 挂起 stsTask 到整批发完 → 全部压在 RX 环里
    ok = b.find(mark, "$RECACK,800,800,ok", 60.0) >= 0
    b.pump(1.0)
    s = stat_rec(b)
    n = fetch_file(b, path, OUTDIR / "t7_rec.jsonl") if path else -1
    lines = (OUTDIR / "t7_rec.jsonl").read_text("utf-8").count("\n") if n > 0 else -1
    got, drops, total = cnt(s, "got"), cnt(s, "drops"), cnt(s, "total")
    res.append(("T7 推理期800", ok and got == 800 and drops == 0 and lines == 800,
                f"ok={ok} got={got} total={total} drops={drops} 文件行数={lines} {s}"))


def t8_params(b: Board, res: list) -> None:
    print("\n===== T8 参数：set recfile / recwait =====", flush=True)
    mark = b.cmd("set recwait 1500", wait=0.5)
    a = b.find(mark, "recwait=1500ms", 3.0) >= 0
    mark = b.cmd("set recfile 0", wait=0.5)
    c = b.find(mark, "recfile=0", 3.0) >= 0
    b.cmd("set recfile 1", wait=0.5)
    b.cmd("set recwait 1000", wait=0.5)
    res.append(("T8 参数", a and c, f"set recwait 1500 生效={a}，set recfile 0 生效={c}（已还原）"))


SCEN = {"t1": t1_normal, "t2": t2_gap, "t3": t3_dup, "t4": t4_badrec,
        "t5": t5_junk, "t6": t6_incomplete, "t7": t7_burst, "t8": t8_params}


def preflight(b: Board, rxbuf: int = 32) -> None:
    """开场：把开机日志里的实际 RX 环大小/记录环打出来，并把参数落到 32 KB。

    ★ 为什么要**看**开机行：`Serial1.setRxBufferSize()` 必须在 begin() 之前生效，
      重启后到底吃了多少只有那行说了算（params.txt 里有 rxbuf 时以它为准）。
    """
    print("\n===== T0 开机自检（RX 环实际大小 / 记录环 / 参数） =====", flush=True)
    boot = list(b.lines)
    for ln in boot:
        if "[uart]" in ln or "[rec] 记录环" in ln or "[rec] 开始记录" in ln:
            print(f"[boot] {ln}", flush=True)
    b.cmd(f"set rxbuf {rxbuf}", wait=0.4)
    b.cmd("set recfile 1", wait=0.4)
    b.cmd("set recwait 1000", wait=0.4)
    fetch_file(b, "/sdcard/zone2/params.txt", OUTDIR / "params_before.txt")
    b.cmd("stat", wait=0.6)


def do_upload(port: str) -> None:
    for attempt in (1, 2):
        print(f"[flash] 烧录（第 {attempt} 次）…", flush=True)
        p = subprocess.run([ARDUINO_CLI, "upload", "--fqbn", FQBN, "-p", port,
                            "--input-dir", BUILD, SKETCH],
                           capture_output=True, text=True, encoding="utf-8",
                           errors="replace")
        if p.returncode == 0:
            print("[flash] OK", flush=True)
            time.sleep(2.0)     # 等 USB CDC 重新枚举
            return
        print((p.stdout or "") + (p.stderr or ""), flush=True)
        time.sleep(4.0)
    raise SystemExit("[flash] 烧录失败（板子可能没进下载模式：按住 BOOT 再点 RESET）")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM4")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--upload", action="store_true", help="先烧录（同一进程里紧接着开会话）")
    ap.add_argument("--only", nargs="*", default=[], help="只跑这些：t1..t8")
    ap.add_argument("--ready-timeout", type=float, default=45.0)
    ap.add_argument("--rxbuf", type=int, default=32, help="preflight 里 set rxbuf <KB>（测 16 KB 时传 16）")
    args = ap.parse_args(argv)

    OUTDIR.mkdir(parents=True, exist_ok=True)

    if args.upload:
        do_upload(args.port)

    b = Board(args.port, args.baud)
    res: list[tuple[str, bool, str]] = []
    try:
        print("[session] 等板子 ready（**ready 之前不写任何字节**）…", flush=True)
        if not b.wait_ready(args.ready_timeout):
            print("[warn] 没等到 ready 标记，仍然继续（可能错过了启动日志）", flush=True)
        b.cmd("tx 0", wait=0.3)            # 关 10 Hz 指令流回显，日志干净点
        b.cmd("rec reset", wait=0.3)
        preflight(b, args.rxbuf)

        todo = args.only or list(SCEN.keys())
        for k in todo:
            if k not in SCEN:
                print(f"[warn] 未知场景 {k}", flush=True)
                continue
            try:
                SCEN[k](b, res)
            except Exception as e:
                print(f"[ERR] {k} 抛异常：{type(e).__name__}: {e}", flush=True)
                res.append((k, False, f"异常 {type(e).__name__}: {e}"))
    finally:
        try:
            b.cmd("stat", wait=0.5)
        except Exception:
            pass
        (OUTDIR / "session.log").write_text("\n".join(b.lines) + "\n", encoding="utf-8")
        b.close()

    print("\n================ 验收结果 ================", flush=True)
    lines = []
    for name, ok, why in res:
        line = f"{'PASS' if ok else 'FAIL'}  {name:12s}  {why}"
        print(line, flush=True)
        lines.append(line)
    (OUTDIR / "summary.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"[out] {OUTDIR}（session.log / summary.txt / t*_rec.jsonl）", flush=True)
    return 0 if all(ok for _, ok, _ in res) else 1


if __name__ == "__main__":
    sys.exit(main())
