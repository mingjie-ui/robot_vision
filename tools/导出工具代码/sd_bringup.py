#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""sd_bringup.py —— SD 换模型链路的"一键验收"：刷固件 → 等 ready → 看 [model] → 跑推理

为什么需要它（两个实测踩过的坑）
------------------------------------------------------------------
1. **启动窗口里往串口写字节，会把板子的 RX 永久卡死**（只能重新 upload 或拔插 USB 恢复）。
   所以本脚本的铁律是：**打开串口后先只读**，必须看到 `[infer] yolo ready`（或 `[idle]`
   说明已经过了初始化）才允许写第一个字节；`--ready-timeout` 用完还没看到就报错退出。
2. 这块板子是原生 USB CDC（`CDCOnBoot=cdc`），跑完 upload 再打开串口时，启动日志的
   前几行早就发完了（没人读 = 丢弃）。所以 `--flash` 之后**先等 ready，再发一条
   `reboot`**，第二条日志才是完整的、从 `=== zone2_nav 启动 ===` 开始的启动日志。

`[model]` 日志的判读
--------------------
    成功：  [sd] 挂载成功 32 ms  cardType=SDHC  容量=15000 MB  CLK=39 CMD=38 D0=40（1 线）
            [model] 从 SD 读到 2897904 B（读 612 ms，4.73 MB/s；总计 645 ms）
            [model] 来源=SD  文件名=/zone2/model.tflite  大小=2897904 B  crc32=0xA09154E5（31ms）
    失败：  [sd] 挂载失败：阶段=2（begin 失败（卡没插/接触不良/非FAT32/供电））...
            [model] SD 不可用（阶段 2：...）→ 用内置模型
            [model] 来源=内置flash  文件名=zone2_model_data.cpp  大小=2897904 B  crc32=0x7123DD44

**A 套和 B 套大小完全一样（2,897,904 B），只有 crc32 能证明真的换上了**：
    A vivid = 0xA09154E5   B gray = 0x7123DD44（= 内置 flash 里那份）
本脚本会自动拿 `--push` 的文件算 zlib.crc32 和板子报的 crc32 对账。

用法
----
    # 1) 只刷固件 + 看启动日志（会自己 reboot 一次拿完整日志）
    python tools\\sd_bringup.py --flash --out runs\\sd_boot.txt

    # 2) 现场换 A 套 → 跑两张图 → 换 B 套 → 再跑两张图（一次会话跑完，不反复开关串口）
    python tools\\sd_bringup.py ^
        --step push:weights\\zone2_A_vivid.tflite ^
        --step image:runs\\live2.jpg --step image:runs\\yolo_now.jpg ^
        --step push:weights\\zone2_B_gray.tflite ^
        --step image:runs\\live2.jpg --step image:runs\\yolo_now.jpg ^
        --out runs\\sd_ab.txt --json runs\\sd_ab.json

    # 3) 只看当前状态（等价于串口敲 m）
    python tools\\sd_bringup.py --step status

`--step` 的类型
--------------
    push:<本地 tflite>   经 `w <n>` 协议写进 SD 的 /zone2/model.tflite，然后自动 reboot 生效
    image:<本地 jpg>     经 `u <n>` 协议喂一张 320x240 JPEG，解析 [u] det / [u] dec
    status               发 m，打印模型来源/大小/crc32 + SD 挂载状态
    reboot               发 reboot（换完模型生效）
    wait:<秒>            单纯等一会儿（读日志）
"""

from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
import time
import zlib
from pathlib import Path

import serial

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass

FQBN = "esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi,PartitionScheme=custom,CDCOnBoot=cdc"
ARDUINO_CLI = r"C:\arduino-cli\arduino-cli.exe"
SKETCH = "esp32\\zone2_nav"
# 用**独立输出目录**，别踩 esp32\build_zone2（那个目录和产物在团队里是共用的，
# 另一路并行做板端验收时会被旧产物污染）。注意：arduino-cli 的 sketch 缓存是按
# (FQBN + sketch 路径) 算的，换输出目录**不会**换缓存 —— 所以同一时刻只让一个人编译。
OUTPUT_DIR = "esp32\\build_sd_own"

CLS = {0: "blue", 1: "red"}
DET_RE = re.compile(r"\[u\] det (\d) ([\d.]+) (-?[\d.]+) (-?[\d.]+) (-?[\d.]+) (-?[\d.]+)")
RES_RE = re.compile(r"\[u\] result n=(\d+) dec=(\d+)ms infer=(\d+)ms")
DEC_RE = re.compile(r"\[u\] dec c=(\S+) e=([+\-][\d.]+) area=([\d.]+) top=([\d.]+) "
                    r"btm=([\d.]+) yest=([+\-][\d.]+) cf=([\d.]+)")
MODEL_RE = re.compile(r"\[model\] 来源=(\S+)\s+文件名=(\S+)\s+大小=(\d+) B\s+crc32=0x([0-9A-Fa-f]{8})")
# "初始化已经跑完、可以安全写串口"的证据。
# 只看 yolo ready 太脆：upload 之后再去开串口，那行可能早就发完了（没人读 = 丢弃）。
# [idle]/[run] 只会在 setup 尾部之后出现，和 board_accept.py 用的是同一套判据。
READY_MARKS = (b"yolo ready", b"[idle]", b"[run]")


def is_ready(buf: bytes) -> bool:
    return any(mk in buf for mk in READY_MARKS)


# ---------------------------------------------------------------- 串口小工具
class Board:
    """一个串口会话。所有写操作都必须先过 wait_ready()。"""

    def __init__(self, port: str, baud: int, ready_timeout: float, log: list[str],
                 echo: bool = True):
        self.log = log
        self.echo = echo
        self.sp = serial.Serial(port, baud, timeout=0.3, write_timeout=10.0)
        # 拉低 DTR/RTS：不让"打开串口"这一次电平变化变成一次复位
        try:
            self.sp.dtr = False
            self.sp.rts = False
        except Exception:
            pass
        self.ready = False
        self.ready_seen = ""
        self.ready_timeout = ready_timeout
        self._lbuf = b""          # read_line() 的行缓冲

    def read_line(self, timeout: float = 15.0) -> str | None:
        """读一行（到 \\n 为止）。超时返回 None。`w` 协议的逐块 ACK 靠它。"""
        t0 = time.time()
        while b"\n" not in self._lbuf:
            if time.time() - t0 > timeout:
                return None
            chunk = self.sp.read(4096)
            if chunk:
                self._lbuf += chunk
        line, _, self._lbuf = self._lbuf.partition(b"\n")
        txt = line.decode("utf-8", "replace").rstrip("\r")
        if txt.strip():
            self.log.append(txt)
            if self.echo:
                print(txt, flush=True)
        return txt

    # ---- 读 ----
    def read_for(self, seconds: float, until: bytes | None = None,
                 max_seconds: float | None = None) -> str:
        """读 seconds 秒（或直到 until 出现 / max_seconds 到）。返回这段文本。"""
        t0 = time.time()
        buf = b""
        while True:
            el = time.time() - t0
            if el >= seconds:
                break
            if max_seconds is not None and el >= max_seconds:
                break
            chunk = self.sp.read(4096)
            if not chunk:
                continue
            buf += chunk
            if until is not None and until in buf:
                break
        txt = buf.decode("utf-8", "replace")
        self._dump(txt)
        return txt

    def read_until(self, until: bytes, timeout: float, what: str = "") -> str:
        t0 = time.time()
        buf = b""
        while time.time() - t0 < timeout:
            chunk = self.sp.read(4096)
            if not chunk:
                continue
            buf += chunk
            if until in buf:
                break
        txt = buf.decode("utf-8", "replace")
        self._dump(txt)
        if until not in buf:
            raise TimeoutError(f"等 {until!r}{('（' + what + '）') if what else ''} 超时 {timeout}s")
        return txt

    def _dump(self, txt: str) -> None:
        for line in txt.splitlines():
            if not line.strip():
                continue
            self.log.append(line)
            if self.echo:
                print(line, flush=True)

    def read_until_any(self, tokens: list[bytes], timeout: float, what: str = "") -> str:
        """等到 tokens 里任意一个出现（不同固件版本的完成标记可能不同）。"""
        t0 = time.time()
        buf = b""
        while time.time() - t0 < timeout:
            chunk = self.sp.read(4096)
            if not chunk:
                continue
            buf += chunk
            if any(t in buf for t in tokens):
                break
        txt = buf.decode("utf-8", "replace")
        self._dump(txt)
        if not any(t in buf for t in tokens):
            raise TimeoutError(f"等 {tokens!r}{('（' + what + '）') if what else ''} 超时 {timeout}s")
        return txt

    # ---- 等 ready（**写任何字节之前必须过这一关**）----
    def wait_ready(self) -> bool:
        if self.ready:
            return True
        t0 = time.time()
        buf = b""
        while time.time() - t0 < self.ready_timeout:
            chunk = self.sp.read(4096)
            if not chunk:
                continue
            buf += chunk
            if is_ready(buf):
                txt = buf.decode("utf-8", "replace")
                self._dump(txt)
                self.ready = True
                return True
        txt = buf.decode("utf-8", "replace")
        self._dump(txt)
        return False

    # ---- 写 ----
    def send(self, text: str) -> None:
        if not self.ready:
            raise RuntimeError("铁律：没看到 [infer] yolo ready 之前不许往串口写字节")
        self.sp.write(text.encode("ascii"))
        self.sp.flush()

    def close(self) -> None:
        try:
            self.sp.close()
        except Exception:
            pass


# ---------------------------------------------------------------- 各步骤
def step_status(b: Board) -> None:
    b.send("m\n")
    b.read_until("[model] SD挂载=".encode("utf-8"), timeout=10.0, what="模型状态")
    b.read_for(0.4)


def step_reboot(b: Board) -> None:
    b.send("reboot\n")
    time.sleep(0.4)
    b.ready = False
    b.read_until("=== zone2_nav 启动".encode("utf-8"), timeout=20.0, what="重启后的启动日志")
    if not b.wait_ready():
        raise TimeoutError("reboot 后没等到 yolo ready")


def _push_once(b: Board, data: bytes, ack_timeout: float = 15.0) -> dict:
    """走固件 `w` 协议 v2（逐块 ACK）：主机发一块 → 等 `[w] A <累计>` → 再发下一块。
    这样**不需要任何速率猜测**：板子没确认，主机就不发，永远不会撑爆 CDC 的接收队列。"""
    b.sp.reset_input_buffer()
    b._lbuf = b""
    b.send(f"w {len(data)}\n")

    # ---- 等 READY，顺便拿到固件报的块大小 ----
    blk = 4096
    t0 = time.time()
    while time.time() - t0 < 20.0:
        line = b.read_line(timeout=5.0)
        if line is None:
            continue
        if line.startswith("[w] FAIL"):
            raise RuntimeError(f"板子拒绝：{line}")
        m = re.search(r"\[w\] READY (\d+)(?:\s+block=(\d+))?", line)
        if m:
            if int(m.group(1)) != len(data):
                raise RuntimeError(f"板子收到的长度 {m.group(1)} != {len(data)}")
            if m.group(2):
                blk = max(256, min(int(m.group(2)), 65536))
            break
    else:
        raise TimeoutError("等 [w] READY 超时")

    print(f"[push] READY 收到，块大小 {blk} B，共 {-(-len(data)//blk)} 块", flush=True)

    got, t_start = 0, time.time()
    while got < len(data):
        part = data[got:got + blk]
        expect = got + len(part)
        b.sp.write(part)
        b.sp.flush()
        deadline = time.time() + ack_timeout
        while True:
            line = b.read_line(timeout=max(0.1, deadline - time.time()))
            if line is None:
                raise TimeoutError(f"等 [w] A {expect} 超时（已确认 {got}/{len(data)} B）")
            if line.startswith("[w] FAIL"):
                raise RuntimeError(f"板子报错：{line}")
            m = re.match(r"\[w\] A (\d+)\s*$", line.strip())
            if m:
                if int(m.group(1)) != expect:
                    raise RuntimeError(f"ACK 不符：板子 {m.group(1)} 期望 {expect}")
                break
        got = expect
        if got % (blk * 64) == 0 or got == len(data):
            dt = max(1e-6, time.time() - t_start)      # 小块/快卡时 dt 可能为 0，别除零
            print(f"[push] {got}/{len(data)} B  {got/1024/dt:.0f} KB/s", flush=True)

    # ---- 等最终 OK / FAIL（含板端 crc32）----
    deadline = time.time() + 60.0
    while time.time() < deadline:
        line = b.read_line(timeout=max(0.1, deadline - time.time()))
        if line is None:
            break
        if line.startswith("[w] OK"):
            m = re.search(r"size=(\d+).*crc32=0x([0-9A-Fa-f]{8})", line)
            if not m:
                raise RuntimeError(f"[w] OK 行格式不认识：{line}")
            return dict(size=int(m.group(1)), board_crc=f"0x{m.group(2).upper()}",
                        seconds=round(time.time() - t_start, 1))
        if line.startswith("[w] FAIL"):
            raise RuntimeError(f"板子报错：{line}")
    raise TimeoutError("等 [w] OK 超时（数据发完但没等到完成确认）")


def step_push(b: Board, path: Path, attempts: int = 3, ack_timeout: float = 15.0) -> dict:
    """把本地 tflite 推进 SD 的 /zone2/model.tflite，并和板端 crc32 对账。

    固件侧协议见 zone2_nav.ino §8.1（2026-11-24 修好）：逐块 ACK + 3 s 空闲超时 +
    收完自算 crc32。失败会自动重试（最多 attempts 次）——因为一次失败就把人卡住
    是最坏的体验，而板子侧失败时会删掉半截文件、自己回到命令循环，重试是安全的。
    """
    data = path.read_bytes()
    if len(data) < 1024:
        raise SystemExit(f"文件太小，不像 tflite：{path}")
    if data[4:8] != b"TFL3":
        raise SystemExit(f"不是 tflite（偏移 4 不是 TFL3）：{path}")
    pc_crc = zlib.crc32(data) & 0xFFFFFFFF
    want_crc = f"0x{pc_crc:08X}"
    print(f"[push] {path.name}  {len(data)} B  PC crc32={want_crc}", flush=True)

    last_err: Exception | None = None
    for attempt in range(1, attempts + 1):
        try:
            res = _push_once(b, data, ack_timeout)
        except (TimeoutError, RuntimeError) as e:
            last_err = e
            print(f"[push] 第 {attempt}/{attempts} 次失败：{e}", flush=True)
            if attempt < attempts:
                time.sleep(1.0)          # 给固件把 FAIL 打完、回到命令循环
                b.ready = True
            continue
        ok = (res["size"] == len(data)) and (res["board_crc"] == want_crc)
        print(f"[push] 板端 size={res['size']} crc32={res['board_crc']} "
              f"（{res['seconds']}s）→ {'crc 一致 ✓' if ok else 'crc 不一致 ✗'}", flush=True)
        if not ok:
            raise SystemExit(f"crc/大小对不上：PC {want_crc}/{len(data)} vs "
                             f"板端 {res['board_crc']}/{res['size']}")
        return dict(file=path.name, bytes=len(data), pc_crc=want_crc,
                    board_crc=res["board_crc"], board_size=res["size"], ok=True)

    raise SystemExit(f"push 失败 {attempts} 次，最后错误：{last_err}"
                     f"（提示：看固件日志里的 [w] FAIL 原因）")



def step_image(b: Board, path: Path, timeout_s: float = 120.0) -> dict:
    data = path.read_bytes()
    b.sp.reset_input_buffer()
    b.send(f"u {len(data)}\n")
    b.read_until(b"[u] READY", timeout=30.0, what="喂图模式")
    for i in range(0, len(data), 128):
        b.sp.write(data[i:i + 128])
        time.sleep(0.012)
    b.sp.flush()
    txt = b.read_until(b"[u] END", timeout=timeout_s, what="推理结果")

    dets, res, dec = [], None, None
    for line in txt.splitlines():
        if not line.startswith("[u]"):
            continue
        m = DET_RE.match(line)
        if m:
            dets.append(dict(cls=int(m.group(1)), conf=float(m.group(2)),
                             box=[float(m.group(i)) for i in range(3, 7)]))
            continue
        m = RES_RE.match(line)
        if m:
            res = dict(n=int(m.group(1)), dec_ms=int(m.group(2)), infer_ms=int(m.group(3)))
            continue
        m = DEC_RE.match(line)
        if m:
            dec = dict(cmd=m.group(1), e=float(m.group(2)), area=float(m.group(3)),
                       top=float(m.group(4)), btm=float(m.group(5)),
                       yest=float(m.group(6)), cf=float(m.group(7)))
    best = {}
    for d in dets:
        k = CLS.get(d["cls"], str(d["cls"]))
        if k not in best or d["conf"] > best[k]["conf"]:
            best[k] = d
    rec = dict(image=path.name, result=res, dec=dec, dets=dets,
               best={k: round(v["conf"], 3) for k, v in best.items()})
    s = " ".join(f"{k}={v['conf']:.3f}" for k, v in best.items()) or "无框"
    print(f"[img] {path.name:22s} n={res['n'] if res else '?'} {s}"
          f"{('  cf=' + str(dec['cf'])) if dec else ''}", flush=True)
    return rec


def parse_model_line(log: list[str]) -> dict:
    """从日志里抽出最后一条 [model] 来源= 行 + [sd] 挂载行。"""
    out: dict = {}
    for line in log:
        m = MODEL_RE.search(line)
        if m:
            out["source"] = m.group(1)
            out["file"] = m.group(2)
            out["bytes"] = int(m.group(3))
            out["crc32"] = "0x" + m.group(4).upper()
        if line.startswith("[sd] 挂载成功"):
            out["sd_mount"] = line
        if line.startswith("[sd] 挂载失败"):
            out["sd_fail"] = line
        if line.startswith("[model] 从 SD 读到"):
            out["sd_read"] = line
        if "[infer] yolo ready" in line:
            out["ready"] = line
        if "arena 选中" in line:
            out["arena"] = line
        if line.startswith("[infer] 首次推理"):
            out["first_infer"] = line
    return out


# ---------------------------------------------------------------- 刷固件
def do_flash() -> None:
    for attempt in (1, 2):
        print(f"[flash] 编译（第 {attempt} 次）...", flush=True)
        p = subprocess.run([ARDUINO_CLI, "compile", "--fqbn", FQBN,
                            "--output-dir", OUTPUT_DIR, SKETCH],
                           capture_output=True, text=True, encoding="utf-8", errors="replace")
        tail = (p.stdout or "") + (p.stderr or "")
        if p.returncode == 0:
            for line in tail.splitlines():
                if "Sketch uses" in line or "Global variables" in line:
                    print("[flash] " + line.strip(), flush=True)
            break
        print(tail[-2000:], flush=True)
        if attempt == 1:
            print("[flash] 编译失败，按硬约束重试一次（杀软扫工具链，几秒后恢复）", flush=True)
            time.sleep(4)
        else:
            raise SystemExit("编译两次都失败")
    print("[flash] 烧录 ...", flush=True)
    p = subprocess.run([ARDUINO_CLI, "upload", "--fqbn", FQBN, "-p", "COM4",
                        "--input-dir", OUTPUT_DIR, SKETCH],
                       capture_output=True, text=True, encoding="utf-8", errors="replace")
    if p.returncode != 0:
        print((p.stdout or "") + (p.stderr or ""), flush=True)
        raise SystemExit("烧录失败")
    print("[flash] OK", flush=True)
    time.sleep(1.5)     # 等 USB CDC 重新枚举（马上开会话容易 PermissionError）


# ---------------------------------------------------------------- main
def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM4")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--flash", action="store_true", help="先编译+烧录（FQBN 写死在脚本里）")
    ap.add_argument("--step", action="append", default=[], metavar="TYPE:ARG",
                    help="push:<tflite> / image:<jpg> / status / reboot / wait:<sec>"
                         "（可重复写多次，按顺序执行）")
    ap.add_argument("--ready-timeout", type=float, default=40.0,
                    help="等 [infer] yolo ready 的上限（模型从 SD 加载慢，给足）")
    ap.add_argument("--boot-log", action="store_true", default=True,
                    help="启动后先读一段、再 reboot 拿完整启动日志（默认开）")
    ap.add_argument("--no-boot-log", dest="boot_log", action="store_false")
    ap.add_argument("--out", default="")
    ap.add_argument("--json", default="")
    args = ap.parse_args(argv)

    log: list[str] = [f"# sd_bringup {time.strftime('%Y-%m-%d %H:%M:%S')} "
                      f"port={args.port} fqbn={FQBN}"]

    if args.flash:
        do_flash()

    steps: list[tuple[str, str]] = []
    for s in args.step:
        typ, _, arg = s.partition(":")
        steps.append((typ.strip().lower(), arg.strip()))

    rows = []
    b = Board(args.port, args.baud, args.ready_timeout, log)
    try:
        # ---- 铁律：先只读，等 ready ----
        if not b.wait_ready():
            print("[warn] 没等到 [infer] yolo ready；为了不把 RX 打挂，本脚本到此为止。",
                  flush=True)
            print("       板子可能还在初始化，或者刚才被别的东西写过串口。"
                  "重新 upload 一次再跑本脚本。", flush=True)
            return 2
        print("[ok] 已经看到 [infer] yolo ready，可以安全写串口了", flush=True)

        # ---- 先要一份完整启动日志：reboot 一次 ----
        if args.boot_log:
            step_reboot(b)

        for typ, arg in steps:
            if typ == "push":
                rows.append({"step": "push", **step_push(b, Path(arg))})
                # 写完必须重启才生效，并重新拿日志（新的 [model] 行在这里）
                step_reboot(b)
            elif typ == "image":
                rows.append({"step": "image", **step_image(b, Path(arg))})
            elif typ == "status":
                step_status(b)
            elif typ == "reboot":
                step_reboot(b)
            elif typ == "wait":
                b.read_for(float(arg))
            else:
                raise SystemExit(f"不认识的 step：{typ}:{arg}")
    finally:
        b.close()

    info = parse_model_line(log)
    print("\n===== 关键行 =====", flush=True)
    for k in ("sd_mount", "sd_fail", "sd_read", "source", "ready", "arena", "first_infer"):
        if k in info:
            print(f"{k:12s}: {info[k]}", flush=True)

    # 对账：如果 push 过文件，板子最后报的 crc32 应该等于该文件
    pushes = [r for r in rows if r.get("step") == "push"]
    checks = []
    if pushes:
        last = pushes[-1]
        ok = (info.get("crc32") == last["pc_crc"]) and (info.get("source") == "SD")
        checks.append({"what": f"最后 push 的 {last['file']} 是否生效",
                       "pc_crc": last["pc_crc"], "board_crc": info.get("crc32"),
                       "board_src": info.get("source"), "pass": ok})
        print(f"[check] {last['file']}  PC={last['pc_crc']}  板子={info.get('crc32')} "
              f"来源={info.get('source')}  → {'PASS' if ok else 'FAIL'}", flush=True)

    if args.out:
        Path(args.out).write_text("\n".join(log) + "\n", encoding="utf-8")
        print(f"[out] {args.out}", flush=True)
    if args.json:
        Path(args.json).write_text(
            json.dumps({"model": info, "rows": rows, "checks": checks},
                       ensure_ascii=False, indent=2),
            encoding="utf-8")
        print(f"[json] {args.json}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
