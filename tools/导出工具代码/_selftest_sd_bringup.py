#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""自测 tools\\sd_bringup.py 的日志解析（**不需要板子**）：喂几行真实格式的日志，看解析对不对。

用法：python tools\\_selftest_sd_bringup.py
"""
from __future__ import annotations

import importlib.util
import re
import sys
import zlib
from pathlib import Path

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("sd_bringup", HERE / "sd_bringup.py")
sb = importlib.util.module_from_spec(spec)
spec.loader.exec_module(sb)

FAILED = []


def check(name: str, got, want) -> None:
    ok = got == want
    print(("  OK  " if ok else " FAIL ") + f"{name}: got={got!r} want={want!r}")
    if not ok:
        FAILED.append(name)


# ---- 1) [model] / [sd] 行解析（成功路径）----
log = [
    "=== zone2_nav 启动（规则 V1.3 · 板端 YOLO 版）===",
    "[mem] 开机内部堆 free=306 KB largest=247 KB",
    "[sd] 挂载成功 32 ms  cardType=SDHC  容量=15000 MB  CLK=39 CMD=38 D0=40（1 线）",
    "[model] 从 SD 读到 2897904 B（读 612 ms，4.51 MB/s；总计 645 ms）",
    "[model] 来源=SD  文件名=/zone2/model.tflite  大小=2897904 B  crc32=0xA09154E5（31ms）",
    "[infer] arena 选址开始：internal free=280 KB largest=231 KB  psram free=4600 KB",
    "[infer] arena 选中 PSRAM  给了 524288 B，实测需要 457916 B（AllocateTensors 121ms）",
    "[infer] yolo ready model=2897904 B src=SD crc=0xA09154E5 parse=0ms alloc=121ms "
    "arena=457916/524288 B(PSRAM) in=int8[1,128,128,3] in_q=(0.003922,-128) "
    "out=int8[1,6,336] out_q=(0.016563,-119) ops=17",
]
info = sb.parse_model_line(log)
check("source", info.get("source"), "SD")
check("file", info.get("file"), "/zone2/model.tflite")
check("bytes", info.get("bytes"), 2897904)
check("crc32", info.get("crc32"), "0xA09154E5")
check("sd_mount 有", bool(info.get("sd_mount")), True)
check("sd_read 有", bool(info.get("sd_read")), True)
check("ready 有", bool(info.get("ready")), True)
check("arena 有", "arena" in info, True)

# ---- 2) 失败路径：内置模型的 [model] 行也要能解析 ----
log2 = [
    "[sd] 挂载失败：阶段=2（begin 失败（卡没插/接触不良/非FAT32/供电））begin=false cardType=NONE 耗时=8 ms",
    "[model] SD 不可用（阶段 2：begin 失败（卡没插/接触不良/非FAT32/供电））→ 用内置模型",
    "[model] 来源=内置flash  文件名=zone2_model_data.cpp  大小=2897904 B  crc32=0x7123DD44（30ms）",
]
info2 = sb.parse_model_line(log2)
check("失败路径 source", info2.get("source"), "内置flash")
check("失败路径 crc", info2.get("crc32"), "0x7123DD44")
check("失败路径 sd_fail 有", bool(info2.get("sd_fail")), True)

# ---- 3) [u] 行解析 ----
u_lines = [
    "[u] result n=2 dec=71ms infer=2306ms",
    "[u] det 0 0.845 12.0 30.0 300.0 239.0",
    "[u] det 1 0.977 0.0 0.0 160.0 239.0",
    "[u] dec c=R e=+0.02 area=0.490 top=0.10 btm=0.99 yest=+900 cf=0.85 trn=3/0ms fwd=12/0ms enter=1 near=0",
    "[u] END",
]
txt = "\n".join(u_lines)
dets = [dict(cls=int(m.group(1)), conf=float(m.group(2)))
        for m in (sb.DET_RE.match(ln) for ln in u_lines) if m]
check("det 个数", len(dets), 2)
check("det[0] 类", dets[0]["cls"], 0)
check("det[0] conf", dets[0]["conf"], 0.845)
res = sb.RES_RE.match(u_lines[0])
check("result n", int(res.group(1)), 2)
dec = sb.DEC_RE.match(u_lines[3])
check("dec cf", float(dec.group(7)), 0.85)

# ---- 4) crc32 指纹：A/B 必须能靠 crc32 区分（这才是"能证明换上了"的前提）----
#      ⚠ 不要断言"两套大小相同"：模型是团队资产，随时会被重训/重 pack，
#      大小和 crc32 都会变（本轮 B 套就在 20:58 被重新 pack 过）。
wa = HERE.parent / "视觉模型V1.0" / "zone2_A_vivid.tflite"
wb = HERE.parent / "视觉模型V1.0" / "zone2_B_gray.tflite"
if wa.exists() and wb.exists():
    da, db = wa.read_bytes(), wb.read_bytes()
    ca, cb = zlib.crc32(da) & 0xFFFFFFFF, zlib.crc32(db) & 0xFFFFFFFF
    print(f"  A: {wa.name} {len(da)} B crc32=0x{ca:08X}")
    print(f"  B: {wb.name} {len(db)} B crc32=0x{cb:08X}")
    check("A/B crc32 不同（能区分）", ca != cb, True)

# ---- 5) `w` 协议 v2（逐块 ACK）主机侧逻辑：用一个**假板子**跑一遍，不需要硬件 ----
#      假板子复刻固件 zone2_nav.ino §8.1 的行为：
#        收到 "w <n>\n" → "[w] READY <n> block=<blk>"
#        每收满 blk 字节 → "[w] A <累计>"
#        收满 n 字节    → "[w] OK size=<n> crc32=0x…"
#      这样能在上板之前就证明"主机不会抢跑、ACK 对得上、crc 会对账"。
class FakeSerial:
    def __init__(self, dev):
        self.dev = dev

    def reset_input_buffer(self):
        pass

    def write(self, b):
        self.dev.feed(bytes(b))
        return len(b)

    def flush(self):
        pass


class FakeDevice:
    """假固件：按协议吐 ACK / OK。"""

    def __init__(self, blk=4096, total=None, silent_after=None):
        self.blk = blk
        self.total = total
        self.silent_after = silent_after      # 收到这么多字节后装死（模拟断流）
        self.got = 0
        self.lines: list[str] = []
        self.started = False

    def feed(self, data: bytes) -> None:
        if not self.started:
            assert data.startswith(b"w "), data[:16]
            self.total = int(data[2:].split(b"\n")[0])
            self.lines.append(f"[w] READY {self.total} block={self.blk}")
            self.started = True
            return
        if self.silent_after is not None and self.got >= self.silent_after:
            return
        self.got += len(data)
        self.lines.append(f"[w] A {self.got}")
        if self.got >= self.total:
            self.lines.append(f"[w] OK size={self.got} crc32=0x{PC_CRC:08X}")


PC_CRC = 0x1234ABCD


class FakeBoard(sb.Board):          # 只借用 read_line / send / log 的行为
    def __init__(self, dev: FakeDevice):
        self.dev = dev
        self.sp = FakeSerial(dev)
        self.log = []
        self.echo = False
        self._lbuf = b""
        self.ready = True

    def send(self, text: str) -> None:
        self.dev.feed(text.encode("ascii"))

    def read_line(self, timeout: float = 15.0):
        if not self.dev.lines:
            raise TimeoutError("假板子没话说了（模拟断流）")
        line = self.dev.lines.pop(0)
        self.log.append(line)
        return line


payload = bytes(10240)              # 10 KB，跨 3 块（4096/4096/2048）
dev = FakeDevice(blk=4096, total=len(payload))
fb = FakeBoard(dev)
sb.zlib.crc32 = lambda _d: PC_CRC   # 让 _push_once 的"PC crc"与假板子一致
try:
    res = sb._push_once(fb, payload, ack_timeout=2.0)
    check("协议 v2: size", res["size"], len(payload))
    check("协议 v2: crc 对账", res["board_crc"], f"0x{PC_CRC:08X}")
    check("协议 v2: 3 块 3 个 ACK", [l for l in fb.log if l.startswith("[w] A")],
          ["[w] A 4096", "[w] A 8192", "[w] A 10240"])
except Exception as e:              # noqa: BLE001
    check("协议 v2: 正常流程", f"异常 {e}", "无异常")

# 断流：收到 4096 后装死 → 必须抛 TimeoutError（而不是永远挂着）
dev2 = FakeDevice(blk=4096, total=len(payload), silent_after=4096)
fb2 = FakeBoard(dev2)
try:
    sb._push_once(fb2, payload, ack_timeout=1.0)
    check("协议 v2: 断流要报错", "没报错（会永远挂着）", "TimeoutError")
except TimeoutError:
    check("协议 v2: 断流要报错", "TimeoutError", "TimeoutError")
except Exception as e:              # noqa: BLE001
    check("协议 v2: 断流要报错", f"抛了 {type(e).__name__}: {e}", "TimeoutError")

print()
if FAILED:
    print(f"FAILED: {len(FAILED)} 项 -> {FAILED}")
    raise SystemExit(1)
print("全部通过（解析逻辑 + w 协议主机侧都不需要板子就能验）")
