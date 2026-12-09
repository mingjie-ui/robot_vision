#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""rv_cmd.py —— ESP32 ↔ STM32 指令帧的编码/解码 + 联调工具

协议（见 docs/区域二_方案_v1.md 第 6 节）：
    $CMD,<seq>,<cmd>,<arg>*<xor>\\n
    cmd : F 前进 / L 左转 / R 右转 / S 停车
    arg : 0~100 强度（S 固定 0）
    seq : 0~65535 递增回绕
    xor : '$' 与 '*' 之间所有字符的异或，两位大写十六进制

三个用法：

1) 模拟 ESP32 发帧，给 STM32 侧调解析用（**不需要 ESP32 在场**）
       python rv_cmd.py sim --dry-run                 # 只打印，不接串口
       python rv_cmd.py sim --port COM7 --hz 10

2) 解码收到的帧，验证对方发得对不对
       python rv_cmd.py decode --port COM4             # 接我的板子，验证我的输出
       python rv_cmd.py decode --stdin < board.log     # 从日志文件解码

3) 自检（不需要任何硬件，验证编解码与校验算法）
       python rv_cmd.py selftest

依赖 pyserial（仅 sim/decode 的串口模式需要；--dry-run 和 selftest 不需要）
"""

from __future__ import annotations

import argparse
import random
import sys
import time

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass

CMDS = {"F": "前进", "L": "左转", "R": "右转", "S": "停车"}
CMD_BY_NAME = {v: k for k, v in CMDS.items()}


# ---------------------------------------------------------------- 编解码
def xor_of(body: str) -> int:
    """body 不含 '$' 和 '*'，即 '$' 之后、'*' 之前的全部字符。"""
    x = 0
    for ch in body:
        x ^= ord(ch)
    return x


def make_frame(seq: int, cmd: str, arg: int) -> str:
    cmd = cmd.upper()
    if cmd not in CMDS:
        raise ValueError(f"未知指令 {cmd!r}，只能是 F/L/R/S")
    arg = 0 if cmd == "S" else max(0, min(100, int(arg)))
    body = f"CMD,{seq & 0xFFFF},{cmd},{arg}"
    return f"${body}*{xor_of(body):02X}\n"


def parse_line(line: str):
    """成功返回 (seq, cmd, arg, ok_xor)，失败返回 None。"""
    line = line.strip()
    if not line.startswith("$") or "*" not in line:
        return None
    body, _, tail = line[1:].partition("*")
    parts = body.split(",")
    if len(parts) != 4 or parts[0] != "CMD":
        return None
    try:
        seq = int(parts[1])
        cmd = parts[2].upper()
        arg = int(parts[3])
    except ValueError:
        return None
    if cmd not in CMDS:
        return None
    try:
        ok = int(tail.strip()[:2], 16) == xor_of(body)
    except ValueError:
        ok = False
    return seq, cmd, arg, ok


# ---------------------------------------------------------------- 自检
def cmd_selftest(args) -> int:
    print("=== 编解码自检（不需要硬件）===")
    bad = 0

    # 1) 编码确定性 + 手工验算一帧
    f = make_frame(123, "F", 60)
    print(f"  帧样例: {f.strip()!r}")
    body = "CMD,123,F,60"
    manual = xor_of(body)
    expect = f"${body}*{manual:02X}\n"
    if f == expect:
        print(f"  ① 编码与手工验算一致（异或 = 0x{manual:02X}）  ✓")
    else:
        print(f"  ① 编码不一致：{f!r} != {expect!r}  ✗")
        bad += 1

    # 2) 往返
    rng = random.Random(0)
    errs = 0
    for _ in range(2000):
        seq = rng.randrange(0, 65536)
        cmd = rng.choice("FLRS")
        arg = rng.randrange(0, 101)
        got = parse_line(make_frame(seq, cmd, arg))
        exp_arg = 0 if cmd == "S" else max(0, min(100, arg))
        if got is None or got[0] != seq or got[1] != cmd or got[2] != exp_arg or not got[3]:
            errs += 1
    print(f"  ② 2000 次随机往返，错误 {errs} 次  {'✓' if errs == 0 else '✗'}")
    bad += 1 if errs else 0

    # 3) 坏帧必须被拒
    cases = [
        ("$CMD,1,F,60*00", "校验错"),          # 校验故意错 → 应 ok=False 而不是解析失败
        ("$CMD,1,X,60*00", "未知指令"),
        ("$CMD,1,F*00", "字段不足"),
        ("CMD,1,F,60*00", "缺 $"),
        ("", "空行"),
    ]
    for line, why in cases:
        r = parse_line(line)
        if line.startswith("$CMD,1,F,60*"):
            ok = (r is not None and r[3] is False)
        else:
            ok = (r is None)
        print(f"  ③ {why:<8} -> {'正确处理 ✓' if ok else '处理错误 ✗'}  ({line!r})")
        bad += 1 if not ok else 0

    # 4) seq 回绕
    a = parse_line(make_frame(65535, "L", 60))
    b = parse_line(make_frame((65536) & 0xFFFF, "L", 60))
    wrap_ok = a[0] == 65535 and b[0] == 0
    print(f"  ④ seq 65535→0 回绕  {'✓' if wrap_ok else '✗'}")
    bad += 1 if not wrap_ok else 0

    print(f"\n{'全部通过 ✓' if bad == 0 else f'{bad} 项失败 ✗'}")
    return 0 if bad == 0 else 1


# ---------------------------------------------------------------- 发送端（模拟 ESP32）
DEFAULT_SCRIPT = [
    ("F", 35, 2.0),   # 爬行 2 秒（看不见蓝区时）
    ("F", 55, 2.0),   # 直行
    ("L", 60, 1.5),   # 左转
    ("F", 55, 2.0),
    ("R", 60, 1.5),   # 右转
    ("F", 55, 2.0),
    ("S", 0, 2.0),    # 停车（应触发 STM32 的"指令有效"路径）
]
# 最后一秒故意停发，用来验证 STM32 的 300 ms 失联停车
GAP_AT_END = 1.0


def open_port(port: str, baud: int):
    try:
        import serial  # type: ignore
    except ImportError:
        raise SystemExit("缺 pyserial：D:\\robot_vision\\.venv\\Scripts\\python.exe -m pip install pyserial")
    return serial.Serial(port, baud, timeout=1)


def cmd_sim(args) -> int:
    ser = None
    if args.dry_run:
        print(f"[sim] 干跑模式（不接串口），{args.hz} Hz，脚本 {len(DEFAULT_SCRIPT)} 段")
    else:
        if not args.port:
            raise SystemExit("要么给 --port，要么用 --dry-run")
        ser = open_port(args.port, args.baud)
        print(f"[sim] 已打开 {args.port} @ {args.baud}，{args.hz} Hz")
        print(f"[sim] ⚠ 如果是接到 STM32，请确认 TX→PA3(RX)、GND 共地；USB-TTL 请接到 PA2/PA3")

    interval = 1.0 / args.hz
    seq = 0
    t0 = time.time()
    for cmd, arg, dur in DEFAULT_SCRIPT:
        n = max(1, int(dur / interval))
        for _ in range(n):
            line = make_frame(seq, cmd, arg)
            if ser:
                ser.write(line.encode("ascii"))
                ser.flush()
            else:
                print(f"  {time.time()-t0:6.2f}s  {line.strip()}   # {CMDS[cmd]} {arg}")
            seq += 1
            time.sleep(interval)

    # 停发一段，验证 STM32 失联停车
    if ser:
        print(f"[sim] 停发 {GAP_AT_END:.0f} 秒（用来验证 STM32 的 300 ms 失联停车）")
        time.sleep(GAP_AT_END)
        # 恢复发送一帧，看 STM32 能否重新接收
        ser.write(make_frame(seq, "S", 0).encode("ascii"))
        ser.flush()
        print("[sim] 已恢复发一帧 S，检查 STM32 是否能重新接收")
        ser.close()
    else:
        print(f"[dry] 实际运行时会停发 {GAP_AT_END:.0f} 秒再补一帧 S")
    print(f"[sim] 共发送 {seq + 1} 帧，用时 {time.time()-t0:.1f}s")
    return 0


# ---------------------------------------------------------------- 接收端（模拟 STM32）
def cmd_decode(args) -> int:
    print("=== 解码 ===")
    n_ok = n_bad = n_gap = 0
    last_seq = None
    expect_interval = 0.1
    times: list[float] = []
    t0 = time.time()

    def feed(line: str):
        nonlocal n_ok, n_bad, n_gap, last_seq
        r = parse_line(line)
        if r is None:
            n_bad += 1
            print(f"  ✗ 无法解析: {line.strip()!r}")
            return
        seq, cmd, arg, ok = r
        if not ok:
            n_bad += 1
            print(f"  ✗ 校验错误: {line.strip()!r}")
            return
        n_ok += 1
        if last_seq is not None:
            d = (seq - last_seq) & 0xFFFF
            if d != 1:
                n_gap += 1
                print(f"  ! 序号跳变 {last_seq}→{seq}（丢 {d-1} 帧）")
        last_seq = seq
        times.append(time.time())

    if args.stdin:
        for line in sys.stdin:
            feed(line)
    else:
        if not args.port:
            raise SystemExit("要么给 --port，要么用 --stdin")
        ser = open_port(args.port, args.baud)
        print(f"  监听 {args.port} @ {args.baud}，Ctrl+C 结束")
        buf = b""
        try:
            end = time.time() + args.duration if args.duration > 0 else float("inf")
            while time.time() < end:
                chunk = ser.read(4096)
                if not chunk:
                    continue
                buf += chunk
                while b"\n" in buf:
                    raw, buf = buf.split(b"\n", 1)
                    feed(raw.decode("ascii", errors="replace"))
        except KeyboardInterrupt:
            pass
        finally:
            ser.close()

    # 统计
    dt = time.time() - t0
    print("\n===== 统计 =====")
    print(f"有效帧 {n_ok}  坏帧 {n_bad}  序号跳变 {n_gap}")
    if len(times) > 2:
        gaps = [times[i + 1] - times[i] for i in range(len(times) - 1)]
        gaps.sort()
        med = gaps[len(gaps) // 2]
        print(f"实际频率 ≈ {1/med:.1f} Hz（中位间隔 {med*1000:.1f} ms）")
    return 0 if (n_ok > 0 and n_bad == 0) else 1


# ---------------------------------------------------------------- main
def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="ESP32↔STM32 指令帧工具")
    sub = ap.add_subparsers(dest="mode", required=True)

    p1 = sub.add_parser("sim", help="模拟 ESP32 发帧")
    p1.add_argument("--port", default="")
    p1.add_argument("--baud", type=int, default=115200)
    p1.add_argument("--hz", type=float, default=10.0)
    p1.add_argument("--dry-run", action="store_true", help="只打印，不接串口")
    p1.set_defaults(func=cmd_sim)

    p2 = sub.add_parser("decode", help="解码收到的帧")
    p2.add_argument("--port", default="")
    p2.add_argument("--baud", type=int, default=115200)
    p2.add_argument("--stdin", action="store_true")
    p2.add_argument("--duration", type=float, default=10.0, help="0=一直跑")
    p2.set_defaults(func=cmd_decode)

    p3 = sub.add_parser("selftest", help="编解码自检（不用硬件）")
    p3.set_defaults(func=cmd_selftest)

    args = ap.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    raise SystemExit(main())
