# -*- coding: utf-8 -*-
"""board_frames.py —— 把 sim\\pose_lib 的渲染图送进板子的 SD，再让**板子自己**解算一遍

为什么要这个脚本
----------------
"三阶段 C++ 移植和 Python 对齐"在 PC 上已经对过了（sim\\ts_host\\run_align.py），
但任务要求的是**板端**也解出同样的数。板子读不了电脑的硬盘，而 mode 3 又需要
"从 SD 读一张图当相机帧"，所以思路是：
    1. PIL 把 pose_lib 的 PNG 转成 320x240 JPEG（板子的 fmt2rgb888 只吃 JPEG）
    2. 用固件新加的 `wf <路径> <字节数>` 命令（逐块 ACK）把 jpg 写进 SD 的 /zone2/sim
    3. 逐张发 `ts <路径>`，固件做 detect+solve 并打印一行 `[ts] ...`
    4. 把板子打印的 φ/x/y 和 Python 的对比（run_align.py 负责出表）

★ 必须先 upload 一次：这块板的上一次串口会话关掉之后，主机→板子的 bulk OUT 会卡死
  （见 tools\\mk\\board.py 文件头），只有 esptool 走一遍下载模式才恢复。

用法
----
    python tools\\mk\\board_frames.py --list 20 --per 8
    python tools\\mk\\board_frames.py --files sim\\pose_lib\\x0620_y0100_yaw+00_normal.png ...
    python tools\\mk\\board_frames.py --list 20 --per 8 --out sim\\ts_host\\board_ts.json
"""
from __future__ import annotations

import argparse
import json
import os
import re
import sys
import time
from pathlib import Path

import serial
from PIL import Image

RV = Path(r"D:\robot_vision")
POSE_LIB = RV / "sim" / "pose_lib"
TMP = RV / "sim" / "ts_host" / "jpg"
BLOCK = 4096
DEST_DIR = "/zone2/sim"

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass


def pick(list_n: int, per: int) -> list[Path]:
    """按 (y, yaw) 分组，尽量覆盖不同距离和不同航向。"""
    idx = json.loads((POSE_LIB / "index.json").read_text(encoding="utf-8"))
    poses = list(idx["poses"].values())
    poses = [p for p in poses if (POSE_LIB / p["file"]).is_file()]
    ys = sorted({p["y"] for p in poses})
    yaws = [0.0, 10.0, -10.0, 20.0, -20.0]
    want_y = [ys[min(len(ys) - 1, int(round(i * (len(ys) - 1) / max(1, list_n - 1))))]
              for i in range(list_n)]
    out = []
    for y in want_y:
        for yaw in yaws:
            hit = [p for p in poses if p["y"] == y and p["yaw"] == yaw]
            out.extend(POSE_LIB / p["file"] for p in hit[:per])
    return out


class Board:
    def __init__(self, port="COM4", baud=115200):
        sp = serial.Serial()
        sp.port = port
        sp.baudrate = baud
        sp.timeout = 0.1
        sp.write_timeout = 5.0
        sp.dtr = False            # 必须先设再 open，见 board.py 文件头
        sp.rts = False
        sp.open()
        sp.reset_input_buffer()
        self.sp = sp
        self.lines: list[str] = []
        self.buf = b""

    def close(self):
        try:
            self.sp.close()
        except Exception:
            pass

    def pump(self, secs: float) -> str:
        t0 = time.time()
        got = ""
        while time.time() - t0 < secs:
            try:
                chunk = self.sp.read(4096)
            except Exception:
                time.sleep(0.05)
                continue
            if not chunk:
                continue
            self.buf += chunk
            txt = chunk.decode("utf-8", "replace")
            got += txt
            sys.stdout.write(txt)
            sys.stdout.flush()
            while b"\n" in self.buf:
                one, self.buf = self.buf.split(b"\n", 1)
                self.lines.append(one.decode("utf-8", "replace").rstrip("\r"))
        return got

    def wait_for(self, pred, secs: float, what: str) -> str:
        """等到某一行满足 pred。★ 命中后**只丢掉它之前（含它）的几行**，
        绝不能 clear() 全部 —— 一个读块里常常同时收到 `[wf] A 5464` 和 `[wf] OK ...`，
        清全部会把后面的 OK 一起吃掉，导致每块都"等 OK 超时"（实测踩过）。"""
        t0 = time.time()
        while time.time() - t0 < secs:
            for i, ln in enumerate(self.lines):
                if pred(ln):
                    self.lines = self.lines[i + 1:]
                    return ln
            self.pump(0.1)
        self.lines = []
        raise TimeoutError("等 %s 超时（%.0fs）" % (what, secs))

    def cmd(self, s: str):
        self.sp.write((s + "\n").encode("utf-8"))
        self.sp.flush()

    def push_file(self, local: Path, dst: str) -> bool:
        data = local.read_bytes()
        n = len(data)
        self.cmd("wf %s %d" % (dst, n))
        try:
            self.wait_for(lambda l: l.startswith("[wf] READY") or l.startswith("[wf] FAIL"), 10, "wf READY")
        except TimeoutError as e:
            print("[push] %s: %s" % (local.name, e), file=sys.stderr)
            return False
        off = 0
        while off < n:
            blk = data[off:off + BLOCK]
            self.sp.write(blk)
            self.sp.flush()
            off += len(blk)
            want = "[wf] A %d" % off
            try:
                self.wait_for(lambda l, w=want: l.strip() == w or l.startswith("[wf] FAIL"),
                              10, "wf A")
            except TimeoutError as e:
                print("[push] %s: %s" % (local.name, e), file=sys.stderr)
                return False
        try:
            ln = self.wait_for(lambda l: l.startswith("[wf] OK") or l.startswith("[wf] FAIL"),
                               15, "wf OK")
        except TimeoutError as e:
            print("[push] %s: %s" % (local.name, e), file=sys.stderr)
            return False
        ok = ln.startswith("[wf] OK")
        print("[push] %s %s (%d B)" % (local.name, "OK" if ok else "FAIL: " + ln, n))
        return ok

    def ts(self, path: str) -> dict | None:
        self.cmd("ts " + path)
        try:
            self.wait_for(lambda l: l.startswith("[ts] END") or l.startswith("[ts] NG"), 25, "ts")
        except TimeoutError:
            return None
        d: dict = {"path": path}
        for ln in self.lines_all:
            pass
        return d


TS_RE = re.compile(r"\[ts\] (.*?) stage=(\S+) note=(\S+) phi=(\S+) x=(\S+) y=(\S+) psi=(\S+) "
                   r"ysrc=(\S+) xsrc=(\S+) h750=(\S+) h1500=(\S+) v750=(\S+) "
                   r"tilt750=(\S+) tilt1500=(\S+) uc=(\S+) det=([\d.]+)ms solve=([\d.]+)ms")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM4")
    ap.add_argument("--no-upload", action="store_true")
    ap.add_argument("--list", type=int, default=0, help="自动挑多少档 y（每档再挑几个 yaw）")
    ap.add_argument("--per", type=int, default=8, help="每档 y 最多几张")
    ap.add_argument("--files", nargs="*", default=[])
    ap.add_argument("--dest", default=DEST_DIR)
    ap.add_argument("--out", default=str(RV / "sim" / "ts_host" / "board_ts.json"))
    ap.add_argument("--no-ts", action="store_true", help="只推图，不在板上解算")
    ap.add_argument("--number", action="store_true",
                    help="目标文件名加 NN_ 前缀（mode 3 的 simseq 按名字排序 = 按顺序喂帧）")
    args = ap.parse_args(argv)

    files = [Path(f) for f in args.files]
    if args.list:
        files = pick(args.list, args.per)
    if not files:
        print("[err] 没有图（--list 或 --files）", file=sys.stderr)
        return 2
    print("[frames] %d 张待推" % len(files))

    TMP.mkdir(parents=True, exist_ok=True)

    if not args.no_upload:
        sys.path.insert(0, str(RV / "tools" / "mk"))
        import board as B  # noqa: E402
        if not B.do_upload():
            return 2
        time.sleep(0.8)

    b = Board(args.port)
    try:
        b.pump(4.0)               # 收完启动日志
        print("[frames] 板子启动完成，开始推图")
        results = []
        okfiles = []
        for i, f in enumerate(files):
            jpg = TMP / (f.stem + ".jpg")
            img = Image.open(f).convert("RGB")
            assert img.size == (320, 240), (f, img.size)
            img.save(jpg, "JPEG", quality=92, subsampling=0)
            name = ("%02d_%s" % (i + 1, jpg.name)) if args.number else jpg.name
            dst = "%s/%s" % (args.dest, name)
            if not b.push_file(jpg, dst):
                continue
            okfiles.append(dst)
        print("[frames] 推完 %d/%d 张" % (len(okfiles), len(files)))

        if not args.no_ts:
            for dst in okfiles:
                b.lines_all = []
                ds = b.pump(0.05) if False else ""
                b.cmd("ts " + dst)
                # 等到 END / NG，并把窗口内所有行留在 b.lines 里
                buf_lines = []
                t0 = time.time()
                done = False
                while time.time() - t0 < 30:
                    b.pump(0.1)
                    while b.lines:
                        ln = b.lines.pop(0)
                        buf_lines.append(ln)
                        if ln.startswith("[ts] END") or ln.startswith("[ts] NG"):
                            done = True
                    if done:
                        break
                res = {"path": dst, "ok": False}
                for ln in buf_lines:
                    m = TS_RE.search(ln)
                    if m:
                        g = m.groups()
                        res.update(dict(
                            ok=(g[1] in ("A", "A+B", "B", "C")),
                            stage=g[1], note=g[2],
                            phi=None if g[3] == "nan" else float(g[3]),
                            x=None if g[4] == "nan" else float(g[4]),
                            y=None if g[5] == "nan" else float(g[5]),
                            psi=None if g[6] == "nan" else float(g[6]),
                            ysrc=g[7], xsrc=g[8],
                            h750=None if g[9] == "nan" else float(g[9]),
                            h1500=None if g[10] == "nan" else float(g[10]),
                            v750=None if g[11] == "nan" else float(g[11]),
                            uc=None if g[14] == "nan" else float(g[14]),
                            det_ms=float(g[15]), solve_ms=float(g[16])))
                results.append(res)
                print("[tsres] %s stage=%s phi=%s x=%s y=%s psi=%s det=%sms solve=%sms"
                      % (Path(dst).name, res.get("stage"), res.get("phi"), res.get("x"),
                         res.get("y"), res.get("psi"), res.get("det_ms"), res.get("solve_ms")))
        Path(args.out).write_text(json.dumps(results, ensure_ascii=False, indent=1),
                                  encoding="utf-8")
        print("[frames] 板端解算 %d 张 -> %s" % (len(results), args.out))
    finally:
        b.close()
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(0)


if __name__ == "__main__":
    raise SystemExit(main())
