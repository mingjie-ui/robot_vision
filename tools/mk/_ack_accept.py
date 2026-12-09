#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""_ack_accept.py —— 动作完成回执($ACK) 的板端验收（upload + 会话绑在一起）

为什么必须"upload + 会话"绑在一次运行里
--------------------------------------
这块板是 ESP32-S3 原生 USB CDC（CDCOnBoot=cdc）：**上一次会话关掉 COM4 之后，
主机→板子方向的 bulk OUT 会永久卡死**（pyserial 抛 Write timeout，任何 DTR/RTS
组合都救不回来）。只有让 esptool 走一遍"进下载模式 → 烧完 → 复位"才恢复。
所以本脚本每一步都是：编译 → upload → 立刻开串口 → 一条命令都不少地发完 → 关。
详见 tools\\mk\\board.py 文件头。

场景（--scenario，可多个；每个场景各自 upload + 会话一次）
--------------------------------------------------------
  a1_noack   不注入任何 $ACK（等于没接 STM32）跑 mode 3 全流程
             → 必须到 S_DONE；`ack timeout=N` 递增；mode=timer
  a2_ack     在 S_EXEC / S_EXEC2 **已经开始动作之后**注入合法 $ACK,done=1
             → mode=ack；收到后立刻进 S_SNAP2 / S_VERIFY（日志 `[ack] ✓ ... 提前 Nms`）
  a3_badxor  同样的时机注入 **xor 故意写错**的 $ACK
             → `ack bad` 递增、`✗ 异或校验错`，流程不受影响（照样按时长走完 S_DONE）
  a4_done0   注入 done=0 → nack 递增、按"动作失败"处理（提前进下一阶段，靠照片判）

★ 注入时机不是拍脑袋的固定秒数：**监听 [plan] 迁移行**，等状态机真进了
  S_EXEC/S_EXEC2 之后再等 0.35 s 才发（那一刻 g_ack.armed 一定已经开了）。
  固定秒数会被 S_SOLVE 里那次 1.9 s 的 YOLO 推理打偏（第一版就踩过）。

用法
----
    python tools\\mk\\_ack_accept.py --scenario a1_noack
    python tools\\mk\\_ack_accept.py --scenario a2_ack a3_badxor a4_done0
    python tools\\mk\\_ack_accept.py --no-build --scenario a2_ack      # 跳过编译

产物（runs\\zone2_ack_accept\\）
    <scen>.txt            串口全量日志（UTF-8，Python 写）
    <scen>.ack.jsonl      板子上的 /sdcard/logs/ack_NNN.jsonl（本次新加的证据）
    <scen>.run.jsonl      同一轮的 run_NNN.jsonl
    SUMMARY.md            全部场景的关键行汇总
"""
from __future__ import annotations

import argparse
import re
import subprocess
import sys
import time
from pathlib import Path

import serial
from PIL import Image

RV = Path(r"D:\robot_vision")
OUTDIR = RV / "runs" / "zone2_ack_accept"
FRAME_DIR = "/zone2/ack3"                  # 板子 SD 上放"相机帧"的目录
POSE_LIB = RV / "sim" / "pose_lib"
TMPJPG = RV / "sim" / "ts_host" / "jpg_ack"
BLOCK = 4096
READY_MARK = "[ctl] 推理节奏"

ARDUINO_CLI = r"C:\arduino-cli\arduino-cli.exe"
FQBN = ("esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi,"
        "PartitionScheme=custom,CDCOnBoot=cdc")
SKETCH = RV / "esp32" / "zone2_nav"
BUILD = RV / "esp32" / "build_sd_own"

# 场景 A 的 3 张图（和 docs\单拍规划_mode3_报告.md 的场景 A 一致）：
#   起点 x=1150,y=200 → 30% 验证点 y=500 → 终点 y=1050（阶段 C 只剩远边一条线）
FRAMES = ["x1150_y0200_yaw+00_normal.png",
          "x1150_y0500_yaw+00_normal.png",
          "x1150_y1050_yaw+00_normal.png"]

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass


# ---------------------------------------------------------------------
# $ACK 帧拼装（xor 规则和固件一致：'$' 之后到 '*' 之前逐字节异或，两位大写十六进制）
# ---------------------------------------------------------------------
def ack_frame(seq: int, done: int, cmd: str, arg: int, dur: int, dist: int,
              bad_xor: bool = False, fields: int = 6) -> str:
    parts = [str(seq), str(done), cmd, str(arg), str(dur), str(dist)][:max(2, fields)]
    body = "$ACK," + ",".join(parts)
    x = 0
    for ch in body[1:].encode("utf-8"):
        x ^= ch
    if bad_xor:
        x ^= 0xFF                       # 故意的错校验
    return "%s*%02X" % (body, x)


RE_LAST_SEQ = re.compile(r"\$CMD,(\d+),[FLRSBE],")


class Board:
    """一次会话：打开→等启动标记→发命令→抓日志→取文件→关（关了就废，所以别关两次）"""

    def __init__(self, port: str = "COM4", baud: int = 115200):
        sp = serial.Serial()
        sp.port = port
        sp.baudrate = baud
        sp.timeout = 0.15
        sp.write_timeout = 3.0
        sp.dtr = False                 # 必须先设再 open（见 board.py 文件头）
        sp.rts = False
        sp.open()
        sp.reset_input_buffer()
        self.sp = sp
        self.buf = b""
        self.lines: list[str] = []
        self.new: list[str] = []       # 仅供 scenario 用（每次 pump 后 append）
        self.in_dump = False
        self.dump_done = False
        self.hex_data = bytearray()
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
                return True
            except Exception:
                time.sleep(0.2)
        print("  [send] FAIL %r" % cmd, flush=True)
        return False

    def pump(self, secs: float, show: bool = True) -> None:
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
                txt = raw.decode("utf-8", "replace").rstrip("\r")
                if not txt:
                    continue
                self.lines.append(txt)
                self.new.append(txt)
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
                if txt.startswith("=== END") and self.in_dump:
                    self.in_dump = False
                    self.dump_done = True
                    continue
                if show:
                    print(txt, flush=True)

    def wait_ready(self, timeout: float = 30.0) -> bool:
        end = time.time() + timeout
        while time.time() < end:
            self.pump(0.4)
            if any(READY_MARK in ln for ln in self.lines[-120:]):
                return True
        return False

    def last_tx_seq(self) -> int:
        """最近一条 10 Hz 下行帧的 seq（注入的 $ACK 用它+1 当回显，走 seq 匹配那条主路）"""
        for ln in reversed(self.lines):
            m = RE_LAST_SEQ.search(ln)
            if m:
                return int(m.group(1))
        return 0

    def fetch(self, path: str, out: Path, secs: float = 40.0) -> int:
        """用固件 `p <path>` 的 HEX 协议取文件（带字节数对账 + 重试）"""
        for attempt in range(1, 4):
            self.dump_done = False
            self.hex_data = bytearray()
            self.expect = -1
            self.write("p " + path)
            end = time.time() + secs
            while time.time() < end:
                self.pump(0.3, show=False)
                if self.dump_done:
                    break
            got, want = len(self.hex_data), self.expect
            if self.dump_done and (want < 0 or got == want):
                out.parent.mkdir(parents=True, exist_ok=True)
                out.write_bytes(bytes(self.hex_data))
                print("  [fetch] %s → %s %d/%d B（第 %d 次）"
                      % (path, out.name, got, want, attempt), flush=True)
                return got
            print("  [fetch] %s 不完整 %d/%d B → 重取" % (path, got, want), flush=True)
            time.sleep(0.4)
        return 0

    # ---- 写 SD：wf <路径> <字节数> + 逐块 ACK（tools\mk\board_frames.py 的老路子）----
    def push_file(self, local: Path, dst: str) -> bool:
        data = local.read_bytes()
        n = len(data)
        self.write("wf %s %d" % (dst, n))
        if not self._wait_for(lambda l: l.startswith("[wf] READY") or l.startswith("[wf] FAIL"),
                              10, "wf READY"):
            return False
        off = 0
        while off < n:
            blk = data[off:off + BLOCK]
            try:
                self.sp.write(blk)
                self.sp.flush()
            except Exception as e:
                print("  [push] 写块失败 %r" % (e,), flush=True)
                return False
            off += len(blk)
            want = "[wf] A %d" % off
            if not self._wait_for(lambda l, w=want: l.strip() == w or l.startswith("[wf] FAIL"),
                                  10, "wf A"):
                return False
        ln = self._wait_for(lambda l: l.startswith("[wf] OK") or l.startswith("[wf] FAIL"),
                            20, "wf OK")
        ok = bool(ln) and ln.startswith("[wf] OK")
        print("  [push] %s %s（%d B）" % (local.name, "OK" if ok else "FAIL", n), flush=True)
        return ok

    def _wait_for(self, pred, secs: float, what: str) -> str:
        t0 = time.time()
        while time.time() - t0 < secs:
            for i, ln in enumerate(self.new):
                if pred(ln):
                    self.new = self.new[i + 1:]
                    return ln
            self.pump(0.1)
        self.new = []
        print("  [wait] %s 超时（%.0fs）" % (what, secs), flush=True)
        return ""


# ---------------------------------------------------------------------
def compile_fw() -> bool:
    cmd = [ARDUINO_CLI, "compile", "--fqbn", FQBN, "--output-dir", str(BUILD), str(SKETCH)]
    p = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    tail = [ln for ln in (p.stdout or "").splitlines()
            if "Sketch uses" in ln or "Global variables" in ln or "error:" in ln]
    for ln in tail:
        print("  " + ln, flush=True)
    print("[compile] rc=%d" % p.returncode, flush=True)
    if p.returncode != 0:
        print((p.stdout or "")[-3000:], file=sys.stderr)
        print((p.stderr or "")[-3000:], file=sys.stderr)
    return p.returncode == 0


def do_upload() -> bool:
    cmd = [ARDUINO_CLI, "upload", "--fqbn", FQBN, "-p", "COM4",
           "--input-dir", str(BUILD), str(SKETCH)]
    p = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    tail = [ln for ln in (p.stdout or "").splitlines()
            if "Hash of data verified" in ln or "New upload port" in ln
            or "error" in ln.lower() or "A fatal error" in ln]
    for ln in tail[-6:]:
        print("  " + ln.strip(), flush=True)
    print("[upload] rc=%d" % p.returncode, flush=True)
    if p.returncode != 0:
        print((p.stdout or "")[-2500:], file=sys.stderr)
        print((p.stderr or "")[-2500:], file=sys.stderr)
    return p.returncode == 0


def push_frames(bd: Board) -> None:
    TMPJPG.mkdir(parents=True, exist_ok=True)
    for i, name in enumerate(FRAMES):
        src = POSE_LIB / name
        if not src.is_file():
            raise SystemExit("[frames] 缺图：%s" % src)
        jpg = TMPJPG / name.replace(".png", ".jpg")
        img = Image.open(src).convert("RGB")
        assert img.size == (320, 240), (src, img.size)
        img.save(jpg, "JPEG", quality=92, subsampling=0)
        dst = "%s/%02d_%s" % (FRAME_DIR, i + 1, jpg.name)   # 名字排序 = 喂帧顺序
        bd.push_file(jpg, dst)


def scenario_cfg(name: str):
    """返回 (setup 命令表, 触发器表, 跑多久, 收尾要补发的命令)

    触发器 = (日志里等这行的子串, 再等几秒, 注入内容 kind)
      kind: "ack1"   → 合法 done=1 六字段（seq 用板上最近发出去的那条 +1）
            "ack0"   → 合法 done=0 六字段
            "badxor" → xor 故意写错
            "f2"     → **只有 seq,done 两个字段**（协议允许省略后面全部）
            "f4"     → 只有 seq,done,cmd,arg 四个字段
    """
    # ★ simseq 必须在**推完图之后**再发（目录不存在时 simseq 直接报
    #   "[simf] NG 目录打不开"，g_simFrameN 还是 0 → planSnap 会去用真摄像头，
    #   mode 3 在桌上必然解不出位姿，全流程直接 S_FAIL。第一次就踩过。）
    base = ["hold", "mode 3", "tx 1"]
    if name == "a1_noack":
        return base, [], 40.0, []
    if name == "a2_ack":
        return base, [("S_PLAN->S_EXEC", 0.35, "ack1"),
                      ("S_REPLAN->S_EXEC2", 0.35, "ack1")], 40.0, []
    if name == "a3_badxor":
        return base, [("S_PLAN->S_EXEC", 0.35, "badxor"),
                      ("S_REPLAN->S_EXEC2", 0.35, "badxor")], 40.0, []
    if name == "a4_done0":
        return base, [("S_PLAN->S_EXEC", 0.35, "ack0")], 40.0, []
    if name == "a5_fields":
        # 字段数不固定：一次只给 seq,done；一次给 seq,done,cmd,arg
        return base, [("S_PLAN->S_EXEC", 0.35, "f2"),
                      ("S_REPLAN->S_EXEC2", 0.35, "f4")], 40.0, []
    if name == "a6_ackauto0":
        # set ackauto 0 = 强制定时：即使有合法 ACK 也不许提前放行
        # set ackmargin 800 顺便验参数生效（armed 行会打"兜底 = 预期+800ms"）
        return (base + ["set ackauto 0", "set ackmargin 800"],
                [("S_PLAN->S_EXEC", 0.35, "ack1")], 40.0,
                ["set ackauto 1", "set ackmargin 500", "set save"])   # 别把现场参数留歪
    raise SystemExit("未知场景 %s" % name)


def make_inject(bd: Board, kind: str) -> str:
    seq = (bd.last_tx_seq() + 1) & 0xFFFF
    if kind == "ack1":
        return "ack inject " + ack_frame(seq, 1, "F", 40, 350, -1)
    if kind == "ack0":
        return "ack inject " + ack_frame(seq, 0, "F", 40, 120, -1)
    if kind == "badxor":
        return "ack inject " + ack_frame(seq, 1, "F", 40, 2530, -1, bad_xor=True)
    if kind == "f2":                       # 只剩 seq,done
        return "ack inject " + ack_frame(seq, 1, "F", 40, 350, -1, fields=2)
    if kind == "f4":                       # seq,done,cmd,arg
        return "ack inject " + ack_frame(seq, 1, "F", 40, 350, -1, fields=4)
    raise SystemExit("未知注入 kind %s" % kind)


def run_scenario(bd: Board, name: str) -> None:
    setup, trig_cfg, run_secs, cleanup = scenario_cfg(name)
    OUTDIR.mkdir(parents=True, exist_ok=True)
    print("\n===== 场景 %s =====" % name, flush=True)

    if not bd.wait_ready():
        print("  [warn] 没等到启动标记，仍然继续", flush=True)
    bd.pump(0.4)
    for c in setup:
        print("  [send] %s" % c, flush=True)
        bd.write(c)
        bd.pump(0.30)
    push_frames(bd)                                  # 先进 SD
    print("  [send] simseq %s" % FRAME_DIR, flush=True)
    bd.write("simseq " + FRAME_DIR)                   # 再排序（此时目录已经有了）
    bd.pump(0.8)
    bd.write("ack")                                   # 注入前先看一次统计
    bd.pump(0.6)
    bd.write("stat")
    bd.pump(1.2)

    print("  ---- 敲 r 开始一轮 ----", flush=True)
    bd.new = []
    bd.write("r")
    t0 = time.time()
    trig = [{"pat": p, "delay": d, "kind": k, "fired": False} for p, d, k in trig_cfg]
    events: list[tuple[float, str, str]] = []
    end = t0 + run_secs
    done = False
    while time.time() < end:
        bd.pump(0.10)
        now = time.time()
        for ln in bd.new:
            for tr in trig:
                if not tr["fired"] and tr["pat"] in ln:
                    tr["fired"] = True
                    events.append((now + tr["delay"], tr["kind"], tr["pat"]))
                    print("  [trig t=%.2fs] 见到 %r → %.2fs 后注入 %s"
                          % (now - t0, tr["pat"], tr["delay"], tr["kind"]), flush=True)
        bd.new.clear()
        for ev in list(events):
            if time.time() >= ev[0]:
                payload = make_inject(bd, ev[1])
                print("  [inject t=%.2fs] %s" % (time.time() - t0, payload), flush=True)
                bd.write(payload)
                events.remove(ev)
        if any("本轮结束" in ln for ln in bd.lines[-60:]):
            done = True
            bd.pump(1.4)       # 等 S,0 ×3 → E,0 → 停发（收尾会 flush ack jsonl）
            break
    print("  ---- 收尾：%s ----" % ("S_DONE/S_FAIL 已见" if done else "超时"), flush=True)
    # 收尾后再补一条合法 ACK：让最后的 stat 能显示 mode=ack（证明"最近 3 s 内有 ACK"）
    if trig_cfg:
        bd.write(make_inject(bd, "ack1"))
        bd.pump(0.3)
    bd.write("ack")
    bd.pump(0.8)
    bd.write("plan")
    bd.pump(1.0)
    bd.write("stat")
    bd.pump(2.0)
    for c in cleanup:                        # 把现场参数改回去（别给下一轮留坑）
        print("  [send] %s" % c, flush=True)
        bd.write(c)
        bd.pump(0.4)

    # ---- 取证据文件 ----
    # ★ run 号必须从日志里拿 "[ev] 开始记录 run N"：g_runIndex 每次上电从 0 开始，
    #   卡上还留着上一次上电的 run_002/003/004，靠"取最大号"会取到旧文件（踩过）。
    idx = 0
    for ln in bd.lines:
        m = re.search(r"\[ev\] 开始记录 run (\d+)", ln)
        if m:
            idx = int(m.group(1))
    bd.write("tx 0")
    bd.pump(0.4)
    bd.new = []
    bd.write("d")
    end = time.time() + 6.0
    while time.time() < end and not any(ln.strip() == "ENDLIST" for ln in bd.new):
        bd.pump(0.2)
    listing = [ln for ln in bd.new if "ENDLIST" not in ln]
    if not idx:                                      # 退路：日志里没抓到就取最大号
        for ln in listing:
            m = re.match(r"LOG /sdcard/logs/(?:run|cmd|ack)_(\d+)\.jsonl", ln)
            if m:
                idx = max(idx, int(m.group(1)))
    have_ack = any(re.match(r"LOG /sdcard/logs/ack_%03d\.jsonl" % idx, ln) for ln in listing)
    print("  [fetch] 本轮 run 号 = %d（ack 文件%s）"
          % (idx, "在" if have_ack else "不在！"), flush=True)
    if idx:
        bd.fetch("/sdcard/logs/ack_%03d.jsonl" % idx, OUTDIR / ("%s.ack.jsonl" % name))
        bd.fetch("/sdcard/logs/run_%03d.jsonl" % idx, OUTDIR / ("%s.run.jsonl" % name))
        bd.fetch("/sdcard/logs/cmd_%03d.jsonl" % idx, OUTDIR / ("%s.cmd.jsonl" % name))

    log = OUTDIR / ("%s.txt" % name)
    log.write_text("\n".join(bd.lines) + "\n", encoding="utf-8")
    print("  [log] → %s（%d 行）" % (log, len(bd.lines)), flush=True)


KEYS = ("[ack] 流程模式", "[ack] 模式切换", "[ack] 本次动作 armed", "[ack] ✓", "[ack] ⏱",
        "[ack] ✗", "[ack] seq=", "[ack] （这是中间段", "[stat] ack ", "[stat] ackx ",
        "m3 ACT", "->S_EXEC reason", "->S_EXEC2 reason", "->S_SNAP2 reason",
        "->S_VERIFY reason", "本轮结束")


def summarize(name: str) -> list[str]:
    p = OUTDIR / ("%s.txt" % name)
    if not p.is_file():
        return []
    txt = p.read_text(encoding="utf-8", errors="replace")
    out = ["", "----- %s 摘要 -----" % name]
    print(out[-1], flush=True)
    for ln in txt.splitlines():
        if any(k in ln for k in KEYS):
            out.append("  " + ln)
            print("  " + ln, flush=True)
    ap = OUTDIR / ("%s.ack.jsonl" % name)
    if ap.is_file():
        out.append("  --- %s.ack.jsonl ---" % name)
        print(out[-1], flush=True)
        for ln in ap.read_text(encoding="utf-8", errors="replace").splitlines():
            out.append("  " + ln)
            print("  " + ln, flush=True)
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenario", nargs="+", required=True)
    ap.add_argument("--no-build", action="store_true", help="跳过编译")
    ap.add_argument("--no-upload", action="store_true", help="跳过烧录（调试用，通常不行）")
    args = ap.parse_args(argv)

    if not args.no_build:
        if not compile_fw():
            return 2
    if not args.no_upload:
        if not do_upload():
            return 2
        time.sleep(0.6)

    slices: list[str] = []
    for k, name in enumerate(args.scenario):
        # ★ 每个场景都有自己的 upload + 会话（USB CDC 关一次就废，必须重新烧一遍）
        if k > 0:
            if not do_upload():
                print("[upload] 重烧失败，后续场景可能收不到命令", file=sys.stderr)
                return 2
            time.sleep(0.6)
        bd = Board()
        try:
            run_scenario(bd, name)
        finally:
            bd.close()
        slices += summarize(name)

    sm = OUTDIR / "SUMMARY.md"
    if sm.is_file():
        slices = ["", "（每次运行追加在下面）"] + slices
        sm.write_text(sm.read_text(encoding="utf-8") + "\n" + "\n".join(slices) + "\n",
                      encoding="utf-8")
    else:
        sm.write_text("# $ACK 验收关键行（每次运行自动追加）\n" + "\n".join(slices) + "\n",
                      encoding="utf-8")
    print("\n[accept] 全部场景跑完 → %s（汇总 %s）" % (OUTDIR, sm), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
