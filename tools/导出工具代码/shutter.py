#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""shutter.py —— 「区域二 快门」桌面小工具

点一下「拍照 + 识别」→ 板子立刻拍一张 → 板端 YOLO 跑一次 → 自动存到专用文件夹。

它做的事（一次点击 = 一条 `s` 命令 + 一次 `p` 取图）
----------------------------------------------------
    1. 往 COM4 发 "s\\n"
       板端（zone2_nav.ino 的 handleShutter）：
         取一帧 → fmt2rgb888 解码 → g_infer->run() 板端 YOLO → 覆盖写 /frames/shot.jpg
         → 结果写 /logs/shot.json → 串口回
             [s] OK n=<n> infer=<ms>
             [s] det <cls> <conf> <x0> <y0> <x1> <y1>      每个框一行（和 [u] det 同格式）
             [s] dec c=<L|R|F|S> e=.. area=.. top=.. btm=.. yest=.. cf=..
             [s] jpg /frames/shot.jpg <bytes>B dec=..ms infer=..ms json=/logs/shot.json
             [s] END
    2. 发 "p /frames/shot.jpg"，按固件的 HEX 协议把图拉回来
    3. 按 [s] det 的框画上去（蓝=橙框、红=红框，标签 "blue 0.85"，和 pc\\box_img.py 同一套配色）
    4. 存到 D:\\robot_vision\\runs\\shots\\：
         shot_YYYYMMDD_HHMMSS.jpg   带框图
         shot_YYYYMMDD_HHMMSS.json  原始检测数据 + 模型 crc + 时间戳
    5. 窗口里刷新显示（360×270）+ 检测结果表

还有「导出指令文件」按钮（2026-12 加）
--------------------------------------
    板子把"发给下位机的指令流"写在证据根里：<evroot>/logs/cmd_%03d.jsonl
    （10 Hz，每行 {"t":<本轮相对 ms>,"line":"$CMD,<seq>,<cmd>,<arg>"}），
    同一轮的汇总在同目录 run_%03d.jsonl。点一下按钮 =
        stat 拿 evroot → 从 run_001 往后探测轮次号（固件 stat 里没有轮次号字段）
        → 复用现成的 Board.fetch_file() 下载 cmd_/run_（有 ack_/rec_ 也顺带）
        → **原样字节**写到 runs\\cmd\\<YYYYMMDD_HHMMSS>_run<N>\\（文件名不变、不加后缀），
          写完读回来比对字节数 + 逐行 json.loads（只校验，绝不改源文件）
        → 另出一份派生的「导出摘要_runNNN.txt」（指令分布 / 时间轴 / 推理期间是否全 S）。
    串口协议一个字没动：还是 Board.fetch_file() 那套 HEX 取文件。

⚠ 两个必须绕开的坑（见 README / docs）
------------------------------------
1) **启动窗口写串口会让 RX 永久卡死** → 本工具**先只读**，看到 `[infer] yolo ready`
   （或 `[run]` / `[idle]`：这两条只可能在 setup 跑完之后出现）才允许写字节。
   写之前没看到 ready，就一个字都不发 —— 和 tools\\board_accept.py / sd_bringup.py 同一套判据。
2) **固件存图有 60 张上限**，超了 evidenceFrame() 就不再写新文件，/frames/f00305.jpg
   会一直是旧图 → 所以**绝不能靠"取最新帧"**拿当前画面。快门的图是固件自己
   esp_camera_fb_get() 取、每次覆盖同一个 /frames/shot.jpg，与那 60 张额度无关。

用法
----
    # 图形界面（默认）—— 双击，或在任意目录下执行（启动器用绝对路径 + .venv 的 python）
    D:\\robot_vision\\tools\\shutter.cmd

    # 等价手写方式：⚠ .py 要给**绝对路径**。写相对路径 `tools\\shutter.py` 只有在当前目录
    # 正好是 D:\\robot_vision 时才找得到，换目录就报
    #   can't open file 'C:\\tools\\shutter.py': [Errno 2] No such file or directory
    D:\\robot_vision\\.venv\\Scripts\\python.exe D:\\robot_vision\\tools\\shutter.py

    # 无窗口（自动化验证 / 排障；走的是同一套串口代码）
    D:\\robot_vision\\tools\\shutter.cmd --cli --count 2

    # 换串口 / 换输出目录
    D:\\robot_vision\\tools\\shutter.cmd --port COM4 --out D:\\robot_vision\\runs\\shots

线程模型（不用多线程乱抢串口）
------------------------------
    UI 线程（tkinter）  --jobs-->  Worker 线程  --ui_q-->  UI 线程 轮询刷新
    Worker 线程独占 serial：连一次、等 ready、发命令、取图、落盘。
    按钮只往 queue 里投一个任务，绝不在 UI 线程里碰串口。
"""
from __future__ import annotations

import argparse
import json
import queue
import re
import sys
import threading
import time
import traceback
from datetime import datetime
from pathlib import Path

import serial

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass

# ---------------------------------------------------------------- 路径 / 常量
ROOT = next((p for p in [Path(__file__).resolve()] + list(Path(__file__).resolve().parents)
        if (p / "esp32").is_dir()), Path(__file__).resolve().parents[2])   # 项目根（向上找含 esp32 的那一层）
SHOTS_DIR = ROOT / "runs" / "shots"                 # 默认存图文件夹
# 窗口里选的"存图文件夹"记在这里，下次启动沿用（换目录不用每次重选）
UI_CFG = ROOT / "runs" / ".shutter_ui.json"
DEFAULT_PORT = "COM4"
BAUD = 115200

# "初始化已经跑完、可以安全写串口"的证据。
# `[infer] yolo ready` 是 setup() 里 TflmInfer::begin() 的最后一行；但**热接**（板子早就在跑，
# 只是我们才打开串口）时那行早发完了 —— 没人读 = 丢弃。所以再认两条只会在 setup 之后
# 反复出现的日志（[idle] 倒计时阶段每秒一条、[run] 主循环每 3 帧一条）。
# 这三条判据和 tools\\board_accept.py、tools\\sd_bringup.py 完全一致。
READY_MARKS = (b"yolo ready", b"[idle]", b"[run]")

CLS_NAME = {0: "blue", 1: "red"}
# BGR，和 pc\\box_img.py 的 COLORS 一致：蓝类用橙框（醒目），红类用红框
COLORS = {0: (255, 160, 0), 1: (0, 0, 255)}

# ---- 串口行的解析（全部按固件里实际 printf 的格式写死，不做模糊匹配）----
RE_OK = re.compile(r"\[s\] OK n=(\d+) infer=(\d+)ms")
RE_DET = re.compile(r"\[s\] det (\d) ([\d.]+) (-?[\d.]+) (-?[\d.]+) (-?[\d.]+) (-?[\d.]+)")
RE_DEC = re.compile(r"\[s\] dec c=(\S+) e=([+\-][\d.]+) area=([\d.]+) top=([\d.]+) "
                    r"btm=([\d.]+) yest=([+\-][\d.]+) cf=([\d.]+)")
RE_JPG = re.compile(r"\[s\] jpg (\S+) (\d+)B dec=(\d+)ms infer=(\d+)ms json=(\S+)")
RE_FAIL = re.compile(r"\[s\] FAIL\s*(.*)")
RE_MODEL = re.compile(r"\[model\] 来源=(\S+)\s+文件名=(\S+)\s+大小=(\d+) B\s+crc32=0x([0-9A-Fa-f]{8})")
# 固件 [stat] 里的分区占用行（2026-11-25 新加）：
#   [stat] fs littlefs=987136/1048576 B (94%)  sd=8/14996 MB  evroot=/sdcard
RE_FS = re.compile(r"\[stat\] fs littlefs=(\d+)/(\d+) B \((\d+)%\)\s+"
                   r"sd=(\d+)/(\d+) MB\s+evroot=(\S+)")
RE_BEGIN = re.compile(r"=== BEGIN (\S+) \((\d+) bytes\) ===")
# cmd_*.jsonl 里每一行的 line 字段（固件 drainCmdEvidence() 写死的格式）：
#   {"t":1234,"line":"$CMD,225,E,0"}
RE_CMD_REC = re.compile(r"^\$CMD,(\d+),([A-Za-z]),(-?\d+)$")

SHOT_TIMEOUT = 10.0        # 等 [s] END 的上限（任务书：10 s）
FETCH_TIMEOUT = 25.0       # p 拉一张 4~10 KB 的图（hex 后 ~2 倍），115200 下够
READY_TIMEOUT = 30.0       # 首次连上等 ready（模型从 SD 读 2.9 MB 要时间）
RECONNECT_TIMEOUT = 12.0   # 断线重连等 ready
RETRY_SLEEP = 3.0          # 连不上就定时重试

# ---- 「导出指令文件」----
# 板端证据文件名写死在这里（固件 evidenceBegin() / drainCmdEvidence() 那一套）：
#   <evroot>/logs/cmd_%03d.jsonl  ← 发给 STM32 的指令流（10 Hz，本功能的主交付物）
#   <evroot>/logs/run_%03d.jsonl  ← 每张照片一行（和 cmd 配合才看得懂）
#   <evroot>/logs/ack_%03d.jsonl  ← STM32 回执（有就顺手带走）
#   <evroot>/logs/rec_%03d.jsonl  ← 电控回传的 E8 执行记录（有就顺手带走）
CMD_DIR = ROOT / "runs" / "cmd"     # 导出根：runs\cmd\<YYYYMMDD_HHMMSS>_run<N>\
CMD_EVID_DIR = "logs"               # evroot 下面的证据目录名
CMD_RUN_PROBE_MAX = 20              # 固件 stat 里没有轮次号 → 从 run_001 往后试，最多试到 20
CMD_PROBE_TIMEOUT = 3.0             # 探测"这一轮在不在"（板子主循环可能正卡在 ~2 s 的推理里）
CMD_MAIN_TIMEOUT = 60.0             # cmd_*.jsonl 几十 KB，hex 后 ×2，115200 下要留够
CMD_OPT_TIMEOUT = 8.0               # ack_/rec_ 是附赠的，失败不报错

# 没有串口时给用户看的话（需求原文，别改口径：这是已知的 USB CDC 卡死问题）
NO_PORT_TIP = (
    "没有可用的串口。请检查：\n"
    "① USB 线是否插好、板子是否上电\n"
    "② 是不是 USB CDC 卡死了 —— 用 esptool 烧一次就能恢复\n"
    "   （已知问题：上次会话关闭后，主机→板子方向会永久卡死）"
)


class ShutterError(RuntimeError):
    """快门链路上任何一步失败（消息直接显示在状态栏）。"""

    def __init__(self, msg: str, lines: list[str] | None = None):
        super().__init__(msg)
        self.lines = lines or []


# =====================================================================
# 1. 串口会话（只在 Worker 线程里用；所有写操作必须先过 wait_ready）
# =====================================================================
class Board:
    def __init__(self, port: str = DEFAULT_PORT, baud: int = BAUD, echo=print):
        self.port = port
        self.baud = baud
        self.echo = echo
        self.sp: serial.Serial | None = None
        self.ready = False
        self.seen_ready = ""
        self.boot_lines: list[str] = []
        # 最近一次 fetch_file 的结果摘要（板端 BEGIN 行里报的字节数 / 实际收到多少）。
        # 「导出指令文件」用它做"本地字节数 == 板上字节数"的校验；拍照那条路径不看它。
        self.last_fetch: dict = {}

    # ---- 开关 ----
    def open(self) -> None:
        if self.sp:
            self.close()
        sp = serial.Serial()
        sp.port = self.port
        sp.baudrate = self.baud
        sp.timeout = 0.3
        sp.write_timeout = 10.0
        # ★ 先设 DTR/RTS 再 open：pyserial 在 open 时才真正拉电平，这样"打开串口"
        #   不会变成一次复位脉冲（板子被复位 = 我们要重等 ready，还可能撞上启动窗口）。
        for line in ("dtr", "rts"):
            try:
                setattr(sp, line, False)
            except Exception:
                pass
        sp.open()
        self.sp = sp
        self.ready = False
        self.seen_ready = ""

    def close(self) -> None:
        self.ready = False
        if self.sp:
            try:
                self.sp.close()
            except Exception:
                pass
        self.sp = None

    @staticmethod
    def _com_pnp_id(port: str) -> str:
        """把 COM4 这类名字换成 PnP DeviceID（给 pnputil 用）。"""
        ps = (
            "Get-CimInstance Win32_PnPEntity | "
            f"Where-Object {{ $_.Name -match '\\({port}\\)' }} | "
            "Select-Object -First 1 -ExpandProperty DeviceID"
        )
        try:
            r = subprocess.run(["powershell", "-NoProfile", "-Command", ps],
                               capture_output=True, text=True, timeout=20)
            return (r.stdout or "").strip().splitlines()[0].strip() if r.stdout.strip() else ""
        except Exception:
            return ""

    def replug_usb(self) -> bool:
        """让 Windows 重启这个 USB 设备（等价拔插线），再重开端口。

        实测（2026-12）：ESP32-S3 的 USB CDC 收方向坏死时，脉冲复位只能救一部分；
        用 pnputil 重启设备能确实恢复一次。需要管理员权限。
        返回 True 表示执行过重启动作。
        """
        dev = self._com_pnp_id(self.port)
        if not dev:
            return False
        self.close()
        try:
            subprocess.run(["pnputil", "/restart-device", dev],
                           capture_output=True, text=True, timeout=60)
        except Exception:
            return False
        time.sleep(4.0)          # 等它重新枚举
        self.ready = False
        self.seen_ready = ""
        return True

    def pulse_reset(self) -> None:
        """USB CDC 写路径卡死时的硬恢复：DTR/RTS 脉冲让 ESP32-S3 复位。

        为什么要这一步（实测 2026-12）：
          这块板是 ESP32-S3 原生 USB CDC。只要写路径坏死一次（Windows 报
          PermissionError 13 / '设备不识别此命令' / WinError 22），后面所有写都会
          继续失败，单纯 close()+open() 救不回来 —— **必须让芯片复位重新枚举**。
          DTR/RTS 脉冲等价于"拔插 USB 线"，但不用手去插。
        """
        self.close()
        time.sleep(0.4)
        sp = serial.Serial()
        sp.port = self.port
        sp.baudrate = self.baud
        sp.timeout = 0.3
        try:
            sp.open()                      # 默认拉 DTR/RTS → 对 S3 相当于一次复位脉冲
            try:
                sp.dtr = False
                sp.rts = True
                time.sleep(0.15)
                sp.rts = False
                time.sleep(0.15)
                sp.dtr = False
            except Exception:
                pass
        finally:
            try:
                sp.close()
            except Exception:
                pass
        time.sleep(1.2)                    # 等它重新枚举
        self.ready = False
        self.seen_ready = ""

    # ---- 读 ----
    def read_until_any(self, marks, timeout: float, collect: bool = True) -> tuple[bool, str]:
        """读到 marks 里任意一个出现为止；返回 (命中与否, 这段文本)。"""
        assert self.sp
        t0 = time.time()
        buf = b""
        while time.time() - t0 < timeout:
            chunk = self.sp.read(4096)
            if not chunk:
                continue
            buf += chunk
            if any(m in buf for m in marks):
                txt = buf.decode("utf-8", "replace")
                if collect:
                    self._dump(txt)
                return True, txt
        txt = buf.decode("utf-8", "replace")
        if collect:
            self._dump(txt)
        return False, txt

    def read_for(self, seconds: float, collect: bool = True) -> str:
        assert self.sp
        t0 = time.time()
        buf = b""
        while time.time() - t0 < seconds:
            chunk = self.sp.read(4096)
            if chunk:
                buf += chunk
        txt = buf.decode("utf-8", "replace")
        if collect:
            self._dump(txt)
        return txt

    def _dump(self, txt: str) -> None:
        for line in txt.splitlines():
            if line.strip():
                self.boot_lines.append(line)
                if self.echo:
                    self.echo(line)

    # ---- 等 ready（**写任何字节之前必须过这一关**）----
    def wait_ready(self, timeout: float = READY_TIMEOUT) -> bool:
        if self.ready:
            return True
        hit, txt = self.read_until_any(READY_MARKS, timeout)
        if hit:
            for mk in READY_MARKS:
                if mk.decode() in txt:
                    self.seen_ready = mk.decode()
                    break
            self.ready = True
        return hit

    # ---- 写 ----
    def send(self, text: str) -> None:
        if not self.ready:
            raise ShutterError("铁律：没看到 [infer] yolo ready 之前不许往串口写字节")
        assert self.sp
        self.sp.write(text.encode("ascii"))
        self.sp.flush()

    # ---- 模型来源 + crc（状态栏要用）----
    # ⚠ 读法必须是"读到目标行出现为止"，不能 read_for(固定秒数)：板子一次主循环要
    #   2~2.5 s（推理），命令响应可能落在窗口之后。第一版用 read_for(2.2) 就漏了。
    def _read_until_re(self, regex, seconds: float, send: str) -> tuple[str, "re.Match | None"]:
        assert self.sp
        self.sp.reset_input_buffer()
        self.send(send)
        t0 = time.time()
        buf = b""
        while time.time() - t0 < seconds:
            chunk = self.sp.read(4096)
            if not chunk:
                continue
            buf += chunk
            txt = buf.decode("utf-8", "replace")
            for line in txt.splitlines():
                m = regex.search(line)
                if m:
                    return line.strip(), m
        return buf.decode("utf-8", "replace").strip(), None

    def model_info(self, seconds: float = 8.0) -> dict:
        info = {"source": "", "name": "", "bytes": 0, "crc": "", "raw": ""}
        try:
            line, m = self._read_until_re(RE_MODEL, seconds, "m\n")
        except ShutterError:
            return info
        if m:
            info.update(source=m.group(1), name=m.group(2), bytes=int(m.group(3)),
                        crc="0x" + m.group(4).upper(), raw=line)
        return info

    # ---- stat：分区占用（状态栏用）----
    # 为什么要它：板子内部 LittleFS 只有 1 MB，证据日志长满后**连存图都会失败**
    # （实测 shot.jpg 被截断成整块 4096 B）。现在证据已经改写到 SD，但这条仍然有用：
    # 一眼能看到 LittleFS 快满了 / SD 还剩多少。
    def fs_info(self, seconds: float = 8.0) -> dict:
        info = {"text": "", "evroot": "", "lfs_pct": -1, "lfs_used": 0, "lfs_total": 0,
                "sd_used_mb": 0, "sd_total_mb": 0}
        try:
            line, m = self._read_until_re(RE_FS, seconds, "stat\n")
        except ShutterError:
            return info
        if m:
            info.update(lfs_used=int(m.group(1)), lfs_total=int(m.group(2)),
                        lfs_pct=int(m.group(3)), sd_used_mb=int(m.group(4)),
                        sd_total_mb=int(m.group(5)), evroot=m.group(6),
                        text=line.replace("[stat] fs ", ""))
        return info

    # ---- c：清板子证据文件（/logs + /frames，LittleFS 与 SD 都清）----
    # 为什么工具里要带这个：板子内部只有 1 MB，证据日志曾经把它写满到写不进图
    # （2026-11-25 实测）。现在证据改写到 SD 了，但旧文件/换卡后仍可能需要清。
    # 这是**破坏性**操作（删板子上的证据），只由用户在窗口里点确认后才发。
    def clean(self, timeout: float = 25.0) -> str:
        assert self.sp
        self.sp.reset_input_buffer()
        self.send("c\n")
        t0 = time.time()
        buf = b""
        while time.time() - t0 < timeout:
            chunk = self.sp.read(4096)
            if not chunk:
                continue
            buf += chunk
            if "现用" in buf.decode("utf-8", "replace"):
                break
        txt = buf.decode("utf-8", "replace")
        hit = [l for l in txt.splitlines() if l.startswith("[ctl]")]
        return hit[-1].strip() if hit else txt.strip()[-200:]

    # ---- 快门：发 s → 收 [s] OK/det/dec/END ----
    def shot(self, timeout: float = SHOT_TIMEOUT) -> dict:
        assert self.sp
        self.sp.reset_input_buffer()            # 丢掉之前残留的 [idle]/[run] 噪声
        t0 = time.time()
        self.send("s\n")

        lines: list[str] = []
        dets: list[dict] = []
        res: dict | None = None
        dec: dict | None = None
        jpg: dict | None = None
        fail: str | None = None
        done = False
        buf = b""
        while not done and (time.time() - t0) < timeout:
            chunk = self.sp.read(4096)
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("utf-8", "replace").rstrip("\r")
                if not line.startswith("[s]"):
                    continue                    # [run]/[idle]/[diag] 等噪声一律忽略
                lines.append(line)
                m = RE_FAIL.match(line)
                if m:
                    fail = m.group(1).strip()
                    done = True
                    break
                m = RE_OK.match(line)
                if m:
                    res = {"n": int(m.group(1)), "infer_ms": int(m.group(2))}
                    continue
                m = RE_DET.match(line)
                if m:
                    dets.append({"cls": int(m.group(1)), "conf": float(m.group(2)),
                                 "box": [float(m.group(i)) for i in range(3, 7)]})
                    continue
                m = RE_DEC.match(line)
                if m:
                    dec = {"c": m.group(1), "e": float(m.group(2)), "area": float(m.group(3)),
                           "top": float(m.group(4)), "btm": float(m.group(5)),
                           "yest": float(m.group(6)), "cf": float(m.group(7))}
                    continue
                m = RE_JPG.match(line)
                if m:
                    jpg = {"path": m.group(1), "bytes": int(m.group(2)),
                           "dec_ms": int(m.group(3)), "infer_ms": int(m.group(4)),
                           "json": m.group(5)}
                    continue
                if line.startswith("[s] END"):
                    done = True
                    break

        if fail:
            raise ShutterError(f"板子回 FAIL：{fail}", lines)
        if not done:
            raise ShutterError(f"等 [s] END 超时（{timeout:.0f}s，RX 可能卡死）", lines)
        if res is None:
            raise ShutterError("收到 END 但没收到 [s] OK（固件版本对不上？）", lines)

        return {"n": res["n"], "infer_ms": res["infer_ms"], "dets": dets, "dec": dec,
                "jpg": jpg, "lines": lines, "elapsed_ms": int((time.time() - t0) * 1000)}

    # ---- p <path>：按 HEX 协议取回一个文件 ----
    def fetch_file(self, path: str, timeout: float = FETCH_TIMEOUT, tries: int = 3,
                   want_jpeg: bool | None = None) -> bytes:
        assert self.sp
        if want_jpeg is None:                      # 只有 .jpg 才查 SOI/EOI，json/txt 不查
            want_jpeg = path.lower().endswith((".jpg", ".jpeg"))
        last_err = ""
        for attempt in range(1, tries + 1):
            self.sp.reset_input_buffer()
            self.send(f"p {path}\n")
            data = bytearray()
            expect = 0
            begun = False
            ended = False
            buf = b""
            t0 = time.time()
            while not ended and (time.time() - t0) < timeout:
                chunk = self.sp.read(8192)
                if not chunk:
                    continue
                buf += chunk
                while b"\n" in buf:
                    raw, buf = buf.split(b"\n", 1)
                    txt = raw.decode("utf-8", "replace").strip()
                    m = RE_BEGIN.search(txt)
                    if m:
                        begun = True
                        expect = int(m.group(2))
                        continue
                    if txt.startswith("===") and "END" in txt:
                        ended = True
                        break
                    if begun and txt.startswith("HEX "):
                        body = txt[4:].strip()
                        # ⚠ 板子 dumpFile() 是分好几次 print 出来的；这期间摄像头/主循环
                        #   的日志（cam_hal: FB-OVF 这类 ISR 打印）**可能插进一行中间**。
                        #   于是只取"从头开始连续合法的那段 hex"，坏掉的整行宁可丢，
                        #   最后用总长度 / JPEG 头尾来判定要不要重试。
                        good = body.split()[0] if body.split() else ""
                        good = re.match(r"[0-9a-fA-F]*", good).group(0) if good else ""
                        if len(good) >= 2 and len(good) % 2 == 0:
                            try:
                                data += bytes.fromhex(good)
                            except ValueError:
                                pass
            blob = bytes(data)
            why: list[str] = []
            if not ended:
                why.append("没收到 END")
            if len(blob) == 0:
                why.append("一个字节都没收到")
            if want_jpeg:
                if blob[:2] != b"\xff\xd8":
                    why.append(f"头不是 FFD8（是 {blob[:2].hex()}）")
                if blob[-2:] != b"\xff\xd9":
                    # ★ 实测典型：LittleFS 写满时板端 shot.jpg 被截断成整块 4096 B，
                    #   大小对得上、但尾巴不是 FFD9 —— 这时报"被截断"，并提示清理空间。
                    why.append(f"尾不是 FFD9（是 {blob[-2:].hex()}），图被截断")
            if expect and len(blob) != expect:
                why.append(f"长度 {len(blob)}/{expect} B")
            self.last_fetch = {"path": path, "expect": expect, "bytes": len(blob),
                               "ok": not why}
            if not why:
                return blob
            last_err = f"{path} 取图失败（第 {attempt}/{tries} 次）：" + "；".join(why)
        raise ShutterError(last_err or f"{path} 取图失败")


# =====================================================================
# 2. 画框 + 落盘（复用 pc\\box_img.py 的配色/标签做法）
# =====================================================================
def _load_box_img():
    """把 pc\\box_img.py 的 NAMES/COLORS 拿过来用；拿不到就用本文件的兜底值。"""
    try:
        import importlib.util
        p = ROOT / "pc" / "box_img.py"
        spec = importlib.util.spec_from_file_location("box_img_rv", p)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)      # type: ignore[union-attr]
        return mod.NAMES, mod.COLORS
    except Exception:
        return CLS_NAME, COLORS


def annotate(jpg_bytes: bytes, dets: list[dict], scale: int = 2) -> tuple[bytes, tuple[int, int]]:
    """在板端原图上画框，放大 scale 倍（标签在小图上糊，2× 后 "blue 0.85" 才看得清）。

    配色/标签位置照抄 pc\\box_img.py 的 draw()：实心色块打底 + 白字。
    """
    import cv2
    import numpy as np

    img = cv2.imdecode(np.frombuffer(jpg_bytes, dtype=np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        raise ShutterError("拉回来的图解不开（JPEG 坏了）")
    h, w = img.shape[:2]
    big = cv2.resize(img, (w * scale, h * scale), interpolation=cv2.INTER_LINEAR)
    names, colors = _load_box_img()
    th = max(2, 2 * scale // 2)
    for d in dets:
        x0, y0, x1, y1 = d["box"]
        p1 = (max(0, int(x0 * scale)), max(0, int(y0 * scale)))
        p2 = (min(big.shape[1] - 1, int(x1 * scale)), min(big.shape[0] - 1, int(y1 * scale)))
        col = colors.get(d["cls"], (0, 255, 0))
        cv2.rectangle(big, p1, p2, col, th)
        label = f"{names.get(d['cls'], d['cls'])} {d['conf']:.2f}"
        fs = 0.45 * scale
        (tw, tht), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, fs, 1)
        ty = p1[1] - 4 if p1[1] - tht - 6 > 0 else p1[1] + tht + 6
        cv2.rectangle(big, (p1[0], ty - tht - 4), (p1[0] + tw + 4, ty + 2), col, -1)
        cv2.putText(big, label, (p1[0] + 2, ty - 2),
                    cv2.FONT_HERSHEY_SIMPLEX, fs, (255, 255, 255), 1, cv2.LINE_AA)
    ok, enc = cv2.imencode(".jpg", big, [cv2.IMWRITE_JPEG_QUALITY, 92])
    if not ok:
        raise ShutterError("标注图编码失败")
    return enc.tobytes(), (big.shape[1], big.shape[0])


def save_shot(out_dir: Path, jpg_bytes: bytes, meta: dict) -> tuple[Path, Path]:
    """存成 shot_YYYYMMDD_HHMMSS.jpg + 同名 .json（Python 写文件，encoding='utf-8'）。"""
    out_dir.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    jpg_path = out_dir / f"shot_{stamp}.jpg"
    n = 1
    while jpg_path.exists():                    # 同一秒连拍两张也不会互相覆盖
        n += 1
        jpg_path = out_dir / f"shot_{stamp}_{n}.jpg"
    jpg_path.write_bytes(jpg_bytes)
    json_path = jpg_path.with_suffix(".json")
    meta = dict(meta, file=jpg_path.name, json=json_path.name, dir=str(out_dir))
    json_path.write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
    return jpg_path, json_path


# ---------------------------------------------------------------- 窗口配置（记住选过的存图文件夹）
def load_ui_cfg() -> dict:
    try:
        return json.loads(UI_CFG.read_text(encoding="utf-8"))
    except Exception:
        return {}


def save_ui_cfg(cfg: dict) -> None:
    try:
        UI_CFG.parent.mkdir(parents=True, exist_ok=True)
        UI_CFG.write_text(json.dumps(cfg, ensure_ascii=False, indent=2), encoding="utf-8")
    except Exception:
        pass                       # 配置写不了不影响拍照


# =====================================================================
# 2.5 导出板子上的指令文件（cmd_*.jsonl 等）—— 只读解析 + 原样落盘
# =====================================================================
# 铁律：**源文件必须逐字节原样**。fetch_file() 拿回来的是 bytes，这里直接
# write_bytes() 落盘，一行都不解包重写、不加注释、不改换行。所有解析/统计
# 都只读内存里的 bytes（或者写完后 read_bytes() 再读一遍），绝不回写源文件。
# 统计结果写**另一个**派生文件（导出摘要_runNNN.txt），和源文件并排放。
# =====================================================================

def list_serial_ports() -> list:
    """当前系统能看到的串口。没板子 / USB CDC 卡死时就是空列表。"""
    try:
        from serial.tools import list_ports
        return sorted(list_ports.comports(), key=lambda p: p.device)
    except Exception:
        return []


def port_names(ports=None) -> list[str]:
    return [p.device for p in (list_serial_ports() if ports is None else ports)]


def norm_evroot(v) -> str:
    """把 [stat] fs 里的 evroot 归一成能拼路径的前缀。

    固件实际打印的是 "/sdcard" 或 "LittleFS"（见 zone2_nav.ino 的 [stat] fs 行）：
        /sdcard  → 证据在卡上，路径要带 /sdcard 前缀
        LittleFS → 证据在内部文件系统，路径就是 /logs/...
    老文档里可能写 "/littlefs"，这里一并当内部根（否则路径会变成 /littlefs/logs/...）。
    """
    v = str(v or "").strip()
    if not v or v.lower() == "littlefs" or v == "/littlefs":
        return ""
    return v.rstrip("/")


def ev_path(evroot: str, kind: str, run: int) -> str:
    """板端证据文件的完整路径（p 命令直接吃这个）。"""
    return f"{evroot}/{CMD_EVID_DIR}/{kind}_{run:03d}.jsonl"


def is_synthetic_rec(blob: bytes) -> tuple[bool, str]:
    """判断 rec_*.jsonl 是不是**台架注入**出来的假数据（`rec blast` / `rec stall`）。

    为什么需要它：固件的 `rec blast [n]`（zone2_nav.ino §rec 命令）会在**没有下位机**时
    自己造 n 条 `$REC` 帧、走同一条解析路径写进 rec_*.jsonl，用来验"800 条突发不掉帧"。
    这种文件和真数据同名混在一起，会被误读成"下位机真的回报了"。

    台架注入的三个特征（实测 800 条样本）：
      1. 条数多（默认 800）且 i 从 0 连续到 n-1
      2. seq 从一个**整千**起（1000+），而真实 seq 从 0 起、与 cmd_*.jsonl 对得上
      3. 相邻 ms 的间隔**恒定**（13 ms），真实时间戳是约 100 ms 且带抖动

    返回 (是否假, 理由)。
    """
    try:
        recs, bad = parse_jsonl(blob)
    except Exception:
        return False, ""
    if len(recs) < 50 or bad:
        return False, ""
    seqs = [r.get("seq") for r in recs if isinstance(r.get("seq"), int)]
    if len(seqs) < len(recs) * 0.9:
        return False, ""
    ms = [r.get("ms") for r in recs if isinstance(r.get("ms"), int)]
    if len(ms) < 2:
        return False, ""
    steps = [b - a for a, b in zip(ms, ms[1:])]
    if not steps:
        return False, ""
    top = max(set(steps), key=steps.count)
    same = steps.count(top)
    if min(seqs) >= 1000 and same >= len(steps) - 2:
        return True, (f"{len(recs)} 条、seq 从 {min(seqs)} 起、相邻 ms 恒为 {top} ms"
                      f"（{same}/{len(steps)}）→ 台架注入")
    return False, ""


def _as_int(v, default=None):
    try:
        return int(v)
    except (TypeError, ValueError):
        return default


def parse_jsonl(blob: bytes) -> tuple[list[dict], int]:
    """把 *_jsonl 的原始字节读成 dict 列表（**只读**）。返回 (记录, 坏行数)。"""
    recs: list[dict] = []
    bad = 0
    for raw in blob.decode("utf-8", "replace").splitlines():
        s = raw.strip()
        if not s:
            continue
        try:
            obj = json.loads(s)
        except Exception:
            bad += 1
            continue
        if isinstance(obj, dict):
            recs.append(obj)
        else:
            bad += 1
    return recs, bad


def cmd_records(blob: bytes) -> tuple[list[dict], int]:
    """cmd_*.jsonl → [{t,seq,cmd,arg,line}]（顺序不动；t 是本轮开始的相对毫秒）。"""
    recs, bad = parse_jsonl(blob)
    out: list[dict] = []
    for r in recs:
        line = str(r.get("line") or "").strip()
        m = RE_CMD_REC.match(line)
        t = _as_int(r.get("t"))
        if not m or t is None:
            bad += 1
            continue
        out.append({"t": t, "seq": int(m.group(1)), "cmd": m.group(2).upper(),
                    "arg": int(m.group(3)), "line": line})
    return out, bad


CMD_ORDER = ("F", "L", "R", "S", "B", "E")


def cmd_distribution(cmds: list[dict]) -> list[tuple[str, int]]:
    """按固定顺序 F L R S B E 统计（答辩时一眼能对上协议 §2 的命令表）。"""
    from collections import Counter
    c = Counter(x["cmd"] for x in cmds)
    order = [k for k in CMD_ORDER if k in c]
    order += [k for k in sorted(c) if k not in CMD_ORDER]
    return [(k, c[k]) for k in order]


def dist_text(dist) -> str:
    return "  ".join(f"{k}={n}" for k, n in dist)


def cmd_span(cmds: list[dict]) -> tuple[int, int]:
    if not cmds:
        return 0, 0
    ts = [c["t"] for c in cmds]
    return min(ts), max(ts)


def cmd_timeline(cmds: list[dict], max_buckets: int = 60) -> list[str]:
    """每 1 秒一档：`  0s  S,0 ×6`（同一档里按 (cmd,arg) 聚合，保持首次出现顺序）。"""
    from collections import Counter
    buckets: dict[int, list[tuple[str, int]]] = {}
    for c in cmds:
        sec = max(0, c["t"]) // 1000
        buckets.setdefault(sec, []).append((c["cmd"], c["arg"]))
    secs = sorted(buckets)
    if len(secs) > max_buckets:                       # 一轮 60 s，正常不会触发
        head, tail = secs[:40], secs[-10:]
        shown: list[int | None] = head + [None] + tail
    else:
        shown = list(secs)
    lines: list[str] = []
    for sec in shown:
        if sec is None:
            lines.append(f"  …（省略 {len(secs) - 50} 档）")
            continue
        cnt = Counter(buckets[sec])
        parts = [f"{k[0]},{k[1]} ×{v}" for k, v in cnt.items()]
        lines.append(f"  {sec}s  " + "  ".join(parts))
    return lines


def infer_windows(run_recs: list[dict]) -> tuple[list[tuple[int, int]], str]:
    """从 run_*.jsonl 还原**推理窗口**（规则要的"静止证据"时间段）。

    固件的时序：planStep 进 S_INFER → planInferOnce()（阻塞 ~1.9 s）→ 结束时
    planLogJson("shot") 写一行 `{"t":<本轮相对毫秒>,"phase":"S_INFER",...,"ims":<推理 ms>}`。
    所以这一行的 t 是"推理刚结束"，ims 是推理耗时 → 窗口 ≈ [t-ims, t]。
    这段里 10 Hz 任务只可能发 S（g_motionArmed 在 S_INFER 一定是 0）。
    """
    wins: list[tuple[int, int]] = []
    for r in run_recs:
        if str(r.get("phase") or "") != "S_INFER":
            continue
        t = _as_int(r.get("t"))
        if t is None:
            continue
        ims = _as_int(r.get("ims")) or 0
        wins.append((max(0, t - ims) if ims > 0 else max(0, t - 2200), t))
    wins.sort()
    merged: list[tuple[int, int]] = []
    for a, b in wins:
        if merged and a <= merged[-1][1] + 150:       # 相邻两段贴一起就合并
            merged[-1] = (merged[-1][0], max(merged[-1][1], b))
        else:
            merged.append((a, b))
    return merged, ("run_*.jsonl 的 S_INFER 行" if merged else "")


def longest_s_block(cmds: list[dict], min_len: int = 5,
                    max_gap_ms: int = 400) -> tuple[int, int] | None:
    """兜底：cmd 里最长的一段连续 S（10 Hz，间隔 ~100 ms；>400 ms 算断了）。"""
    best: list[dict] | None = None
    cur: list[dict] = []
    for c in cmds:
        if c["cmd"] != "S":
            cur = []
            continue
        if cur and c["t"] - cur[-1]["t"] > max_gap_ms:
            cur = []
        cur.append(c)
        if len(cur) >= min_len and (best is None or len(cur) > len(best)):
            best = list(cur)
    return (best[0]["t"], best[-1]["t"]) if best else None


def check_static(cmds: list[dict], run_recs: list[dict]) -> dict:
    """「S_INFER 期间是否全是 S？」—— 规则要的静止证据，必须算。

    返回 {ok: True/False/None, text, windows, n_inside, n_bad, src}
    """
    wins, src = infer_windows(run_recs)
    if not wins:
        blk = longest_s_block(cmds)
        if blk:
            wins, src = [blk], "cmd 里最长的一段连续 S（run 里没有 S_INFER 行）"
    seg = "、".join(f"{a / 1000:.1f}~{b / 1000:.1f}s" for a, b in wins[:4])
    if len(wins) > 4:
        seg += "…"
    if not wins:
        return {"ok": None, "windows": [], "n_inside": 0, "n_bad": 0, "src": "",
                "text": "无法判定（run 里没有 S_INFER 行，cmd 里也没有 ≥5 条的连续 S 段）"}
    inside = [c for c in cmds if any(a <= c["t"] <= b for a, b in wins)]
    bad = [c for c in inside if c["cmd"] != "S"]
    if not inside:
        return {"ok": None, "windows": wins, "n_inside": 0, "n_bad": 0, "src": src,
                "text": f"无法判定（{seg} 的 S_INFER 窗口里一条 cmd 都没有，证据缺失）"}
    if not bad:
        return {"ok": True, "windows": wins, "n_inside": len(inside), "n_bad": 0, "src": src,
                "text": f"是（{src}：{seg}；窗口内 {len(inside)} 条全为 S）"}
    ex = "；".join(f"{c['t'] / 1000:.2f}s {c['cmd']},{c['arg']}" for c in bad[:3])
    return {"ok": False, "windows": wins, "n_inside": len(inside), "n_bad": len(bad), "src": src,
            "text": f"否（{seg} 窗口内 {len(inside)} 条里有 {len(bad)} 条不是 S：{ex}）"}


def new_export_dir(run_no: int) -> Path:
    """runs\\cmd\\<YYYYMMDD_HHMMSS>_run<N>\\（同一秒导两次也不会互相覆盖）。"""
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    p = CMD_DIR / f"{stamp}_run{run_no}"
    n = 1
    while p.exists():
        n += 1
        p = CMD_DIR / f"{stamp}_run{run_no}_{n}"
    p.mkdir(parents=True, exist_ok=True)
    return p


def rel_to_root(p: Path) -> str:
    try:
        return str(Path(p).resolve().relative_to(ROOT))
    except Exception:
        return str(p)


def jsonl_file_check(path: Path) -> tuple[int, int]:
    """落盘后再读一遍：每行能不能 json.loads（**只读**，验完就丢）。返回 (好行, 坏行)。"""
    ok = bad = 0
    for raw in path.read_bytes().splitlines():
        s = raw.strip()
        if not s:
            continue
        try:
            json.loads(s)
            ok += 1
        except Exception:
            bad += 1
    return ok, bad


def make_summary_text(run_no: int, cmd_blob: bytes, run_blob: bytes,
                      ack_blob: bytes | None = None,
                      rec_blob: bytes | None = None) -> tuple[str, dict]:
    """生成**派生**的说明文本（给人看的），源文件一个字节都不碰。"""
    cmds, bad_cmd = cmd_records(cmd_blob)
    runs, bad_run = parse_jsonl(run_blob)
    t0, t1 = cmd_span(cmds)
    dist = cmd_distribution(cmds)
    st = check_static(cmds, runs)

    out: list[str] = []
    out.append(f"# 轮次 {run_no} 的说明（派生文件：只读上面的 cmd_{run_no:03d}.jsonl / "
               f"run_{run_no:03d}.jsonl 算出来，源文件逐字节未改）")
    out.append("")
    out.append(f"轮次 {run_no}  共 {len(cmds):,} 条  跨度 {t0:,}~{t1:,} ms")
    out.append(f"指令分布：{dist_text(dist)}")
    out.append("时间轴（每 1 秒一档）：")
    out.extend(cmd_timeline(cmds))
    out.append(f"最后一帧：{cmds[-1]['line']}" if cmds else "最后一帧：（没有指令）")
    out.append(f"结论：S_INFER 期间是否全是 S？→ {st['text']}")
    if bad_cmd or bad_run:
        out.append(f"（提示：解析时 cmd 有 {bad_cmd} 行、run 有 {bad_run} 行不是合法 JSON，"
                   f"源文件未改，原样保留）")

    out.append("")
    out.append(f"—— 附：run_{run_no:03d}.jsonl（每张照片一行，共 {len(runs)} 行）——")
    for i, r in enumerate(runs, 1):
        out.append(
            f"  #{i} t={r.get('t')}ms phase={r.get('phase')} cmd={r.get('cmd')},"
            f"{r.get('arg')} n={r.get('n')} cls={r.get('cls')} conf={r.get('conf')}"
            f" yest={r.get('yest')} aligned={r.get('aligned')} reason={r.get('reason')}")
    if ack_blob:
        ack, bad_ack = parse_jsonl(ack_blob)
        out.append("")
        out.append(f"—— 附：ack_{run_no:03d}.jsonl（STM32 回执，共 {len(ack)} 条，坏行 {bad_ack}）——")
        for r in ack[-5:]:
            out.append("  " + json.dumps(r, ensure_ascii=False)[:160])
    if rec_blob:
        rec, bad_rec = parse_jsonl(rec_blob)
        out.append("")
        out.append(f"—— 附：rec_{run_no:03d}.jsonl（E8 执行记录，共 {len(rec)} 条，坏行 {bad_rec}）——")
        for r in rec[-5:]:
            out.append("  " + json.dumps(r, ensure_ascii=False)[:160])
    info = {"n_cmd": len(cmds), "t0": t0, "t1": t1, "dist": dist, "static": st,
            "bad_cmd": bad_cmd, "bad_run": bad_run, "n_run": len(runs)}
    return "\n".join(out) + "\n", info


# =====================================================================
# 3. Worker 线程（独占串口）
# =====================================================================
class Worker(threading.Thread):
    """一个后台线程 + 两个队列：jobs（UI→板子）、ui_q（板子→UI）。

    UI 线程只投任务、只收消息，绝不碰 serial —— 串口只由本线程读写。
    """

    def __init__(self, port: str, out_dir: Path, echo=print):
        super().__init__(name="shutter-worker", daemon=True)
        self.port = port
        self.out_dir = out_dir          # 日志目录（固定）；图片目录由每次任务的 out_dir 决定
        self.echo = echo
        self.jobs: queue.Queue[dict] = queue.Queue()
        self.ui_q: queue.Queue[dict] = queue.Queue()
        self.stop_evt = threading.Event()
        self.link_evt = threading.Event()      # 连上且模型信息已拿到（--cli 靠它同步）
        self.board = Board(port, echo=echo)
        self.model: dict = {}
        self.fs: dict = {}
        self.shots = 0
        self.last_fail = ""             # 最近一次连接失败的原因（要能说清"为什么连不上"）

    # ---- 给 UI 用的投递口 ----
    def submit_shot(self, out_dir: Path | None = None) -> None:
        """投一个拍照任务；图片目录随任务一起传（窗口里改目录不影响正在跑的那张）。"""
        self.jobs.put({"kind": "shot", "out_dir": str(out_dir or self.out_dir)})

    def submit_clean(self) -> None:
        self.jobs.put({"kind": "clean"})

    def submit_export_cmd(self) -> None:
        """投一个「导出指令文件」任务（板子没就绪时先排队，连上后自动跑）。"""
        self.jobs.put({"kind": "cmd_export"})

    def post(self, kind: str, **kw) -> None:
        self.ui_q.put(dict(kind=kind, **kw))

    # ---- 落盘日志：每次尝试一行，失败原因/耗时都留档（排障用，不含图片）----
    def _log(self, text: str) -> None:
        try:
            self.out_dir.mkdir(parents=True, exist_ok=True)
            p = self.out_dir / "_shutter.log"
            if p.exists() and p.stat().st_size > 4 * 1024 * 1024:   # 简单轮转
                p.replace(p.with_suffix(".log.1"))
            with p.open("a", encoding="utf-8") as f:
                f.write(datetime.now().strftime("%Y-%m-%d %H:%M:%S ") + text + "\n")
        except Exception:
            pass

    # ---- 连接（含定时重试）----
    def _connect(self, timeout: float) -> bool:
        """连板子。失败时说清是**哪一种**失败（没串口 / 被占用 / 没回 ready）。"""
        self.link_evt.clear()
        self.last_fail = ""

        # ① 先看系统里到底有没有串口。没有 = 板子没插/没上电/USB CDC 卡死，
        #    这时连 open 都不用试（省 30 s，也不会在状态栏说一句没用的"连接失败"）。
        ports = list_serial_ports()
        names = port_names(ports)
        if not ports:
            self.last_fail = "没检测到串口（板子未连接/USB CDC 卡死）"
            self.post("link", ok=False, msg=self.last_fail, reason="no_port")
            return False
        if self.port not in names:
            self.last_fail = f"没有 {self.port}（现有串口：{', '.join(names)}）"
            self.post("link", ok=False, msg=self.last_fail, reason="no_port")
            return False

        # ② 有串口，打开。失败 = 被别的程序占用 / 驱动异常
        try:
            self.board.open()
        except Exception as e:                              # 占用 / 不存在 / 权限
            err = str(e)
            low = err.lower()
            if any(k in low for k in ("拒绝访问", "access is denied", "permissionerror",
                                      "being used", "占用", "cannot open port")):
                self.last_fail = f"{self.port} 被其他程序占用（关掉占用它的窗口/程序再试）"
            elif any(k in low for k in ("filenotfound", "找不到", "cannot find",
                                        "does not exist", "no such file")):
                self.last_fail = f"{self.port} 不存在（刚拔掉？U 口换号了？）"
            else:
                self.last_fail = f"打不开 {self.port}：{err}"
            self.post("link", ok=False, msg=self.last_fail, reason="busy")
            return False

        # ③ 打开了，但板子不说话
        hit = self.board.wait_ready(timeout)
        if not hit:
            self.last_fail = (f"{self.port} 已打开但板子没回 ready"
                              f"（{timeout:.0f}s 内没看到 [infer] yolo ready）")
            self.post("link", ok=False, msg=self.last_fail, reason="no_ready")
            self.board.close()
            return False
        self.model = self.board.model_info()
        self.fs = self.board.fs_info()          # 分区占用（littlefs/sd/证据根）
        self.link_evt.set()
        self.post("link", ok=True, msg=f"{self.port} 已就绪", model=self.model,
                  fs=self.fs, seen=self.board.seen_ready)
        return True

    @staticmethod
    def _is_cdc_stuck(exc) -> bool:
        """判断是不是"USB CDC 写路径卡死"这一类错误。

        典型文本：PermissionError(13, '设备不识别此命令。', None, 22)
                  SerialException('ClearCommError failed ... WinError 22')
                  write failed: [WinError 22]
        共同点：能打开、能读，**只有写失败**；单纯重开端口无效。
        """
        s = f"{type(exc).__name__} {exc}".lower()
        keys = ("设备不识别此命令", "winerror 22", "没有该命令", "bad command",
                "permissionerror", "access is denied", "拒绝访问",
                "write timeout", "serialtimeout", "写入超时", "clearcommerror")
        return any(k in s for k in keys)

    def _recover(self, why: str, exc=None) -> None:
        """超时/异常后的恢复：普通错误关掉重开；CDC 卡死则先脉冲复位再重开。"""
        stuck = exc is not None and self._is_cdc_stuck(exc)
        if stuck:
            self.post("link", ok=False,
                      msg=f"{why}\n→ 判定为 USB CDC 写路径卡死：发 DTR/RTS 脉冲复位板子后重连…")
            self._log("[recover] 检测到 CDC 写路径坏死（WinError 22 类），执行脉冲复位")
            try:
                self.board.pulse_reset()
                self._log("[recover] 脉冲复位完成，等板子重新枚举后重连")
            except Exception as e2:
                self._log(f"[recover] 脉冲复位失败：{e2}")
            # 复位救不回来时，再让 Windows 重启这个 USB 设备（等价拔插）
            try:
                if self.board.replug_usb():
                    self._log("[recover] 已重启 USB 设备（pnputil），重新打开端口")
            except Exception as e3:
                self._log(f"[recover] 重启 USB 设备失败：{e3}（请手动拔插 USB 线）")
        else:
            self.post("link", ok=False, msg=f"{why} → 正在重连 {self.port}…")
            self.board.close()
            time.sleep(0.3)
        self._connect(RECONNECT_TIMEOUT)

    # ---- 一次完整快门 ----
    def _do_shot(self, job: dict | None = None) -> None:
        t_wall = datetime.now()
        img_dir = Path((job or {}).get("out_dir") or self.out_dir)   # 图片存这里（窗口里可选）
        try:
            if not self.board.ready:
                raise ShutterError("串口还没就绪（等 [infer] yolo ready）")
            info = self.board.shot()                        # 1) s
            # 路径一律用板子 `[s] jpg` 里报的那一条 —— 证据根可能是 /sdcard，
            # 也可能退回 /（LittleFS），电脑侧不许自己猜
            jpg_meta = info.get("jpg") or {}
            path = jpg_meta.get("path", "/frames/shot.jpg")
            raw_jpg = self.board.fetch_file(path)           # 2) p <板子报的路径>
            # 板端 shot.json 也顺手取回来（best-effort，只为留证，失败不影响出图）
            board_json = ""
            try:
                board_json = self.board.fetch_file(
                    jpg_meta.get("json", "/logs/shot.json"), timeout=6.0,
                    tries=1).decode("utf-8", "replace").strip()
            except Exception:
                board_json = ""
            annotated, size = annotate(raw_jpg, info["dets"])   # 3) 画框
            meta = {                                        # 4) 落盘
                "ts": t_wall.isoformat(timespec="milliseconds"),
                "ts_unix": time.time(),
                "port": self.port,
                "board": "ESP32-S3-CAM / zone2_nav",
                "model": {"source": self.model.get("source", ""),
                          "name": self.model.get("name", ""),
                          "bytes": self.model.get("bytes", 0),
                          "crc32": self.model.get("crc", "")},
                "n": info["n"],
                "dets": info["dets"],
                "dec": info["dec"] or {},
                "infer_ms": info["infer_ms"],
                "board_ms": info["elapsed_ms"],
                "board_jpg": {**jpg_meta, "raw_bytes": len(raw_jpg)},
                "annotated_px": list(size),
                "board_shot_json": board_json,
                "serial_lines": info["lines"],
                "source": "tools/shutter.py",
            }
            jpg_path, json_path = save_shot(img_dir, annotated, meta)
            self.shots += 1
            self._log(f"OK  n={info['n']} infer={info['infer_ms']}ms board={info['elapsed_ms']}ms "
                      f"jpg={jpg_path.name} raw={len(raw_jpg)}B dir={jpg_path.parent}")
            self.post("shot", ok=True, jpg=str(jpg_path), json=str(json_path),
                      dets=info["dets"], dec=info["dec"], model=self.model,
                      infer_ms=info["infer_ms"], board_ms=info["elapsed_ms"],
                      n=info["n"], size=size, index=self.shots, dir=str(jpg_path.parent))
        except ShutterError as e:
            self._log(f"FAIL {e}")
            self.post("shot", ok=False, msg=str(e), lines=e.lines)
            if "超时" in str(e) or "取图" in str(e) or "不完整" in str(e):
                self._recover(f"快门失败：{e}", e)
        except Exception as e:
            self._log(f"FAIL 内部错误 {e}")
            self.post("shot", ok=False, msg=f"内部错误：{e}",
                      lines=traceback.format_exc().splitlines())
            self._recover(f"快门异常：{e}", e)

    # ---- 清板子 LittleFS（删 /logs + /frames；破坏性，只由用户点确认后发）----
    def _do_clean(self) -> None:
        try:
            if not self.board.ready:
                raise ShutterError("串口还没就绪")
            txt = self.board.clean()
            self._log(f"CLEAN {txt}")
            self.post("clean", ok=True, msg=txt)
        except Exception as e:
            self._log(f"CLEAN FAIL {e}")
            self.post("clean", ok=False, msg=str(e))

    # ---- 导出板子上的指令文件（cmd_*.jsonl 等；**原样字节**落盘）----
    def _probe_run(self, evroot: str, lines: list[str]) -> tuple[int, bytes, int, str]:
        """固件 stat 里**没有**轮次号 → 从 run_001 往后试 fetch_file，直到第一次失败。

        返回 (最大轮次, run 文件字节, 板端报的字节数, 第一个不存在的文件名)。最多试 20 轮。
        文件不存在时板子立刻回 `[cmd] 打不开 ...`，fetch_file 会空等到 timeout 再抛
        ShutterError —— 所以探测用短 timeout + tries=1。
        """
        last: tuple[int, bytes, int] | None = None
        tried: list[str] = []
        miss = ""
        n = 0
        for n in range(1, CMD_RUN_PROBE_MAX + 1):
            path = ev_path(evroot, "run", n)
            try:
                blob = self.board.fetch_file(path, timeout=CMD_PROBE_TIMEOUT, tries=1)
            except ShutterError:
                tried.append(f"run_{n:03d}✗")
                miss = f"run_{n:03d}"
                break
            expect = int((self.board.last_fetch or {}).get("expect") or 0)
            tried.append(f"run_{n:03d}✓")
            last = (n, blob, expect)
        text = " ".join(tried)
        lines.append(f"[cmd] 探测轮次：{text}")
        if last is None:
            raise ShutterError(
                "板子上没有读得到 run_*.jsonl（还没跑过一轮？刚被「清理板子空间」删了？"
                "板子正在跑这一轮时文件可能还被占着，等它跑完再点一次）")
        return last[0], last[1], last[2], miss

    def _do_export_cmd(self) -> None:
        """把板子 SD/LittleFS 上的 cmd_*.jsonl / run_*.jsonl 等**原样**导回 PC。

        流程：stat（拿 evroot）→ 探测轮次 → fetch_file 下载 → write_bytes 落盘
              → 读回来比对字节数 + 逐行 json.loads（只校验，不改文件）
              → 派生一份「导出摘要_runNNN.txt」（另起文件名，绝不碰源文件）
        """
        lines: list[str] = []
        try:
            if not self.board.ready:
                raise ShutterError("串口还没就绪（等 [infer] yolo ready）")

            # 1) stat → 证据根（/sdcard 或内部 LittleFS）
            self.post("cmd", done=False, msg="[cmd] 读 stat（拿证据根 evroot）…")
            fs = self.board.fs_info()
            evroot = norm_evroot(fs.get("evroot", ""))
            lines.append(f"[cmd] 证据根 evroot={evroot or '/'}"
                         f"（stat 报 {fs.get('evroot') or '未知'}）")

            # 2) 轮次号：stat 里没有 → 探测法
            run_n, run_blob, run_expect, miss = self._probe_run(evroot, lines)
            lines.append(f"[cmd] 当前最大轮次 run {run_n}" +
                         (f"（{miss} 不存在，探测停止）" if miss else "（探测试满 "
                          f"{CMD_RUN_PROBE_MAX} 轮仍未失败）"))

            # 3) 主文件：cmd_*.jsonl（这条才是"给下位机的指令文件"）
            self.post("cmd", done=False,
                      msg=f"[cmd] 下载 cmd_{run_n:03d}.jsonl / run_{run_n:03d}.jsonl …")
            cmd_blob = self.board.fetch_file(ev_path(evroot, "cmd", run_n),
                                             timeout=CMD_MAIN_TIMEOUT, tries=2)
            cmd_expect = int((self.board.last_fetch or {}).get("expect") or 0)
            got: list[tuple[str, bytes, int]] = [
                (f"cmd_{run_n:03d}.jsonl", cmd_blob, cmd_expect),
                (f"run_{run_n:03d}.jsonl", run_blob, run_expect),
            ]

            # 4) 附赠：ack_/rec_（有就带走，没有不报错）
            opt: list[tuple[str, bytes]] = []
            for kind in ("ack", "rec"):
                try:
                    b = self.board.fetch_file(ev_path(evroot, kind, run_n),
                                              timeout=CMD_OPT_TIMEOUT, tries=1)
                except Exception:
                    continue                    # 本批不要求，失败就跳过
                # ★ 台架注入的假 $REC（rec blast）不落盘：它冒充"下位机回报"，会误导证据链
                if kind == "rec":
                    fake, why = is_synthetic_rec(b)
                    if fake:
                        lines.append(f"[cmd] 跳过 {kind}_{run_n:03d}.jsonl：{why}（不当作证据）")
                        self._log(f"CMDEXPORT 跳过 rec_{run_n:03d}.jsonl（台架注入：{why}）")
                        continue
                got.append((f"{kind}_{run_n:03d}.jsonl", b,
                            int((self.board.last_fetch or {}).get("expect") or 0)))
                opt.append((kind, b))

            # 5) 原样落盘 + 回读校验（write_bytes 不做任何换行/编码转换）
            out_dir = new_export_dir(run_n)
            written: list[dict] = []
            for name, blob, expect in got:
                p = out_dir / name
                p.write_bytes(blob)             # ★ 一个字节都不改
                back = p.read_bytes()
                if back != blob:
                    raise ShutterError(f"{name} 落盘后读回来内容不一致"
                                       f"（{len(back)} B vs {len(blob)} B）")
                if expect and len(blob) != expect:
                    raise ShutterError(f"{name} 字节数和板端报的不一致"
                                       f"（本地 {len(blob)}，板端 {expect}）")
                n_lines = len(blob.splitlines())
                ok_json, bad_json = (jsonl_file_check(p) if name.endswith(".jsonl") else (0, 0))
                written.append({"name": name, "bytes": len(blob), "expect": expect,
                                "lines": n_lines, "ok_json": ok_json, "bad_json": bad_json})
                self._log(f"CMDEXPORT {name} {len(blob)}B expect={expect} lines={n_lines} "
                          f"dir={rel_to_root(out_dir)}")

            # 6) 派生摘要（可选附加物：独立文件名，绝不覆盖/改写源文件）
            summary_name = ""
            info: dict = {}
            try:
                ack_blob = next((b for k, b in opt if k == "ack"), None)
                rec_blob = next((b for k, b in opt if k == "rec"), None)
                text, info = make_summary_text(run_n, cmd_blob, run_blob, ack_blob, rec_blob)
                sp = out_dir / f"导出摘要_run{run_n:03d}.txt"
                sp.write_text(text, encoding="utf-8")
                summary_name = sp.name
            except Exception as e:              # 摘要失败不影响源文件导出
                lines.append(f"[cmd] 摘要生成失败（源文件已导出，不受影响）：{e}")

            # 7) 日志摘要
            rel = rel_to_root(out_dir)
            lines.append(f"[cmd] run {run_n}  已导出 {len(written)} 个文件 -> {rel}")
            for w in written:
                chk = (f"板端 {w['expect']:,} B，逐字节一致" if w["expect"]
                       else "板端未报大小，已回读逐字节一致")
                lines.append(f"[cmd]   {w['name']:<17s} {w['bytes']:>8,} 字节"
                             f" {w['lines']:>6,} 行  （{chk}）")
            n_bad_json = sum(w["bad_json"] for w in written)
            n_ok_json = sum(w["ok_json"] for w in written)
            lines.append(f"[cmd] 校验: {len(written)}/{len(written)} 个文件回读一致；"
                         f"json.loads 通过 {n_ok_json:,} 行"
                         + (f"，坏行 {n_bad_json}（源文件没动，可能是板子在写）"
                            if n_bad_json else ""))
            if info:
                dist = dist_text(info["dist"])
                lines.append(f"[cmd] 指令分布: {dist}   （共 {info['n_cmd']:,} 条）")
                lines.append(f"[cmd] 时间跨度: {info['t0']:,} ~ {info['t1']:,} ms")
                lines.append(f"[cmd] 推理期间: {info['static']['text']}")
            if summary_name:
                lines.append(f"[cmd] 摘要（派生文件，源文件未改）: {summary_name}")
            lines.append(f"[cmd] 目录: {out_dir}")

            self.post("cmd", done=True, ok=True, lines=lines, dir=str(out_dir), run=run_n)
        except ShutterError as e:
            self._log(f"CMDEXPORT FAIL {e}")
            lines.append(f"[cmd] 导出失败：{e}")
            self.post("cmd", done=True, ok=False, msg=str(e), lines=lines)
        except Exception as e:
            self._log(f"CMDEXPORT FAIL 内部错误 {e}")
            lines.append(f"[cmd] 导出失败（内部错误）：{e}")
            self.post("cmd", done=True, ok=False, msg=f"内部错误：{e}", lines=lines)

    # ---- 线程主体 ----
    def run(self) -> None:
        attempt = 0
        while not self.stop_evt.is_set():
            if not self.board.ready:
                attempt += 1
                self.post("link", ok=False, msg=f"正在连接 {self.port}…（第 {attempt} 次）")
                if not self._connect(READY_TIMEOUT):
                    # 失败原因跟着"3s 后重试"一起报，别只说一句连接失败
                    self.post("link", ok=False,
                              msg=f"连接失败，{RETRY_SLEEP:.0f}s 后重试",
                              detail=self.last_fail)
                    for _ in range(int(RETRY_SLEEP * 10)):
                        if self.stop_evt.is_set():
                            return
                        time.sleep(0.1)
                    continue
                attempt = 0
            try:
                job = self.jobs.get(timeout=0.2)
            except queue.Empty:
                continue
            if job.get("kind") == "shot":
                self._do_shot(job)
            elif job.get("kind") == "clean":
                self._do_clean()
            elif job.get("kind") == "cmd_export":
                self._do_export_cmd()
        self.board.close()


# =====================================================================
# 4. tkinter 界面
# =====================================================================
class App:
    # 预览框 360×270（板端 320×240 的 1.125 倍，还是 4:3 不变形）。
    # 从 480×360 缩下来是**为了给下面的「导出日志」腾地方**：窗口本来就顶到屏幕下沿
    # （本机工作区只有 827 逻辑高），再往上加东西就会把状态栏挤到任务栏底下去。
    IMG_W, IMG_H = 360, 270

    def __init__(self, root, port: str, out_dir: Path, echo=print):
        import tkinter as tk
        from tkinter import ttk

        self.tk = tk
        self.ttk = ttk
        self.root = root
        self.out_dir = out_dir
        self.echo = echo
        self.busy = False
        self.last_png = None            # 防止 PhotoImage 被 GC
        self.ready = False
        self.export_queued = False      # 「导出指令文件」是否已排队（板子没 ready 时）

        root.title("区域二 快门")
        # 固定位置贴着屏幕左上：这台机器是 125% 缩放，768 逻辑高 ≈ 990 物理像素，
        # 从 y=0 开始放才不会把最下面那两行状态栏顶出屏幕（截窗口图时要能看全）。
        # 786 是加了「导出日志」之后的高度：本机工作区只有 827 逻辑高（1080 物理屏，任务栏
        # 占 37），786 + 标题栏 ≈ 824，刚好卡在 827 里面。再高就把状态栏顶到任务栏底下了。
        root.geometry("560x786+190+0")
        root.minsize(540, 700)

        # ---- 状态栏先 pack（side=bottom）→ 永远留出位置，不会被上面的图挤掉 ----
        bar = ttk.Frame(root, padding=(12, 4, 12, 8))
        bar.pack(fill="x", side="bottom")
        self.st_link = tk.Label(bar, text=f"串口：{port} 未连接", font=("Microsoft YaHei UI", 9),
                                fg="#b91c1c", anchor="w")
        self.st_link.grid(row=0, column=0, sticky="w")
        self.st_model = tk.Label(bar, text="模型：—", font=("Microsoft YaHei UI", 9), anchor="w")
        self.st_model.grid(row=1, column=0, sticky="w")
        self.st_time = tk.Label(bar, text="耗时：—", font=("Microsoft YaHei UI", 9), anchor="w")
        self.st_time.grid(row=2, column=0, sticky="w")
        self.st_save = tk.Label(bar, text="刚存：—", font=("Microsoft YaHei UI", 8),
                                fg="#6b7280", anchor="w")
        self.st_save.grid(row=3, column=0, sticky="w")
        bar.columnconfigure(0, weight=1)

        # ---- 大按钮 ----
        top = ttk.Frame(root, padding=(12, 10, 12, 4))
        top.pack(fill="x")
        self.btn = tk.Button(top, text="拍照 + 识别", font=("Microsoft YaHei UI", 20, "bold"),
                             bg="#1f6feb", fg="white", activebackground="#1858c0",
                             activeforeground="white", relief="raised", bd=2,
                             # ★ takefocus=0 是必须的：Tk 的 Button 默认绑定 <Key-space> →
                             #   invoke()，而窗口一弹出来按钮就是"第一个可取焦控件"。实测踩过：
                             #   在别的窗口里打字（中文输入法候选词也发空格）时，空格被送到本窗口，
                             #   快门就自己按了一下。禁掉键盘取焦后只有鼠标点才拍。
                             takefocus=0,
                             state="disabled", command=self.on_click)
        self.btn.pack(fill="x", ipady=12)

        # ---- 提示 / 错误行（红字）----
        self.hint = tk.Label(root, text="正在连接板子…（没看到 [infer] yolo ready 之前按钮是灰的）",
                             font=("Microsoft YaHei UI", 9), fg="#b45309", anchor="w",
                             justify="left", wraplength=520)
        self.hint.pack(fill="x", padx=12)

        # ---- 最近一张图（固定 400×300 的画面框；用 pack_propagate(False) 锁死尺寸，
        #      绝不能靠 Label 的 width/height —— 那单位是**字符**，没图时会把窗口撑爆）----
        box = ttk.LabelFrame(root, text=" 最近一张（带框）", padding=6)
        box.pack(fill="none", expand=False, padx=12, pady=(6, 4))
        holder = tk.Frame(box, width=self.IMG_W, height=self.IMG_H, bg="#111418")
        holder.pack_propagate(False)
        holder.pack()
        self.img_label = tk.Label(holder, text="还没有照片", bg="#111418", fg="#9aa4b2")
        self.img_label.pack(fill="both", expand=True)

        # ---- 工具行（必须**在表格之前** pack，并且用 side="bottom"：
        #      表格是 expand=True，pack 顺序靠后的控件在空间不足时会被挤成 0 高，
        #      第一版把它放在表格后面，结果按钮直接看不见了）----
        # 清板子空间：板子只有 1 MB LittleFS，证据日志长满后任何写盘都会失败，
        # 实测会把 /frames/shot.jpg 截断成整块 4096 B（[s] 报 OK、电脑侧取到坏图）。
        tools_row = ttk.Frame(root)
        tools_row.pack(fill="x", side="bottom", padx=12, pady=(2, 2))
        self.clean_btn = tk.Button(tools_row, text="清理板子空间（删板子 /logs + /frames）",
                                   font=("Microsoft YaHei UI", 8), takefocus=0,
                                   state="disabled", command=self.on_clean)
        self.clean_btn.pack(side="right")
        # 导出指令文件：放在「清理板子空间」左边。
        # ★ 故意**不随连接状态置灰**：没板子的时候点它要能弹出"没有可用的串口"那段提示，
        #   而不是变成个点了没反应的死按钮（见 on_export / NO_PORT_TIP）。
        self.export_btn = tk.Button(tools_row, text="导出指令文件", font=("Microsoft YaHei UI", 8),
                                    takefocus=0, command=self.on_export)
        self.export_btn.pack(side="right", padx=(0, 4))
        self.st_fs = tk.Label(tools_row, text="板子存储：—", font=("Microsoft YaHei UI", 8),
                              fg="#6b7280", anchor="w")
        self.st_fs.pack(side="left")

        # ---- 导出日志（界面下方的日志区）----
        # 位置：工具行上面、存图文件夹行下面（都是 side="bottom"，打包早的在更下面）。
        # 5 行字高 ≈ 84 px；摘要一行 6~8 条，多了可以滚。
        logf = ttk.LabelFrame(root, text=" 导出日志", padding=(6, 2))
        logf.pack(fill="x", side="bottom", padx=12, pady=(2, 2))
        self.log_text = tk.Text(logf, height=5, font=("Microsoft YaHei UI", 8), wrap="word",
                                bg="#0b0f14", fg="#d1d5db", insertbackground="#d1d5db",
                                relief="flat", padx=4, pady=2, state="disabled")
        log_sb = ttk.Scrollbar(logf, orient="vertical", command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=log_sb.set)
        log_sb.pack(side="right", fill="y")
        self.log_text.pack(side="left", fill="both", expand=True)
        self.log("[cmd] 日志区：点「导出指令文件」后，板子上的 cmd_*.jsonl / run_*.jsonl "
                 "会原样导到 runs\\cmd\\…，摘要 / 字节校验 / 失败原因都打在这里。")

        # ---- 存图文件夹（可选择）+ 打开 ----
        # 同样必须在表格之前 pack（side="bottom"），否则会被 expand 的表格挤没。
        dir_row = ttk.Frame(root)
        dir_row.pack(fill="x", side="bottom", padx=12, pady=(0, 2))
        self.dir_btn = tk.Button(dir_row, text="选择文件夹…", font=("Microsoft YaHei UI", 8),
                                 takefocus=0, command=self.on_choose_dir)
        self.dir_btn.pack(side="right")
        self.open_btn = tk.Button(dir_row, text="打开", font=("Microsoft YaHei UI", 8),
                                  takefocus=0, command=self.on_open_dir)
        self.open_btn.pack(side="right", padx=(0, 4))
        self.st_dir = tk.Label(dir_row, text=f"存图文件夹：{out_dir}",
                               font=("Microsoft YaHei UI", 8), fg="#374151", anchor="w")
        self.st_dir.pack(side="left", fill="x", expand=True)

        # ---- 检测结果表格 ----
        tbl = ttk.LabelFrame(root, text=" 检测结果", padding=6)
        tbl.pack(fill="both", expand=True, padx=12, pady=4)
        cols = ("cls", "conf", "box")
        self.tree = ttk.Treeview(tbl, columns=cols, show="headings", height=5)
        for c, t, wd in (("cls", "类别", 90), ("conf", "置信度", 80), ("box", "框 (x0,y0,x1,y1)", 300)):
            self.tree.heading(c, text=t)
            self.tree.column(c, width=wd, anchor="w")
        self.tree.pack(fill="both", expand=True)
        self.tbl_note = tk.Label(tbl, text="", font=("Microsoft YaHei UI", 9), fg="#9aa4b2",
                                 anchor="w")
        self.tbl_note.pack(fill="x")

        # ---- 后台线程 ----
        self.worker = Worker(port, out_dir, echo=echo)
        self.worker.start()
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        root.focus_set()          # 焦点给 toplevel 自己，别落到按钮上（理由见上面 takefocus=0）
        root.after(120, self.poll)

    # ---- 按钮 ----
    def on_choose_dir(self) -> None:
        """选存图文件夹（tkinter 原生目录选择框），选完立刻生效并记住。"""
        from tkinter import filedialog
        if self.busy:
            return
        p = filedialog.askdirectory(initialdir=str(self.out_dir), title="选择存图文件夹",
                                    mustexist=False)
        if not p:
            return                      # 用户点了取消
        self.set_out_dir(Path(p))

    def set_out_dir(self, p: Path) -> None:
        """切换存图目录：先真写一次探针文件，只读/无权限当场报错，不会等到按快门才炸。"""
        try:
            p.mkdir(parents=True, exist_ok=True)
            probe = p / ".shutter_write_test"
            probe.write_text("ok", encoding="utf-8")
            probe.unlink()
        except Exception as e:
            self.hint.config(text=f"这个文件夹不能用：{p}（{e}）", fg="#b91c1c")
            return
        self.out_dir = p
        self.st_dir.config(text=f"存图文件夹：{p}")
        save_ui_cfg({**load_ui_cfg(), "out_dir": str(p)})
        self.hint.config(text=f"之后都存到 {p}（已记住，下次打开还是这里）", fg="#15803d")

    def on_open_dir(self) -> None:
        import os
        try:
            self.out_dir.mkdir(parents=True, exist_ok=True)
            os.startfile(str(self.out_dir))          # 只支持 Windows（本机就是）
        except Exception as e:
            self.hint.config(text=f"打不开 {self.out_dir}：{e}", fg="#b91c1c")

    def on_click(self) -> None:
        if self.busy or not self.ready:
            return
        self.busy = True
        self.btn.config(state="disabled", text="拍照中…")
        self.clean_btn.config(state="disabled")
        self.export_btn.config(state="disabled")
        self.hint.config(text="已发 s，等板子拍 + 跑 YOLO…（正常 3~6 s）", fg="#b45309")
        self.worker.submit_shot(self.out_dir)     # 目录随任务走：改目录不影响在飞的那张

    def on_clean(self) -> None:
        """清板子 LittleFS（破坏性：删 /logs + /frames 里的证据文件）。"""
        from tkinter import messagebox
        if self.busy or not self.ready:
            return
        ok = messagebox.askyesno(
            "确认清理板子空间",
            "会删掉板子 LittleFS 里 /logs 和 /frames 的**全部**证据文件\n"
            "（run_*.jsonl / cmd_*.jsonl / meta_*.json / f*.jpg，实测约 600 KB）。\n\n"
            "/frames/shot.jpg 也会被删，下次按快门会重新写。\n"
            "电脑上已存的 runs\\shots\\*.jpg/.json 不受影响。\n\n确定要清吗？")
        if not ok:
            return
        self.busy = True
        self.btn.config(state="disabled")
        self.clean_btn.config(state="disabled")
        self.export_btn.config(state="disabled")
        self.hint.config(text="正在清板子 LittleFS…", fg="#b45309")
        self.worker.submit_clean()

    # ---- 日志区 ----
    def log(self, lines) -> None:
        """往界面下方的日志区追加几行（只在 UI 线程里调）。"""
        if isinstance(lines, str):
            lines = [lines]
        lines = [ln for ln in (lines or []) if str(ln).strip()]
        if not lines:
            return
        t = self.log_text
        t.config(state="normal")
        for ln in lines:
            t.insert("end", str(ln).rstrip("\n") + "\n")
        t.see("end")                       # 永远滚到最新一行
        t.config(state="disabled")

    def show_no_port_tip(self) -> None:
        """一个串口都没有时点「导出指令文件」→ 弹提示（不抛栈、不卡 UI）。"""
        from tkinter import messagebox
        self.log(["[cmd] " + s if i == 0 else "[cmd]   " + s
                  for i, s in enumerate(NO_PORT_TIP.splitlines())])
        self.hint.config(text="没有可用的串口 —— 检查 USB 线 / 板子是否上电 / USB CDC 是否卡死",
                         fg="#b91c1c")
        messagebox.showwarning("导出指令文件", NO_PORT_TIP)

    def on_export(self) -> None:
        """「导出指令文件」：把板子上的 cmd_*.jsonl / run_*.jsonl 原样导回 PC。

        串口状态的三种情况分开处理：
          ① 一个串口都没有 → 弹 NO_PORT_TIP（已知的 USB CDC 卡死问题，要求写清楚）
          ② 有串口但板子还没 ready → 任务先排队，连上后 Worker 自动跑
          ③ 已就绪 → 立刻投任务
        """
        if self.busy:
            return
        ports = list_serial_ports()
        if not ports:
            self.show_no_port_tip()
            return
        if not self.ready:
            if self.export_queued:
                self.hint.config(text="导出任务已经排着了，等板子 ready 就会自动跑",
                                 fg="#b45309")
                return
            names = "、".join(port_names(ports))
            self.export_queued = True
            self.log(f"[cmd] 检测到串口 {names}，但板子还没就绪：导出任务已排队，"
                     f"连上后自动执行。")
            self.hint.config(text=f"检测到串口 {names}，但板子还没回 ready："
                                  f"导出任务已排队，连上后自动执行", fg="#b45309")
            self.worker.submit_export_cmd()
            return
        self.busy = True
        self.btn.config(state="disabled")
        self.clean_btn.config(state="disabled")
        self.export_btn.config(state="disabled")
        self.hint.config(text="正在从板子导出指令文件…（读 stat → 探测轮次 → 下载 → 校验）",
                         fg="#b45309")
        self.log(f"[cmd] 开始导出（{self.worker.port}）…")
        self.worker.submit_export_cmd()

    # ---- 轮询 UI 队列（只在 UI 线程里更新控件）----
    def poll(self) -> None:
        try:
            while True:
                msg = self.worker.ui_q.get_nowait()
                self.handle(msg)
        except queue.Empty:
            pass
        self.root.after(120, self.poll)

    def handle(self, msg: dict) -> None:
        kind = msg["kind"]
        if kind == "link":
            self.ready = bool(msg.get("ok"))
            if self.ready:
                m = msg.get("model") or {}
                self.st_link.config(text=f"串口：{self.worker.port} 已就绪（{msg.get('seen', '')}）",
                                    fg="#15803d")
                if m.get("crc"):
                    self.st_model.config(
                        text=f"模型：{m.get('source', '?')} {m.get('crc', '')} "
                             f"{m.get('bytes', 0)} B  {Path(m.get('name') or '').name}",
                        fg="#111827")
                else:
                    self.st_model.config(text="模型：未知（敲 m 没回可解析的行）", fg="#b45309")
                if not self.busy:
                    self.btn.config(state="normal", text="拍照 + 识别")
                    self.clean_btn.config(state="normal")
                    self.export_btn.config(state="normal")
                    self.hint.config(text="板子就绪，可以按了", fg="#15803d")
                fs = msg.get("fs") or {}
                if fs.get("lfs_pct", -1) >= 0:
                    # 只有"证据还写在 LittleFS 上、且快满了"才标红：证据改到 SD 之后
                    # LittleFS 占用高也不影响存图（旧文件而已）
                    warn = fs["lfs_pct"] >= 90 and fs.get("evroot") != "/sdcard"
                    self.st_fs.config(
                        text=f"LFS {fs['lfs_used'] // 1024}/{fs['lfs_total'] // 1024}KB"
                             f"({fs['lfs_pct']}%)  SD {fs['sd_used_mb']}/"
                             f"{fs['sd_total_mb'] // 1024}GB  ev={fs.get('evroot', '?')}",
                        fg="#b91c1c" if warn else "#6b7280")
            else:
                # 失败原因分两种字段：msg = 一行结论（"连接失败，3s 后重试"），
                # detail = 到底是哪一种（没串口 / 被占用 / 没回 ready）。
                short = msg.get("detail") or msg.get("msg", "未连接")
                self.st_link.config(text=f"串口：{short}", fg="#b91c1c")
                if msg.get("msg") and "第" not in str(msg.get("msg")) and not self.busy:
                    text = msg.get("msg", "")
                    if msg.get("detail"):
                        text = f"{text} —— {msg['detail']}"
                    self.hint.config(text=text, fg="#b91c1c")
                if not self.busy:
                    self.btn.config(state="disabled", text="拍照 + 识别")
        elif kind == "shot":
            self.busy = False
            self.clean_btn.config(state="normal" if self.ready else "disabled")
            self.export_btn.config(state="normal")
            if msg.get("ok"):
                self.show_shot(msg)
                self.btn.config(state="normal" if self.ready else "disabled", text="拍照 + 识别")
            else:
                reason = str(msg.get("msg", ""))
                # 板子写盘失败（空间不足）时，直接把"点清理按钮"写进提示里
                tip = ""
                if any(k in reason for k in ("空间", "不完整", "No more free", "截断")):
                    tip = "\n→ 板子 LittleFS 满了：点右下角「清理板子空间」，再按一次拍照。"
                # 失败原因同时写进状态栏的"耗时"行（一行放不下就截断，完整原因在红字行里）
                self.st_time.config(text="耗时：本次失败 —— " + reason[:70], fg="#b91c1c")
                self.hint.config(text=f"失败：{reason}（可以再按一次重试）{tip}", fg="#b91c1c")
                self.btn.config(state="normal" if self.ready else "disabled", text="拍照 + 识别")
        elif kind == "clean":
            self.busy = False
            if msg.get("ok"):
                self.hint.config(text=f"板子空间已清理：{msg.get('msg', '')}", fg="#15803d")
                self.st_fs.config(text=f"板子存储：{msg.get('msg', '')}", fg="#15803d")
            else:
                self.hint.config(text=f"清理失败：{msg.get('msg', '')}", fg="#b91c1c")
            self.export_btn.config(state="normal")
            if self.ready:
                self.btn.config(state="normal", text="拍照 + 识别")
                self.clean_btn.config(state="normal")
        elif kind == "cmd":
            # 进度行（done=False）只往日志里追加，不动按钮
            if not msg.get("done", True):
                self.log(msg.get("msg", ""))
                return
            self.busy = False
            self.export_queued = False
            self.export_btn.config(state="normal")
            if self.ready:
                self.btn.config(state="normal", text="拍照 + 识别")
                self.clean_btn.config(state="normal")
            self.log(msg.get("lines") or [])
            if msg.get("ok"):
                self.hint.config(text=f"导出完成（run {msg.get('run', '?')}）→ {msg.get('dir', '')}",
                                 fg="#15803d")
            else:
                self.hint.config(text=f"导出失败：{msg.get('msg', '')}", fg="#b91c1c")

    def show_shot(self, msg: dict) -> None:
        from PIL import Image, ImageTk

        img = Image.open(msg["jpg"]).convert("RGB")
        img = img.resize((self.IMG_W, self.IMG_H), Image.LANCZOS)
        self.last_png = ImageTk.PhotoImage(img)
        self.img_label.config(image=self.last_png, text="")

        for row in self.tree.get_children():
            self.tree.delete(row)
        dets = msg.get("dets") or []
        for d in dets:
            b = d["box"]
            self.tree.insert("", "end", values=(
                CLS_NAME.get(d["cls"], d["cls"]),
                f"{d['conf']:.3f}",
                f"{b[0]:.0f}, {b[1]:.0f}, {b[2]:.0f}, {b[3]:.0f}"))
        self.tbl_note.config(text=f"本次 {len(dets)} 个框" if dets else "本次没有检测框（图已存）")

        m = msg.get("model") or {}
        dec = msg.get("dec") or {}
        self.st_time.config(
            text=f"耗时：板端到收到 END {msg.get('board_ms', 0)} ms"
                 f"（infer {msg.get('infer_ms', 0)} ms）"
                 f"  决策 c={dec.get('c', '?')} cf={dec.get('cf', 0):.2f}"
                 f"  第 {msg.get('index', 0)} 张",
            fg="#111827")
        self.st_model.config(
            text=f"模型：{m.get('source', '?')} {m.get('crc', '')} {m.get('bytes', 0)} B",
            fg="#111827")
        self.st_save.config(text="刚存：" + Path(msg["jpg"]).name + "  +  " +
                                 Path(msg["json"]).name)
        self.hint.config(text=f"已保存 {Path(msg['jpg']).name}"
                              f"（标注图 {msg['size'][0]}×{msg['size'][1]}）", fg="#15803d")

    # ---- 关闭 ----
    def on_close(self) -> None:
        self.worker.stop_evt.set()
        self.worker.join(timeout=1.5)
        self.root.destroy()


# =====================================================================
# 5. 入口
# =====================================================================
def run_cli(port: str, out_dir: Path, count: int) -> int:
    """无窗口模式：等价于按 count 次按钮，跑的是同一套 Worker/Board 代码。"""
    w = Worker(port, out_dir, echo=lambda s: print(s, flush=True))
    w.start()
    if not w.link_evt.wait(timeout=READY_TIMEOUT + 10):
        print("[cli] 板子没就绪，退出")
        w.stop_evt.set()
        return 2
    print(f"[cli] 模型：{w.model}")
    ok = 0
    for i in range(count):
        print(f"[cli] ==== 第 {i + 1}/{count} 张 ====", flush=True)
        w.submit_shot(out_dir)
        got = None
        t1 = time.time()
        while time.time() - t1 < SHOT_TIMEOUT + FETCH_TIMEOUT + 10:
            try:
                msg = w.ui_q.get(timeout=0.2)
            except queue.Empty:
                continue
            if msg["kind"] == "shot":
                got = msg
                break
        if got and got.get("ok"):
            ok += 1
            print(f"[cli] OK -> {got['jpg']}")
            print(f"[cli]      {got['json']}")
            print(f"[cli]      n={got['n']} infer={got['infer_ms']}ms "
                  f"board={got['board_ms']}ms")
        else:
            print(f"[cli] 失败：{(got or {}).get('msg')}")
            return 1
    w.stop_evt.set()
    w.join(timeout=2.0)
    print(f"[cli] 完成 {ok}/{count}")
    return 0 if ok == count else 1


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="区域二 快门（点一下 → ESP32 拍一张 → 板端 YOLO → 存盘）")
    ap.add_argument("--port", default=DEFAULT_PORT)
    ap.add_argument("--out", default=None,
                    help=f"存图目录（默认取窗口里上次选的；没选过就是 {SHOTS_DIR}）")
    ap.add_argument("--cli", action="store_true", help="不开窗口（自动化用）")
    ap.add_argument("--count", type=int, default=1, help="--cli 时拍几张")
    args = ap.parse_args(argv)

    # 目录优先级：--out 显式给了 > 窗口里上次选的（runs\.shutter_ui.json）> 默认 runs\shots
    if args.out:
        out_dir = Path(args.out)
    else:
        saved = load_ui_cfg().get("out_dir")
        out_dir = Path(saved) if saved else SHOTS_DIR
    if args.cli:
        return run_cli(args.port, out_dir, args.count)

    import tkinter as tk
    root = tk.Tk()
    App(root, args.port, out_dir, echo=lambda s: print(s, flush=True))
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
