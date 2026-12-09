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
    5. 窗口里刷新显示（480×360）+ 检测结果表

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
ROOT = Path(__file__).resolve().parents[1]          # D:\robot_vision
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

SHOT_TIMEOUT = 10.0        # 等 [s] END 的上限（任务书：10 s）
FETCH_TIMEOUT = 25.0       # p 拉一张 4~10 KB 的图（hex 后 ~2 倍），115200 下够
READY_TIMEOUT = 30.0       # 首次连上等 ready（模型从 SD 读 2.9 MB 要时间）
RECONNECT_TIMEOUT = 12.0   # 断线重连等 ready
RETRY_SLEEP = 3.0          # 连不上就定时重试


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

    # ---- 给 UI 用的投递口 ----
    def submit_shot(self, out_dir: Path | None = None) -> None:
        """投一个拍照任务；图片目录随任务一起传（窗口里改目录不影响正在跑的那张）。"""
        self.jobs.put({"kind": "shot", "out_dir": str(out_dir or self.out_dir)})

    def submit_clean(self) -> None:
        self.jobs.put({"kind": "clean"})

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
        self.link_evt.clear()
        try:
            self.board.open()
        except Exception as e:                              # 占用 / 不存在 / 权限
            self.post("link", ok=False, msg=f"打不开 {self.port}：{e}")
            return False
        hit = self.board.wait_ready(timeout)
        if not hit:
            self.post("link", ok=False,
                      msg=f"{self.port} 已打开，但 {timeout:.0f}s 内没看到 "
                          f"[infer] yolo ready —— 按铁律这时**不许写串口**，稍后重试")
            self.board.close()
            return False
        self.model = self.board.model_info()
        self.fs = self.board.fs_info()          # 分区占用（littlefs/sd/证据根）
        self.link_evt.set()
        self.post("link", ok=True, msg=f"{self.port} 已就绪", model=self.model,
                  fs=self.fs, seen=self.board.seen_ready)
        return True

    def _recover(self, why: str) -> None:
        """超时/异常后的恢复：关掉重开，再等一次 ready。"""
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
                self._recover(f"快门失败：{e}")
        except Exception as e:
            self._log(f"FAIL 内部错误 {e}")
            self.post("shot", ok=False, msg=f"内部错误：{e}",
                      lines=traceback.format_exc().splitlines())
            self._recover(f"快门异常：{e}")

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

    # ---- 线程主体 ----
    def run(self) -> None:
        attempt = 0
        while not self.stop_evt.is_set():
            if not self.board.ready:
                attempt += 1
                self.post("link", ok=False, msg=f"正在连接 {self.port}…（第 {attempt} 次）")
                if not self._connect(READY_TIMEOUT):
                    self.post("link", ok=False, msg=f"连接失败，{RETRY_SLEEP:.0f}s 后重试")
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
        self.board.close()


# =====================================================================
# 4. tkinter 界面
# =====================================================================
class App:
    IMG_W, IMG_H = 480, 360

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

        root.title("区域二 快门")
        # 固定位置贴着屏幕左上：这台机器是 125% 缩放，768 逻辑高 ≈ 990 物理像素，
        # 从 y=0 开始放才不会把最下面那两行状态栏顶出屏幕（截窗口图时要能看全）。
        root.geometry("560x768+190+0")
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

        # ---- 最近一张图（固定 480×360 的画面框；用 pack_propagate(False) 锁死尺寸，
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
        self.st_fs = tk.Label(tools_row, text="板子存储：—", font=("Microsoft YaHei UI", 8),
                              fg="#6b7280", anchor="w")
        self.st_fs.pack(side="left")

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
        self.hint.config(text="正在清板子 LittleFS…", fg="#b45309")
        self.worker.submit_clean()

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
                self.st_link.config(text=f"串口：{msg.get('msg', '未连接')}", fg="#b91c1c")
                if msg.get("msg") and "第" not in str(msg.get("msg")) and not self.busy:
                    self.hint.config(text=msg.get("msg", ""), fg="#b91c1c")
                if not self.busy:
                    self.btn.config(state="disabled", text="拍照 + 识别")
        elif kind == "shot":
            self.busy = False
            self.clean_btn.config(state="normal" if self.ready else "disabled")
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
            if self.ready:
                self.btn.config(state="normal", text="拍照 + 识别")
                self.clean_btn.config(state="normal")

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
