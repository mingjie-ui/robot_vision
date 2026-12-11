# -*- coding: utf-8 -*-
"""_selftest_cmdexport.py —— 「导出指令文件」的离线自测（不需要板子）。

做法：把 Worker.board 换成一个**假板子**（只有 fetch_file / fs_info / ready），
喂它几段和固件写得一模一样的 cmd_/run_/ack_/rec_ jsonl，然后真跑
Worker._do_export_cmd()，校验：
  1) 落盘的源文件**逐字节**等于"板上"那份（sha256 + len 都比）
  2) 每行 json.loads 都通过（证明没被改写）
  3) 派生摘要里「S_INFER 期间是否全是 S？」算得对（正例 + 反例）
  4) 界面日志区真能把摘要显示出来
  5) 没有串口时点按钮 → 弹提示、不抛异常

跑法：
    D:\\robot_vision\\.venv\\Scripts\\python.exe D:\\robot_vision\\tools\\_selftest_cmdexport.py
"""
from __future__ import annotations

import hashlib
import json
import queue
import sys
from pathlib import Path

sys.path.insert(0, r"D:\robot_vision\tools")
import shutter  # noqa: E402

FAILS: list[str] = []


class FakeWorker:
    """界面场景用的替身线程：不碰串口，只提供 App 需要的那几个口。"""

    def __init__(self, port, out_dir, echo=print):
        self.port = port
        self.out_dir = out_dir
        self.ui_q: queue.Queue = queue.Queue()
        self.jobs: queue.Queue = queue.Queue()

    def start(self):
        pass

    def submit_shot(self, *a, **k):
        pass

    def submit_clean(self, *a, **k):
        pass

    def submit_export_cmd(self, *a, **k):
        self.jobs.put("cmd_export")

    def join(self, timeout=None):
        pass


def check(ok: bool, what: str) -> None:
    print(("[OK]   " if ok else "[FAIL] ") + what)
    if not ok:
        FAILS.append(what)


# ---------------------------------------------------------------- 假板子
class FakeBoard:
    """只有 p 命令（fetch_file）和 stat（fs_info）的板子。文件放 files 字典里。"""

    def __init__(self, files: dict[str, bytes], evroot: str = "/sdcard"):
        self.files = files
        self.ready = True
        self.evroot = evroot
        self.last_fetch: dict = {}
        self.fetch_log: list[str] = []

    def fs_info(self, seconds: float = 8.0) -> dict:
        return {"evroot": self.evroot, "text": "littlefs=1/2 B (0%) sd=1/2 MB evroot="
                + self.evroot}

    def fetch_file(self, path: str, timeout: float = 25.0, tries: int = 3,
                   want_jpeg: bool | None = None) -> bytes:
        self.fetch_log.append(path)
        if path not in self.files:
            self.last_fetch = {"path": path, "expect": 0, "bytes": 0, "ok": False}
            raise shutter.ShutterError(f"{path} 取图失败（第 1/{tries} 次）：没收到 END")
        blob = self.files[path]
        self.last_fetch = {"path": path, "expect": len(blob), "bytes": len(blob), "ok": True}
        return blob


def mk_evidence(phase_bad: bool = False) -> tuple[dict[str, bytes], int]:
    """造一轮 20 s、10 Hz 的 cmd/run/ack/rec（内容与固件写出来的格式一致）。"""
    run_no = 1
    # 两段推理：[6520,8420] 和 [13050,15000]
    win1 = (6520, 8420)
    win2 = (13050, 15000)

    cmds = []
    seq = 0
    for t in range(0, 20001, 100):
        if win1[0] <= t <= win1[1] or win2[0] <= t <= win2[1]:
            cmd, arg = "S", 0
        elif t == 19900:
            cmd, arg = "E", 0
        elif t < 6500:
            cmd, arg = ("S", 0) if (t // 100) % 3 == 0 else ("F", 40)
        else:
            cmd, arg = (("L", 40), ("S", 0), ("R", 40), ("S", 0), ("F", 30))[(t // 100) % 5]
        if cmd == "S":
            arg = 0
        cmds.append((t, seq, cmd, arg))
        seq += 1

    if phase_bad:                       # 反例：推理窗口里混进一条 F
        for i, (t, s, c, a) in enumerate(cmds):
            if t == 7000:
                cmds[i] = (t, s, "F", 40)

    cmd_lines = [json.dumps({"t": t, "line": f"$CMD,{s},{c},{a}"}, separators=(",", ":"))
                 for t, s, c, a in cmds]
    cmd_blob = ("\n".join(cmd_lines) + "\n").encode("utf-8")

    run_rows = [
        {"t": 8420, "f": 3, "n": 1, "cls": 0, "conf": 0.86, "box": [100, 120, 200, 210],
         "e": -0.21, "area": 0.041, "top": 0.50, "btm": 0.88, "yest": 1050,
         "yest_src": "near", "cmd": "F", "arg": 40, "enter": 0, "stop": 0, "inf": 1,
         "ims": 1900, "phase": "S_INFER", "cum_deg": 0.0, "shots": 1, "aligned": 0,
         "dist_mm": 0, "dur_ms": 0, "reason": "shot"},
        {"t": 12000, "f": 9, "n": 1, "cls": 0, "conf": 0.91, "box": [90, 130, 210, 220],
         "e": -0.10, "area": 0.05, "top": 0.52, "btm": 0.92, "yest": 1120,
         "yest_src": "near", "cmd": "F", "arg": 30, "enter": 0, "stop": 0, "inf": 1,
         "ims": 0, "phase": "S_DECIDE", "cum_deg": 12.0, "shots": 2, "aligned": 0,
         "dist_mm": 0, "dur_ms": 0, "reason": "shot"},
        {"t": 15000, "f": 15, "n": 0, "cls": -1, "conf": 0.0, "box": [0, 0, 0, 0],
         "e": 0.0, "area": 0.0, "top": 0.0, "btm": 0.0, "yest": 0,
         "yest_src": "far", "cmd": "S", "arg": 0, "enter": 0, "stop": 0, "inf": 1,
         "ims": 1950, "phase": "S_INFER", "cum_deg": 12.0, "shots": 3, "aligned": 0,
         "dist_mm": 0, "dur_ms": 0, "reason": "shot"},
        {"t": 20000, "f": 21, "n": 1, "cls": 1, "conf": 0.77, "box": [120, 100, 200, 190],
         "e": 0.02, "area": 0.03, "top": 0.42, "btm": 0.79, "yest": 0,
         "yest_src": "far", "cmd": "E", "arg": 0, "enter": 0, "stop": 1, "inf": 1,
         "ims": 0, "phase": "S_DONE", "cum_deg": 12.0, "shots": 3, "aligned": 1,
         "dist_mm": 800, "dur_ms": 0, "reason": "done"},
    ]
    run_blob = ("\n".join(json.dumps(r, ensure_ascii=False) for r in run_rows) + "\n").encode()

    ack_blob = (json.dumps({"t": 8430, "seq": 84, "done": 1, "cmd": "F", "arg": 40,
                            "dur_ms": 350, "dist_mm": 120, "ok": 1}, ensure_ascii=False)
                + "\n").encode()
    rec_blob = (json.dumps({"t": 8440, "n": 1, "b": "E8"}, ensure_ascii=False) + "\n").encode()

    files = {
        f"/sdcard/logs/run_{run_no:03d}.jsonl": run_blob,
        f"/sdcard/logs/cmd_{run_no:03d}.jsonl": cmd_blob,
        f"/sdcard/logs/ack_{run_no:03d}.jsonl": ack_blob,
        f"/sdcard/logs/rec_{run_no:03d}.jsonl": rec_blob,
    }
    return files, len(cmds)


def drain(w) -> list[dict]:
    out = []
    while True:
        try:
            out.append(w.ui_q.get_nowait())
        except queue.Empty:
            return out


def run_export(files: dict[str, bytes], evroot: str = "/sdcard") -> tuple[list[dict], FakeBoard]:
    w = shutter.Worker("COM4", shutter.SHOTS_DIR, echo=lambda s: None)
    w.board = FakeBoard(files, evroot=evroot)
    w._do_export_cmd()
    return drain(w), w.board


# ---------------------------------------------------------------- 1. 正例
def scenario_ok() -> Path:
    print("\n===== 场景 1：正常一轮（推理期间全 S）=====")
    files, n_cmd = mk_evidence(phase_bad=False)
    msgs, fb = run_export(files)
    done = [m for m in msgs if m.get("kind") == "cmd" and m.get("done")]
    check(len(done) == 1 and done[0].get("ok"), "导出任务成功返回")
    if not done:
        return Path()
    out_dir = Path(done[0]["dir"])
    print("导出目录:", out_dir)

    # ① 逐字节一致（源文件）
    for name, blob in ((f"cmd_001.jsonl", files["/sdcard/logs/cmd_001.jsonl"]),
                       (f"run_001.jsonl", files["/sdcard/logs/run_001.jsonl"]),
                       (f"ack_001.jsonl", files["/sdcard/logs/ack_001.jsonl"]),
                       (f"rec_001.jsonl", files["/sdcard/logs/rec_001.jsonl"])):
        p = out_dir / name
        got = p.read_bytes()
        check(p.exists() and got == blob and
              hashlib.sha256(got).hexdigest() == hashlib.sha256(blob).hexdigest(),
              f"{name} 逐字节一致（{len(got):,} B，sha256 相同）")

    # ② 每行 json.loads 通过
    for name in ("cmd_001.jsonl", "run_001.jsonl"):
        lines = (out_dir / name).read_bytes().splitlines()
        bad = 0
        for ln in lines:
            try:
                json.loads(ln)
            except Exception:
                bad += 1
        check(bad == 0 and len(lines) > 0, f"{name} 的 {len(lines):,} 行全部 json.loads 通过")

    # ③ 源文件里不能有多余的东西
    raw = (out_dir / "cmd_001.jsonl").read_bytes()
    check(raw.startswith(b'{"t":0,"line":"$CMD,0,') and raw.endswith(b"}\n"),
          "cmd_001.jsonl 头尾都是原始记录（没有加注释/空行）")
    check(b"#" not in raw and b"\r" not in raw, "cmd_001.jsonl 里没有注释符 / CRLF 改写")

    # ④ 摘要文件（派生、独立文件名）
    sp = out_dir / "导出摘要_run001.txt"
    check(sp.exists(), "派生摘要 导出摘要_run001.txt 存在（与源文件不同名）")
    txt = sp.read_text(encoding="utf-8") if sp.exists() else ""
    check("S_INFER 期间是否全是 S？→ 是" in txt, "摘要里给出了「全 S」的结论")
    print("\n------------ 摘要文件原文（节选）------------")
    print("\n".join(txt.splitlines()[:14]))
    print("…（后面是 run 每张照片一行 + ack/rec 附注）")

    # ⑤ 界面日志的真实文本
    print("\n------------ 界面日志区里的内容 ------------")
    for ln in (done[0].get("lines") or []):
        print(ln)
    return out_dir


# ---------------------------------------------------------------- 2. 反例
def scenario_bad() -> None:
    print("\n===== 场景 2：反例（推理窗口里混进 F，应判「否」）=====")
    files, _ = mk_evidence(phase_bad=True)
    msgs, _ = run_export(files)
    done = [m for m in msgs if m.get("kind") == "cmd" and m.get("done")]
    ok = done and done[0].get("ok")
    check(bool(ok), "反例场景也能正常导出（源文件照样原样落盘）")
    if not ok:
        return
    lines = done[0].get("lines") or []
    infer_line = next((ln for ln in lines if "推理期间" in ln), "")
    print(infer_line)
    check("推理期间: 否" in infer_line, "「S_INFER 全 S」判成了否（说明这一条真在算，不是写死的）")
    txt = (Path(done[0]["dir"]) / "导出摘要_run001.txt").read_text(encoding="utf-8")
    check("S_INFER 期间是否全是 S？→ 否" in txt, "摘要文件里同样写成「否」")


# ---------------------------------------------------------------- 2.5 连接失败原因
def scenario_connect_msgs() -> None:
    print("\n===== 场景 2.5：连接失败要说清是哪种（④）=====")
    import serial as pyserial

    class FakePort:
        def __init__(self, dev):
            self.device = dev

    real = shutter.list_serial_ports
    try:
        # (a) 一个串口都没有
        w = shutter.Worker("COM4", shutter.SHOTS_DIR, echo=lambda s: None)
        shutter.list_serial_ports = lambda: []
        check(w._connect(0.2) is False, "(a) 没串口时返回 False")
        msg = drain(w)[-1]
        check(msg.get("msg") == "没检测到串口（板子未连接/USB CDC 卡死）",
              f"(a) 状态栏文案：{msg.get('msg')}")

        # (b) 有串口，但不是配置的那个
        w = shutter.Worker("COM4", shutter.SHOTS_DIR, echo=lambda s: None)
        shutter.list_serial_ports = lambda: [FakePort("COM9")]
        check(w._connect(0.2) is False, "(b) 端口不在列表时返回 False")
        msg = drain(w)[-1]
        check("没有 COM4" in msg.get("msg", "") and "COM9" in msg.get("msg", ""),
              f"(b) 状态栏文案：{msg.get('msg')}")

        # (c) 被别的程序占用（pyserial 在 Windows 上抛的就是 PermissionError 13）
        w = shutter.Worker("COM4", shutter.SHOTS_DIR, echo=lambda s: None)
        shutter.list_serial_ports = lambda: [FakePort("COM4")]

        def _busy():
            raise pyserial.SerialException(
                "could not open port 'COM4': PermissionError(13, '拒绝访问。', None, 5)")
        w.board.open = _busy
        check(w._connect(0.2) is False, "(c) 打开失败时返回 False")
        msg = drain(w)[-1]
        check("被其他程序占用" in msg.get("msg", ""), f"(c) 状态栏文案：{msg.get('msg')}")

        # (d) 打开了但板子不回 ready
        w = shutter.Worker("COM4", shutter.SHOTS_DIR, echo=lambda s: None)
        w.board.open = lambda: None
        w.board.wait_ready = lambda timeout: False
        w.board.close = lambda: None
        check(w._connect(0.2) is False, "(d) 没回 ready 时返回 False")
        msg = drain(w)[-1]
        check("已打开但板子没回 ready" in msg.get("msg", ""),
              f"(d) 状态栏文案：{msg.get('msg')}")
    finally:
        shutter.list_serial_ports = real


# ---------------------------------------------------------------- 3. 没串口
def scenario_no_port() -> None:
    print("\n===== 场景 3：一个串口都没有（弹提示，不抛栈）=====")
    import tkinter as tk
    from tkinter import messagebox

    real_ports = shutter.list_serial_ports
    real_warn = messagebox.showwarning
    real_worker = shutter.Worker
    captured: list[str] = []
    shutter.list_serial_ports = lambda: []
    shutter.Worker = FakeWorker
    messagebox.showwarning = lambda title, msg, **kw: captured.append(f"{title}|{msg}")
    try:
        root = tk.Tk()
        app = shutter.App(root, "COM4", shutter.SHOTS_DIR, echo=lambda s: None)
        root.update_idletasks()
        app.on_export()                       # ← 点了「导出指令文件」
        root.update_idletasks()
        check(len(captured) == 1, "弹了一个提示框")
        if captured:
            title, msg = captured[0].split("|", 1)
            check(title == "导出指令文件", f"提示框标题 = {title}")
            check("没有可用的串口。请检查：" in msg and "① USB 线是否插好" in msg
                  and "② 是不是 USB CDC 卡死了" in msg
                  and "已知问题：上次会话关闭后，主机→板子方向会永久卡死" in msg,
                  "提示框文字和要求的一字不差")
            print("------------ 弹窗正文 ------------")
            print(msg)
        log_txt = app.log_text.get("1.0", "end").strip()
        check("没有可用的串口" in log_txt, "日志区也留了一份")
        print("------------ 日志区（无板子时）------------")
        print(log_txt)
        root.destroy()
    finally:
        shutter.list_serial_ports = real_ports
        shutter.Worker = real_worker
        messagebox.showwarning = real_warn


# ---------------------------------------------------------------- 4. 界面显示摘要
def scenario_ui(log_lines: list[str]) -> None:
    print("\n===== 场景 4：把真实导出消息塞进界面，读回日志区 =====")
    import tkinter as tk
    real_worker = shutter.Worker
    shutter.Worker = FakeWorker
    try:
        root = tk.Tk()
        app = shutter.App(root, "COM4", shutter.SHOTS_DIR, echo=lambda s: None)
        app.handle({"kind": "cmd", "done": True, "ok": True, "lines": log_lines,
                    "dir": r"D:\robot_vision\runs\cmd\20261211_120000_run1", "run": 1})
        root.update_idletasks()
        txt = app.log_text.get("1.0", "end").strip()
        check(all(ln in txt for ln in log_lines), "日志区完整显示了导出摘要")
        check(app.export_btn.cget("state") == "normal", "导出按钮已恢复可点")

        # 顺手确认连接失败/拍照/清理这几条 UI 分支没被改坏
        app.handle({"kind": "link", "ok": False, "msg": "连接失败，3s 后重试",
                    "detail": "没检测到串口（板子未连接/USB CDC 卡死）"})
        check("没检测到串口" in app.st_link.cget("text"),
              f"状态栏显示连接失败原因：{app.st_link.cget('text')}")
        check("没检测到串口" in app.hint.cget("text"),
              f"红字行也带上原因：{app.hint.cget('text')}")
        app.handle({"kind": "link", "ok": True, "model": {}, "fs": {},
                    "seen": "[infer] yolo ready"})
        check(app.btn.cget("state") == "normal", "板子就绪后「拍照 + 识别」恢复可点")
        app.handle({"kind": "shot", "ok": False, "msg": "测试失败"})
        check("测试失败" in app.hint.cget("text"), "拍照失败分支正常")
        app.handle({"kind": "clean", "ok": True, "msg": "删掉 0 个证据文件"})
        check("已清理" in app.hint.cget("text"), "清理分支正常")
        root.destroy()
    finally:
        shutter.Worker = real_worker


def main() -> int:
    out_dir = scenario_ok()
    scenario_bad()
    scenario_connect_msgs()
    scenario_no_port()
    # 复用场景 1 的日志行
    files, _ = mk_evidence(phase_bad=False)
    msgs, _ = run_export(files)
    done = [m for m in msgs if m.get("kind") == "cmd" and m.get("done")]
    if done:
        scenario_ui(done[0].get("lines") or [])

    print("\n===== 结果 =====")
    if FAILS:
        for f in FAILS:
            print("FAIL:", f)
        return 1
    print("全部通过")
    print("导出目录（真跑出来的）:", out_dir)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
