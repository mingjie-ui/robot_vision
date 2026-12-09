# -*- coding: utf-8 -*-
"""run_align.py —— C++ 移植（esp32\\zone2_nav\\ts_port.cpp）与 Python（sim\\three_stage.py）逐张对表

做的事
------
1. 从 sim\\pose_lib\\index.json 里挑一批图（默认 40 张，覆盖 x/y/yaw/光照）；
2. 每张图 PIL 解码成 320x240x3 裸 RGB，写到 sim\\ts_host\\raw\\*.raw；
3. **Python 侧**：three_stage.detect + solve_detection（用 calib.json 的标定参数，
   和固件同参数：edge_near=762.05 / edge_far=1482.50 / pitch_fixed=phi_cal / u_bias）；
4. **C++ 侧**：用 MSVC 编 sim\\ts_host\\host.cpp（它 #include 了同一份 ts_port.cpp），
   跑同一个 manifest；
5. 逐张比 φ / x / y，出 markdown 表 + 最大差异。

用法
----
    python sim\\ts_host\\run_align.py                # 默认 40 张
    python sim\\ts_host\\run_align.py --n 120        # 多来点
    python sim\\ts_host\\run_align.py --all          # 全部 pose_lib 图
    python sim\\ts_host\\run_align.py --no-build     # 复用已编好的 host.exe
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
from PIL import Image

ROOT = Path(r"D:\robot_vision")
SIM = ROOT / "sim"
HOST_DIR = SIM / "ts_host"
RAW_DIR = HOST_DIR / "raw"
POSE_LIB = SIM / "pose_lib"
OUT_JSON = HOST_DIR / "align.json"
OUT_MD = HOST_DIR / "ALIGN_REPORT.md"

sys.path.insert(0, str(SIM))
import three_stage as TS  # noqa: E402

VCVARS = Path(r"C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat")
CL = Path(r"C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Tools\MSVC\14.44.35207\bin\Hostx64\x64\cl.exe")

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass


def build_host() -> Path:
    exe = HOST_DIR / "host.exe"
    bat = HOST_DIR / "build.bat"
    if exe.exists():
        exe.unlink()
    p = subprocess.run(["cmd", "/c", str(bat)], capture_output=True, text=True,
                       encoding="utf-8", errors="replace")
    out = (p.stdout or "") + (p.stderr or "")
    if p.returncode != 0 or not exe.exists():
        print(out)
        raise SystemExit("host.exe 编译失败")
    print("[build] host.exe ok")
    return exe


def pick_images(n: int) -> list[Path]:
    idx = json.loads((POSE_LIB / "index.json").read_text(encoding="utf-8"))
    poses = list(idx["poses"].values())
    # 按 yaw 分桶轮转，保证姿态覆盖均匀
    buckets: dict[float, list] = {}
    for r in poses:
        buckets.setdefault(float(r["yaw"]), []).append(r)
    order = [0.0, 10.0, -10.0, 20.0, -20.0, 45.0, -45.0, 90.0, -90.0, 135.0, -135.0, 180.0]
    rows = []
    keys = [k for k in order if k in buckets] + [k for k in sorted(buckets) if k not in order]
    i = 0
    while len(rows) < n:
        added = False
        for k in keys:
            b = buckets[k]
            if i < len(b):
                rows.append(b[i])
                added = True
                if len(rows) >= n:
                    break
        if not added:
            break
        i += 1
    files = []
    for r in rows:
        p = POSE_LIB / r["file"]
        if p.is_file():
            files.append(p)
    return files


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=40)
    ap.add_argument("--all", action="store_true")
    ap.add_argument("--no-build", action="store_true")
    args = ap.parse_args(argv)

    files = pick_images(10 ** 6 if args.all else args.n)
    print("[pick] %d 张" % len(files))
    RAW_DIR.mkdir(parents=True, exist_ok=True)

    # ---- Python 侧 ----
    cfg = TS.SolverCfg(edge_near=762.05, edge_far=1482.50,
                       pitch_fixed=25.120953639635477, u_bias=0.7385076478503976)
    py_rows = []
    manifest = []
    for fp in files:
        img = np.asarray(Image.open(fp).convert("RGB"))
        assert img.shape == (240, 320, 3), (fp, img.shape)
        raw = RAW_DIR / (fp.stem + ".raw")
        img.tofile(raw)
        manifest.append("%s\t%s" % (raw, fp.name))
        t0 = time.perf_counter()
        det = TS.detect(img)
        sol = TS.solve_detection(det, cfg)
        dt_ms = 1000.0 * (time.perf_counter() - t0)
        py_rows.append(dict(name=fp.name, det=det, sol=sol, py_ms=dt_ms))

    mf = HOST_DIR / "manifest.txt"
    mf.write_text("\n".join(manifest) + "\n", encoding="utf-8")

    # ---- C++ 侧 ----
    exe = (HOST_DIR / "host.exe") if args.no_build else build_host()
    p = subprocess.run([str(exe), str(mf)], capture_output=True, text=True,
                       encoding="utf-8", errors="replace")
    if p.returncode != 0:
        print(p.stdout)
        print(p.stderr, file=sys.stderr)
        raise SystemExit("host.exe 运行失败")
    cpp: dict[str, dict] = {}
    for ln in p.stdout.splitlines():
        parts = ln.split()
        if not parts or parts[0] != "TS":
            continue
        name = parts[1]
        d = {}
        for tok in parts[2:]:
            if "=" in tok:
                k, v = tok.split("=", 1)
                d[k] = v
        cpp[name] = d

    # ---- 对比 ----
    rows = []
    maxd = dict(phi=0.0, x=0.0, y=0.0)
    nd = 0
    for r in py_rows:
        name = r["name"]
        c = cpp.get(name, {})
        s = r["sol"]

        def f(key):
            v = c.get(key, "nan")
            try:
                fv = float(v)
            except Exception:
                return None
            return None if fv != fv else fv

        d_phi = d_x = d_y = None
        if s["phi"] is not None and f("phi") is not None:
            d_phi = f("phi") - s["phi"]
        if s["x"] is not None and f("x") is not None:
            d_x = f("x") - s["x"]
        if s["y"] is not None and f("y") is not None:
            d_y = f("y") - s["y"]
        if d_phi is not None:
            maxd["phi"] = max(maxd["phi"], abs(d_phi))
        if d_x is not None:
            maxd["x"] = max(maxd["x"], abs(d_x))
        if d_y is not None:
            maxd["y"] = max(maxd["y"], abs(d_y))
        if d_phi is not None or d_y is not None:
            nd += 1
        rows.append(dict(name=name, stage_py=s["stage"], stage_cpp=c.get("stage", "-"),
                         phi_py=s["phi"], phi_cpp=f("phi"), d_phi=d_phi,
                         x_py=s["x"], x_cpp=f("x"), d_x=d_x,
                         y_py=s["y"], y_cpp=f("y"), d_y=d_y,
                         py_ms=r["py_ms"],
                         det_us=int(c.get("det_us", 0)), solve_us=int(c.get("solve_us", 0)),
                         note=c.get("note", "-"),
                         h750=f("h750"), h1500=f("h1500"), v750=f("v750")))

    stage_bad = [r for r in rows if r["stage_py"] != r["stage_cpp"]]

    # ---- 出表 ----
    def fx(v, nd=2):
        return "—" if v is None else ("%.*f" % (nd, v))

    def fd(v, nd=2):
        return "—" if v is None else ("%+.*f" % (nd, v))

    lines = []
    lines.append("# C++ ↔ Python 三阶段解算对齐表\n")
    lines.append("- 图源：`sim/pose_lib`（真渲染，8 位 PNG，320×240）")
    lines.append("- 参数两边完全一致：`edge_near=762.05`、`edge_far=1482.50`、"
                 "`pitch_fixed=25.120954`、`u_bias=0.738508`、色度阈值 0.62/0.18/L>25")
    lines.append("- C++ 侧：`sim/ts_host/host.exe`，**直接 `#include` 了固件用的同一份 "
                 "`esp32/zone2_nav/ts_port.cpp`**")
    lines.append("")
    lines.append("## 1. 最大差异\n")
    lines.append("| 量 | 最大 |Δ| | 说明 |")
    lines.append("| --- | --- | --- |")
    lines.append("| φ 俯角 | %.4f° | 阶段 A 解出来时才有 |" % maxd["phi"])
    lines.append("| x 横向 | %.2f mm | 阶段 B 解出来时才有 |" % maxd["x"])
    lines.append("| y 纵向 | %.2f mm | 阶段 A/B/C 都有 |" % maxd["y"])
    lines.append("")
    lines.append("- 参与对比的解算行数：%d / %d；阶段判定不一致：%d 张"
                 % (nd, len(rows), len(stage_bad)))
    if stage_bad:
        for r in stage_bad[:10]:
            lines.append("  - `%s`：Python=%s，C++=%s" % (r["name"], r["stage_py"], r["stage_cpp"]))
    lines.append("")
    lines.append("## 2. 逐张对比\n")
    lines.append("| # | 图 | 阶段(Python/C++) | φ Py | φ C++ | Δφ | x Py | x C++ | Δx | "
                 "y Py | y C++ | Δy |")
    lines.append("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |")
    for i, r in enumerate(rows, 1):
        lines.append("| %d | `%s` | %s/%s | %s | %s | %s | %s | %s | %s | %s | %s | %s |"
                     % (i, r["name"], r["stage_py"], r["stage_cpp"],
                        fx(r["phi_py"], 3), fx(r["phi_cpp"], 3), fd(r["d_phi"], 4),
                        fx(r["x_py"], 1), fx(r["x_cpp"], 1), fd(r["d_x"], 2),
                        fx(r["y_py"], 1), fx(r["y_cpp"], 1), fd(r["d_y"], 2)))
    lines.append("")
    lines.append("## 3. 耗时\n")
    py_ms = sorted(r["py_ms"] for r in rows)
    det_us = sorted(r["det_us"] for r in rows)
    sol_us = sorted(r["solve_us"] for r in rows)
    lines.append("| 侧 | 中位 | P95 | 最大 |")
    lines.append("| --- | --- | --- | --- |")
    lines.append("| Python（检测+解算，NumPy，PC） | %.1f ms | %.1f ms | %.1f ms |"
                 % (np.median(py_ms), np.percentile(py_ms, 95), max(py_ms)))
    lines.append("| C++ 检测（MSVC，PC 单核） | %.2f ms | %.2f ms | %.2f ms |"
                 % (np.median(det_us) / 1000.0, np.percentile(det_us, 95) / 1000.0,
                    max(det_us) / 1000.0))
    lines.append("| C++ 解算（MSVC，PC 单核） | %.3f ms | %.3f ms | %.3f ms |"
                 % (np.median(sol_us) / 1000.0, np.percentile(sol_us, 95) / 1000.0,
                    max(sol_us) / 1000.0))
    lines.append("")
    OUT_MD.write_text("\n".join(lines), encoding="utf-8")
    OUT_JSON.write_text(json.dumps(rows, ensure_ascii=False, indent=1), encoding="utf-8")

    print("[align] 最大差异  phi=%.4f°  x=%.2f mm  y=%.2f mm   (n=%d, stage_bad=%d)"
          % (maxd["phi"], maxd["x"], maxd["y"], nd, len(stage_bad)))
    print("[align] -> %s" % OUT_MD)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
