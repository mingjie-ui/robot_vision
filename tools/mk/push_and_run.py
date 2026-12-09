# -*- coding: utf-8 -*-
"""push_and_run.py —— 一次会话里：烧录 → 推图到 SD → 连跑 4 个 mode 3 场景

为什么要"一次会话"：这块板的 USB CDC 在**上一次串口会话关掉之后**，主机→板子方向
会卡死（见 tools\\mk\\board.py 文件头），只有 esptool 走一遍下载模式才恢复。

★ 顺序很重要：每换一个场景必须先 `hold`（把发令时刻推到 1 小时后）再 `mode 3`。
  否则 `mode 3` 复位状态机后，上一轮还在跑 → 立刻用**旧序列**开始拍（实测踩到：
  场景 B 一开始就把 A 剩下的空序列当帧，3 帧取不到直接 snap_fail）。

场景（全部用 sim\\pose_lib 的**真渲染图**当相机帧，车不用动）：
  A 纯纵深： (1150,200) → 目标 (1125,1050) → 验证图 (1150,1050) → S_DONE
  B 修一次： (1150,200) → 走到一半 (1150,600) 才算到位 → 修正 → (1150,1050) → S_DONE
  C 修两次： (1010,200) → (1010,600) 纵深差 → (1010,1050) 横向差 112mm → 直角侧移
            → (1150,1050) → S_DONE
  D 倒车 B： ytarget_y 临时改 950，起点 (1150,1050) 走过头 100mm → 验证仍不达标 →
            **B 倒车 100mm** → (1150,900) → S_DONE
"""
from __future__ import annotations

import argparse
import os
import sys
import time
from pathlib import Path

RV = Path(r"D:\robot_vision")
POSE = RV / "sim" / "pose_lib"

sys.path.insert(0, str(RV / "tools" / "mk"))
import board as B                       # noqa: E402
from board_frames import Board, TMP     # noqa: E402
from PIL import Image                   # noqa: E402

SCEN = {
    "A": dict(dir="/zone2/sim/A",
              files=["x1150_y0200_yaw+00_normal.png",
                     "x1150_y0500_yaw+00_normal.png",
                     "x1150_y1050_yaw+00_normal.png"],
              pre=[], post=[]),
    "B": dict(dir="/zone2/sim/B",
              files=["x1150_y0200_yaw+00_normal.png",
                     "x1150_y0500_yaw+00_normal.png",
                     "x1150_y0750_yaw+00_normal.png",
                     "x1150_y1050_yaw+00_normal.png"],
              pre=[], post=[]),
    "C": dict(dir="/zone2/sim/C",
              files=["x1010_y0200_yaw+00_normal.png",
                     "x1010_y0500_yaw+00_normal.png",
                     "x1010_y1050_yaw+00_normal.png",
                     "x1150_y1050_yaw+00_normal.png"],
              pre=[], post=[]),
    # 同一张图推两份：起点和验证都是"走过头"的 pose
    "D": dict(dir="/zone2/sim/D",
              files=["x1150_y1050_yaw+00_normal.png",
                     "x1150_y1050_yaw+00_normal.png",
                     "x1150_y0900_yaw+00_normal.png"],
              pre=["set ytarget_y 950"], post=["set ytarget_y 1050"]),
}


def is_terminal(ln: str) -> bool:
    return ("phase=S_DONE" in ln) or ("phase=S_FAIL" in ln) or ln.startswith("[plan] FAIL")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", nargs="*", default=["A", "B", "C", "D"])
    ap.add_argument("--no-upload", action="store_true")
    ap.add_argument("--no-push", action="store_true")
    ap.add_argument("--runsecs", type=float, default=120.0)
    args = ap.parse_args(argv)

    if not args.no_upload:
        if not B.do_upload():
            return 2
        time.sleep(0.8)

    b = Board()
    try:
        b.pump(4.0)
        for key in args.only:
            sc = SCEN[key]
            for i, nm in enumerate(sc["files"]):
                src = POSE / nm
                img = Image.open(src).convert("RGB")
                jpg = TMP / (src.stem + ".jpg")
                if not jpg.exists():
                    img.save(jpg, "JPEG", quality=92, subsampling=0)
                dst = "%s/%02d_%s.jpg" % (sc["dir"], i + 1, src.stem)
                if not b.push_file(jpg, dst):
                    print("[run] push failed %s" % dst, file=sys.stderr)
                    return 3
        print("[run] 推图完成")

        res = {}
        for key in args.only:
            sc = SCEN[key]
            print("\n[run] ===== 场景 %s =====" % key, flush=True)
            b.lines = []
            b.cmd("hold")
            b.pump(0.3)
            b.cmd("mode 3")
            b.pump(0.3)
            for c in sc["pre"]:
                b.cmd(c)
                b.pump(0.2)
            b.cmd("simseq " + sc["dir"])
            b.pump(0.4)
            b.cmd("tx 1")
            b.pump(0.2)
            b.cmd("r")
            t0 = time.time()
            done = False
            while time.time() - t0 < args.runsecs:
                b.pump(0.2)
                if time.time() - t0 < 1.0:
                    continue                      # 开头 1 秒里的终态是上一轮残留
                if any(is_terminal(ln) for ln in b.lines[-40:]):
                    done = True
                    b.pump(2.5)                   # 把收尾的 S,0 → E,0 抓全
                    break
            for c in sc["post"]:
                b.cmd(c)
                b.pump(0.3)
            b.cmd("stat")
            b.pump(0.6)
            res[key] = done
            print("[run] 场景 %s done=%d 用时 %.1fs" % (key, done, time.time() - t0))
        print("\n[run] 全部完成：%s" % res)
    finally:
        b.close()
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(0)


if __name__ == "__main__":
    raise SystemExit(main())
