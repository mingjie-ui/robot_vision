#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""zone2_logcheck.py —— 离散模式验收日志检查器（只读串口日志，不改板子）

它检查的就是用户列的四条验收里最硬的那条：
  **S_INFER 期间抓 10 Hz 指令流，必须全是 S**
外加把 [plan] 迁移链、累计角、拍照张数、重试次数、最终 S_DONE/S_FAIL 摘成表。

输入：tools\\_zone2_cmd.py 抓下来的串口日志（--out 写的那个 .txt）

用法：
    python tools\\zone2_logcheck.py runs\\zone2_discrete_accept\\t1_static.txt
    python tools\\zone2_logcheck.py runs\\...\\t2_align.txt --show-window
    python tools\\zone2_logcheck.py runs\\...\\t4_blind.txt --json runs\\...\\t4.json

退出码：0 = 全部检查通过；1 = 有 S_INFER 期间发了动作指令（这是硬失败）
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass

TX_RE = re.compile(r"^\[tx\] (-?\d+) (\S+) (\w),(\d+)$")
PLAN_RE = re.compile(r"^\[plan\] (\S+)->(\S+) reason=(\S+) deg=([+\-][\d.]+) cum=([+\-][\d.]+) "
                     r"shots=(\d+)$")
SHOT_RE = re.compile(r"^\[plan\] shot=(\d+)/(\d+) n=(\d+) infer=(\d+)ms decMs=(\d+) \| "
                     r"blue=(\d) cf=([\d.]+) red=(\d) cf=([\d.]+) \| e=([+\-][\d.]+) "
                     r"area=([\d.]+) top=([\d.]+) btm=([\d.]+) yest=([+\-][\d.]+)"
                     r"(?:\((\w+)\))?$")
ACT_RE = re.compile(r"^\[plan\] ACT (\w+) arg=(\d+) dur=(\d+)ms (\w) deg=([+\-][\d.]+) "
                    r"cum=([+\-][\d.]+)$")
TURN_REQ_RE = re.compile(r"^\[plan\] 转向请求 ([+\-][\d.]+)°（截到 ([+\-][\d.]+)°）"
                         r"@([\d.]+)°/s → dur=(\d+)ms cmd=(\w)(\d+)$")
ACT_RES = {"S_TURN", "S_DRIVE"}


def parse(path: Path):
    tx, plan, shots, acts, turns, misc = [], [], [], [], [], []
    seen_fail = seen_done = False
    for raw in path.read_text(encoding="utf-8", errors="replace").splitlines():
        ln = raw.strip()
        if not ln:
            continue
        m = TX_RE.match(ln)
        if m:
            tx.append(dict(t=int(m.group(1)), phase=m.group(2), cmd=m.group(3),
                           arg=int(m.group(4))))
            continue
        m = PLAN_RE.match(ln)
        if m:
            plan.append(dict(frm=m.group(1), to=m.group(2), reason=m.group(3),
                             deg=float(m.group(4)), cum=float(m.group(5)),
                             shots=int(m.group(6))))
            continue
        m = SHOT_RE.match(ln)
        if m:
            shots.append(dict(shots=int(m.group(1)), maxt=int(m.group(2)), n=int(m.group(3)),
                              infer=int(m.group(4)), dec=int(m.group(5)),
                              blue=int(m.group(6)), bcf=float(m.group(7)),
                              red=int(m.group(8)), rcf=float(m.group(9)),
                              e=float(m.group(10)), area=float(m.group(11)),
                              top=float(m.group(12)), btm=float(m.group(13)),
                              yest=float(m.group(14)),
                              src=(m.group(15) or "?")))
            continue
        m = ACT_RE.match(ln)
        if m:
            acts.append(dict(kind=m.group(1), arg=int(m.group(2)), dur=int(m.group(3)),
                             dir=m.group(4), deg=float(m.group(5)), cum=float(m.group(6))))
            continue
        m = TURN_REQ_RE.match(ln)
        if m:
            turns.append(dict(req=float(m.group(1)), clipped=float(m.group(2)),
                              rate=float(m.group(3)), dur=int(m.group(4)),
                              cmd=m.group(5), arg=int(m.group(6))))
            continue
        if ln.startswith("[plan] FAIL"):
            seen_fail = True
        if "S_DONE（已进入" in ln:
            seen_done = True
        misc.append(ln)
    return dict(tx=tx, plan=plan, shots=shots, acts=acts, turns=turns,
                misc=misc, fail=seen_fail, done=seen_done)


def infer_windows(tx):
    """把 tx 序列按 phase 切成连续段，返回所有 phase==S_INFER 的段。"""
    wins = []
    i = 0
    while i < len(tx):
        j = i
        while j < len(tx) and tx[j]["phase"] == tx[i]["phase"]:
            j += 1
        if tx[i]["phase"] == "S_INFER":
            wins.append(tx[i:j])
        i = j
    return wins


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("log", help="串口日志（_zone2_cmd.py --out 写的）")
    ap.add_argument("--show-window", action="store_true", help="把 S_INFER 窗口原样贴出来")
    ap.add_argument("--json", default="", help="把检查结果写成 JSON")
    args = ap.parse_args(argv)

    path = Path(args.log)
    if not path.exists():
        raise SystemExit(f"日志不存在：{path}")
    d = parse(path)
    tx, plan, shots = d["tx"], d["plan"], d["shots"]
    print(f"=== {path.name} ===")
    print(f"[行数] tx={len(tx)}  plan迁移={len(plan)}  shot={len(shots)}  act={len(d['acts'])}  "
          f"转向请求={len(d['turns'])}")

    # ---- 1) S_INFER 期间只允许 S ----
    wins = infer_windows(tx)
    bad = []
    print(f"\n[检查1] S_INFER 窗口 {len(wins)} 个")
    for k, w in enumerate(wins, 1):
        cmds = [f"{t['cmd']}{t['arg'] if t['cmd'] != 'S' else ''}" for t in w]
        non_s = [t for t in w if t["cmd"] != "S"]
        bad += non_s
        span = w[-1]["t"] - w[0]["t"] if len(w) > 1 else 0
        print(f"  窗口{k}: t={w[0]['t']}~{w[-1]['t']}ms  条数={len(w)}  跨度={span}ms  "
              f"指令={','.join(sorted(set(cmds)))}  "
              f"{'✓ 全是 S' if not non_s else '✗ 有动作指令！'}")
        if args.show_window:
            for t in w:
                print(f"      [tx] {t['t']} {t['phase']} {t['cmd']},{t['arg']}")
    if not wins:
        print("  ⚠ 没找到 S_INFER 窗口（日志里没有推理阶段？）")
    print(f"  → 结论：{'PASS：推理期间 10 Hz 全是 S' if not bad else f'FAIL：{len(bad)} 条动作指令'}")

    # ---- 2) 迁移链 ----
    print("\n[检查2] [plan] 迁移链")
    for p in plan:
        print(f"  {p['frm']:>8s} -> {p['to']:<8s} reason={p['reason']:<20s} "
              f"deg={p['deg']:+7.1f} cum={p['cum']:+7.1f} shots={p['shots']}")

    # ---- 3) 拍照/测量 ----
    if shots:
        print("\n[检查3] 每张照片的测量（推理期间静止 → 这张就是当前位姿）")
        for s in shots:
            yest = f"{s['yest']:+7.0f}" if s["yest"] > -1.0e5 else "  无效"
            print(f"  #{s['shots']}/{s['maxt']} infer={s['infer']}ms n={s['n']} "
                  f"blue={s['blue']}(cf={s['bcf']:.2f}) red={s['red']}(cf={s['rcf']:.2f}) "
                  f"e={s['e']:+.2f} area={s['area']:.3f} top={s['top']:.3f} "
                  f"btm={s['btm']:.3f} yest={yest} via={s['src']}")

    # ---- 4) 动作 ----
    if d["acts"]:
        print("\n[检查4] 发出的动作（时长=角度/角速度，已扣 LAG）")
        for a in d["acts"]:
            print(f"  {a['kind']} {a['dir']}{a['arg']} dur={a['dur']}ms "
                  f"deg={a['deg']:+.1f} cum={a['cum']:+.1f}")

    # ---- 5) 结论 ----
    cum = plan[-1]["cum"] if plan else 0.0
    print(f"\n[检查5] 结果：shots={len(shots)} 累计转角={cum:+.1f}° "
          f"S_DONE={'YES' if d['done'] else 'no'} S_FAIL={'YES' if d['fail'] else 'no'}")
    ok = (not bad) and len(wins) > 0
    print(f"\n[总判] {'PASS' if ok else 'FAIL'}")

    if args.json:
        out = Path(args.json)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(dict(
            log=str(path), infer_windows=len(wins),
            infer_all_s=not bad, bad_lines=bad, plan=plan, shots=shots,
            acts=d["acts"], turns=d["turns"], done=d["done"], fail=d["fail"],
        ), ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"[json] → {out}")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
