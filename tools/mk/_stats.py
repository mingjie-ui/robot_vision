# -*- coding: utf-8 -*-
"""_stats.py —— 从板端日志里抽出交付要用的证据：E 帧、静止段、三阶段耗时。"""
import io
import re
import statistics as st
import sys
from collections import Counter

path = sys.argv[1] if len(sys.argv) > 1 else r"D:\robot_vision\logs\mk_final.log"
L = io.open(path, encoding="utf-8", errors="replace").read().split("\n")

print("=== E 帧（文件末尾的收尾） ===")
for i, l in enumerate(L):
    if ",E,0*" in l:
        # 打出它前面 4 帧，证明是 S,0 之后才 E
        for k in range(max(0, i - 5), i + 1):
            if "$CMD" in L[k]:
                print("   " + L[k].strip())

pat = re.compile(r"\[tx\] (\d+) (S_\w+) \$CMD,(\d+),([A-Z]),(\d+)\*")
out = [pat.match(l).groups() for l in L if pat.match(l)]
print("\n=== 10 Hz 帧总数 %d ===" % len(out))
print("   各阶段帧数: %s" % dict(Counter(x[1] for x in out)))

seg = [x for x in out if x[1] in ("S_SOLVE", "S_SOLVE2", "S_PLAN", "S_REPLAN")]
print("\n=== 推理/解算阶段（必须全 S）===")
print("   帧数 %d，命令集 %s，arg 集合 %s" %
      (len(seg), sorted(set(x[3] for x in seg)), sorted(set(x[4] for x in seg))))
if seg:
    print("   样例: %s" % (seg[:4],))

# 最长连续 S 段（10 Hz → 帧数 ≈ 时长/100ms）
best = cur = 0
for x in out:
    if x[3] == "S":
        cur += 1
        best = max(best, cur)
    else:
        cur = 0
print("   最长连续 S 帧 = %d（≈ %.1f s @10Hz）" % (best, best * 0.1))

det = [float(m.group(1)) for l in L for m in [re.search(r"det=([\d.]+)ms", l)] if m]
sol = [float(m.group(1)) for l in L for m in [re.search(r"solve=([\d.]+)ms", l)] if m]
if det:
    print("\n=== 三阶段耗时（板端，n=%d）===" % len(det))
    print("   检测 detect: min %.1f / median %.1f / p95 %.1f / max %.1f ms"
          % (min(det), st.median(det), sorted(det)[int(len(det) * 0.95) - 1], max(det)))
    print("   解算 solve : median %.2f / max %.2f ms" % (st.median(sol), max(sol)))
    print("   合计每帧   : median %.1f ms" % (st.median(det) + st.median(sol)))
