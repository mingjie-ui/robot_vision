# -*- coding: utf-8 -*-
"""_check_md_tables.py —— 粗查 markdown 表：每张表每行的竖线数（忽略 \\|）必须一致。"""
import io
import sys

P = sys.argv[1] if len(sys.argv) > 1 else r"D:\robot_vision\sim\VIRTUAL_REPORT.md"
lines = io.open(P, encoding="utf-8").read().splitlines()


def npipe(l):
    return l.replace("\\|", "").count("|")


tbl, bad, msg = [], 0, []
for i, l in enumerate(lines, 1):
    if l.lstrip().startswith("|"):
        tbl.append((i, l))
    else:
        if len(tbl) >= 2:
            w = [npipe(x[1]) for x in tbl]
            if len(set(w)) > 1:
                bad += 1
                msg.append("L%d widths=%s  %s" % (tbl[0][0], w, tbl[0][1][:70]))
        tbl = []
print("\n".join(msg))
print("tables_bad=%d  lines=%d" % (bad, len(lines)))
