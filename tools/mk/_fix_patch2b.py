# -*- coding: utf-8 -*-
"""_fix_patch2b.py —— 补回被误删的换行：三引号收尾和下一个赋值挤到一行了。"""
import io
import re

P = r"D:\robot_vision\tools\mk\patch_zone2_newarch_2.py"
s = io.open(P, encoding="utf-8").read()
T = '"' * 3
# 形如：  <T><NAME> =  →  <T>\n<NAME> =
pat = re.compile(T + r"([A-Za-z_][A-Za-z0-9_]*) = ")
n = len(pat.findall(s))
s = pat.sub(T + "\n" r"\1 = ", s)
io.open(P, "w", encoding="utf-8", newline="").write(s)
print("[fix] 补回 %d 处换行" % n)
