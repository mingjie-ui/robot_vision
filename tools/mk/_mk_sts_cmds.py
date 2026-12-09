# -*- coding: utf-8 -*-
"""_mk_sts_cmds.py —— 生成 $STS 注入测试的命令脚本（UTF-8 无 BOM）。

★ 不要用 PowerShell 写这个文件：`$STS` 会被 PowerShell 当变量展开成空串，
  实测第一次就是这么把帧头吃掉的。
"""
import io


def frame(seq, online, fault, ok, bad, drop):
    body = "STS,%d,%d,%d,%d,%d,%d" % (seq, online, fault, ok, bad, drop)
    x = 0
    for ch in body:
        x ^= ord(ch)
    return "$%s*%02X" % (body, x)


good = frame(7, 1, 0, 123, 4, 2)
faulty = frame(8, 0, 1, 130, 4, 5)
badexor = good[:-2] + "00"

lines = [
    "0.5|stat",
    "0.8|sts inject " + good,       # 合法帧：应当 rc=1，stat 里 ok/bad/drop 更新
    "1.1|sts inject " + badexor,    # 异或错：应当 rc=2，xerr+1
    "1.4|sts inject " + faulty,     # online=0 fault=1：应当打告警行
    "1.7|sts",
    "2.0|stat",
]
io.open(r"D:\robot_vision\logs\sts_cmds.txt", "w", encoding="utf-8", newline="").write(
    "\n".join(lines) + "\n")
print("good   =", good)
print("faulty =", faulty)
print("badxor =", badexor)
