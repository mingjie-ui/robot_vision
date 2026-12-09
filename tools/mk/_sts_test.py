# -*- coding: utf-8 -*-
"""_sts_test.py —— 板端 $STS 解析验证（没有真 STM32 时，走同一条解析器）

生成三条帧：
  1) 合法帧（online=1 fault=0）
  2) 异或错的帧（应当被拒，xerr+1）
  3) 掉线/故障帧（online=0 fault=1，应当打告警行）
"""
import sys

def frame(seq, online, fault, ok, bad, drop):
    body = "STS,%d,%d,%d,%d,%d,%d" % (seq, online, fault, ok, bad, drop)
    x = 0
    for ch in body:
        x ^= ord(ch)
    return "$%s*%02X" % (body, x)

good = frame(7, 1, 0, 123, 4, 2)
faulty = frame(8, 0, 1, 130, 4, 5)
badexor = good[:-2] + "00"
print("good   =", good)
print("faulty =", faulty)
print("badxor =", badexor)
