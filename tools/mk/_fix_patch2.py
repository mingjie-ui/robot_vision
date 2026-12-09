# -*- coding: utf-8 -*-
"""_fix_patch2.py —— 修 patch_zone2_newarch_2.py 里我写错的那几处（一次性小工具）。"""
import io

P = r"D:\robot_vision\tools\mk\patch_zone2_newarch_2.py"
s = io.open(P, encoding="utf-8").read()

reps = [
    # 1) 去掉那行占位垃圾
    ('  tsParamsDefault(nullptr == nullptr ? &(*(new TsParams)) : nullptr);'
     '   // 占位，下面统一打印\n',
     ''),
    # 2) segSet(1,...) 里多余的三元
    ('  segSet(1, (cmdF != 3) ? cmdF : 3, (cmdF != 3) ? argF : 0,\n'
     '         (cmdA != 3) ? (uint32_t)durF : (uint32_t)durF);',
     '  segSet(1, (cmdF != 3) ? cmdF : 3, (cmdF != 3) ? argF : 0, (uint32_t)durF);'),
    # 3) planLog3 里那个没有对应格式符的实参
    ('                g_motionArmed ? 1 : 0,\n'
     '                (g_pl.shots > 0) ? "" : "");',
     '                g_motionArmed ? 1 : 0);'),
    # 4) 声明 g_tsPose
    ('static TsDet    g_tsDet;\n',
     'static TsDet    g_tsDet;\n'
     'static TsPose   g_tsPose;     // 最近一次三阶段解算结果（stat / ts 命令看它）\n'),
    # 5) PH_EXEC 里 simApplyTurn 的怪三元
    ('          if (g_pl.durA >= 20.0f) simApplyTurn(g_pl.durA ? ((g_pl.dtheta > 0) ? 2 : 1) : 3,\n'
     '                                               g_pl.argA, (uint32_t)g_pl.durA);',
     '          if (g_pl.durA >= 20.0f)\n'
     '            simApplyTurn((g_pl.dtheta > 0) ? 2 : 1, g_pl.argA, (uint32_t)g_pl.durA);'),
]

for old, new in reps:
    c = s.count(old)
    if c != 1:
        raise SystemExit("[FAIL] 命中 %d 次：%r" % (c, old[:120]))
    s = s.replace(old, new, 1)

io.open(P, "w", encoding="utf-8", newline="").write(s)
print("[ok] patch2 修好 5 处")
