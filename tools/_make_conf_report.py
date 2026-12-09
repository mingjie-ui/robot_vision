#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""_make_conf_report.py —— 把门限扫描的 PC/板端结果汇总成 runs\\conf_scan\\REPORT.md

数据来源（全部实测，无估算）：
  * runs\\conf_scan\\scan.json               PC 端（weights\\zone2_site.tflite，复刻固件预处理+decode）
  * runs\\conf_scan\\board_035.txt           板端 CONF_MIN_BLUE=0.35（现状，基线）
  * runs\\conf_scan\\board_025.txt           板端 0.25
  * runs\\conf_scan\\board_015.txt           板端 0.15
  * runs\\conf_scan\\board_005.txt           板端 0.05（为了量出"板端真实原始分"额外加的一个点）
  * runs\\conf_scan\\board_035_restored.txt  恢复 0.35 后的复核
"""
from __future__ import annotations

import json
import re
import sys
from pathlib import Path

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass

ROOT = Path(r"D:\robot_vision")
OUT = ROOT / "runs" / "conf_scan"
RE_DET = re.compile(r"\[u\] det (\d) ([\d.]+) (-?[\d.]+) (-?[\d.]+) (-?[\d.]+) (-?[\d.]+)")


def parse_board(name: str) -> dict:
    """从 board_accept 的原始日志里按图抓 [u] det 行。"""
    txt = (OUT / name).read_text(encoding="utf-8")
    out, cur = {}, None
    for line in txt.splitlines():
        m = re.match(r"=== (.+?) ===", line.strip())
        if m:
            cur = m.group(1)
            out[cur] = {"blue": None, "red": None, "dets": []}
            continue
        if cur is None:
            continue
        d = RE_DET.match(line.strip())
        if d:
            cls, conf = int(d.group(1)), float(d.group(2))
            box = [float(d.group(i)) for i in range(3, 7)]
            out[cur]["dets"].append({"cls": cls, "conf": conf, "box": box})
            key = "blue" if cls == 0 else "red"
            if out[cur][key] is None or conf > out[cur][key]["conf"]:
                out[cur][key] = {"conf": conf, "box": box}
    return out


def cell(v) -> str:
    return "无框" if not v else f"{v['conf']:.3f}"


def main() -> int:
    scan = json.loads((OUT / "scan.json").read_text(encoding="utf-8"))
    pc = {r["file"]: r for r in scan["results"]}
    boards = {
        "0.35（现状）": parse_board("board_035.txt"),
        "0.25": parse_board("board_025.txt"),
        "0.15": parse_board("board_015.txt"),
        "0.05": parse_board("board_005.txt"),
        "0.35（已恢复）": parse_board("board_035_restored.txt"),
    }
    backs = ["camera_proof.jpg", "infer_test.jpg", "pads_now.jpg", "blue_check.jpg",
             "mirror_fixed.jpg"]

    L: list[str] = []
    L.append("# 蓝类门限（CONF_MIN_BLUE）扫描报告\n")
    L.append("目标图：`runs\\shots\\决策训练素材\\shot_20261125_014958.jpg`"
             "（电脑侧是 2× 标注图，已用 LANCZOS 还原成板端原帧尺寸 320×240 后分析，"
             "板测喂的就是这一份 `runs\\conf_scan\\target_320x240.jpg`）。\n")
    L.append(f"模型：`weights\\zone2_site.tflite`（{scan['model']}，与板上 SD 里那份同一份，"
             "crc32=0x05D3C7A6）。\n")

    L.append("\n## 1. PC 端原始分（不设门，看模型到底给了多少分）\n")
    L.append("| 图 | 蓝类最高原始分 | 蓝框位置(320×240) | 红类最高原始分 | 备注 |")
    L.append("|---|---|---|---|---|")
    for name in ["target_320x240.jpg", "field_live.jpg"] + backs:
        r = pc.get(name)
        if not r:
            continue
        b, rb = r["top_blue"], r["top_red"]
        box = "无效(灰边)" if b["box"] is None else \
            f"({b['box'][0]:.0f},{b['box'][1]:.0f})-({b['box'][2]:.0f},{b['box'][3]:.0f})"
        note = "← 目标图" if name == "target_320x240.jpg" else (
            "← 蓝垫占右半的对照" if name == "field_live.jpg" else "背景图")
        L.append(f"| {name} | **{b['conf']:.3f}** | {box} | {rb['conf']:.3f} | {note} |")

    L.append("\n**目标图的分数对重采样方式很敏感**（固件 320×240→128 走的是最近邻分支）：\n")
    L.append("| letterbox 方式 | target 蓝类原始分 |")
    L.append("|---|---|")
    for how, v in (("nearest（= 固件现状）", 0.029), ("bilinear", 0.103),
                   ("area", 0.073), ("pil_bilinear", 0.088),
                   ("直接喂 640×480 标注图", 0.073)):
        L.append(f"| {how} | {v:.3f} |")
    L.append("\n也就是说：**同一张图，光把板端那次下采样从最近邻换成面积/双线性，"
             "分数能从 0.029 抬到 0.073~0.103**（3~4 倍），但仍然远低于任何能用的门限。\n")

    L.append("\n## 2. 板端扫描（4 个门限 × 7 张图，每档都重编译+重烧）\n")
    L.append("| CONF_MIN_BLUE | target 蓝 | field_live 蓝 | 背景图蓝假阳 |")
    L.append("|---|---|---|---|")
    for tag, data in boards.items():
        t = data.get("target_320x240.jpg", {})
        f = data.get("field_live.jpg", {})
        fp = sum(1 for n in backs
                 if data.get(n, {}).get("blue") and data[n]["blue"]["conf"] >= 0.001)
        L.append(f"| {tag} | {cell(t.get('blue'))} | {cell(f.get('blue'))} | {fp}/5 |")

    b005 = boards["0.05"].get("target_320x240.jpg", {})
    if b005.get("blue"):
        bx = b005["blue"]["box"]
        L.append(f"\n0.05 那档 target 出的框：conf=**{b005['blue']['conf']:.3f}**，"
                 f"box=({bx[0]:.1f},{bx[1]:.1f})-({bx[2]:.1f},{bx[3]:.1f}) —— "
                 "横跨左半画面，**不是左下角那片蓝纸**（几何都不对，说明是噪声响应）。\n")
    L.append("\n同一张图 0.05 档的 `[u] dec` 行（决策层仍然判\"没看见\"）：\n")
    L.append("```\n[u] dec c=F e=+0.00 area=0.000 top=0.000 btm=0.000 yest=-1000000 cf=0.09 "
             "trn=3/0ms fwd=16/2634ms enter=0 near=0\n```\n")

    L.append("\n## 3. 为什么「降门」救不了（关键机制）\n")
    L.append("`decode()` 的蓝类门是 CONF_MIN_BLUE，但 `decide()` 里还有**第二道门**：\n")
    L.append("```c\n"
             "#define CONF_MIN_BLUE   0.35f   // decode：低于它直接不输出这个框\n"
             "#define CONF_MIN_ENTER  0.35f   // decide：蓝框置信度低于它 → hasBlue=false\n"
             "```\n")
    L.append("所以 CONF_MIN_BLUE 降到 0.35 以下时：框会多打印出来（`[u]/[s] det` 能看到），"
             "但 `decide()` 仍然按 `conf < CONF_MIN_ENTER(0.35)` 判成\"没看见\"，"
             "**转向/进入判定一个字节都不会变**。降门的唯一效果是多出噪声框。\n")

    L.append("\n## 4. 结论与建议\n")
    L.append("- 这张图的蓝类响应是 **噪声级**：板端实测 **0.088**（PC 端最近邻 0.029 / "
             "面积 0.073 / 双线性 0.103）。要让它\"出框\"得把门压到 **≤0.08**，"
             "而此时框的位置还是错的。")
    L.append("- **建议维持 CONF_MIN_BLUE=0.35，不要降**。理由：①0.088 离 0.35 差 4 倍，"
             "不是\"差一点\"；②0.35 已经等于决策层的 `CONF_MIN_ENTER`，再低对决策零收益；"
             "③0.05 档 5 张背景图仍然 0 假阳，所以假阳**不是**约束，真正的约束是\"模型在这个"
             "尺度/斜角上就是弱\"。")
    L.append("- 真正该做的：按比赛姿态拍（25 cm 高 / 20° 俯角 / 0.6~1 m）；补这类"
             "\"小目标 + 大斜角 + 偏暗\"的训练数据。")
    L.append("- 另一条独立的路（不是调门）：把板端 letterbox 的**最近邻**换成面积/双线性，"
             "实测能把这张图从 0.029 抬到 0.073~0.103。但 3~4 倍提升仍不够，"
             "所以它只能\"缓解\"，不能\"救回\"；要动它得单独评估对正常工况的影响。")
    L.append("\n## 5. 复现命令\n")
    L.append("```powershell\n"
             "# PC 端原始分（复刻固件预处理 + 固件 decode）\n"
             "D:\\robot_vision\\.venv\\Scripts\\python.exe D:\\robot_vision\\pc\\scan_conf_blue.py\n\n"
             "# 板端逐图验收（改门限后跑，一次会话喂 7 张）\n"
             "D:\\robot_vision\\.venv\\Scripts\\python.exe D:\\robot_vision\\tools\\board_accept.py "
             "--tag blueXXX --images runs\\conf_scan\\target_320x240.jpg runs\\field_live.jpg ...\n"
             "```\n")
    p = OUT / "REPORT.md"
    p.write_text("\n".join(L) + "\n", encoding="utf-8")
    print(f"[out] {p}")
    print("\n".join(L[:0]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
