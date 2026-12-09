# -*- coding: utf-8 -*-
"""删除 `没用的` 前先写清单，再删除。可审计、可追溯。"""
import os, sys, shutil, time
from pathlib import Path

root = Path(r"D:\robot_vision")
target = root / "没用的"

print("=" * 70)
print("删除前核对")
print("=" * 70)
print(f"目标路径: {target}")
if not target.exists():
    print("路径不存在，中止")
    sys.exit(1)
print(f"是目录: {target.is_dir()}")
print(f"最后修改: {time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(target.stat().st_mtime))}")

files = [p for p in target.rglob("*") if p.is_file()]
total = sum(p.stat().st_size for p in files)
print(f"文件数: {len(files)}")
print(f"总大小: {total / 1024**3:.2f} GB")

# 安全检查：必须是 D:\robot_vision 下的子目录，且名字正确
assert target.parent == root, "父目录不对，中止"
assert target.name == "没用的", "目录名不对，中止"
assert len(files) > 0, "空目录，中止（可能路径错了）"

print()
print("=" * 70)
print("顶层条目")
print("=" * 70)
rows = []
for d in sorted(target.iterdir()):
    if d.is_dir():
        fs = [p for p in d.rglob("*") if p.is_file()]
        sz = sum(p.stat().st_size for p in fs)
        n = len(fs)
    else:
        fs, sz, n = [d], d.stat().st_size, 1
    rows.append((d.name, sz, n, time.strftime('%Y-%m-%d %H:%M', time.localtime(d.stat().st_mtime))))
    print(f"  {d.name:<34} {sz/1024**2:>10.1f} MB  {n:>5} 个文件  {rows[-1][3]}")

# 写清单
manifest = root / "docs" / "_已删除_没用的_清单.md"
lines = []
lines.append("# 已删除目录清单：`没用的`")
lines.append("")
lines.append(f"- 删除时间：{time.strftime('%Y-%m-%d %H:%M:%S')}")
lines.append(r"- 原始路径：`D:\robot_vision\没用的`")
lines.append(f"- 文件数：{len(files)}")
lines.append(f"- 总大小：{total/1024**3:.2f} GB")
lines.append("- 原因：长期标记为「待删」的实验残留（旧版 scripts、SD 卡备份、废弃草稿）")
lines.append("- 说明：本清单由 `docs/_删_没用的.py` 自动生成，用于事后追溯")
lines.append("")
lines.append("## 顶层条目")
lines.append("")
lines.append("| 名称 | 大小(MB) | 文件数 | 最后修改 |")
lines.append("|---|---:|---:|---|")
for name, sz, n, mt in rows:
    lines.append(f"| {name} | {sz/1024**2:.1f} | {n} | {mt} |")
lines.append("")
lines.append(f"## 完整文件列表（共 {len(files)} 条，全部）")
lines.append("")
lines.append("```")
for p in sorted(files):
    rel = p.relative_to(target)
    lines.append(f"{rel}  ({p.stat().st_size} B)")
lines.append("```")
manifest.write_text("\n".join(lines), encoding="utf-8")
print()
print(f"清单已写: {manifest}  ({manifest.stat().st_size} B, {len(lines)} 行)")

# 删除
print()
print("=" * 70)
print("开始删除...")
print("=" * 70)
shutil.rmtree(target)
print(f"已删除: {target}")
print(f"释放空间: {total/1024**3:.2f} GB")
print(f"目录是否还存在: {target.exists()}")
