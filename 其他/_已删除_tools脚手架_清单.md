# 已删除清单：`tools/` 根目录的施工脚手架

- 删除时间：2026-12-11 13:54:57
- 口径：保护 YOLO 模型源码 / 决策代码源码 / 图片与决策文件导出工具；一次性补丁脚本、备份、日志、编译缓存属「没影响」，删除
- 删除 16 个文件（234.0 KB）+ __pycache__ 99.9 KB

## 删除列表

| 文件 | 字节 | 性质 |
|---|---:|---|
| _patch_zone2_button.py | 16757 | 补丁脚本 |
| _patch_zone2_discrete.py | 52849 | 补丁脚本 |
| _patch_zone2_discrete_fix1.py | 4883 | 补丁脚本 |
| _patch_zone2_discrete_fix2.py | 15697 | 补丁脚本 |
| _patch_zone2_discrete_fix3.py | 7722 | 补丁脚本 |
| _patch_zone2_discrete_fix4.py | 3324 | 补丁脚本 |
| _patch_zone2_discrete_fix5.py | 3681 | 补丁脚本 |
| _patch_zone2_discrete_fix6.py | 3962 | 补丁脚本 |
| _patch_zone2_rec.py | 46177 | 补丁脚本 |
| _patch_zone2_virtual.py | 17750 | 补丁脚本 |
| _patch_zone2_virtual_fix.py | 3724 | 补丁脚本 |
| _fix_zone2_rec.py | 1598 | 补丁脚本 |
| _diff_ino.py | 2347 | 一次性检查工具 |
| _probe_field_blend.py | 1623 | 一次性检查工具 |
| shutter.py.bak_before_cmdexport | 49897 | 备份 |
| fetch_core.log | 7604 | 日志 |

## 说明

- 补丁脚本的作用已体现在 `esp32/zone2_nav/zone2_nav.ino`（git 中完好可编译）
- `shutter.py.bak_before_cmdexport` 是加「导出指令文件」功能前的备份，当前版本在 git 里有历史，可从 commit 恢复
