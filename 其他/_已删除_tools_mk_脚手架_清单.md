# 已删除清单：`tools/mk/` 施工脚手架

- 删除时间：2026-12-11 13:52:33
- 原因：均为一次性补丁脚本 / 代码片段 / 临时小工具，补丁已并入固件，源码在 git 里
- 删除 36 个文件，共 437.4 KB

## 保留的文件

| 文件 | 作用 |
|---|---|
| board.py | 板子会话驱动器（upload 复位 + 串口会话） |
| board_frames.py | 推图到 SD、板端解算（图片导出工具） |
| serial_log.py | 串口只读日志工具 |
| push_and_run.py | 一键烧录+推图+跑 mode3 场景 |
| _ack_accept.py | $ACK 协议验收 harness（可重跑） |

## 删除的完整列表

### pycache（5 个，112.8 KB）

```
__pycache__\_ack_accept.cpython-312.pyc  (30603 B)
__pycache__\board.cpython-312.pyc  (10890 B)
__pycache__\board_frames.cpython-312.pyc  (17947 B)
__pycache__\patch_zone2_newarch_6.cpython-312.pyc  (37871 B)
__pycache__\patch_zone2_newarch_8.cpython-312.pyc  (18196 B)
```

### 一次性小工具（11 个，23.6 KB）

```
_ack_lines.py  (3024 B)
_ack_logcheck.py  (4249 B)
_ack_params_dump.py  (2998 B)
_cleanup_mk.py  (3670 B)
_fix_patch2.py  (1712 B)
_fix_patch2b.py  (512 B)
_lines.py  (3412 B)
_mk_sts_cmds.py  (1070 B)
_stats.py  (2068 B)
_strip_stray_paren.py  (768 B)
_sts_test.py  (684 B)
```

### 代码片段(已并入固件)（3 个，44.3 KB）

```
_m3_block2.txt  (25666 B)
_m3_planner.txt  (6475 B)
_patch6_parts.py  (13242 B)
```

### 补丁脚本(ack)（7 个，87.8 KB）

```
_patch_zone2_ack.py  (31341 B)
_patch_zone2_ack2.py  (3921 B)
_patch_zone2_ack3.py  (3032 B)
_patch_zone2_ack4.py  (2913 B)
_patch_zone2_ack5.py  (3809 B)
_patch_zone2_ack6.py  (2561 B)
_patch_zone2_ack7.py  (42370 B)
```

### 补丁脚本(newarch)（10 个，168.8 KB）

```
patch_zone2_newarch_1.py  (29257 B)
patch_zone2_newarch_10.py  (9232 B)
patch_zone2_newarch_2.py  (51489 B)
patch_zone2_newarch_3.py  (6483 B)
patch_zone2_newarch_4.py  (2352 B)
patch_zone2_newarch_5.py  (3741 B)
patch_zone2_newarch_6.py  (37660 B)
patch_zone2_newarch_7.py  (9491 B)
patch_zone2_newarch_8.py  (17306 B)
patch_zone2_newarch_9.py  (5872 B)
```
