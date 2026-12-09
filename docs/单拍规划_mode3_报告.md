# zone2_nav 新架构交付报告（单拍规划 + 一次验证 · 原地转 · 协议 v1.1）

日期：2026-12-04　板子：ESP32-S3 / COM4　FQBN：
`esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi,PartitionScheme=custom,CDCOnBoot=cdc`

---

## 0. 三个数

| 指标 | 结果 |
| --- | --- |
| **C++ 与 Python 最大差异** | PC（980 张）：φ **0.0232°**、x **0.86 mm**、y **3.95 mm**；板端（20 张 JPEG）：φ **0.0000°**、x **5.93 mm**、y **4.76 mm** |
| **三阶段耗时（板端）** | 检测中位 **94.2 ms** + 解算 **0.12 ms** ≈ **94 ms/帧**（目标 ≤50 ms —— **没达到**，见 §5） |
| **mode 3 是否跑通** | **跑通**：4 个场景全部 S_DONE（3/5/5/3 张照片，含 P3 补纵深、P2 横移、B 倒车） |

---

## 1. 改动位置（`esp32/zone2_nav/`）

`zone2_nav.ino` 5007 行（原 3588）；新增 `ts_port.h`(111) + `ts_port.cpp`(668)。

| 内容 | 位置 |
| --- | --- |
| `#include "ts_port.h"` | ino L82 |
| 常量块（mode3 / 倒车 / 侧移保护 / vfrac） | ino L341 |
| 命令编号 `0=F 1=L 2=R **3=S** 4=B 5=E` | ino L351 |
| `cmdName()` 加 B / E | ino L1468 |
| `PlanParams`（k 已删；加 padnear/padfar/ytx/yty/tspitch/ubias/useyolo/rarg/revmax/vfrac） | ino L423 |
| `g_seg[3]`（侧移要"转-走-转回"三段） | ino L1490 |
| E 帧收尾状态 + `cmdTask`（10 Hz + 收尾） | ino L1514 / L1517 |
| `planTxEndBegin()` | ino L1602 |
| `$STS` 结构 / 解析器 / 读串口任务 | ino L1619 / L1638 / L1674 |
| `rotRate` / `fwdRate`（原地转） | ino L2228 |
| `simApplyTurn`（原地转）/ `simApplyDrive`（±倒退） | ino L2238 / L2249 |
| 三阶段接线 §8.1.9 / `tsRunOnRgb`（两遍解算） | ino L2268 / L2314 |
| `simFrameGrab`（SD 图当相机帧） | ino L2378 |
| `planSnap` 的 SD 帧分支 | ino L2757 |
| mode 3 状态机 `planStepSingle` | ino L2840 |
| `planPlanOnce`（初始：转+走 30%） | ino L3105 |
| `planReplan`（在线重标 + 剩余 / 基元） | ino L3187 |
| `planVerifyOk` / `planLog3` / `planSolveOnce` / `planExecStep` | ino L3333 / L3347 / L3393 / L3432 |
| `wf <路径> <字节>`（往 SD 推任意文件） | ino L4153 |
| 命令 `ts` / `simframe|simseq` / `sts` | ino L4504 / L4546 / L4570 |
| classify(含 c_in) / median / _robust_line / _half_cross / _find_band | cpp L118 / L75 / L184 / L148 / L161 |
| tsDetect / stage_a / stage_b / stage_c / tsSolve | cpp L269 / L486 / L532 / L546 / L557 |
| yaw_from_vline / tsSolveAuto（两遍） | cpp L640 / L654 |

### 编译/烧录

```
arduino-cli compile --fqbn <fqbn> --output-dir esp32\build_sd_own esp32\zone2_nav
→ Sketch uses 3,623,758 bytes (21%)   Global variables 76,992 B (23%)
arduino-cli upload  --fqbn <fqbn> -p COM4 --input-dir esp32\build_sd_own esp32\zone2_nav
→ Hash of data verified.  New upload port: COM4
```

---

## 2. C++ ↔ Python 对齐

* PC：`sim\ts_host\run_align.py --all`（980 张 pose_lib PNG，同一份 `ts_port.cpp` 用 MSVC 编成 host 程序）
  → 表在 `sim\ts_host\ALIGN_REPORT.md`
* 板端：`tools\mk\board_frames.py` 把 20 张图推成 JPEG(q92) 进 SD，固件 `ts` 命令逐张解算
  → 表在 `sim\ts_host\ALIGN_BOARD.md`

两个最大差异都远小于 1%：φ 0.023°/25° = 0.09%，x 0.86/~750 = 0.11%，y 3.95/~1000 = 0.4%。
**980 张里阶段判定（A+B/A/B/C/REJECT）0 张不一致。**
板端比 PC 大 6 倍的那点差（x 5.93 mm）来自 JPEG 有损压缩 —— Python 那边喂的是 PNG 原图。

---

## 3. mode 3 全流程真实日志（场景 A，节选）

```
[plan] S_IDLE->S_SNAP reason=start
[simf] #0 .../01_x1150_y0200_yaw+00_normal.jpg → 320x240 10033 B（当相机帧用）
[plan] S_SNAP->S_SOLVE reason=snap_ok
[ts] m3 stage=A+B note=ok phi=25.199 x=1150.0 y=205.9 psi=0.06 det=94.2ms solve=0.16ms
[plan] S_SOLVE->S_PLAN reason=solve_done
[plan] m3 规划(初) Δθ=+0.0°（ψ=+0.06°）转 0ms；直行 253mm（总行程 844 × 30%）905ms；段数=1
[plan] S_PLAN->S_EXEC reason=planned
[plan] m3 ACT 1 段： [0]F40 905ms（合计 905ms）armed=1
[plan] S_EXEC->S_SNAP2 reason=run30_done
[simf] #1 .../02_x1150_y0500_yaw+00_normal.jpg → 320x240
[plan] S_SNAP2->S_SOLVE2 reason=snap2_ok
[ts] m3 stage=A+B note=ok phi=25.118 x=1152.3 y=502.4 psi=0.09 det=105.7ms
[plan] m3 recal 指令 253mm 实测 297mm → 比例 1.171；mmps 600.0 → 702.6 mm/s
[plan] m3 规划(重) kind=P3_depth_fwd Δθ=+0.0° 纵向 +548mm 走 1798ms；mmpsEff=703
[plan] S_REPLAN->S_EXEC2 reason=replanned
[plan] m3 ACT 1 段： [0]F40 1798ms
[plan] S_EXEC2->S_VERIFY reason=exec2_done
[ts] m3 stage=C note=ok phi=25.121 x=nan y=1049.7 psi=nan det=79.8ms
[plan] m3 ✓ 验证通过（x=nan（阶段 B 不可观，不判），y=1049.7/1050.0 Δ=-0mm ...）→ 发 S 停 2000 ms → S_DONE
[plan] S_VERIFY->S_DONE reason=verified
```

四个场景（`logs/mk_final.log`）：

| 场景 | 照片 | 修正 | 结果 | 关键动作 |
| --- | --- | --- | --- | --- |
| A 纯纵深 | 3 | 0 | S_DONE 15.3 s | 重标 mmps 1.171 |
| B 修两次 | 5 | 2 | S_DONE 22.3 s | P3 补纵深 ×2 |
| C 补纵深+横移 | 5 | 2 | S_DONE 31.7 s | P3 → **P2 横移** `[0]R50 4992ms [1]F40 324ms [2]L50 4992ms` |
| D 走过头 | 3 | 0 | S_DONE 13.0 s | **`[plan] reverse dx=+0 dist=100 dur=265ms reason=overshoot`** → `[0]B40 265ms` |

---

## 4. E 帧与 `$STS` 真实抓包

### `$CMD` 逐字节（USB CDC 回显的就是 UART1 上真发的字节）

```
[tx] 11905 S_DONE $CMD,222,S,0*37
[tx] 12005 S_DONE $CMD,223,S,0*36
[tx] 12105 S_DONE $CMD,224,S,0*31
[tx] 12205 S_DONE $CMD,225,E,0*26      ← 收尾 E 帧
[tx] E 帧已发（seq=225）→ 停发 UART
```
四次运行都以 `S,0 ×3 → E,0 → 停发` 结束（seq 225 / 419 / 708 / 804）。

### `$STS` 解析（没有真 STM32，走**同一条解析器**的注入路径）

```
[sts] 注入：$STS,7,1,0,123,4,2*54
[sts] seq=7 online=1 fault=0 ok=123 bad=4 drop=2（注入）      rc=1 合法
[sts] 注入：$STS,7,1,0,123,4,2*00
[sts] ✗ 异或校验错：帧内 0x54，帧尾 0x00（bad 帧不采信）      rc=2
[sts] 注入：$STS,8,0,1,130,4,5*5E
[sts] seq=8 online=0 fault=1 ok=130 bad=4 drop=5
[sts] ⚠⚠⚠ 告警 online=0 fault=1(超时停车) ... —— 下行链路断了：STM32 已按 300 ms 超时停车
[stat] sts ok=130 bad=4 drop=5 online=0 fault=1 rx=2 xerr=1
```

### 10 Hz 静止保证

S_SOLVE / S_SOLVE2 / S_PLAN / S_REPLAN 共 **165 帧，命令集 = {S}，arg 集合 = {0}**，
最长连续 288 帧全 S（28.8 s）。`g_motionArmed` 是唯一闸门。

---

## 5. 性能

| 项 | 板端实测 |
| --- | --- |
| `tsDetect`（classify + 行投影 + 列投影 + LMS 拟合 + tilt） | min 79.7 / **中位 94.2** / p95 134.2 / max 137.8 ms |
| `tsSolve`（含两遍） | 中位 0.12 / max 0.16 ms |
| 合计 | **≈94 ms/帧** |

**没达到 ≤50 ms 的目标（约 2×）**。已做的优化：
1. 掩码缓冲改**内部 SRAM 优先**（原 PSRAM，每帧被扫 4~5 遍）；
2. 带内色度对比 `c_in` 合进 classify 那一趟，省掉一次 230 KB 的 RGB 重读；
3. `ts_median` 的 qsort 改插入排序（`_robust_line` 一次流程要 ~1.8 万次排序）。

还没做的（估计能再砍一半）：
* `_robust_line` 的斜率网格是 214 点 × 2 次中位数，`_fit_edge` 一次要跑 42 个 —— 最大值化；
* `g_rgb` 在 PSRAM，classify 每帧要读 230 KB（~12 ms 起步），可考虑把 320×240 的 RGB 也搬内部；
* 现在 `[ts]` 的 det 统计里还混着"读 SD + JPEG 解码"之外的其它开销，S_SOLVE 里的数才是准的。

---

## 6. 没做到的 / 已知限制

1. **≤50 ms 没做到**（见 §5）。
2. **`$STS` 没有真实 STM32 上行**：板子那侧 RX(GPIO44) 没接任何东西，只能用 `sts inject`
   走同一条解析器验（本机 `arduino-cli board list` 只有 COM4）。真硬件接上后应该直接就能跑。
3. **在线重标 mmps 在仿真图序列下量到的是"假"比例**：图片是按位姿摆的，不反映真实位移，
   所以场景 A 报的 1.171 是图片间距造成的，不是底盘标定。真实底盘上这一项才有意义。
   代码路径本身（指令/实测 → 比例 → 新 mmps → 剩余时长）是通的、日志可查。
4. **P4（转 180° 倒回来）按要求没有实现**；B 只在"走过头 ≤ revmax(150 mm)"时用，
   超过就 `planFail("reverse_too_far")`。
5. **符号冲突处理**：需求说"`B` 用 4"，但 4 之前已经被 `E` 占了，所以定成
   **`0=F 1=L 2=R 3=S 4=B 5=E`**。`3` 仍然是 `S`，全文件十几处 `c == 3` 的停车判断一个没动
   （已用完整流程验证：最后是 `S,0` 再 `E,0`）。
6. **验收脚本的环境坑**（已写进工具文件头，供后来者参考）：
   * 这块板 USB CDC 在**上一次会话关闭后**主机→板子方向会永久卡死，必须先用 esptool
     走一遍 upload 才恢复 → 所有板端脚本都是"upload + 会话"绑一起；
   * PowerShell 会展开 `$STS`/`$CMD` 里的 `$`，生成测试脚本必须用 Python 写文件；
   * `tools\mk\serial_log.py` 早期版本漏了 `rts=False`，板子会被一直按在复位里。
7. **杀软**：中途 `xtensa-esp32s3-elf-gcc.exe` 被 360 删掉过一次（编译报
   `executable file not found`），用同目录的 `xtensa-esp32s3-elf-gcc-14.4.0.exe` 复制回去修复。
