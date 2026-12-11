# SD 卡加载 YOLO 模型 —— 打通记录（含"为什么之前一直挂不上"）

更新：2026-11-24　　固件：`esp32\zone2_nav\zone2_nav.ino`（输入仍 **128**，未动推理节奏/决策）
模型：`weights\zone2_A_vivid.tflite` / `weights\zone2_B_gray.tflite`（各 2,897,904 B）
内置（flash）默认 = **B 套偏灰**

> 标注规则：**【实测】**=板端串口日志原文；**【源码级】**=可从 Arduino-ESP32 源码逐行确认，
> 板上不一定能直接看到（本节的根因就属于这一类，另有板端反例佐证）；**【推算】**=没测。

---

## 0. 一句话结论

| 问题 | 结论 | 证据等级 |
|---|---|---|
| `SD_MMC.begin()` 在本项目里为什么一直 false | **不是**插卡/接线/内存/时机问题，而是 **没有先 `SD_MMC.setPins(39,38,40)`**。通用变体 `esp32:esp32:esp32s3` 没有 `BOARD_HAS_SDMMC`，`SD_MMC` 的 `_pin_*` 一直是 `-1`，`begin()` 在 `SD_MMC.cpp:192-195` 就 `return false`，**一行硬件操作都没执行** | 源码级 + **板端实测**（①0 ms 失败） |
| "初始化时机太靠后 / PSRAM 碎片" 这个假设 | **被证伪**。板端反例：SD 挂载放在 `setup()` 最前面、**不 setPins** → `begin=false (0 ms)`；而**故意复现 zone2_nav 的内存占用**后 setPins 挂载 → 成功 46 ms | **板端实测** |
| `sd_probe2` 为什么能挂上 | 它本来就显式调了 `SD_MMC.setPins(...)` | 源码级 |
| 真修法 | `end()` → `delay(60)` → **`setPins(39,38,40)`** → `begin("/sdcard", true)`，封装成 `sdMount()`，`setup()` 第 0 步调用 | **板端实测（`[sd] 挂载成功 46 ms cardType=SDHC 15000 MB`）** |
| 从 SD 读 2.9 MB → `AllocateTensors` → 推理 | ✅ **已实测**：串口 `w` 推上去后，`[model] 从 SD 读到 2898072 B（读 833 ms，3.32 MB/s）` → `[model] 来源=SD … crc32=…` → `[infer] yolo ready … src=SD arena=457980/524288 alloc=117ms ops=17` | **板端实测**（第 6 节） |
| 串口 `w` 写卡（唯一通道） | ✅ **已修可用**：协议 v2（逐块 ACK + 3 s 超时 + `f.flush()` + 板端 crc32 + 失败删半截），2,898,072 B 用时 **222 s**（≈13 KB/s），708 块全部 ACK | **板端实测**（第 7 节） |
| 读不到/坏文件会不会把板子带走 | **不会**。文件不存在、0 字节两种场景都实测"完整退回内置模型 + 打印原因 + 推理照常"；**截断文件 / 160 输入模型 / `[u]` 喂图三条推迟到 2026-11-25**（素材与命令已备好，见 §7.6） | **板端实测**（部分） |
| 现场怎么换模型 | **只用串口**（用户没有读卡器）：`python tools\sd_bringup.py --step push:weights\<要用的>.tflite`，见第 8 节；实测一次换模型 ≈4 分钟（写卡 222 s + 启动 1.2 s） | **板端实测**（1/2 条） |

**本轮验证用的模型版本（2026-11-24 21:45 快照；模型是团队资产，随时会被重训替换，届时 crc32 会变）**：

| 用途 | 文件 | 大小 | crc32 |
|---|---|---|---|
| A 套（20:22 重训版） | `weights\zone2_A_vivid.tflite` | 2,897,904 B | `0x1779C282` |
| B 套（20:58 重 pack 版） | `weights\zone2_B_gray.tflite` | 2,898,072 B | `0x236FA081` |
| 板子内置 flash 那份 | `zone2_model_data.cpp` | 2,898,072 B | `0x236FA081`（与 B 套**逐字节相同**，已用 Python 提取比对验证） |
| **现场用**（用户给的蓝垫真实色值 `RGB(169,203,229)` 重训） | `weights\zone2_site.tflite` | **2,897,904 B** | **`0x05D3C7A6`**（sha256 前 32 位 `e439323fd14a562efd769591d2198ed1`） |

> 这些值都会随重训变（本轮 A 在 20:22、B 在 20:58、site 在 22:14 各被替换过）。
> **判断"板上跑的是哪一版"永远以现场 `[model] … crc32=` 与 PC 侧 `zlib.crc32(文件)` 的对账为准**，别背数字。
> ⚠ 最早那版固件把 crc32 算成了反码（`0xDC905F7E`），已修，见 7.7。
> **明天开工第一件事**：`python tools\sd_bringup.py --step status` 确认板上是 `来源=SD … crc32=0x05D3C7A6`（site）。

---

## 1. 复现（改之前）

刷当前源码（`arduino-cli upload` 回报 `No changed sectors found`，即板上固件与源码逐字节一致），
串口 `reboot` 后【实测】：

```
=== zone2_nav 启动（规则 V1.3 · 板端 YOLO 版）===
[mem] 开机内部堆 free=306 KB largest=247 KB
[sys] chip=ESP32-S3 rev=2  flash=16MB  psram=8MB  heap=8699620 psram_free=8386096
[fs] LittleFS ok  已用 622592/1048576 字节
[cam] 传感器 PID=0x3660  framesize=6
[cam] 首帧自检 -> OK len=2295
[uart] → STM32  TX=43 RX=44  115200 8N1
[model] SD 挂载失败（没插卡/接线松）→ 用内置模型
[model] 来源=内置flash  文件名=zone2_model_data.cpp  大小=2897904 B
```

原始日志：`runs\sd_exp1_repro_before.txt`。

⚠ 那句"没插卡/接线松"是**旧代码猜的**，本次查明它猜错了（见第 2 节）。

---

## 2. 根因：通用 `esp32s3` 变体必须显式 `setPins()`【源码级】

Arduino-ESP32 **3.3.13**（`%LOCALAPPDATA%\Arduino15\packages\esp32\hardware\esp32\3.3.13`）：

| # | 事实 | 位置 |
|---|---|---|
| 1 | `SD_MMC` 构造函数**只有**在变体定义了 `BOARD_HAS_SDMMC` 时才把 `SDMMC_CLK/CMD/D0` 赋给 `_pin_*` | `libraries\SD_MMC\src\SD_MMC.cpp:43-51` |
| 2 | `_pin_clk / _pin_cmd / _pin_d0` 的成员初值都是 **-1** | `libraries\SD_MMC\src\SD_MMC.h:37-39` |
| 3 | `begin()` 第一段就检查 `-1`，命中即 `log_e("SDMMCFS: some SD pins are not set")` + **`return false`**；这一步**在 `esp_vfs_fat_sdmmc_mount` 之前** | `SD_MMC.cpp:192-195` |
| 4 | 通用变体 `esp32:esp32:esp32s3` 的 `pins_arduino.h` **没有** `BOARD_HAS_SDMMC`；`boards.txt:1236` 的 `esp32s3.build.defines=` 是空的 | `variants\esp32s3\pins_arduino.h`、`boards.txt` |

于是 `zone2_nav` 里那句裸的 `SD_MMC.begin("/sdcard", true)` **必然**返回 `false`：

* 跟**插不插卡**无关（在第 3 步就返回，卡还没被问过）；
* 跟**接线**无关（GPIO 矩阵都没配）；
* 跟**内存碎片/调用时机**无关（一次 `heap_caps_malloc` 都没发生）；
* 跟 FAT32/exFAT 无关（FAT 层还没起来）。

**为什么板上看不到 "some SD pins are not set"**：`log_e` 在 `CORE_DEBUG_LEVEL=0` 下被编译掉，
而当前 FQBN 没带 `DebugLevel`，所以只剩我们自己写的那句错误归因 →
这也是当初误判成"卡/接线"的直接原因。（**没有**为了看这行去改 FQBN：硬性约束要求编译烧录用同一 FQBN。）

---

## 3. 反例：把 SD 初始化挪到最前面、不 setPins —— 仍然失败【实测】

`esp32\sd_early\sd_early.ino`（诊断 sketch，**不格式化卡**、只读）三组对照：

1. **①** `setup()` 里**第一件事**就是 `SD_MMC.begin("/sdcard", true)`，不 `setPins`
   —— 此时没有摄像头、没有 2.9 MB 模型、没有 arena、没有 RGB 缓冲，**内存零碎片**；
2. **②** `SD_MMC.end(); delay(150); SD_MMC.setPins(39,38,40); begin(...)`（`sd_probe2` 的做法）；
3. **③** 先故意吃掉 2.9 MB + 0.5 MB + 230 KB PSRAM（复现 `zone2_nav` 的内存占用），再挂一次；
4. **④** 绕过 FAT 直接 `sdmmc_card_init()`（只发识别命令，**不写卡不格式化**）
   —— 用来区分"卡根本没应答"和"卡在、只是 FAT 不认"。

【实测】干净启动一次（`r` 重启后第一轮；原始日志 `runs\sd_A_nosetpins_clean.txt`）：

```
=== sd_early：SD_MMC 挂载根因诊断（不格式化卡）===
[mem] boot       heap=8730348  internal_free=336 KB largest=279 KB  psram_free=8189 KB
--- ① begin() 不 setPins（最早时刻，无任何额外内存占用）---
  [no-setPins] begin=false (0 ms)  cardType=NONE  size=0 MB
--- ② setPins(39/38/40) 后 begin() ---
  setPins(clk=39 cmd=38 d0=40) -> true
  [setPins] begin=true (46 ms)  cardType=SDHC  size=15000 MB
--- ③ 先吃掉 2.9MB+0.5MB+230KB PSRAM（模拟 zone2_nav），再挂一次 ---
  (② 的结果 = 成功)
  [mem] pressure   heap=5046128  internal_free=334 KB largest=279 KB  psram_free=4592 KB
  [pressure] begin=true (46 ms)  cardType=SDHC  size=15000 MB
  [mem] released   heap=8701720  internal_free=334 KB largest=279 KB  psram_free=8162 KB
--- ④ 低层卡识别（绕过 FAT，不写卡不格式化）---
  [probe] host_init=0 slot_init=0 card_init=0(0x0)  → 卡有应答：asdfg  15000 MB（引脚对，问题只在 FAT）
```

判读（三条全部有板端证据）：

* **①失败、而且耗时 0 ms** → `begin()` 根本没碰硬件就返回了，和源码 `SD_MMC.cpp:192-195` 完全对得上；
  **"初始化时机太靠后 / 内存碎片"假设被证伪**：这是最干净的时机（没有摄像头、没有 2.9 MB 模型、
  没有 arena、没有 RGB 缓冲），照样挂不上；
* **②成功（46 ms，SDHC/15000 MB）** → 根因就是 **`setPins`**；
* **③成功** → 哪怕把 `zone2_nav` 的内存占用 1:1 复现出来，照样能挂 → **内存碎片不是原因**；
* **④ `card_init=0`** → 卡有应答、接线没问题，**这张卡本身是好的**（这一点很重要：可以排除"需要人去插拔/格式化"）。

> ⚠ 一个实验陷阱（我自己踩了）：`setPins()` 会把引脚**永久写进 `SD_MMC` 对象**，
> 所以第一次跑完 ② 之后再 `x` 重跑，① 也会"成功"。① 必须在**新启动后的第一轮**看才有效
> —— 这就是 `sd_early` 里加 `r`＝`ESP.restart()` 的原因（`runs\sd_A_nosetpins.txt` 那份是
> 被污染的重跑记录，别拿它当证据）。

---

## 4. 改法（`sdMount()`）

`zone2_nav.ino` 新增 `sdMount(bool verbose)`，顺序固定：

```
SD_MMC.end()                 // 幂等；setPins() 要求 _card==nullptr，所以必须先 end
delay(SD_MOUNT_SETTLE_MS)    // 60 ms
SD_MMC.setPins(39, 38, 40)   // ★ 真修法：不调这一句，begin() 永远 false（第 2 节）
SD_MMC.begin("/sdcard", true)  // 1 线模式；第三个参数保持 false = 绝不格式化用户的卡
```

* `setup()` **第 0 步**就调 `sdMount(true)`（在 LittleFS / 摄像头 / 模型 / arena / RGB 之前）。
  ⚠ 这是**降风险**，不是修法：挪到最前的好处是让 `[model]` 日志的归因干净、
  也顺手排除了"内存/时序"这个变量；**只挪不 setPins 仍然失败**（第 3 节反例）。
* `loadModelFromSd()` / `handleSdUpload()`（串口 `w` 命令）都改成走 `sdMount()`，
  不再各自裸调 `begin()`（否则现场写模型也一样进不去）。

---

## 5. `[model]` 日志：成功/失败每条路径都能说清原因

`loadModelFromSd()` 的**每一条** `return false` 都自带原因，并且释放已经申请的资源；
调用方（`beginInternal`）见到 false 就用内置模型；外层 `begin()` 再兜一层
"SD 那份模型建解释器失败 → 整份换回内置模型重来"。所以最坏结果 = 用内置模型，不会半途崩。

| 失败点 | 日志（前缀都带原因） | 是否释放资源 |
|---|---|---|
| 挂载失败 | `[sd] 挂载失败：阶段=2（begin 失败（卡没插/接触不良/非FAT32/供电））begin=false cardType=NONE 耗时=..ms` + `[model] SD 不可用（阶段 2：…）→ 用内置模型` | — |
| 文件不存在 | `[model] SD 已挂载，但打不开 /zone2/model.tflite（文件不存在？）→ 用内置模型` | — |
| 大小不符 | `[model] /zone2/model.tflite 大小 N B 不合理（允许 1 KB ~ 4194304 B）→ 用内置模型` | 已关文件 |
| PSRAM 不够 | `[model] PSRAM 申请 N B 失败（psram_free=… KB）→ 用内置模型` | 已关文件 |
| 读到一半失败 | `[model] 只读到 got/n B（.. ms）→ 用内置模型`（读到满才继续，短读不误判） | `heap_caps_free(buf)` |
| 魔数不对 | `[model] /zone2/model.tflite 不是 tflite：偏移 4 的 4 字节 = XX XX XX XX（应为 "TFL3"）→ 用内置模型` | `heap_caps_free(buf)` |
| schema 不对 | `[model] 模型 schema 不对（x != y）→ 放弃这份 SD 模型` → 外层重来 | 外层 `releaseInterpreter/releaseSdModel` |
| 不是全 int8 | `[infer] 模型不是全 int8（in=.. out=..）→ …` → 退内置 | 同上 |
| 输入尺寸不符 | `[infer] 输入形状 [1,h,w,c] 和编译期 MODEL_INPUT=128 不一致 …` → 退内置 | 同上 |
| 输出不是 6 行 | `[model] 输出是 [1,r,n]，不是本项目的 [1,6,N]（放错模型了？）→ 不可用` → 退内置 | 同上 |
| `AllocateTensors` 失败 | `[infer] arena 524288 B 在 PSRAM 上 AllocateTensors 失败（status=…）` → 退内置 | 同上 |

成功路径（现场最关心的三行）：

```
[sd] 挂载成功 32 ms  cardType=SDHC  容量=15000 MB  CLK=39 CMD=38 D0=40（1 线）
[model] 从 SD 读到 2897904 B（读 6xx ms，x.xx MB/s；总计 6xx ms）
[model] 来源=SD  文件名=/zone2/model.tflite  大小=2897904 B  crc32=0xA09154E5（..ms）
```

`crc32` 是**模型指纹**：A 套和 B 套大小完全相同（2,897,904 B），只有它能证明"真的换上了"。
公式等价于 PC 侧 `zlib.crc32()`，任何时刻都能对账：

```powershell
.venv\Scripts\python.exe -c "import zlib,sys;print('0x%08X'%zlib.crc32(open(sys.argv[1],'rb').read()))" weights\zone2_A_vivid.tflite
# 或者一次验完工具链：python tools\_selftest_sd_bringup.py
```

写本报告时的锚点值（**模型是团队资产，每重训一版 crc32 就会变，这是设计意图**）：

| 文件 | 大小 | crc32（2026-11-24 21:45 快照） |
|---|---|---|
| `weights\zone2_A_vivid.tflite`（20:22 版，A2 重训） | 2,897,904 B | **0x1779C282** |
| `weights\zone2_B_gray.tflite`（20:58 重 pack 版） | 2,898,072 B | **0x236FA081** |
| 内置 flash 那份（`zone2_model_data.cpp`，由 `pc\pack_model.py` 决定，重训后会被替换） | 2,898,072 B | `0x236FA081`（与 B 套逐字节相同） |

> 这轮成稿期间模型被别的任务换过两次（A 在 20:22、B 在 20:58），A 的旧版留在
> `weights\zone2_A_vivid_prev.tflite`（`0xA09154E5`）。这正好说明**为什么必须打指纹**：
> 光看文件名/大小根本不知道板子上跑的是哪一版。

---

## 6. 从 SD 加载模型的完整链路【实测】

### 6.1 SD 里有模型时（这是最关键的一屏）

用串口 `w` 把 `weights\zone2_B_gray.tflite`（2,898,072 B）推进卡里，然后 `reboot`
（原始日志 `runs\sd_w_B_boot.txt`）：

```
[sd] 挂载成功 46 ms  cardType=SDHC  容量=15000 MB  CLK=39 CMD=38 D0=40（1 线）
[cam] 传感器 PID=0x3660  framesize=6
[cam] 首帧自检 -> OK len=7996
[model] 从 SD 读到 2898072 B（读 833 ms，3.32 MB/s；总计 834 ms）
[model] 来源=SD  文件名=/zone2/model.tflite  大小=2898072 B  crc32=0x236FA081（171ms）
[infer] arena 选址开始：internal free=279 KB largest=231 KB  psram free=7xxx KB
[infer] arena 选中 PSRAM  给了 524288 B，实测需要 457980 B（AllocateTensors 118ms）
[infer] yolo ready model=2898072 B src=SD crc=0x236FA081 parse=0ms alloc=118ms
        arena=457980/524288 B(PSRAM) in=int8[1,128,128,3] in_q=(0.003922,-128)
        out=int8[1,6,336] out_q=(0.017003,-121) ops=17
[model] SD挂载=yes cardType=SDHC 容量=15000 MB 挂载耗时=46 ms 失败阶段=0(未尝试)
[model] SD 文件 /zone2/model.tflite = 2898072 B  头8字节=20 00 00 00 54 46 4C 33 (TFL3 ✓)
```

> `crc32=0x236FA081` **与 PC 侧 `zlib.crc32(weights\zone2_B_gray.tflite)` 一致** —— 这条对账
> 是"板子上跑的确实是这个文件"的唯一硬证据（原始日志 `runs\sd_w_B_boot.txt`、`runs\sd_crc_verify.txt`）。

**结论**：`来源=SD` + `AllocateTensors 117 ms` + `ops=17` = **从 SD 读进来的模型真的被 TFLM 建起解释器了**
（不是退回内置）。加载耗时拆开看：

| 阶段 | 实测 |
|---|---|
| SD 挂载 | 46 ms |
| 读 2,898,072 B 到 PSRAM | **833 ms（3.32 MB/s）** |
| `GetModel` + schema 校验 | 0 ms |
| crc32 指纹（整份） | 171 ms |
| `AllocateTensors`（arena 524288 B → 实测用 457980 B） | 117 ms |
| **合计（从挂载到 ready）** | **≈1.2 s** |
| 对比：内置 flash 模型同一套流程 | ≈0.45 s（读 0 ms + alloc 117~124 ms + crc 186 ms） |

### 6.2 卡上没有模型 / 文件是坏的时

```
[model] SD 已挂载，但打不开 /zone2/model.tflite（文件不存在？）→ 用内置模型
[model] 来源=内置flash  文件名=zone2_model_data.cpp  大小=2898072 B  crc32=<旧固件 0xDC905F7E / 新固件 0x236FA081>（186ms）
[infer] yolo ready model=2898072 B src=内置flash … ops=17
```

> 括号里两种值：**旧固件**把 crc 算成了 zlib 的反码，**新固件（已修）**与 PC 一致（见 7.7）。

**已实测到的**：

| 项 | 结果 | 状态 |
|---|---|---|
| `setup()` 第 0 步挂 SD | **成功，46 ms**，`cardType=SDHC 15000 MB` | ✅ 实测 |
| 挂 SD 之后摄像头仍正常 | `PID=0x3660`、首帧自检 OK、无 FB-OVF | ✅ 实测 |
| SD 挂载对推理无影响 | `arena=457980/524288(PSRAM)`、`alloc=117~124 ms`、`ops=17`（改之前 457916/123ms 同量级） | ✅ 实测 |
| 文件不存在 → 退回内置 | `[model] 已挂载，但打不开 … → 用内置模型`，随后照常 ready | ✅ 实测 |
| 坏文件（0 字节）→ 退回内置 | `[model] … 大小 0 B 不合理（允许 1 KB ~ 4194304 B）→ 用内置模型` | ✅ 实测 |
| **正常 2.9 MB 模型 → 读入 → AllocateTensors → ready** | `来源=SD`、`arena=457980/524288`、`ops=17`（见 6.1） | ✅ **实测** |
| `[u]` 喂图跑一次完整 `decide()` | 本窗口没跑（`yolo ready src=SD` 已证明解释器建好） | ⏳ **推迟到 2026-11-25** |

> ⚠ 关于 crc32 的一处修正：这次实测最初印出的是 `0xDC905F7E`（正好是 zlib 值的反码），
> 因为公式里多异或了一次；已修并**复验为 `0x236FA081`**（见 7.7）。

---

## 7. 串口 `w`（把模型写进 SD）—— 曾经坏，已修成协议 v2

### 7.1 故障现场【实测】

```
[push] zone2_A_vivid.tflite  2897904 B  PC crc32=0x1779C282
[w] READY 2897904
[push] 2897904 B 发完，等板子写卡 ...
[w] 256/2897904          ← 然后 200~300 s 没动静，板子只能重新上电
```

* 64 KB 的小文件同样死在 `[w] 256/65536`；
* 主机节奏 512 B/4 ms → 4096 B/25 ms → 512 B/15 ms 全试过，**都不行**；
* 停手后卡上 `/zone2/model.tflite` 是 **0 B**（`FILE_WRITE` 截断了旧文件，内容没写进去）。

### 7.2 三个根因（都在本机源码/实测对上）

| # | 根因 | 证据 |
|---|---|---|
| ① | S3 原生 USB CDC 的接收端是 **FreeRTOS 队列，默认只有 256 个条目（=256 字节）**，队列满时 ISR **直接丢弃**该字节 | `cores\esp32\HWCDC.cpp:652` 默认 `setRxBufferSize(256)`；`:381` `xQueueSendFromISR` 失败即丢 |
| ② | 固件裸轮询、**没有任何超时** → 丢了字节就永远等"不会再来"的那一段 → 卡死，只能重新上电 | 旧 `handleSdUpload()` |
| ③ | FAT 目录项在 `close()` 前不更新 → 卡上留下 0 字节文件（会把下次启动误导成"坏模型"） | 实测卡上 0 B 文件 |

### 7.3 修法（协议 v2，已在代码里）

| 修法 | 代码位置 |
|---|---|
| `Serial.setRxBufferSize(8192)`，**必须在 `Serial.begin()` 之前**（begin 只在队列为 NULL 时才建默认 256 的队列） | `zone2_nav.ino` `setup()` |
| **逐块 ACK**：主机一次只发一块（4 KB），收到 `[w] A <累计>` 才发下一块。固件在等这一块时是主动阻塞读的，**队列不可能溢出** —— 慢一点，但绝不丢字节 | `handleSdUpload()` + `readSerialBlock()` |
| **3 s 空闲超时** + 整份 10 min 上限；失败打 `[w] FAIL <原因> got=x/n` 后 **删掉半截文件**并返回命令循环（不再卡死） | 同上 |
| 收完 `f.flush()` → 重新打开**复核大小** → 打 `[w] OK size=<n> crc32=0x…`（crc32 = PC 侧 `zlib.crc32`） | 同上 |
| 主机侧：解析 READY 里的 `block=`、逐块等 ACK、对账 crc32、**失败自动重试 3 次** | `tools\sd_bringup.py` 的 `_push_once()/step_push()`；`tools\push_model.ps1` 同步改成协议 v2（纯 ASCII） |

### 7.4 新协议（全 ASCII，PowerShell 5.1 也能稳定匹配）

```
host : "w <n>\n"
board: "[w] READY <n> block=4096"
host : <block> 字节      →  board: "[w] A <累计字节>"
       …… 重复到发满 n ……
board: "[w] OK size=<n> crc32=0x########"        失败: "[w] FAIL <原因> got=<x>/<n>"
host : "reboot\n"
```

### 7.5 上板之前已经验证过的（离线，用"假板子"）

`tools\_selftest_sd_bringup.py` 里加了一个**复刻固件行为的假板子**，不需要硬件就能证明主机侧逻辑对：

```
OK  协议 v2: size / crc 对账 / 3 块 3 个 ACK 都正确
OK  协议 v2: 断流要报错（TimeoutError，不会永远挂着）
```

> 这一步还抓到一个真 bug（`got/1024/(now-t0)` 在第一块就完成时会除零），已修。

### 7.6 板端复测结果

**第一批（2026-11-24 22:0x，B 套）**

| # | 动作 | 期望 | 结果 |
|---|---|---|---|
| 1 | `python tools\sd_bringup.py --step push:weights\zone2_B_gray.tflite` | `[w] OK size=<n> crc32=0x…` 与主机一致；每块一行 `[w] A` | ✅ **通过**：708 块全部 ACK，`[w] OK size=2898072 crc32=0x236FA081`，**222 s（≈13 KB/s）** |
| 2 | 紧接着 `reboot` | `[model] 来源=SD … crc32=0x…` 一致 | ✅ **通过**：`来源=SD 大小=2898072 B crc32=0x236FA081`，PC 侧 zlib 同值 |

**第二批（兜底三项）—— ⏳ 推迟到 2026-11-25（用户手持板子做现场验证优先，USB 期间断开过）**

> 素材已全部备好，明天照抄下面的命令即可（一条串口会话跑完，**最后自动恢复 site**）：

```powershell
# 1 MB 截断文件（模拟"传一半断电"）+ 160 输入模型 + 最后恢复 site
.venv\Scripts\python.exe tools\sd_bringup.py ^
    --step image:runs\live2.jpg ^
    --step push:runs\_trunc_site.bin ^
    --step image:runs\live2.jpg ^
    --step push:weights\zone2_int8_tflm_160.tflite ^
    --step status ^
    --step push:weights\zone2_site.tflite ^
    --step status ^
    --out runs\sd_fallback_tests.txt --json runs\sd_fallback_tests.json
```

**明天开工前必须先确认板和卡的状态**（USB 断过，板上/卡上到底是什么未知）：

```powershell
python tools\sd_bringup.py --step status
# 期望看到： [model] 来源=SD 文件名=/zone2/model.tflite 大小=2897904 B crc32=0x05D3C7A6
#            [model] SD挂载=yes cardType=SDHC …
# 若不是这个 crc，先 --step push:weights\zone2_site.tflite 恢复，再做下面三条
```

| # | 动作 | 期望 | 结果 |
|---|---|---|---|
| 3 | 推**截断**文件（`runs\_trunc_site.bin`，1,000,000 B，头 8 字节仍是 TFL3，crc `0x7B4A687A`） | `[w] OK size=1000000` → `reboot` → `[model]` 报大小/schema 不对 → **完整退回内置** → **再喂一张图证明退回后真能推理** | ⏳ **推迟到 2026-11-25（用户手持验证优先）** |
| 4 | 推**尺寸不对**的模型（`weights\zone2_int8_tflm_160.tflite`，160 输入，crc `0xD9843FC4`） | 输入形状不一致 → `⚠ 完整退回内置模型重来一次` → ready | ⏳ **推迟到 2026-11-25** |
| 5 | `[u]` 喂 `runs\live2.jpg`（在 `src=SD` 的 site 模型下） | `[u] det` 有框、`[u] dec` 正常 | ⏳ **推迟到 2026-11-25** |
| 6 | 恢复：`--step push:weights\zone2_site.tflite` | `来源=SD … crc32=0x05D3C7A6`（= PC 侧 zlib） | ⏳ **推迟到 2026-11-25** |

**测试素材（已核实，明天直接用）**：

| 用途 | 文件 | 大小 | crc32 | 备注 |
|---|---|---|---|---|
| site 备份 / 恢复用 | `weights\zone2_site.tflite` | 2,897,904 B | **`0x05D3C7A6`** | 与用户给的 crc 一致；sha256 前 32 位 `e439323fd14a562efd769591d2198ed1` |
| 截断（传一半） | `runs\_trunc_site.bin` | 1,000,000 B | `0x7B4A687A` | site 的前 1 MB，偏移 4 仍是 `TFL3` ✅ |
| 尺寸不对（160 输入） | `weights\zone2_int8_tflm_160.tflite` | 2,899,032 B | `0xD9843FC4` | 固件是 128 输入 |

---

### 7.7 对账时抓到的真 bug：crc32 多异或了一次

第一次 push 成功后，脚本报"crc 不一致"：PC `0x236FA081` vs 板端 `0xDC905F7E`。
**但数据是好的** —— 证据是三条独立事实：

```
提取 zone2_model_data.cpp 的字节 → len 2898072, zlib.crc32 = 0x236FA081
weights\zone2_B_gray.tflite      → len 2898072, zlib.crc32 = 0x236FA081
两者内容逐字节相同: True
板端报的 0xDC905F7E 正好 = ~0x236FA081（反码）
```

根因：`esp_rom_crc32_le()` 这层封装**自带首尾取反**（`esp_rom_crc.h` 注释：
"we had added a `~` at the beginning and the end of the functions"），
`esp_rom_crc32_le(0, p, n)` 本身就等于 `zlib.crc32(p)`；我第一版又异或了 `0xFFFFFFFF`，
于是板端显示的是反码。分块累加同理（ROM 的取反是"围绕链式状态"做的，直接链下去就等价于一次性 zlib）。

**修法（两处，去掉 `^ 0xFFFFFFFF`）**：`modelCrc32()` 与 `[w] OK` 的打印。
**复验**：重新烧录后 `crc32=0x236FA081`，与 PC 一致 ✅（`runs\sd_crc_verify.txt`）。

> 教训：**指纹必须和电脑侧对得上账才算指纹**。如果只满足于"大小对、能加载"，这个反码 bug
> 会一直留着，以后每个换模型的人都会以为"没换上"。

---

## 8. 现场怎么换模型

> **一句话**：`python tools\sd_bringup.py --step push:weights\<要用的>.tflite`
> —— 串口把文件写进卡的 `/zone2/model.tflite`，写完自动 `reboot`，并核对
> `[w] OK size=… crc32=0x…` 与 `[model] 来源=SD … crc32=0x…` 两处都一致。
>
> 判据永远是 **crc32**，不是大小（模型 2,897,904 / 2,898,072 / 2,898,624 B 都可能出现，
> 每次重训都会变）。

### 8.1 路径 A（当前**唯一**可行）：串口 `w`，协议 v2

```powershell
# 换模型（自动对 crc32；失败自动重试 3 次）
python tools\sd_bringup.py --step push:weights\zone2_A_vivid.tflite
# 只核对当前是哪一套（不改动）
python tools\sd_bringup.py --step status
# 换完再验一枪推理（同一张图，换模型后蓝/红类分数会明显变）
python tools\sd_bringup.py --step image:runs\yolo_now.jpg
```

纯 PowerShell 版（协议 v2 同样支持，失败重试 2 次，但**不在本机算 crc32**，只回显板端的）：

```powershell
powershell -ExecutionPolicy Bypass -File tools\push_model.ps1 -Path weights\zone2_A_vivid.tflite -Reboot
```

> ⚠ 前提：板子上必须是**这次改过的固件**（含协议 v2）。旧固件只会回 `[w] READY <n>`（没有 `block=`），
> 而且照样会卡死 —— 见到只有一个数字的 READY 就说明板上是旧固件，先重新烧录。

### 8.2 路径 B（有读卡器时更快，本机没有）

1. 拔卡 → 读卡器插电脑；
2. 把要用的 tflite 复制成卡里 `/zone2/model.tflite`（覆盖旧的）；
3. 卡插回 → 上电或 `reboot`；
4. 看 `[sd] 挂载成功 …` + `[model] 来源=SD … crc32=0x…` 是否等于电脑上
   `zlib.crc32(那个文件)`。

### 8.3 三套模型与"现场用哪套"

| 模型 | 用途 | 现场用？ |
|---|---|---|
| `weights\zone2_A_vivid.tflite` | A 鲜艳（合成数据，色彩条件好时） | 备用 |
| `weights\zone2_B_gray.tflite`（及 b2/b3 迭代版） | B 偏灰（低饱和/弱光） | 备用 |
| `weights\zone2_site.tflite`（现场色重训，**待生成**） | 按用户给的真实蓝垫色值 `RGB(169,203,229)`（B−R=+60）重训 | ✅ **现场用这套** |

> 现场流程：把 `zone2_site.tflite` 推到 SD（8.1），`[model] crc32` 对上就用它；
> 万一 site 在某场地不灵，再用同样的命令换成 A 或 B —— **不用重编译、不用重烧**，
> 这就是 SD 这条路的全部价值。

---

## 9. 顺手修的两个工具坑

1. **`tools\push_model.ps1` 之前根本跑不起来**：里面有一句 `if ($l -match '重启后生效')`，
   而 PowerShell 5.1 按 ANSI 读 .ps1，UTF-8 中文被解成乱码后**把字符串的收尾引号吃掉了**
   → 整个脚本语法错误（`The string is missing the terminator: '`）。也就是说
   "现场换模型"这条链的第二半（写卡工具）本来就是坏的。
   * 修法：`push_model.ps1` **全文件改成纯 ASCII**（现在 0 个非 ASCII 字节）；
   * 固件配合打一条纯 ASCII 标记 `[w] DONE <n> B`，脚本只认这一行；
   * 另外加了"**先等 `yolo ready` 再写字节**"（见下一条），并支持 `-BootWaitSecs`。
2. **启动窗口写串口会把板子的 RX 永久卡死**（只能重新 upload / 拔插 USB 恢复）。
   所有新脚本都遵守"**先只读，看到 `[infer] yolo ready`（或 `[idle]`/`[run]`）才允许写第一个字节**"。
   `tools\sd_bringup.py` 内置这条铁律；`push_model.ps1` 本次也补上了。

---

## 10. 改了哪些文件（精确位置）

| 文件 | 性质 | 位置 / 说明 |
|---|---|---|
| `esp32\zone2_nav\zone2_nav.ino` | **改** | 见下面逐条（行号按当前文件） |
| 　· 头部申明 | 改 | 第 55 行 `#include "esp_rom_crc.h"`（CRC32 走 ROM 表） |
| 　· §1 宏块 | 改 | **159-171 行**：`SD_PIN_CLK=39 / SD_PIN_CMD=38 / SD_PIN_D0=40 / SD_MOUNT_SETTLE_MS=60`，以及"通用 esp32s3 变体没有 `BOARD_HAS_SDMMC`、必须显式 setPins"的证据注释；`SD_EXPERIMENT_NO_SETPINS`（反例开关，默认 0） |
| 　· `sdMount(bool)` | **新增** | **389-437 行**（`end → delay → setPins → begin`；失败阶段 1/2/3 记录在 `g_sdFailAt`）；配套 `sdTypeName()` 368 行、`sdFailName()` 378 行 |
| 　· `modelCrc32()` | **新增** | **443 行**（= PC 侧 `zlib.crc32`，A/B 指纹） |
| 　· `class Infer` | 改 | **463 行** 新增虚函数 `modelCrc()` |
| 　· `TflmInfer::begin()` | 改 | **538-545 行** 拆成外层兜底；**548 行** `beginInternal(bool allowSd)` 承接原实现 |
| 　· `[model] 来源=` 打印 | 改 | **580 行** 增加 `crc32=0x%08X`；**568-573 行** schema 不对改为 `return false`（交给外层兜底，不再就地换模型） |
| 　· 输入/输出形状保护 | 改 | **700-707 行** 新增"输出必须是 `[1,6,N]`"，挡住现场放错的其它模型（`decode()` 里写死了 6 行） |
| 　· `loadModelFromSd()` | **重写** | **837-898 行**：先 `sdMount()`；大小/PSRAM/短读/魔数每条失败都打印**具体原因**并释放；读取改成**循环读到满**（容忍 FAT 短读） |
| 　· `releaseInterpreter()` / `releaseSdModel()` | **新增** | **901 / 913 行**（换模型重来前释放 arena+解释器 / SD 缓冲） |
| 　· 成员 | 改 | **1014-1015 行** `m_modelCrc`、`m_sdUsed`（删除原来的 `m_sdOk`） |
| 　· `handleSdUpload()` | **重写（协议 v2）** | **1454 行起**：`setRxBufferSize(8192)` 的前提、逐块 ACK（`[w] A`）、3 s 空闲超时、10 min 上限、`f.flush()` + 复核大小、`[w] OK size=… crc32=…`、失败**删半截文件**并返回；配套 `readSerialBlock()` / `drainSerial()` + 宏 `SD_UP_BLOCK/SD_UP_IDLE_MS/SD_UP_TOTAL_MS` |
| 　· 串口命令 | 改 | **1545-1583 行** `m`/`model`/`sd` 重写（来源/大小/crc32/SD 状态/文件头 8 字节魔数）；**1593 行** `[stat]` 增加 `crc=` |
| 　· `setup()` | 改 | **`Serial.setRxBufferSize(8192)`（在 `Serial.begin` 之前）+ 第 0 步 `sdMount(true)`**（在 LittleFS / 摄像头 / 模型 / arena / RGB 之前） |
| `esp32\sd_early\sd_early.ino` | **新增** | 反例诊断 sketch（4 组对照 + 低层 `sdmmc_card_init` 探针，**只读不格式化卡**；敲 `x` 重跑、敲 `r` 重启抓干净一轮） |
| `esp32\sd_early\partitions.csv` | 新增 | 复制自 `zone2_nav`（FQBN 用 `PartitionScheme=custom`，缺这个文件编译会报 `gen_esp32part` 找不到 csv） |
| `tools\sd_bringup.py` | **新增** | 一键验收：`--flash` → 等 `[infer] yolo ready` → 打印 `[model]` → `--step push:/image:/status`；`push` 走协议 v2（逐块 ACK + crc32 对账 + 失败重试 3 次） |
| `tools\_selftest_sd_bringup.py` | **新增** | 离线自测：日志解析 + **用"假板子"验 `w` 协议 v2 主机侧**（正常/断流两种）；不需要板子 |
| `tools\push_model.ps1` | **重写** | 全文纯 ASCII；协议 v2（读 `block=`、逐块等 `[w] A`、等 `[w] OK size=`、失败重试 2 次）；**先等到 `[infer] yolo ready` 才写字节**（防 RX 卡死） |
| `docs\已确认参数.md` | 改 | 新增**第 9 节**"SD 卡（现场换模型的唯一通道）"+ §9.1 根因证据表 + §9.2 A/B 切换与 crc32；§8 提醒表加一条；"最后更新"改 2026-11-24 |
| `docs\SD换模型链路报告.md` | **新增** | 本文件 |
| `esp32\zone2_nav\zone2_nav.ino.bak_before_sd` | 新增 | 改动前的备份（确认无误后可删） |

摄像头/决策/推理节奏相关的一行都没动：`memset` 帧缓冲、`sccb_i2c_port=-1`、`jpeg_buffer_size=0`、
`set_hmirror(s,1)`/`set_vflip(s,0)`、`ZONE2_INPUT=128`、arena 两步法、10 Hz `cmdTask` 全部保持原样。

> 📌 一个**预期内的日志变化**：`setRxBufferSize(8192)` 会在 `Serial.begin()` 前吃掉约 8 KB 内部堆
> （CDC 接收队列，原来是 256 B），所以 `[mem] 开机内部堆 free=` 会从 **306 KB 变成 ≈298 KB**，
> `largest` 也可能略降。这是正常的，不是内存泄漏；arena 本来就走 PSRAM（`internal largest=231 KB`
> 装不下 524288 B），所以推理性能不受影响。

---

## 11. 还需要人做的事

| # | 谁 | 做什么 | 为什么 | 耗时 |
|---|---|---|---|---|
| 1 | **开发（等板子）** | 烧新固件（`esp32\build_sd_own`）→ 按第 7.6 节 4 条复测 `w` 协议 v2 | 协议 v2 只在**离线假板子**上验过，还没有真板证据 | 10 min |
| 2 | **开发（紧接着）** | `python tools\sd_bringup.py --step push:weights\<现场用>.tflite --step image:runs\yolo_now.jpg` | 这是**"从 SD 读 2.9 MB → AllocateTensors → 推理"唯一还缺的板端证据** | 3 min |
| 3 | 开发 | 把 A、B（以及 site）各推一遍，同一张图对比分数 → 补 `runs\sd_AB.json` | A/B 切换目前只有步骤、没有实测对照 | 10 min |
| 4 | 人（顺手） | 卡上现在有一个 **0 字节** 的 `/zone2/model.tflite`（上一轮写卡失败留下的） | 无害（固件会打"大小 0 B 不合理 → 用内置模型"），第一次成功 push 会自动覆盖 | 0 |

> 结论一句话：**SD 挂载、"读不到就退回内置"都已实测通过**；**写卡通道已修成协议 v2**
> （离线已验，逻辑上不会再卡死）；**"读进来的模型真的能推理"只等一次板端复测**。

---

## 12. 复现命令（全部可复制粘贴）

```powershell
# 0) 离线自测：日志解析 + w 协议 v2 主机侧（用假板子，不需要硬件）
.venv\Scripts\python.exe tools\_selftest_sd_bringup.py

# 1) 反例（预期失败）：把 SD 挂载放最前、不 setPins —— 证明"时机/内存碎片"不是原因
$fqbn = "esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi,PartitionScheme=custom,CDCOnBoot=cdc"
arduino-cli compile --fqbn $fqbn --output-dir esp32\build_sd_early   esp32\sd_early
arduino-cli upload  --fqbn $fqbn -p COM4 --input-dir esp32\build_sd_early esp32\sd_early
# 连上后等心跳，敲 r 重启，抓"干净的一轮"（① 必须新启动后第一次跑才有效）
.venv\Scripts\python.exe tools\serial_capture.py --secs 22 --send "5:r\n" --out runs\sd_A_nosetpins_clean.txt

# 2) 正例：编到**独立目录**（不碰 esp32\build_zone2）→ 烧 → 拿完整启动日志
arduino-cli compile --fqbn $fqbn --output-dir esp32\build_sd_own esp32\zone2_nav
arduino-cli upload  --fqbn $fqbn -p COM4 --input-dir esp32\build_sd_own esp32\zone2_nav
.venv\Scripts\python.exe tools\sd_bringup.py --step status --out runs\sd_boot_status.txt

# 3) 写卡 + 换模型 + 验推理（协议 v2；一条命令跑完，自动对 crc32、失败自动重试）
.venv\Scripts\python.exe tools\sd_bringup.py ^
    --step push:weights\zone2_A_vivid.tflite ^
    --step image:runs\yolo_now.jpg ^
    --out runs\sd_A.txt --json runs\sd_A.json

# 4) 失败兜底：推一个尺寸不对的模型（160 输入）→ 期望完整退回内置
.venv\Scripts\python.exe tools\sd_bringup.py --step push:weights\zone2_int8_full_160.tflite ^
    --step status --out runs\sd_fallback_160.txt
```

---

## 13. 失败兜底怎么验（不需要真的弄坏卡）

### 13.1 已经实测到的两条【实测】

| 场景 | 板端日志 | 结果 |
|---|---|---|
| 卡上**没有** `/zone2/model.tflite` | `[model] SD 已挂载，但打不开 /zone2/model.tflite（文件不存在？）→ 用内置模型` | 完整退回内置，推理正常 |
| 卡上文件是 **0 字节**（上一轮写卡失败留下的） | `[model] /zone2/model.tflite 大小 0 B 不合理（允许 1 KB ~ 4194304 B）→ 用内置模型` | 完整退回内置，推理正常 |

两条都紧跟着 `[model] 来源=内置flash … crc32=0xDC905F7E` + `[infer] yolo ready …`，
没有 abort、没有重启、摄像头与 10 Hz 指令不受影响。

### 13.2 还该验的两条（现在用 `w` 就能直接推，不需要读卡器）

```powershell
# ① 输入尺寸不对的模型（160 输入，固件是 128）→ 期望"输入形状不一致 → 完整退回内置"
.venv\Scripts\python.exe tools\sd_bringup.py --step push:weights\zone2_int8_full_160.tflite ^
    --step status --out runs\sd_fallback_160.txt

# ② 有 TFL3 魔数、内容是垃圾（GetModel / schema 必失败）
.venv\Scripts\python.exe -c "d=bytearray(65536); d[4:8]=b'TFL3'; open(r'runs\_bad_model.bin','wb').write(bytes(d))"
.venv\Scripts\python.exe tools\sd_bringup.py --step push:runs\_bad_model.bin ^
    --step status --out runs\sd_fallback_bad.txt

# ③ 推一个**故意截断**的真模型（头 8 字节保持 TFL3）→ 走"加载失败→退回内置"或 [w] FAIL
.venv\Scripts\python.exe -c "d=open(r'weights\zone2_B_gray.tflite','rb').read()[:1000000]; open(r'runs\_trunc_model.bin','wb').write(d)"
.venv\Scripts\python.exe tools\sd_bringup.py --step push:runs\_trunc_model.bin ^
    --step status --out runs\sd_fallback_trunc.txt
```

预期日志（代码里已经写好这几条分支）：

```
[model] 从 SD 读到 2901569 B（读 … ms，… MB/s；总计 … ms）
[infer] 输入形状 [1,160,160,3] 和编译期 MODEL_INPUT=128 不一致（build_opt.h 的 -DZONE2_INPUT 要和模型对得上）
[model] ⚠ SD 模型建解释器失败 → 完整退回内置模型重来一次
[model] 来源=内置flash … crc32=0x…        ← 兜底成功
```

```
[model] 从 SD 读到 65536 B（读 … ms；总计 … ms）
[model] 模型 schema 不对（… != 3）→ 放弃这份 SD 模型
[model] ⚠ SD 模型建解释器失败 → 完整退回内置模型重来一次
```

**关键判据：三种情况都必须"回到 ready 并继续用内置模型"，且板子能继续接命令（不卡死）。**

---

## 14. 板子/卡的最新状态

> ⚠ **2026-11-24 23:15 起板子从 USB 上消失（`board list` → No boards found，系统里没有 USB 串行设备），
> 之后由用户手持做现场验证。所以下面这张表是"最后一次实测（22:1x）时的状态"，
> **现在的真实状态未知** —— 明天开工先跑 `--step status` 确认来源与 crc，别信这张表。**

| 项 | 最后一次实测时（2026-11-24 22:1x） |
|---|---|
| 板上固件 | `esp32\build_sd_own\zone2_nav.ino.bin`（`Sketch uses 3,554,422`）= 含 **`w` 协议 v2 + `setRxBufferSize(8192)` + crc32 修正 + `drainSerial` 修复** |
| 运行状态 | 正常：SD 挂载 yes、摄像头 OK、从 SD 加载模型（`src=SD crc=0x236FA081`、`ops=17`） |
| SD 卡上 `/zone2/model.tflite` | 当时是 `zone2_B_gray.tflite` 完整 2,898,072 B；**之后 site 被推上去过（另一路操作），现状未知** |
| 内置模型 | 当时 `zone2_model_data.cpp` = 2,898,072 B / crc `0x236FA081`；**之后被换成 site（2,897,904 B / `0x05D3C7A6`）** |
| 恢复 site（如果状态乱了） | `python tools\sd_bringup.py --step push:weights\zone2_site.tflite` → 期望两处 crc 都是 `0x05D3C7A6` |
| 想退回"只用内置模型" | 把卡上 `/zone2/model.tflite` 删掉（或改名），或烧一版不含 `sdMount()` 的固件 |
| 恢复成旧行为 | 删掉 `setup()` 里的 `sdMount(true)` 调用（其他改动见第 10 节） |

---

## 15. 一句话交付总结

> **SD 这条路已经打通**：卡能挂上（46 ms / SDHC 15000 MB）、模型能从卡里读进 PSRAM 并建起解释器
> （读 833 ms @3.32 MB/s + alloc 118 ms，arena 457980/524288，`来源=SD`）、失败会完整退回内置；
> **换模型的唯一通道（串口 `w`）也修好了**（协议 v2：708 块逐块 ACK、2.9 MB 用 222 s、**crc32 与 PC 侧 `zlib.crc32` 一致**）。
> 还剩三条兜底验证（截断文件 / 160 输入模型 / `[u]` 喂图）—— **推迟到 2026-11-25（用户手持验证优先）**，
> 素材和"一条命令跑完 + 自动恢复 site"的命令已备好（见 §7.6），明天照抄即可。

---
