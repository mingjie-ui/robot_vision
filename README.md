# 工程结构说明

> 区域二（视觉定位）比赛工程 · 更新 2026-12-09

ESP32-S3 板端跑 YOLO 找红蓝色垫，用三阶段几何解算自己的位姿（毫米级），拍一张规划全程，走完再拍一张验证；同时把证据和指令流写 SD 卡。

---

## 顶层目录

| 目录 | 作用 | 入 git |
|---|---|:--:|
| **`esp32/`** | **板端固件**（主战场） | ✅ |
| **`sim/`** | **几何/定位/决策仿真与验证** | ✅ |
| **`pc/`** | PC 端工具：训练与导出 / 数据合成与标注 / 分析与诊断 / 板端验证与证据 / 协议与联调（5 个中文子目录） | ✅ |
| **`tools/`** | 板端验收脚本、交互工具 | ✅ |
| **`rules_v13/`** | 比赛规则 V1.3 的配图（正文需另行补入） | ✅ |
| **`视觉模型V1.0/`** | 第一版模型（A/B 两套 tflite）+ 多视角重训报告 | ✅ |
| **`视觉模型V2.0（增强蓝色识别）/`** | 真实光照重训（site + lit 模型）+ 硬负样本报告 | ✅ |
| **`视觉模型V3.0（增加定位系统）/`** | 三阶段定位的 8 份技术报告（代码仍在 sim/、esp32/） | ✅ |
| **`决策V1.0/`** | 连续决策（边走边算，已淘汰）——README 指向 .ino 的 mode 1 | ✅ |
| **`决策V2.0（算一段走一段）/`** | 离散三拍决策 + 设计文档（代码在 .ino 的 mode 2） | ✅ |
| **`决策V3.0（一张照片规划全程）/`** | 单拍规划 + 设计文档（代码在 .ino 的 mode 3） | ✅ |
| **`其他/`** | 协议、联调、进度、已确认参数等杂项 | ✅ |
| **`视觉模型V3.0（增加定位系统）/field/`** | 场地 Blender 模型 + 几何基准（原 `hardware/field`） | ✅ |
| `yolo_debt/` | 独立 YOLO 小工程（参考实现，非主链） | ✅ |
| `视觉模型V2.0（增强蓝色识别）/dataset/` | 训练数据集（27 MB，随 V2 一起） | ✅ |
| `runs/` | 运行时产物（只保留 `cmd/` 指令导出与 `shots/`） | ❌ |

| `.venv/` | Python 环境（7 GB，可重建） | ❌ |

---

## `esp32/` —— 板端固件

```
zone2_nav/
├─ zone2_nav.ino        主固件（约 6500 行）
├─ ts_port.h / .cpp     三阶段定位 C++ 移植（与 sim/three_stage.py 对齐 <1%）
├─ zone2_model_data.cpp 模型数组（zone2_lit.tflite 生成，14.5 MB 文本 / 数组 2.9 MB，已入库，clone 即可编译）
├─ partitions.csv       app 5 MB + LittleFS 1 MB
└─ build_opt.h
（编译产物目录 build_sd_own/ 已删除，编译时自动重建：）
```

**常用命令（串口 115200，COM4）**

| 命令 | 作用 |
|---|---|
| `stat` | 状态总览（模型/内存/SD/ack/rec） |
| `s` / `shot` | 拍一张 + 识别 |
| `r` | 跑一轮 |
| `p` / `d` / `c` | 推理 / 决策 / 颜色检查 |
| `sim <路径>` | 用 SD 上的 jpg 当相机帧 |
| `set <键> <值>` | 运行期改参数（存 SD `params.txt`） |
| `rec blast [n]` | 台架：灌 n 条 `$REC` |
| `reboot` | 重启 |

**关键参数**：`degps` `mmps` `lag` `align` `turnarg` `fwdarg` `ytarget` `ytx` `yty` `rxbuf` `recwait` `ackmargin` `revmax`

---

## `sim/` —— 仿真与验证

| 文件 | 作用 |
|---|---|
| `geometry.py` | 针孔投影、场地几何、盲区（⚠ 内含 `CAM_OFFSET=20mm` 过期常数，见下） |
| `three_stage.py` | **三阶段定位**：H750/H1500/V750 检测 + 解算 |
| `twoline_calib.py` | 两线法自标定俯角（阶段 A） |
| `decision_sim.py` | 决策状态机仿真 |
| `openloop2.py` | 单拍开环达标率仿真 |
| `phone_pose.py` | 手机照片反解位姿 |
| `virtual_loop.py` | 渲染图闭环验证 |

**已知坑**：`geometry.Pose.cam_xy` 里相机偏移写死 20 mm（旧 40 mm 车模遗留），本项目车长 400 mm、相机在车头最前缘（偏移 200 mm）。用它的地方需要先构造等价 Pose 前移 180 mm。

---

## `pc/` —— PC 端工具（5 类）

| 目录 | 放什么 |
|---|---|
| `训练与导出/` | 训练（`train_lit.py`）、导出 int8 tflite、`pack_model.py` 打包成 C 数组、`fix_depthwise.py` 模型手术 |
| `数据合成与标注/` | 合成渲染（`synth_zone2.py`）、后处理（`blender_post/lit_post/site_post`）、负样本、`prepare_dataset.py` |
| `分析与诊断/` | 失败挖掘（`mine_failures.py`）、门限扫描、域随机化对照、量化/重采样探针 |
| `板端验证与证据/` | `export_evidence.py` / `replay_evidence.py` / `verify_on_board.py` / `box_img.py` |
| `协议与联调/` | `rv_cmd.py`（ESP32↔STM32 指令帧编解码 + `sim`/`sts` 自检） |

> 旧路径 `pc/xxx.py` → 新路径见 `pc/README.md` 的映射表。
> 已删：`transport.py`/`vision_server.py`/`simulate_esp.py`（WiFi 方案，规则 4.6 禁止）、
> `calibrate.py`（被三阶段定位取代）、`autolabel.py`（依赖 vision_server）。

## 关键约束（改代码前必读）

1. **推理期间车必须绝对静止**：`g_motionArmed` 是唯一闸门
2. **下层（STM32）指令语义**：`F` 直行 / `B` 倒车 / `L` `R` **原地转** / `S` 停 / `E` 结束
3. **命令编号**：`0=F 1=L 2=R 3=S 4=B 5=E`（**3 必须仍是 S**，全文件靠它判停车）
4. **300 ms 失联停车**是电控侧硬要求
5. **SD 只能 1 线模式**（GPIO43 同时是串口 TX）
6. **USB CDC 会话关闭后 RX 会永久卡死** → 板端脚本必须 "esptool upload + 会话" 绑一起

---

## 重建环境

```powershell
python -m venv .venv
.\.venv\Scripts\pip install -r requirements_frozen.txt
```

**torch CUDA** 需从 SJTU cu126 镜像装；**ultralytics 锁 8.4.82**（≥8.4.83 会阻止 TFLite 导出）。

---

## 当前状态

| 层 | 状态 |
|---|---|
| 三阶段定位（C++） | ✅ 980 张对齐 φ 0.023° / x 0.86 mm / y 3.95 mm |
| 单拍规划 mode 3 | ✅ 四场景 S_DONE |
| `$ACK` 回执 / `$REC` 日志 | ✅ 800 条 0 丢，回执可查 |
| 电控接收端 | ❌ 待电控实现 |
| 标定（mmps/σ/lag/degps） | ❌ 待车造出来 |
