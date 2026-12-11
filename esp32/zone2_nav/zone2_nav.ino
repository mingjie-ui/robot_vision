/*
 * zone2_nav.ino —— 区域二：板端视觉导航固件（规则 V1.3）
 *
 * 链路：OV3660 采集 → 板端 YOLO(int8, TFLM+ESP-NN) → 决策 → UART 指令给 STM32
 *       → LittleFS 落盘留证（原帧 / 检测结果 / 发出的指令 / 运行日志）
 *
 * 规则依据（V1.3）：
 *   4.6  摄像、YOLO 推理、导航决策必须在车载 ESP32 完成；断开电脑和无线仍能跑
 *   4.6  输出红区/蓝区的类别、位置、置信度；据此向 STM32 发转向/前进/停车
 *   4.6  必须保存带时间戳的摄像原帧、板端 YOLO 输出、STM32 接收指令、运行日志
 *   6.2  成功 = 底盘投影 >50% 进入蓝区 且连续停稳 2 秒
 *
 * 本固件不连 Wi-Fi、不连电脑，纯机载闭环。
 *
 * ─────────────────────────────────────────────────────────────────────
 * 编译/烧录（实测可用；custom 分区表 + 16M + opi PSRAM + CDC：
 *             "custom" 方案见同目录 partitions.csv，模型见 zone2_model_data.cpp）
 *   $fqbn = "esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi,PartitionScheme=custom,CDCOnBoot=cdc"
 *   arduino-cli compile --fqbn $fqbn --output-dir esp32\build_zone2 esp32\zone2_nav
 *   arduino-cli upload  --fqbn $fqbn -p COM4 --input-dir esp32\build_zone2 esp32\zone2_nav
 *
 * 推理栈：ESP_TF 2.1.2（Espressif esp-tflite-micro 的 Arduino 封装）+ esp-nn 的
 *         ESP32-S3 汇编内核。开法在同目录 build_opt.h：
 *             -DESP_NN -DCONFIG_NN_OPTIMIZED -DARCH_ESP32_S3
 *         （少了这三行也能跑，但会退回纯 C 参考内核，慢一个数量级，务必确认
 *          启动日志里出现 "esc-nn" 那行和实测 infer 毫秒数）
 *
 * 串口命令（115200，USB CDC）：
 *   d / dump      把 evidence 目录里的文件名列出来
 *   l / ls        同上
 *   p <path>      打印（hex+ascii）一个小文件，用于把日志拷回电脑
 *   r / run       提前开始一轮（跳过倒计时）
 *   s / shot      快门（桌面工具 tools\shutter.py 用）：立刻取一帧 → 板端 YOLO 一次
 *                 → 原帧**覆盖**写 /frames/shot.jpg + 结果写 /logs/shot.json，
 *                 串口回 `[s] OK` / `[s] det`×n / `[s] dec` / `[s] END`；
 *                 失败回 `[s] FAIL <原因>` 并回到命令循环（不卡死）
 *   stat          打印当前状态（含推理统计）
 *                 ★ 以前 `s` 是 stat 的别名，现在 `s` 专给快门；看状态请敲 stat
 *   v             切换"每次推理都打印检测框"（cls conf x0 y0 x1 y1）
 *   u <nbytes>    接收一张 320×240 JPEG（紧跟 nbytes 个原始字节）做一次板端推理，
 *                 打印检测结果。用于离线验证框对不对，不需要摆场地。
 *                 电脑侧：tools\push_image.ps1
 *   b / bench     诊断：打印 CPU 频率、PSRAM 拷贝带宽，并跑一次 Invoke 后按算子
 *                 聚合耗时（定位"慢在哪一层"用，实测靠它抓到 LOGISTIC 吃掉 34 秒）
 *   c / clear     删掉 /logs 和 /frames 里的证据文件（LittleFS 只有 1 MB）
 *   m / model     打印当前模型来源/文件名/大小/CRC32 指纹 + SD 挂载状态（换模型后先敲它）
 *   w <nbytes>    ~~现场换模型~~ 已停用（模型只认固件内置那份；见 SD_MODEL_SWAP）
 *                 **逐块 ACK 协议 v2**（见 §8.1）：板子回 `[w] READY <n> block=4096`，
 *                 主机每发一块等一行 `[w] A <累计>`，全部发完板子回
 *                 `[w] OK size=<n> crc32=0x…`；失败回 `[w] FAIL <原因> got=<x>/<n>` 并删掉
 *                 半截文件（不会卡死）。写完敲 reboot 生效。
 *                 电脑侧：tools\sd_bringup.py --step push:<文件>（会自动对 crc32）
 *   reboot        重启（换完模型一条命令生效）
 *
 * 推理节奏：每 INFER_EVERY_FRAMES 帧才做一次"解码+推理"，其余帧只取帧丢弃（不解码）。
 *           实测单帧推理 12.9 秒（320 输入），逐帧解码+推理会把链路拖死；
 *           所以 $CMD 发送也挪到了 core 0 的独立任务，主循环卡多久都不影响 10 Hz。
 *
 * ⚠ 推理有两种实现，见下方 Infer 抽象：
 *   ColorInfer —— 颜色阈值，只用于联调和"模型没上板"时兜底，**不是比赛方案**
 *   TflmInfer  —— 板端 YOLO（int8 tflite），比赛用这个
 */

// ============================================================================
// ★ 证据纯净开关：比赛固件**禁止一切注入/模拟**，保证 cmd_/rec_/ack_/run_ 里
//   每一行都来自真实硬件（相机 / 下位机 UART）。
//   要打开 rec blast / ack blast / sts inject 这类台架自测命令，
//   编译时加 -DEVIDENCE_ALLOW_INJECT=1（或写进 build_opt.h）——
//   它们会伪造 $ACK/$REC 帧，落到证据文件里就冒充"下位机回报"。
// ============================================================================
#ifndef EVIDENCE_ALLOW_INJECT
#define EVIDENCE_ALLOW_INJECT 0
#endif

#include "esp_camera.h"
#include "img_converters.h"          // fmt2rgb888：JPEG → RGB888
#include "esp_heap_caps.h"
#include "esp_rom_crc.h"             // 模型指纹 CRC32（等价 PC 侧 zlib.crc32）
#include <LittleFS.h>
#include <SD_MMC.h>                  // 现场换模型：从 SD 卡读 /zone2/model.tflite
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// 板端推理栈（ESP_TF = esp-tflite-micro + esp-nn）
#include <ESP_TF.h>
#include "tensorflow/lite/micro/micro_interpreter.h"
#include "tensorflow/lite/micro/micro_mutable_op_resolver.h"
#include "tensorflow/lite/micro/micro_profiler_interface.h"
#include "tensorflow/lite/schema/schema_generated.h"
#include "esp_timer.h"
#include "driver/uart.h"          // uart_set_loopback（$ACK 台架环回注入）

#include "zone2_model_data.h"        // const unsigned char zone2_model_tflite[]
#include "ts_port.h"                  // 三阶段定位（three_stage.py 的 C++ 移植）

// =====================================================================
// 1. 要改的地方（几乎全是等电控/机械给数的 TODO）
// =====================================================================

// ---- 和 STM32 的串口（TODO(电控) E2/E3/E4）----
#define STM32_BAUD     115200     // TODO(电控) E3
#define STM32_TX_PIN   43         // TODO(电控) E2：ESP32 的 TX → STM32 的 RX
#define STM32_RX_PIN   44         // TODO(电控) E2：ESP32 的 RX ← STM32 的 TX
#define CMD_PERIOD_MS  100        // 指令发送周期 10 Hz（STM32 侧 300ms 失联停车）

// ---- 摄像头引脚：已在本机实测可用（OV3660, PID=0x3660），别乱改 ----
#define CAM_PIN_PWDN  -1
#define CAM_PIN_RESET -1
#define CAM_PIN_XCLK  15
#define CAM_PIN_SIOD  4
#define CAM_PIN_SIOC  5
#define CAM_PIN_D7    16
#define CAM_PIN_D6    17
#define CAM_PIN_D5    18
#define CAM_PIN_D4    12
#define CAM_PIN_D3    10
#define CAM_PIN_D2    8
#define CAM_PIN_D1    9
#define CAM_PIN_D0    11
#define CAM_PIN_VSYNC 6
#define CAM_PIN_HREF  7
#define CAM_PIN_PCLK  13

// 采集用 QVGA（320×240）：模型输入 320，VGA 解码一帧要 ~200 ms，
// 会导致 cam_hal:FB-OVF 刷屏且拖慢决策；QVGA 视场角不变、证据文件也小 4 倍
#define FRAME_SIZE    FRAMESIZE_QVGA
#define JPEG_QUALITY  12

// 训练/导出的输入尺寸，必须和模型一致（模型里写死了，对不上 begin() 直接返回 false）。
// 2026-11-24 的输入尺寸扫描（192/160/128）结论：128 最快（实测 2.2 s/帧）且 mAP50 不掉，
// 所以默认值定 128。换尺寸 = 改下面这一个数字 + 重新 pack 模型 + 重新编译烧录。
// ⚠ 别用 build_opt.h 的 -D 来传这个值：改动 build_opt.h 不会让 arduino-cli 重编 .ino，
//    实测会出现"模型是 128、固件还按 160 编译"的错配（begin() 会报输入形状不一致）。
#ifndef ZONE2_INPUT
#define ZONE2_INPUT   128             // 默认值 = 扫描后的推荐配置
#endif
#define MODEL_INPUT   ZONE2_INPUT

// ---- 推理节奏 ----
// 单帧推理实测 ~1 s（见 docs\板端推理接入记录.md），逐帧解码（83ms）+ 推理会把
// 帧率拖到 1 fps 以下、还会让 FB 排队溢出。所以每 N 帧才解码+推理一次，
// 其余帧只把 JPEG 帧取走丢掉（保帧新鲜，避免驱动里积压旧帧）。
#define INFER_EVERY_FRAMES  3

// ---- 推理 tensor arena ----
// 实测（docs\板端推理接入记录.md）：320 输入要 1,364,444 B，只能放 PSRAM，而这块板子
// PSRAM 拷贝带宽只有 19 MB/s → 卷积被带宽拖死（12.88 s/帧）。
// 所以策略是 **内部 SRAM 优先**：内部 SRAM 的读写是 ~1 GB/s 量级，激活值只要进去，
// 卷积立刻从"带宽瓶颈"变回"算力瓶颈"（这正是 esp-dl 快的真正原因）。
// 装不下（或内部堆不够）才退回 PSRAM —— 两个选择都在串口打印出来，不许猜。
//
// ★ 坑（2026-11-24 实测）：**不能**用"从小往大试 AllocateTensors"的办法找最小 arena。
//   这个 TFLM 版本在 arena 不够时不会干净地返回 kTfLiteError，而是在
//   micro_allocator.cc:222 的 TFLITE_DCHECK(result != nullptr) 直接 abort()：
//     Failed to allocate tail memory. Requested: 36, available 4, missing: 32
//     abort() was called at PC 0x4200c1ad  → 板子复位重启
//   所以改成两步：
//     ① ZONE2_ARENA_BYTES == 0（试算模式）：给一个**肯定够大**的 PSRAM arena，
//        AllocateTensors 成功后打印 arena_used_bytes() 的实测值；
//     ② ZONE2_ARENA_BYTES == 实测值+余量（正式模式）：按这个数选址，内部 SRAM 优先。
//   同一份模型两次 AllocateTensors 的规划是确定的，所以②不会再触发上面的 abort。
#define ZONE2_ARENA_BYTES   524288   // 0 = 试算模式；正式烧录时填①量出来的字节数
#define ARENA_ANCHOR_320_USED (1364444u)  // 320 输入在 PSRAM 上实测的 arena_used_bytes()
#define ARENA_PROBE_FACTOR  3   // 试算模式给 估算值×3，保证一定能成功
#define ARENA_INTERNAL_FLOOR (40u << 10)  // 内部 SRAM 装完 arena 后至少还要剩这么多给系统

// ============================================================================
// ★ 现场从 SD 换模型 —— **已停用**（2026-12-11）
//   这套东西是当初"色垫颜色/模型版本还不确定"时的临时手段：主机按字节把
//   tflite 推进 SD 的 /zone2/model.tflite，重启后从卡上加载。
//   现在模型版本已经定死（视觉模型V2.0/zone2_lit.tflite，编进固件），
//   换模型就重编译重烧 —— 少一条运行期路径，就少一种"板子上到底跑哪版"的歧义。
//   SD 卡仍然照常用：证据落盘（/sdcard/logs）和 `wf` 推任意文件都不受影响。
// ============================================================================
#ifndef SD_MODEL_SWAP
#define SD_MODEL_SWAP 0                  // 0=只用内置模型（比赛版）；1=恢复旧行为
#endif
#define SD_MODEL_PATH        "/zone2/model.tflite"
#define SD_MODEL_MAX_BYTES   (4u << 20)   // 4 MB 上限，防止误放了别的文件把 PSRAM 吃光
// ★★ SD 引脚必须**显式**给，不能靠库的默认值 —— 2026-11-24 实测踩过这个坑：
//   Arduino-ESP32 3.3.13 的 SD_MMC 构造函数只有在变体定义了 BOARD_HAS_SDMMC 时才把
//   SDMMC_CLK/CMD/D0 写进 _pin_*（SD_MMC.cpp:43-51）；而通用变体
//   `esp32:esp32:esp32s3` 的 variants\esp32s3\pins_arduino.h **没有** BOARD_HAS_SDMMC
//   （boards.txt 里 esp32s3.build.defines 也是空的），于是 _pin_clk/_pin_cmd/_pin_d0
//   一直是 SD_MMC.h:37-39 的初值 -1，begin() 走到 SD_MMC.cpp:192-195 就
//   log_e("SDMMCFS: some SD pins are not set") + return false —— **一行硬件操作都没执行**。
//   所以"是不是初始化太靠后/PSRAM 碎片导致 DMA 描述符分不到"这个猜测是错的：
//   跟插不插卡、内存够不够、调用时机全都无关，只跟有没有 setPins 有关。
//   （esp32\sd_probe2 当初能挂上，就是因为它显式调了 setPins。）
#define SD_PIN_CLK           39
#define SD_PIN_CMD           38
#define SD_PIN_D0            40           // 1 线模式，只用到 CLK/CMD/D0
#define SD_MOUNT_SETTLE_MS   60           // end() → setPins() 之间的复位裕量
#define SD_CRC_SAMPLE_BYTES  0            // 0 = 整份算 CRC32（2.9 MB，ROM 硬件表，~几十 ms）

// 反例开关（默认 0，正常烧录不要动）：置 1 时 sdMount() **不调 setPins**，
// 专门用来在板子上复现"把 SD 初始化挪到最前面、仍然失败"，从而证伪
// "初始化时机太靠后 / 内存碎片"这个假设。编译方式见 docs\多视角重训报告.md 第 6 节。
#ifndef SD_EXPERIMENT_NO_SETPINS
#define SD_EXPERIMENT_NO_SETPINS 0
#endif

// ---- 检测解码参数 ----
#define CONF_MIN        0.45f         // 低于这个置信度当没看见（进解释器前先按 int8 比）
// ★ 2026-11-24 新增：蓝类单独一个更低的门（红类仍用 CONF_MIN，见下方第二处定义）
//   理由：真实照片里"近中性的灰蓝垫"在 int8 上只有 0.35~0.65 分（float 层同图 0.79），
//   0.45 的门会把整块蓝垫丢掉；而 decide() 里另有 CONF_MIN_ENTER(0.35) 兜"进入判定"，
//   转向仍要求 >= CONF_MIN，所以放宽蓝类不会让转向乱动。
//   红类是软指标（decide() 只统计蓝类），不做放宽。
#define CONF_MIN_BLUE   0.35f         // 蓝类（blue_zone）的展示/进入置信度门
#define NMS_IOU         0.45f         // 同类框 IoU 超过这个就抑制
#define MAX_DET         8             // 最多留给决策几个框（Det dets[8]）

// ---- 相机安装常数（★ 俯角是唯一还没给机械的数，见 docs\阈值标定记录.md）----
// 这三个数只影响"把画面比例换算成物理位置"这一步（estYFromTop）。俯角给了一改就行，
// 不用重标任何比例阈值 —— 这是本轮把阈值写成物理量而不是像素比例的原因。
#define CAM_HEIGHT_MM     250.0f   // 机械口头：≈250 mm（已确认参数 第 4 节）
// ★ 俯角：仍是**未实测**的数，但它对纵向定位的影响大到必须当参数养着：
//   dyest/dδ = h/sin²(θ)，h=250 时 **每错 1° 纵向错 110 mm**，而整个安全预算只有约
//   ±130 mm → 俯角允差只有 ±1.5°（sim\report.md 第 5.2 节，纯几何 + 解析检测 MC）。
//   所以：① 默认值按 sim 推荐的支架角 25°（可用 22~30°，硬上限 30°：再大蓝区远边
//        会出画面上沿，top 被钳到 0，yest 立刻偏 +100 mm 以上）；
//        ② **运行期可改**：串口 `set pitch <deg>`，实测标定后写进 params.txt 即可，
//        不许为了改一个角度重编译（estYFromTop 里用的是 g_pp.pitch，不是这个宏）。
#define CAM_PITCH_DEG      25.0f   // 编译默认值；运行期用 set pitch 覆盖
#define CAM_FOV_H_DEG      65.0f   // OV3660 大致水平视场（未标定）
#define PAD_FAR_Y_MM     1500.0f   // 蓝垫**远边** y=1500（场地几何，固定）

// ---- 进入判定（把旧的"像素比例"换成"物理位置 + 比例"，都是分辨率无关量）----
// 为什么不再用面积阈值：实测（docs\阈值标定记录.md 表 A1）蓝区框面积占比
// **先升后降**，峰值 0.30 在 y≈525，进入蓝区时反而掉到 0.15 以下；旧阈值
// ENTER_AREA_RATIO=0.42 在这条轨迹上**永远不可能达到**（峰值只有 0.30）。
#define ENTER_Y_MM         950.0f   // 判定"已进入"的纵向位置（底盘投影>50% 的最坏情况）
#define ENTER_BOTTOM_MIN    0.95f   // 蓝区框底边要压到画面底（近边已在视野之外）
#define ENTER_AREA_MIN      0.18f   // 面积下限，只用来挡"细长碎片"误检（不是主判据）
#define ENTER_E_MAX         0.30f   // 横向必须已对准（= 不再处于"正在转向"的状态）
#define NEAR_Y_MM          700.0f   // 末段起点：从这里开始减速（采样要密）
#define STOP_CONFIRM_MS     2000    // 进入判定连续满足 ≥2 秒（用时间戳累加，不用帧数）

// ---- 转向：小步修正（开环、无航向闭环，一次多转 1° 都是事故）----
// 死区做滞环：|e| 超过 DEAD_ON 才开始转，低于 DEAD_OFF 才停止 —— 避免左右反复横跳。
// 单次转角由"时间截断"限住（见 planDrive）：主循环一次决策要 2.6 秒，光限制 arg
// 限不住角度，必须在 10 Hz 指令任务里把转向**只发一小段**，然后回直行。
#define DEAD_ON             0.30f   // 滞环上沿：|e| 大于这个 → 开始转
#define DEAD_OFF            0.15f   // 滞环下沿：|e| 小于这个 → 停止转（死区）
#define TURN_ARG              30    // 转向强度（旧值 60 太大，见记录"新旧对照"）
#define TURN_GAIN_DEG_PER_E  30.0f  // 每 1.0 的 |e| 误差对应 30° 修正
#define TURN_MIN_DEG          2.0f  // 单次最小转角（太小的 burst 到不了 10 Hz 粒度）
#define TURN_MAX_DEG_FAR     12.0f  // 远段单次最大转角
#define TURN_MAX_DEG_NEAR     8.0f  // 末段单次最大转角（离得近，角度更敏感）

// ---- 车速与帧率匹配：一次决策最多走多远 ----
// 实测（已确认参数 第 5 节）：单帧推理 1.9~2.1 s，两次决策间隔 **2.634 s**
//（17 次推理跨 44,772 ms）。所以 2.6 秒里走多远 = 车速 × 2.634 s。
//
// 推算（★ 周还没给 arg→速度 映射，这里的数字是**推算**，不是实测）：
//   arg=100 → 0.6 m/s（4 个直流有刷减速电机 + 麦轮，12 V，取偏快的假设更安全）
//   → 每 1 个 arg 单位 ≈ 6 mm/s
// 于是"单帧位移 ≤ 250 mm" ⇒ 速度 ≤ 250/2.634 = 95 mm/s ⇒ arg ≤ 95/6 = 15.8。
// 末段（y ≥ 700）要求更细，取 120 mm/帧 ⇒ 46 mm/s ⇒ arg ≤ 7.6。
//
// ★ arg=7.6 很可能低于电机死区（"默认 50% 占空比"启车，死区估计 10~15%）。
//   所以下面不是硬把 arg 压下去，而是**arg 托底在 FWD_ARG_MIN，剩下的用占空比补**：
//   例如 arg=12、占空比 63% ⇒ 平均速度仍是 45 mm/s，单帧位移仍 ≤ 120 mm，而且
//   每一小段都在电机死区之上。这样即使 SPEED_MM_S_AT_ARG100 估错 2 倍，
//   单帧位移的上界也不会被突破（见 speedForBudget）。
#define STEP_MM_FAR        250.0f   // 远段每帧位移预算
#define STEP_MM_NEAR       120.0f   // 末段每帧位移预算
#define SPEED_MM_S_AT_ARG100 600.0f // ★ 推算，等周给 arg→CCR 映射后校准
#define YAW_DEG_S_AT_ARG100  90.0f  // ★ 推算：arg=100 原地转约 90 °/s
#define FWD_ARG_MIN           12    // arg 托底（≈电机死区上限）
#define FWD_ARG_MAX           55    // arg 上限（远段预算算出来也到不了这么多）
#define CYCLE_MS_INIT      2634.0f  // 帧周期初值（实测 2.634 s），运行中按实测平滑

// ---- 检测解码参数 ----
// CONF_MIN 是"转向用"的门（要 e 可信，所以严一点）。
// CONF_MIN_ENTER 是"进入判定用"的门：板端实测（喂 y1000_ctr 那张图）int8 模型
// 给出 conf=0.516，而 PC 上同一张图的浮点模型是 0.73 —— int8 在"蓝垫铺满画面"
// 这种分布外位姿上掉分明显。进入判定另有 bottom≥0.95 / area≥0.18 / yest≥950
// 三道几何约束兜底，误检很难同时满足，所以这里放宽到 0.35，换来的是
// "接近入口时不会因为某一帧 0.44 就把 2 秒计时打断"。
#define CONF_MIN        0.45f         // 转向/找目标的置信度门
#define CONF_MIN_ENTER  0.35f         // 进入判定的置信度门（更低，靠几何约束兜底）
// ★ 2026-11-24：蓝类用一个单独的门（红类不放宽）。原因见上面第一处 CONF_MIN 的注释。
//   decode() 里按类各用一个 int8 阈值；decide() 的 steerOk 仍然用 CONF_MIN（0.45），
//   所以 0.35~0.45 的蓝框只参与"看到蓝区/进入判定"，不参与转向的 e。
#define CONF_MIN_BLUE   0.35f         // 蓝类（blue_zone）的展示/进入置信度门
#define NMS_IOU         0.45f         // 同类框 IoU 超过这个就抑制
#define MAX_DET         8             // 最多留给决策几个框（Det dets[8]）
#define LOST_STOP_MS    8000          // 连续看不见蓝区这么久 → 停车（别盲开出界）

// ---- 旧参数（本轮被替换，名字留在记录里方便对照，代码里不再使用）----
// DEADBAND 0.22 / TURN_ARG 60 / FWD_ARG 55 / CRAWL_ARG 35 / STABLE_FRAMES 3
// ENTER_AREA_RATIO 0.42 / ENTER_BOTTOM_Y 0.72 / STOP_HOLD_MS 2000

#define RUN_TIMEOUT_MS  60000          // 一轮限时 60 秒
#define START_DELAY_MS  8000           // 上电到发令的等待（TODO(队长) C3）

// ---- 证据落盘 ----
#define SAVE_EVERY_FRAMES  5           // 每 5 帧存一张原帧
#define MAX_SAVED_FRAMES   60          // 单轮最多存 60 张（约 0.5 MB）

// ---- 串口喂图验证 ----
#define UPLOAD_MAX_BYTES  (96 * 1024)  // 一张 320×240 q30 JPEG 约 10~20 KB

// =====================================================================
// 1.5 离散模式（mode 2）：拍一张 → 静止推理 → 精确动作 → 停 → 再拍
// =====================================================================
// 实现见 §8.2。老模式（mode 1，"边走边算"）**原样保留**做对照，串口 `mode 1/2` 切换。
// 为什么默认离散：单帧推理 1.9~2.1 s，连续模式里这 2 秒车一直在动，"照片对应的位置"
// 和"发指令时的位置"差半米以上；开环底盘（无航向闭环）上这是硬伤。
#define PLAN_MODE_DEFAULT    2       // 上电默认：2=离散（1=老的连续模式）
#define SINGLE_TURN_MAX_DEG  45.0f   // 单次转角上限（防一次转过头）
#define CUM_TURN_MAX_DEG    180.0f   // 一轮累计转角上限（防原地打转）
#define BLIND_FIX_DEG        90.0f   // 蓝红都看不见 → 左转 90°（单次被截到 SINGLE_TURN_MAX_DEG）
#define RED_ONLY_FIX_DEG     45.0f   // 只见红不见蓝 → 右转 45°
#define BLIND_FIX_MAX           2    // 一轮里 BLIND_FIX 最多几次
#define RED_ONLY_FIX_MAX        3    // 一轮里 RED_ONLY_FIX 最多几次
// 一轮最多拍几张：60 s ÷ ~5 s/次 = 12 次推理，所以 12 张是"时间允许的上限"。
// （虚拟闭环 fail_turn 场景出现过"车已经在蓝区上、8 张却用完没机会复核"，故 8 → 12）
#define PLAN_MAX_SHOTS         12    // 一轮最多拍几张
#define PRE_MOVE_STOP_MS      200    // 每次动作前先显式发这么久 S
#define POST_STOP_MS          300    // 动作结束后先发这么久 S 再拍照（防拖影/防还在动）
#define SNAP_SETTLE_MS        120    // 进 S_SNAP 后再等这么久才按快门
#define VERIFY_CONFIRM_MS     700    // S_VERIFY 里两次"仍然进入"复核的最小间隔
#define YEST_INVALID_RETRY      2    // yest 无效时最多重拍几次（**绝不盲走**）
// "走到位"的容差(mm)。dist ≤ 这个值就进 S_VERIFY，不再为最后几毫米多拍一张。
// 没有它的话，mmps 只要偏 2% 就会变成"无穷逼近"（870 → 898.5 → 899.9 …），
// 8 张照片先烧光。进没进蓝区由 S_VERIFY 的 yest≥800 守卫 + btm/area/e 决定。
#define PLAN_ARRIVE_TOL_MM   40.0f
// "进区"的物理位置守卫：**车头** yest 必须 ≥ 这个值才算进区。
// ★ 2026-11-25 修正（sim\VIRTUAL_REPORT.md §0.2）：车体是 **400 mm 长**、相机在**车头最前缘**，
//   所以 `yest` = 车头 y，车身 = [yest−400, yest]。规则要"底盘投影 >50% 在蓝区(y≥750)"：
//     车头  900 → 蓝区内 (900−750)/400 = 37.5%  ❌（上一版就是这个值，板上全绿、裁判 0 分）
//     车头 1050 → 75% ✅（真闭环 100%，所以 ytarget=1050）
//     车头 1100 → 87.5%，但真闭环掉到 80%（要开更远、更容易过头）
//   守卫取 1000（车头 ≥1000 ⇒ 至少 (1000−750)/400 = 62.5% 在区内）。
// 注意 ENTER_BOTTOM_MIN/ENTER_AREA_MIN 是**必要条件不是充分条件**：它们在车头 y≈524
// 就成立（近端盲区），单靠它们会在蓝区外宣布成功。
#define PLAN_ENTER_Y_MIN   1000.0f

// ---- yest 反推：近边优先 ----
// 蓝垫近边 y=750（判别区交界线）、远边 y=1500。
// ★ 为什么优先用近边：真模型 bbox 上边比几何投影高 0.8 px（绝对 1.7 px），经远边反推放大成
//   yest 中位 −105 mm（偏低）→ 一次直行冲过 y=1294（近端盲区 205.8 mm 的临界）→ 蓝区整个
//   出视场 → 只剩盲转。近边的 dy/dθ 只有 ~20 mm/°（远边 ~110 的 1/5.5），对俯角误差和框偏差
//   都没那么敏感；虚拟闭环实测把成功率从 80% 拉到 **100% / R5 100%**。
// 代价：车头快到蓝区时（y ≳ 540）近边会掉出画面底 → `btm` 被裁到 1.0 → 这时必须回落远边。
//   回落阈值 0.97 与 sim\decision_sim.py:204 完全一致。
#define PAD_NEAR_Y_MM      750.0f
#define BTM_VALID_MAX        0.97f
#define YEST_SRC_FAR            0
#define YEST_SRC_NEAR           1

// =====================================================================
// 1.5.2 单拍规划（mode 3）+ 协议 v1.1 的常量
// =====================================================================
// 协议 v1.1（docs 里 Z 给的文档，2026-12-02）补齐了三件事：
//   ① E 帧：一轮结束时先 S,0 再 E,0 然后停发（cmdTask 里实现）
//   ② 上行 $STS 2 Hz：STM32 回执，固件解析后进 stat，online=0/fault≠0 高亮
//   ③ L/R 的真实语义是"边走边转"（弧线），转向分量 = k×arg（默认 k=0.7）
#define PLAN_MODE_SINGLE      3     // mode 3 = 单拍规划 + 一气呵成 + 一次验证
// ★ 底盘**只会原地转**（电控 2026-12 确认）：L/R 不前进，只改航向。
//   曾按"边走边转"（协议 v1.1 §4 的 ARC_K=0.7、R≈1403 mm）实现过一版，
//   2026-12 按要求**整段删除**（连宏一起）—— 留两套语义以后一定有人误用。
// 下行命令编号。★ CMD_S 必须是 3：全文件有十几处 c==3 的判断（静止闸门、
// segSet(0,3,..)、cmdTask 的停车分支……），改它就等于把整个安全链路改了。
//   0=F 1=L 2=R **3=S** 4=B 5=E
// B（倒车）按需求给 4；E（结束帧）挪到 5 —— E 是本次新加的，挪它不破坏历史语义，
// 而且下行帧里是**文本** "B"/"E"，STM32 侧按字符收，编号只影响本固件的日志/证据。
// 电控 uart_cmd.c 已实现：'F' fwd=+arg、'B' fwd=-arg、'L' turn=-arg、'R' turn=+arg。
#define CMD_S                 3     // 停车（等于老固件里的字面量 3，不能改！）
#define CMD_B                 4     // 倒车（fwd = -arg，只用于修正"走过头"）
#define CMD_E                 5     // 结束帧（协议 v1.1 §2.1）
#define E_PRE_STOP_MS       300     // 收尾：先连发这么久 S,0（≥3 帧），再发一帧 E,0

// ---- 动作完成回执 $ACK（§5.1.1）：把"定时开环"改成"等回执，超时兜底" ----
// 改动前：S_EXEC/S_EXEC2 只是"发动作 → 按算好的时长等 → 发 S → 拍下一张"，
// **根本不知道 STM32 到底做完了没有**。有 $ACK 就按回执走，没有就退回原来的定时行为。
#define ACK_MARGIN_DEF      500     // 回执超时余量 ms（预期时长 + 它 = 兜底时刻；set ackmargin 改）
#define ACK_FRESH_MS       3000     // 最近这么久内收到过合法 $ACK → 用"等回执"模式

// ---- mode 3 的动作保护（原地转 + 直行）----
#define TS_MAX_FIXES          2     // 一轮最多修正几次（用户要求"不得超过 2 次"）
#define TS_MIN_TURN_DEG     1.5f    // 小于这个角度不值得单独发一段转
#define TS_MIN_DRIVE_MM    15.0f    // 小于这个距离不值得单独发一段走
#define TS_MAX_DRIVE_MM  1400.0f    // 单段直行上限（场地只有 1500）
#define TS_SHIFT_MAX_MM   400.0f    // 直角侧移的单次上限（再大就不该用侧移，直接重规划）
// ---- 倒车保护（B 只用于修正"走过头"，绝不用在主阶段）----
#define TS_REV_MAX_DEF    150.0f    // 单次最大倒车距离 mm（保守值，可用 set revmax 改）
#define TS_REAR_MIN_Y      20.0f    // 倒完之后车尾 y 必须 > 这个值（车长 400，不能出场）
// ★ 验证拍放在总行程的百分之几（默认 0.30）。为什么不是 1.0（走到终点再验）：
//   终点处相机 y≈1050~1325，近边 H750 掉进 206 mm 盲区、V750 出画，三阶段只剩
//   H1500 一条线，实测**可用率 46%**；30% 处（车头 y≈510）三条线全在，可测率 100%。
#define TS_VFRAC_DEF        0.30f
#define TS_FIELD_X_MIN    150.0f    // 侧移后车头 x 必须留在这个范围里（车身 380 宽）
#define TS_FIELD_X_MAX   1350.0f

// ---- mode 3 的目标点与容差 ----
// 目标点是**相机（=车头最前缘）**的场地位置。蓝区 y∈[750,1500]，车长 400 mm、
// 相机在车头 ⇒ 车头 1050 时车身 [650,1050] 有 75% 落在蓝区内（规则要 >50%）。
// 横向取蓝区中心 x=1125（车头朝 +y 时车头 x 就是车身中心 x）。
#define TS_YTARGET_X_DEF  1125.0f
#define TS_YTARGET_Y_DEF  1050.0f
#define TS_VERIFY_TOL_MM    60.0f   // 位置判定容差（x/y 都按这个）
#define TS_VERIFY_TOL_PHI    6.0f   // 朝向判定容差（deg）
#define TS_SOLVE_MIN_CONF    0.10f  // 三阶段解算的最低"可信度"门槛（给不给用）
#define TS_DET_WORK_BYTES  (320 * 240)   // 掩码暂存（PSRAM）
#define SD_FILE_MAX_BYTES  (512u << 10)   // wf 写文件的上限（一张 QVGA jpg 才 10~40 KB）

// =====================================================================
// 1.6 启动键：板载 BOOT（GPIO0）—— 规则 4.6 禁止比赛时依赖电脑/无线
// =====================================================================
// GPIO0 是 **strapping 脚**：上电/复位时被按住会进串口下载模式（固件根本不跑）。
// 所以：① 上电后先等 BTN_SETTLE_MS 再开始检测；② 绝不主动拉低它；③ README 写清楚
// "上电时不要按着启动键"。
#define BTN_PIN            0        // 板载 BOOT 键 = GPIO0，低电平有效（INPUT_PULLUP）
#define BTN_SETTLE_MS   1500        // 上电后 1.5 s 内不管按键（避开 strapping 窗口）
#define BTN_DEBOUNCE_MS   60        // 软件消抖（要求 ≥50 ms）：电平稳定这么久才算数
#define BTN_COUNTDOWN_MS 3000       // 按下 → 3 秒倒计时 → 开跑

enum StartState { SS_IDLE = 0, SS_COUNTDOWN, SS_RUNNING, SS_DONE };
volatile int g_startState   = SS_IDLE;
uint32_t     g_countdownT0  = 0;
int          g_cdDigit      = 0;
uint32_t     g_bootMs       = 0;            // setup 里的开机时刻（算 BTN_SETTLE_MS 用）
const char  *g_startTrigger = "boot";       // 最近一次出发信号来源

// 状态机阶段（10 Hz 任务也要看，所以放在最前面）
enum PlanPhase {
  PH_IDLE = 0, PH_SNAP, PH_INFER, PH_DECIDE, PH_TURN, PH_DRIVE, PH_VERIFY, PH_DONE, PH_FAIL,
  // ---- mode 3（单拍规划）----
  PH_SOLVE,   // 三阶段解算起点位姿（x0,y0,φ,ψ）
  PH_PLAN,    // 位姿 → 段计划（原地转 Δθ + 直行 vfrac·d_total）
  PH_EXEC,    // 执行"转 + 走 30%"
  PH_SNAP2,   // ★ 验证点再拍一张（行程 30%，三条线都还看得见）
  PH_SOLVE2,  // 解验证点位姿
  PH_REPLAN,  // ★ 在线重标 mmps + 重算剩余行程（或选修正基元）
  PH_EXEC2    // 执行剩余行程 / 修正动作
};

// ⚠ 这里**不能**写函数定义：Arduino 会把自动生成的函数原型插在"本文件第一个
// 函数定义"之前；§1.5 一旦出现定义，原型就被插到 struct Det/Decision 之前，编译
// 直接报 "'Det' has not been declared"（2026-11-25 踩过，生成文件第 305 行能看到）。
// 所以这里只留声明，实现放 §8.2（那里已经远在 Det/Decision 之后）。
const char *phaseName(int p);

// 可调参数：串口 set 改，自动存 /sdcard/zone2/params.txt，开机读回
// （硬要求：**不许为了改参数重编译**）
struct PlanParams {
  float degps;     // 满力（arg=100）时每秒转多少度
  float mmps;      // F,100 时每秒走多少 mm
  int   lag;       // 起步延迟 ms。正 = 停指令后还会多走/多转的时长（指令时长扣掉它）；
                   //              负 = 实测是"起步滞后"（指令时长加上它）。
                   //              一个带符号的数就能同时表达"起步滞后"和"停车滑行"两种底盘。
  int   turnarg;   // 转向力度
  int   fwdarg;    // 直行力度
  float align;     // 对准容差 deg
  float gain;      // °/e：横向偏差 e=1 时车头要修多少度
  float ytarget;   // 目标 yest(mm)：**车头要走到哪里停**，默认 1050
                   //   ★ 为什么不是题面的 600~700：规则要"底盘投影 >50% 在蓝区"。
                   //   车体 400 mm 长、相机在车头最前缘 ⇒ 车头 y − 400 = 车尾 y。
                   //   车头 1050 → 车身 [650,1050] → 蓝区内 300/400 = 75% ✅
                   //   车头  900 → 37.5% ❌（上一版，板上全绿但裁判判 0 分）
                   //   车头 1100 → 87.5%，但真闭环掉到 80%（要开更远、更容易过头）
                   //   依据：sim\VIRTUAL_REPORT.md（真渲染 + 真 int8 + 真三段式，20 次）
  float pitch;     // 相机俯角 deg（运行期参数，set pitch；见 CAM_PITCH_DEG 那段注释）

  // ---- mode 3 新增（2026-12 单拍规划升级）----
  // ★ degps/mmps 的口径（电控确认"只会原地转"之后）：
  //   degps = arg=100 时**原地旋转**的角速度 °/s；mmps = arg=100 时**直行**的线速度 mm/s。
  float padnear;   // 色垫**近边**的实际世界 y（标定值 762.05，不是名义 750）
  float padfar;    // 色垫**远边**的实际世界 y（标定值 1482.50，不是名义 1500）
  float ytx;       // mode 3 目标：车头（=相机）x，默认 1125（蓝区中线）
  float yty;       // mode 3 目标：车头 y，默认 1050（车身 75% 进蓝区）
  float tspitch;   // 三阶段阶段 B/C 用的**已标定俯角**（calib.json 的 phi_cal=25.121°）
  float ubias;    // 竖线像素偏置（calib.json 的 u_bias=0.7385，红/蓝判别不对称）
  int   useyolo;  // mode 3 的 S_SOLVE 里是否顺便跑一次 YOLO（1=跑，给 btm/area 兜底）
  int   rarg;     // 倒车力度（B 帧的 arg）。默认与 fwdarg 相同，set rarg 可改
  float revmax;   // 单次最大倒车距离 mm（默认 150；超过就放弃修正判 S_FAIL）
  float vfrac;    // ★ 验证拍放在总行程的百分之几（默认 0.30：三条线都还看得见）
  // ---- 动作完成回执（$ACK，§5.1.1）----
  int   ackmargin; // 回执超时余量 ms：预期时长 + 它 = 兜底时刻（默认 500）
  int   ackauto;
  // ---- 800 条执行证据回传（§5.1.1）：缓冲与触发 ----
  int   rxbuf;     // UART1 RX 环缓冲 KB（set rxbuf；**重启生效**，默认 32）
  int   acktrig;   // 0=any 收到任意合法 $ACK 就放行（默认）1=ack 只认 done=1   // 1=自适应（最近 ACK_FRESH_MS 内有合法 ACK 就等回执） 0=强制定时
  // ---- E8 执行日志（$REC/$RECBATCH/$RECDONE，§5.1.4）----
  int   recfile;   // 1=$REC 逐条落盘 /logs/rec_<run>.jsonl（默认） 0=只计数不写卡
  int   recwait;   // 收到 $RECDONE 后等多少 ms 再对账（默认 1000，等补传尾巴）
};

// 默认值依据见 §1.5 / §2 的注释：ytarget=1050 是"400 mm 车长 + 相机在车头"算出来的
// （车头 1050 ⇒ 车身 [650,1050]，蓝区内 75%）；align=11°；pitch=25°。
PlanParams g_pp = {35.0f, 600.0f, 150, 50, 40, 11.0f, 30.0f, 1050.0f, CAM_PITCH_DEG,
                   TS_PAD_NEAR_DEF, TS_PAD_FAR_DEF,
                   TS_YTARGET_X_DEF, TS_YTARGET_Y_DEF, TS_PITCH_FIX_DEF, TS_U_BIAS_DEF, 1,
                   40, TS_REV_MAX_DEF, TS_VFRAC_DEF, ACK_MARGIN_DEF, 1,
                   32, 0,      // rxbuf=32 KB（★ 800 条整批突发，原来 16）、acktrig=any
                   1, 1000};   // recfile=1 逐条落盘、recwait=1000 ms（RECDONE 后对账窗口）

// 模式与动作闸门（10 Hz 任务读，必须 volatile）
volatile int  g_planMode    = PLAN_MODE_DEFAULT;  // 1=连续（老） 2=离散（新）
volatile bool g_motionArmed = false;              // ★ 只有 true 才允许发 F/L/R；推理期间必为 false
volatile int  g_smPhase     = PH_IDLE;            // 当前状态机阶段（[plan]/[tx] 用）
bool          g_txLog       = true;               // 10 Hz 指令流回显（验收证据；tx 0 关掉）

// =====================================================================
// 2. 检测结果与推理接口
// =====================================================================

// ---- 逐算子计时器（只为诊断用，命令 b 会打印）----
// TFLM 会在每个算子前后调 BeginEvent/EndEvent，tag 就是算子名（"CONV_2D" 等）。
class OpProf : public tflite::MicroProfilerInterface {
 public:
  static const int MAXE = 640;
  const char *tag[MAXE];
  uint32_t    st[MAXE], du[MAXE];
  int         n = 0;
  void reset() { n = 0; }
  uint32_t BeginEvent(const char *t) override {
    if (n >= MAXE) return 0xFFFFFFFFu;
    int s = n++;
    tag[s] = t;
    st[s] = (uint32_t)esp_timer_get_time();
    du[s] = 0;
    return (uint32_t)s;
  }
  void EndEvent(uint32_t h) override {
    if (h >= (uint32_t)n) return;
    du[h] = (uint32_t)esp_timer_get_time() - st[h];
  }
};
OpProf g_prof;

struct Det {
  int   cls;          // 0=blue_zone(目标) 1=red_zone
  float conf;
  float x0, y0, x1, y1;   // 原图像素坐标
};

struct Decision {
  int   cmd;          // 主指令 0=F 1=L 2=R 3=S（占空比段之后的那一段）
  int   arg;
  int   turnCmd;      // 周期**前段**的转向（0/1/2；3 表示不转）
  int   turnArg;
  uint32_t turnMs;    // 前段持续多久（"小步"就是靠它把角度截断的）
  uint32_t runMs;     // 中段直行多久（= 占空比 × 周期）
  float e;            // 横向偏差
  float areaRatio;    // 蓝区框面积 / 画面
  float bottomY;      // 蓝区框底边 / 画面高
  float topY;         // 蓝区框顶边 / 画面高  ← 随接近**单调**上升
  float yEst;         // 由 topY 反推的自车纵向位置(mm)，负=还没进场，大=已深入
  float conf;         // 蓝区框置信度（0 = 没看见）
  bool  hasBlue;
};

#define DEG2RAD 0.017453293f
#define RAD2DEG 57.295780f

// 由"蓝区框顶边比例"反推自车纵向位置 y(mm)。
//
// 原理：蓝区框的顶边 = 蓝垫**远边**（场地 y=1500，固定不变）在画面里的位置。
// 相机看得见的最近地面点在 height/tan(pitch+vfov/2) 处，所以远边一旦滑到
// 画面顶外/顶边上，就说明车已经深入蓝区（实测 pitch=20° 时 y>1255 蓝垫整个
// 滑出近场，框会消失 —— 这是"停车必须发生在 1255 之前"的硬约束）。
//
//     u = (top - 0.5) * (h/w) * 2*tan(fov/2)   = tan(theta - pitch)
//     theta = atan(u) + pitch                  # 该地面点的视线俯角
//     y = PAD_FAR_Y - height/tan(theta)
//
// 只用到**比例**（h/w 是画面宽高比、top 是 0~1 比例），所以对分辨率完全不敏感：
// 320×240 和 640×480 算出来一模一样。
// ★ 用的是**运行期**俯角 g_pp.pitch（串口 set pitch 改），不是编译常量 CAM_PITCH_DEG。
//   理由：俯角允差只有 ±1.5°（每错 1° 纵向错 110 mm），装好后必须实测标定，
//   而标定时一定是在板子上试出来的，不能每次都重编译。
float estYFromTop(float topRatio, int w, int h) {
  const float k = ((float)h / (float)w) * 2.0f *
                  tanf(0.5f * CAM_FOV_H_DEG * DEG2RAD);
  const float u = (topRatio - 0.5f) * k;
  const float theta = atanf(u) * RAD2DEG + g_pp.pitch;
  if (theta <= 0.05f) return -1.0e6f;         // 远边在水平线以上 → 远得没边
  return PAD_FAR_Y_MM - CAM_HEIGHT_MM / tanf(theta * DEG2RAD);
}

// 由"蓝区框**底边**比例"反推自车纵向位置 y(mm) —— 用**近边** y=750 当参考。
//
//     u     = (btm - 0.5) * k                    # k 与 estYFromTop 同一个常数
//     theta = atan(u) + pitch                    # 近边那条视线俯角
//     d     = height / tan(theta)                # 近边在相机前方多远
//     y     = PAD_NEAR_Y_MM - d                  # 车头 y
//
// 与 estYFromTop 的区别只有一个：拿哪条边当参考（近边 750 / 远边 1500）。
// 精度：dy/dθ ≈ h/sin²θ，近边在起点 θ≈27.5° → **20 mm/°**；远边 θ≈11.5° → 110 mm/°。
// 这就是为什么近边反推能把"yest 系统性偏低 105 mm"消掉（见文件头 §1.5 的注释）。
// 注意：近边掉出画面（btm 被裁到 ≈1.0）时这个式子**不成立**，必须回落 estYFromTop。
float estYFromBottom(float btmRatio, int w, int h) {
  const float k = ((float)h / (float)w) * 2.0f *
                  tanf(0.5f * CAM_FOV_H_DEG * DEG2RAD);
  const float u = (btmRatio - 0.5f) * k;
  const float theta = atanf(u) * RAD2DEG + g_pp.pitch;
  if (theta <= 0.05f) return -1.0e6f;         // 反推到地平线以上 → 无效
  return PAD_NEAR_Y_MM - CAM_HEIGHT_MM / tanf(theta * DEG2RAD);
}

// 选边：近边还在画面里（btm < BTM_VALID_MAX）就用近边，否则回落远边。
// *src 记下用的是哪个（写进 [plan]/证据，现场判断"这次 yest 可信不可信"要看它）。
float estYAuto(float topRatio, float btmRatio, int w, int h, int *src) {
  if (btmRatio < BTM_VALID_MAX) {
    const float y = estYFromBottom(btmRatio, w, h);
    if (y > -1.0e5f) { if (src) *src = YEST_SRC_NEAR; return y; }
  }
  if (src) *src = YEST_SRC_FAR;
  return estYFromTop(topRatio, w, h);
}

// 按"每帧位移预算"算 (arg, 占空比)。arg 不压到电机死区以下，剩下的差用占空比补，
// 所以单帧位移的上界与 SPEED_MM_S_AT_ARG100 估得准不准**无关**（只影响走多快，
// 不影响"最多走多远"）。
void speedForBudget(float budgetMm, float cycleMs, int *arg, float *duty) {
  if (cycleMs < 300.0f) cycleMs = 300.0f;
  const float want = budgetMm * 1000.0f / cycleMs;              // mm/s
  const float a = want * 100.0f / SPEED_MM_S_AT_ARG100;         // 需要的 arg
  if (a >= (float)FWD_ARG_MIN) {
    *arg = (int)lroundf(fminf(a, (float)FWD_ARG_MAX));
    *duty = 1.0f;
  } else {
    *arg = FWD_ARG_MIN;                                         // 托底，靠占空比降速
    *duty = fmaxf(0.05f, a / (float)FWD_ARG_MIN);
  }
}


// =====================================================================
// SD 卡挂载（现场换 A/B 模型的唯一通道）
// =====================================================================
// 顺序必须是 end() → setPins() → begin()：
//   * end() 幂等（没挂载时什么都不做）；setPins() 在 _card != nullptr 时会直接
//     log_e("must be called before begin") + return false，所以必须先 end()。
//   * 不传 format_if_mount_failed=true — **绝不格式化用户的卡**。
//   * 1 线模式（只 CLK/CMD/D0），和 esp32\sd_probe2 实测通过的那套完全一致。
//
// 失败阶段 g_sdFailAt 的取值（日志里会打出来，便于现场判断是谁的问题）：
//   0 没试过 / 1 setPins 返回 false（变体不支持 GPIO 矩阵？）
//   2 begin() 返回 false（卡没插 / 接触不良 / 不是 FAT32 / 供电不足）
//   3 begin() 返回 true 但 cardType()==CARD_NONE（挂了但认不到卡，极少见）
static bool g_sdMounted = false;
static int  g_sdFailAt  = 0;
static uint32_t g_sdMountMs = 0;
static uint32_t g_sdCardMb  = 0;

static const char *sdTypeName(sdcard_type_t t) {
  switch (t) {
    case CARD_NONE: return "NONE";
    case CARD_MMC:  return "MMC";
    case CARD_SD:   return "SDSC";
    case CARD_SDHC: return "SDHC";
    default:        return "UNKNOWN";
  }
}

static const char *sdFailName(int stage) {
  switch (stage) {
    case 1: return "setPins 失败";
    case 2: return "begin 失败（卡没插/接触不良/非FAT32/供电）";
    case 3: return "已挂载但 cardType=NONE";
    default: return "未尝试";
  }
}

// 挂 SD 卡；已挂上就直接返回 true（幂等）。
// verbose=true 打印全过程，false 只在失败时静默（由调用方统一打原因）。
bool sdMount(bool verbose) {
  if (g_sdMounted && SD_MMC.cardType() != CARD_NONE) return true;
  g_sdMounted = false;
  g_sdFailAt  = 0;

  SD_MMC.end();
  delay(SD_MOUNT_SETTLE_MS);

#if SD_EXPERIMENT_NO_SETPINS
  // 反例实验：故意跳过 setPins。此时 _pin_* 还是 -1（通用 esp32s3 变体没有
  // BOARD_HAS_SDMMC），begin() 会在 SD_MMC.cpp:192 直接 return false。
  if (verbose) Serial.println("[sd] ⚠ 实验模式：跳过 setPins（预期 begin() 失败）");
#else
  if (!SD_MMC.setPins(SD_PIN_CLK, SD_PIN_CMD, SD_PIN_D0)) {
    g_sdFailAt = 1;
    if (verbose) {
      Serial.printf("[sd] setPins(clk=%d cmd=%d d0=%d) -> false（这个变体不支持 GPIO 矩阵？）\n",
                    SD_PIN_CLK, SD_PIN_CMD, SD_PIN_D0);
    }
    return false;
  }
#endif

  uint32_t t0 = millis();
  bool ok = SD_MMC.begin("/sdcard", true);        // mode1bit=true；不格式化
  g_sdMountMs = millis() - t0;
  sdcard_type_t ct = SD_MMC.cardType();

  if (!ok || ct == CARD_NONE) {
    g_sdFailAt = ok ? 3 : 2;
    if (verbose) {
      Serial.printf("[sd] 挂载失败：阶段=%d（%s）begin=%s cardType=%s 耗时=%u ms\n",
                    g_sdFailAt, sdFailName(g_sdFailAt), ok ? "true" : "false",
                    sdTypeName(ct), (unsigned)g_sdMountMs);
    }
    SD_MMC.end();
    return false;
  }

  g_sdMounted = true;
  g_sdCardMb  = (uint32_t)(SD_MMC.cardSize() / (1024ULL * 1024ULL));
  if (verbose) {
    Serial.printf("[sd] 挂载成功 %u ms  cardType=%s  容量=%u MB  "
                  "CLK=%d CMD=%d D0=%d（1 线）\n",
                  (unsigned)g_sdMountMs, sdTypeName(ct), (unsigned)g_sdCardMb,
                  SD_PIN_CLK, SD_PIN_CMD, SD_PIN_D0);
  }
  return true;
}

// 模型指纹：A/B/site 各套**大小可能完全相同**，日志里只看大小分不出到底加载的是哪一套；
// 只有 CRC32 能证明"真的换上了"。
// ★ 2026-11-24 实测修正：**不要再自己异或 0xFFFFFFFF**。
//   esp_rom_crc32_le() 这层封装**已经**在首尾各做了一次取反（见 esp_rom_crc.h 的注释
//   "we had added a `~` at the beginning and the end of the functions"），所以
//   `esp_rom_crc32_le(0, p, n)` 直接就等于 PC 侧 `zlib.crc32(p)`。
//   我第一版多异或了一次，导致板端报 0xDC905F7E 而 PC 是 0x236FA081 —— 两者正好互为反码，
//   是"推上去的模型 crc 对不上"这个现象把它抓出来的（模型本身是好的：内容逐字节相同、
//   能正常 AllocateTensors）。分块累加同理：`crc = esp_rom_crc32_le(crc, blk, len)` 直接链下去
//   就等价于一次性 zlib.crc32(整份)。
static uint32_t modelCrc32(const uint8_t *p, uint32_t n) {
  if (!p || n == 0) return 0;
  return esp_rom_crc32_le(0, p, n);
}

class Infer {
 public:
  virtual ~Infer() {}
  virtual bool begin() = 0;
  virtual int  run(const uint8_t *rgb, int w, int h, Det *out, int maxOut) = 0;
  virtual const char *name() = 0;
  virtual uint32_t lastMs() { return 0; }     // 上一次 run() 的耗时（含预处理+NMS）
  virtual uint32_t arenaUsed() { return 0; }  // TFLM 的 tensor arena 实际占用
  virtual uint32_t arenaSize() { return 0; }
  virtual const char *arenaLoc() { return "-"; }  // "INTERNAL" / "PSRAM"
  virtual uint32_t allocMs() { return 0; }
  virtual int      ops() { return 0; }
  virtual uint32_t modelBytes() { return 0; }        // 实际加载的模型字节数
  virtual const char *modelSource() { return "-"; }  // "SD" / "内置flash"
  virtual const char *modelName() { return "-"; }    // 文件名
  virtual uint32_t modelCrc() { return 0; }          // 模型指纹（A/B 两套大小相同，靠它区分）
};

// ---------------------------------------------------------------- 颜色兜底
// 只用于联调 / 模型未上板时验证链路。比赛方案必须是 TflmInfer。
class ColorInfer : public Infer {
 public:
  bool begin() override { return true; }
  const char *name() override { return "color(fallback)"; }

  int run(const uint8_t *rgb, int w, int h, Det *out, int maxOut) override {
    // 极简做法：RGB 三个通道的对比度就够判红了 —— 蓝垫 B 明显大于 R，
    // 红垫 R 明显大于 B。这里不用 HSV，省掉 3 次浮点转换。
    int cnt = 0;
    long sumBx = 0, sumBy = 0, nBlue = 0;
    long sumRx = 0, sumRy = 0, nRed = 0;
    for (int y = 0; y < h; y += 2) {
      const uint8_t *row = rgb + (size_t)y * w * 3;
      for (int x = 0; x < w; x += 2) {
        int r = row[x * 3 + 0], g = row[x * 3 + 1], b = row[x * 3 + 2];
        if (b > r + 35 && b > 70) { sumBx += x; sumBy += y; nBlue++; }
        else if (r > b + 45 && r > 90) { sumRx += x; sumRy += y; nRed++; }
      }
    }
    int total = (w / 2) * (h / 2);
    // 用"质心 + 固定比例框"凑一个框出来，只为把链路跑通
    if (nBlue > total * 0.03 && cnt < maxOut) {
      int cx = sumBx / nBlue, cy = sumBy / nBlue;
      float half = sqrtf((float)nBlue) * 3.0f;
      out[cnt++] = {0, 0.90f,
                    (float)fmax(0, cx - half), (float)fmax(0, cy - half),
                    (float)fmin(w - 1, cx + half), (float)fmin(h - 1, cy + half)};
    }
    if (nRed > total * 0.03 && cnt < maxOut) {
      int cx = sumRx / nRed, cy = sumRy / nRed;
      float half = sqrtf((float)nRed) * 3.0f;
      out[cnt++] = {1, 0.90f,
                    (float)fmax(0, cx - half), (float)fmax(0, cy - half),
                    (float)fmin(w - 1, cx + half), (float)fmin(h - 1, cy + half)};
    }
    return cnt;
  }
};

// ---------------------------------------------------------------- letterbox 重采样
// ★ 2026-11-25 改：320×240 → 128×96 原来走**最近邻**（`sx = (int)(x / s)`，s=0.4），
//   等于"每 2.5 个源像素只留 1 个、其余 60% 直接扔掉"。小目标 / 大斜角纸片本来只有几
//   个像素宽，"抽一个留一个"会把低对比度的色差整片抽没 —— 这就是板端分数比 pc 端低
//   一截的独立原因之一（见 docs\\区域二_方案_v1.md 与 runs\\lit\\ 的对照实验）。
//   现在改成**面积加权（box）**：目标像素覆盖的源像素按重叠面积加权平均，
//   等价于 cv2.INTER_AREA。可分离实现，X/Y 各一张抽头表。
//
//   ★ 抽头索引必须是 int16_t：源图 320×240，索引最大 319/239，而 int8 只到 127。
//     第一版用 int8 装索引，溢出成负数 → 读到缓冲区前面 → 图像右半/下半全是噪声，
//     实测表现为「PC 预测 0.95、板端 0.00」（field_live 因为目标在画面上方反而没暴露）。
//   想退回最近邻做 A/B：编译期加 -DZONE2_LB_NEAREST。
#define LB_MAX_TAPS 6
static int16_t g_lbTapX[MODEL_INPUT][LB_MAX_TAPS];
static uint8_t g_lbWgtX[MODEL_INPUT][LB_MAX_TAPS];
static uint8_t g_lbCntX[MODEL_INPUT];
static int16_t g_lbSumX[MODEL_INPUT];
static int16_t g_lbTapY[MODEL_INPUT][LB_MAX_TAPS];
static uint8_t g_lbWgtY[MODEL_INPUT][LB_MAX_TAPS];
static uint8_t g_lbCntY[MODEL_INPUT];
static int16_t g_lbSumY[MODEL_INPUT];

// 建一轴的抽头表。返回抽头数上限（>0 表示可用），-1 表示这个比例不支持（走最近邻）。
static int lbBuildTaps(int srcN, int dstN, int16_t tap[][LB_MAX_TAPS],
                       uint8_t wgt[][LB_MAX_TAPS], uint8_t cnt[], int16_t wsum[]) {
  if (dstN <= 0 || dstN > MODEL_INPUT || srcN < dstN) return -1;   // 放大不支持
  const float r = (float)srcN / (float)dstN;
  const int nTaps = (int)ceilf(r) + 1;
  if (nTaps > LB_MAX_TAPS) return -1;                              // 比例太大，放弃
  for (int d = 0; d < dstN; ++d) {
    const float lo = (float)d * r;
    const float hi = (float)(d + 1) * r;
    int s0 = (int)floorf(lo);
    if (s0 < 0) s0 = 0;
    int s1 = (int)ceilf(hi);
    if (s1 > srcN) s1 = srcN;
    int n = 0, sum = 0;
    for (int s = s0; s < s1 && n < LB_MAX_TAPS; ++s) {
      const float a = fmaxf(lo, (float)s);
      const float b = fminf(hi, (float)(s + 1));
      const float ov = b - a;                       // 与目标像素的重叠长度
      if (ov <= 0.0f) continue;
      int w = (int)lroundf(ov * 256.0f / r);        // 归一化到 256 定标
      if (w < 1) w = 1;
      if (w > 255) w = 255;
      tap[d][n] = (int16_t)s;
      wgt[d][n] = (uint8_t)w;
      sum += w;
      ++n;
    }
    if (n == 0) return -1;
    cnt[d] = (uint8_t)n;
    wsum[d] = (int16_t)sum;
  }
  return nTaps;
}

// ---------------------------------------------------------------- 板端 YOLO
// 模型：weights\zone2_int8_full.tflite（由 pc\train_zone2.py 导出后，取
//       best_saved_model\best_full_integer_quant.tflite —— 那个才是全 int8；
//       目录里的 *_int8.tflite 是 fp32 进出的"动态范围量化"，TFLM 直接拒收）
//   - 输入 int8 [1,320,320,3]，量化 (scale=1/255, zp=-128) → 等价于 rgb-128
//   - 输出 int8 [1,6,2100]，行 = cx,cy,w,h,c0,c1（归一化到 320×320），
//     2100 = 40×40 + 20×20 + 10×10 三个 stride 的 anchor 数
//
// 预处理：QVGA 320×240 → 等比 letterbox 到 320×320（scale=1.0，上下各补 20...40 行灰边）
//        letterbox 参数记下来，出框后按同一套参数逆映射回 320×240。
// 后处理：在 int8 空间直接比阈值（省 2100 次反量化），贪心取最大分框 → 抑制同类
//        重叠 anchor（把它们的分数改写成 zp 就地抹掉）→ 循环取下一个，天然按置信度降序。
class TflmInfer : public Infer {
 public:
  const char *name() override { return "yolo(tflm+esp-nn)"; }
  uint32_t lastMs() override { return m_lastMs; }
  uint32_t arenaUsed() override { return m_arenaUsed; }
  uint32_t arenaSize() override { return m_arenaSize; }
  const char *arenaLoc() override { return m_arenaInternal ? "INTERNAL" : "PSRAM"; }
  uint32_t allocMs() override { return m_allocMs; }
  int      ops() override { return m_ops; }
  uint32_t parseMs() { return m_parseMs; }
  uint32_t modelBytes() override { return m_modelLen; }
  const char *modelSource() override { return m_source.c_str(); }
  const char *modelName() override { return m_modelName.c_str(); }
  uint32_t modelCrc() override { return m_modelCrc; }

  // 对外只有一个 begin()。内部先按"SD 优先、内置兜底"建解释器；
  // **万一 SD 那份模型在建解释器的任何一步失败**（schema 不对 / 张量类型不对 /
  //  输入形状不对 / arena 不够 / AllocateTensors 失败），就把它整份扔掉，
  // 用内置模型从头再来一次。这样"SD 上的文件半坏 / 放错模型"最坏只退化成内置模型，不崩。
  bool begin() override {
    if (beginInternal(true)) return true;
    if (!m_sdUsed) return false;                 // 本来就用的内置模型 → 真的没救
    Serial.println("[model] ⚠ SD 模型建解释器失败 → 完整退回内置模型重来一次");
    releaseInterpreter();
    releaseSdModel();
    return beginInternal(false);
  }

  // 内部实现（对外只用上面那个 begin()）
  bool beginInternal(bool allowSd) {
    // --- 0) 模型来源：SD 卡优先，找不到退回编进 flash 的内置模型 ---
    //     现场"两套模型换着用"就是靠这里：把 A 或 B 改名成 /zone2/model.tflite
    //     覆盖到 SD 卡上，重启即可，**不用重编译、不用重烧**。
    //     app 分区只有 5 MB，装不下两套 2.9 MB 的 int8 模型，所以只能从 SD 读。
    const uint8_t *modelData = zone2_model_tflite;
    uint32_t modelLen = zone2_model_tflite_len;
    m_source = "内置flash";
    m_modelName = "zone2_model_data.cpp";
    m_sdUsed = false;

#if SD_MODEL_SWAP
    if (allowSd && loadModelFromSd(&modelData, &modelLen)) {
      m_source = "SD";
      m_sdUsed = true;
    }
#endif

    // --- 1) 模型：内置的那份就在 flash 里被 XIP 读；SD 那份已经拷进 PSRAM ---
    uint32_t t0 = millis();
    m_model = tflite::GetModel(modelData);
    m_parseMs = millis() - t0;
    if (!m_model || m_model->version() != TFLITE_SCHEMA_VERSION) {
      Serial.printf("[model] 模型 schema 不对（%d != %d）→ %s\n",
                    m_model ? (int)m_model->version() : -1, TFLITE_SCHEMA_VERSION,
                    m_sdUsed ? "放弃这份 SD 模型" : "内置模型也不可用");
      return false;   // 若来源是 SD，外层 begin() 会自动换成内置模型重来一次
    }
    m_modelLen = modelLen;
    // 指纹：A 套和 B 套**大小完全相同**（2,897,904 B），日志里只有 CRC32 能证明
    // "现场真的换上了另一套"，光看大小是看不出来的。ROM 里有 CRC 表，2.9 MB 只要几十 ms。
    {
      uint32_t tc = millis();
      m_modelCrc = modelCrc32(modelData, modelLen);
      Serial.printf("[model] 来源=%s  文件名=%s  大小=%u B  crc32=0x%08X（%lums）\n",
                    m_source.c_str(), m_modelName.c_str(), (unsigned)m_modelLen,
                    (unsigned)m_modelCrc, (unsigned long)(millis() - tc));
    }

    // --- 2) 算子解析器：只注册这个模型真正用到的 16 个算子 ---
    //     （用 all_ops_resolver 会把几 MB 的算子全链进来，app 分区放不下）
    m_ops = 0;
    if (resolver.AddConv2D() != kTfLiteOk)                { Serial.println("[infer] +CONV_2D 失败"); return false; }
    if (resolver.AddDepthwiseConv2D() != kTfLiteOk)       { Serial.println("[infer] +DEPTHWISE_CONV_2D 失败"); return false; }
    if (resolver.AddAdd() != kTfLiteOk)                   { Serial.println("[infer] +ADD 失败"); return false; }
    if (resolver.AddMul() != kTfLiteOk)                   { Serial.println("[infer] +MUL 失败"); return false; }
    if (resolver.AddSub() != kTfLiteOk)                   { Serial.println("[infer] +SUB 失败"); return false; }
    if (resolver.AddLogistic() != kTfLiteOk)              { Serial.println("[infer] +LOGISTIC 失败"); return false; }
    if (resolver.AddSoftmax() != kTfLiteOk)               { Serial.println("[infer] +SOFTMAX 失败"); return false; }
    if (resolver.AddMaxPool2D() != kTfLiteOk)             { Serial.println("[infer] +MAX_POOL_2D 失败"); return false; }
    if (resolver.AddReshape() != kTfLiteOk)               { Serial.println("[infer] +RESHAPE 失败"); return false; }
    if (resolver.AddConcatenation() != kTfLiteOk)         { Serial.println("[infer] +CONCATENATION 失败"); return false; }
    if (resolver.AddStridedSlice() != kTfLiteOk)          { Serial.println("[infer] +STRIDED_SLICE 失败"); return false; }
    if (resolver.AddPad() != kTfLiteOk)                   { Serial.println("[infer] +PAD 失败"); return false; }
    if (resolver.AddTranspose() != kTfLiteOk)             { Serial.println("[infer] +TRANSPOSE 失败"); return false; }
    if (resolver.AddBatchMatMul() != kTfLiteOk)           { Serial.println("[infer] +BATCH_MATMUL 失败"); return false; }
    if (resolver.AddResizeNearestNeighbor() != kTfLiteOk) { Serial.println("[infer] +RESIZE_NEAREST_NEIGHBOR 失败"); return false; }
    if (resolver.AddQuantize() != kTfLiteOk)              { Serial.println("[infer] +QUANTIZE 失败"); return false; }
    // SPLIT 是 pc\export_int8_tflm.py 打开 disable_group_convolution 之后才出现的
    //（分组卷积被拆成 64 个普通 conv + split），不注册会 "Didn't find op"
    if (resolver.AddSplit() != kTfLiteOk)                 { Serial.println("[infer] +SPLIT 失败"); return false; }
    m_ops = 17;

    // --- 3) tensor arena：内部 SRAM 优先，装不下才退回 PSRAM ---
    //     为什么不能"从小往大试"见上面 ZONE2_ARENA_BYTES 的注释（会 abort 重启）。
    //     两种模式：
    //       ZONE2_ARENA_BYTES == 0 → 试算：给 PSRAM 一大块，成功即打印 arena_used
    //       ZONE2_ARENA_BYTES >  0 → 正式：按这个字节数选址（内部 SRAM 优先）
    {
      const size_t inFree    = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
      const size_t inLargest = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
      Serial.printf("[infer] arena 选址开始：internal free=%u KB largest=%u KB  psram free=%u KB\n",
                    (unsigned)(inFree / 1024), (unsigned)(inLargest / 1024),
                    (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024));

      // 面积比估算（锚点就是 320 那份实测值；只用来做合理性检查/日志）
      const size_t est = (size_t)((double)ARENA_ANCHOR_320_USED *
                                  (double)MODEL_INPUT * (double)MODEL_INPUT / (320.0 * 320.0));

      size_t want;
      bool wantInternal = false;
      if (ZONE2_ARENA_BYTES == 0) {
        want = est * ARENA_PROBE_FACTOR;
        Serial.printf("[infer] 试算模式：面积比估算 arena≈%u B，先给 %u B PSRAM 拿实测值\n",
                      (unsigned)est, (unsigned)want);
      } else {
        want = (size_t)ZONE2_ARENA_BYTES;
        wantInternal = (want <= inLargest) && (inFree >= want + ARENA_INTERNAL_FLOOR);
        Serial.printf("[infer] 正式模式：arena 指定 %u B（面积比估算 %u B）→ 内部 SRAM %s\n",
                      (unsigned)want, (unsigned)est,
                      wantInternal ? "装得下，先试内部" : "装不下，用 PSRAM");
      }

      const int nTry = wantInternal ? 2 : 1;
      for (int i = 0; i < nTry && !m_interp; ++i) {
        const bool internal = wantInternal && (i == 0);
        const uint32_t caps = internal ? (MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) : MALLOC_CAP_SPIRAM;
        uint8_t *buf = (uint8_t *)heap_caps_aligned_alloc(16, want, caps);
        if (!buf) {
          Serial.printf("[infer] arena %u B 在 %s 申请失败（连续块不够）\n",
                        (unsigned)want, internal ? "内部 SRAM" : "PSRAM");
          continue;
        }
        tflite::MicroInterpreter *ip =
            new tflite::MicroInterpreter(m_model, resolver, buf, want, nullptr, &g_prof);
        uint32_t ta = millis();
        TfLiteStatus st = ip->AllocateTensors();
        if (st == kTfLiteOk) {
          m_arena = buf; m_interp = ip; m_arenaSize = want;
          m_arenaUsed = (uint32_t)ip->arena_used_bytes();
          m_allocMs = millis() - ta;
          m_arenaInternal = internal;
          Serial.printf("[infer] arena 选中 %s  给了 %u B，实测需要 %u B（AllocateTensors %lums）\n",
                        internal ? "内部 SRAM" : "PSRAM", (unsigned)want,
                        (unsigned)m_arenaUsed, (unsigned long)m_allocMs);
          break;
        }
        Serial.printf("[infer] arena %u B 在 %s 上 AllocateTensors 失败（status=%d）\n",
                      (unsigned)want, internal ? "内部 SRAM" : "PSRAM", (int)st);
        delete ip;
        heap_caps_free(buf);
      }
      if (!m_interp) {
        Serial.printf("[infer] arena %u B 放不下（内部 SRAM + PSRAM 都试过）\n", (unsigned)want);
        return false;
      }
      if (ZONE2_ARENA_BYTES == 0) {
        // 试算模式：把"下一版固件该填什么数"直接打出来，省得再算
        Serial.printf("[infer] >>> 实测需要 %u B；内部 SRAM largest=%u KB free=%u KB → %s\n",
                      (unsigned)m_arenaUsed, (unsigned)(inLargest / 1024), (unsigned)(inFree / 1024),
                      ((m_arenaUsed + 4096 <= inLargest) &&
                       (inFree >= m_arenaUsed + 4096 + ARENA_INTERNAL_FLOOR))
                          ? "装得下，把 ZONE2_ARENA_BYTES 设成它（+4096）再烧一次"
                          : "装不下，只能留在 PSRAM");
      }
    }

    // --- 4) 记下输入输出的量化参数和形状 ---
    m_in  = m_interp->input(0);
    m_out = m_interp->output(0);
    if (!m_in || !m_out) { Serial.println("[infer] 取不到输入/输出张量"); return false; }
    if (m_in->type != kTfLiteInt8 || m_out->type != kTfLiteInt8) {
      Serial.printf("[infer] 模型不是全 int8（in=%d out=%d）→ TFLM 跑不了混合模型\n",
                    (int)m_in->type, (int)m_out->type);
      return false;
    }
    if (m_in->dims->size != 4 || m_in->dims->data[1] != MODEL_INPUT ||
        m_in->dims->data[2] != MODEL_INPUT || m_in->dims->data[3] != 3) {
      Serial.printf("[infer] 输入形状 [1,%d,%d,%d] 和编译期 MODEL_INPUT=%d 不一致"
                    "（build_opt.h 的 -DZONE2_INPUT 要和模型对得上）\n",
                    (int)m_in->dims->data[1], (int)m_in->dims->data[2],
                    (int)m_in->dims->data[3], MODEL_INPUT);
      return false;
    }
    if (m_out->dims->size != 3) { Serial.println("[infer] 输出形状异常"); return false; }
    // 本项目 YOLO 的输出是 [1,6,N]（cx,cy,w,h + 两类分数）。decode() 里写死了 6 行，
    // 所以**必须**在这里挡住别的模型：现场往 SD 上放错文件时，宁可退内置模型，
    // 也不能让 decode() 按 6 行去越界读 int8 数据。
    if (m_out->dims->data[1] != 6) {
      Serial.printf("[model] 输出是 [1,%d,%d]，不是本项目的 [1,6,N]（放错模型了？）→ 不可用\n",
                    (int)m_out->dims->data[1], (int)m_out->dims->data[2]);
      return false;
    }
    m_rows    = m_out->dims->data[1];        // 6 = cx,cy,w,h + 两类分数
    m_anchors = m_out->dims->data[2];        // 2100
    m_inScale  = m_in->params.scale;
    m_inZp     = m_in->params.zero_point;
    m_outScale = m_out->params.scale;
    m_outZp    = m_out->params.zero_point;

    // 预处理查表：raw 0..255 → 量化后的 int8
    for (int v = 0; v < 256; ++v) {
      int q = (int)lroundf((v / 255.0f) / m_inScale) + m_inZp;
      if (q < -128) q = -128; else if (q > 127) q = 127;
      m_lut[v] = (int8_t)q;
    }
    m_padQ = m_lut[114];                     // letterbox 灰边（ultralytics 用 114）

    Serial.printf("[infer] yolo ready model=%u B src=%s crc=0x%08X parse=%lums alloc=%lums "
                  "arena=%u/%u B(%s) "
                  "in=int8[1,%d,%d,3] in_q=(%.6f,%d) out=int8[1,%d,%d] out_q=(%.6f,%d) ops=%d\n",
                  (unsigned)m_modelLen, m_source.c_str(), (unsigned)m_modelCrc,
                  (unsigned long)m_parseMs,
                  (unsigned long)m_allocMs, (unsigned)m_arenaUsed, (unsigned)m_arenaSize,
                  arenaLoc(),
                  MODEL_INPUT, MODEL_INPUT, m_inScale, m_inZp,
                  (int)m_rows, (int)m_anchors, m_outScale, m_outZp, m_ops);
    return true;
  }

  int run(const uint8_t *rgb, int w, int h, Det *out, int maxOut) override {
    if (!m_interp) return 0;
    m_srcW = w; m_srcH = h;
    uint32_t t0 = millis();

    // ---- 预处理：等比 letterbox 到 320×320，直接写进解释器的输入张量 ----
    // 320×240 → 320×320 时 scale 正好 = 1.0，所以下面是"整行拷贝 + 上下补灰边"，
    // 一个像素都不用插值；只有换 FRAME_SIZE 时才会走通用缩放分支。
    float s = fminf((float)MODEL_INPUT / (float)w, (float)MODEL_INPUT / (float)h);
    int nw = (int)lroundf(w * s), nh = (int)lroundf(h * s);
    int ox = (MODEL_INPUT - nw) / 2, oy = (MODEL_INPUT - nh) / 2;
    m_lbS = s; m_lbOx = ox; m_lbOy = oy;

    int8_t *dst = m_in->data.int8;
    memset(dst, m_padQ, (size_t)MODEL_INPUT * MODEL_INPUT * 3);
    int8_t *lut = m_lut;
    if (nw == w && nh == h) {
      for (int y = 0; y < h; ++y) {
        const uint8_t *srow = rgb + (size_t)y * w * 3;
        int8_t *drow = dst + ((size_t)(y + oy) * MODEL_INPUT + ox) * 3;
        const int n = w * 3;
        for (int i = 0; i < n; ++i) drow[i] = lut[srow[i]];
      }
    } else if (
#ifndef ZONE2_LB_NEAREST
        nw < w && nh < h &&
        lbBuildTaps(w, nw, g_lbTapX, g_lbWgtX, g_lbCntX, g_lbSumX) > 0 &&
        lbBuildTaps(h, nh, g_lbTapY, g_lbWgtY, g_lbCntY, g_lbSumY) > 0
#else
        false
#endif
    ) {
      // ---- 面积加权（box）下采样：等价 cv2.INTER_AREA ----
      // 累加器上限 = 255 ×(256×256) = 16.7M，uint32 装得下
      for (int y = 0; y < nh; ++y) {
        int8_t *drow = dst + ((size_t)(y + oy) * MODEL_INPUT + ox) * 3;
        const int ny = g_lbCntY[y];
        const uint32_t sy = (uint32_t)g_lbSumY[y];
        for (int x = 0; x < nw; ++x) {
          const int nx = g_lbCntX[x];
          uint32_t a0 = 0, a1 = 0, a2 = 0;
          for (int ty = 0; ty < ny; ++ty) {
            const uint8_t *srow = rgb + (size_t)g_lbTapY[y][ty] * w * 3;
            const uint32_t wy = (uint32_t)g_lbWgtY[y][ty];
            for (int tx = 0; tx < nx; ++tx) {
              const uint8_t *p = srow + (size_t)g_lbTapX[x][tx] * 3;
              const uint32_t ww = wy * (uint32_t)g_lbWgtX[x][tx];
              a0 += (uint32_t)p[0] * ww;
              a1 += (uint32_t)p[1] * ww;
              a2 += (uint32_t)p[2] * ww;
            }
          }
          const uint32_t tot = sy * (uint32_t)g_lbSumX[x];
          drow[x * 3 + 0] = lut[(uint8_t)((a0 + tot / 2) / tot)];
          drow[x * 3 + 1] = lut[(uint8_t)((a1 + tot / 2) / tot)];
          drow[x * 3 + 2] = lut[(uint8_t)((a2 + tot / 2) / tot)];
        }
      }
    } else {   // 兜底：最近邻（放大 / 极端比例 / -DZONE2_LB_NEAREST 时才走到）
      for (int y = 0; y < nh; ++y) {
        int sy = (int)(y / s); if (sy >= h) sy = h - 1;
        const uint8_t *srow = rgb + (size_t)sy * w * 3;
        int8_t *drow = dst + ((size_t)(y + oy) * MODEL_INPUT + ox) * 3;
        for (int x = 0; x < nw; ++x) {
          int sx = (int)(x / s); if (sx >= w) sx = w - 1;
          drow[x * 3 + 0] = lut[srow[sx * 3 + 0]];
          drow[x * 3 + 1] = lut[srow[sx * 3 + 1]];
          drow[x * 3 + 2] = lut[srow[sx * 3 + 2]];
        }
      }
    }
    uint32_t tPre = millis() - t0;

    // ---- 推理 ----
    uint32_t ti = millis();
    TfLiteStatus st = m_interp->Invoke();
    uint32_t tInf = millis() - ti;
    if (st != kTfLiteOk) { Serial.println("[infer] Invoke 失败"); m_lastMs = tInf; return 0; }

    // ---- 后处理：阈值 + 贪心 NMS ----
    int n = decode(out, maxOut);
    m_lastMs = millis() - t0;
    if (m_firstRun) {
      m_firstRun = false;
      Serial.printf("[infer] 首次推理 pre=%lums invoke=%lums post=%lums total=%lums dets=%d\n",
                    (unsigned long)tPre, (unsigned long)tInf,
                    (unsigned long)(m_lastMs - tPre - tInf), (unsigned long)m_lastMs, n);
    }
    return n;
  }

  // 诊断用：填一个固定测试图跑一次 Invoke，按算子聚合耗时（命令 b）
  void bench() {
    if (!m_interp) { Serial.println("[bench] 没有解释器"); return; }
    int8_t *d = m_in->data.int8;
    for (int i = 0; i < MODEL_INPUT * MODEL_INPUT * 3; ++i)
      d[i] = (int8_t)((i * 37) & 0x7f);          // 非平凡的灰阶图，只为测时间
    g_prof.reset();
    uint32_t t0 = millis();
    TfLiteStatus st = m_interp->Invoke();
    uint32_t ms = millis() - t0;
    Serial.printf("[bench] invoke=%lums events=%d status=%d\n",
                  (unsigned long)ms, g_prof.n, (int)st);

    struct Agg { const char *t; uint32_t us; int n; };
    Agg agg[24];
    int na = 0;
    for (int i = 0; i < g_prof.n; ++i) {
      int k = -1;
      for (int j = 0; j < na; ++j) if (agg[j].t == g_prof.tag[i]) { k = j; break; }
      if (k < 0) {
        if (na >= 24) continue;
        k = na++; agg[k].t = g_prof.tag[i]; agg[k].us = 0; agg[k].n = 0;
      }
      agg[k].us += g_prof.du[i]; agg[k].n++;
    }
    for (int i = 0; i < na; ++i)
      for (int j = i + 1; j < na; ++j)
        if (agg[j].us > agg[i].us) { Agg tmp = agg[i]; agg[i] = agg[j]; agg[j] = tmp; }
    for (int i = 0; i < na && i < 12; ++i)
      Serial.printf("[op] %-24s n=%3d total=%7lums avg=%6lums\n", agg[i].t, agg[i].n,
                    (unsigned long)(agg[i].us / 1000),
                    (unsigned long)(agg[i].us / 1000 / (agg[i].n ? agg[i].n : 1)));
  }

 private:
  // ---- SD 卡加载模型：/zone2/model.tflite → PSRAM ----
  //     为什么要拷进 PSRAM 而不是"边读边用"：TFLM 把 flatbuffer 当只读内存直接索引，
  //     需要一个连续、稳定的地址；SD 卡的 File 接口不能随机访问。
  //     2.9 MB 在 8 MB PSRAM 里放得下（arena 还要 0.5 MB）。拷完就把文件关掉。
  //
  // ★ 安全设计（现场换模型的唯一通道，坏文件绝不能把板子带走）：
  //   下面**每一条** return false 之前都把已经申请的资源释放干净，并且把"哪一步、
  //   为什么失败"打在日志里；调用方（beginInternal）见到 false 就用内置模型，
  //   外层 begin() 还兜一层"SD 那份建解释器失败 → 换成内置整份重来"。
  //   所以最坏情况 = 用内置模型，绝不会半途崩。
  bool loadModelFromSd(const uint8_t **outData, uint32_t *outLen) {
    uint32_t t0 = millis();
    // 1 线模式（实测可用）：CLK=39 / CMD=38 / D0=40，**必须显式 setPins**（见 §1 注释）
    if (!sdMount(false)) {
      Serial.printf("[model] SD 不可用（阶段 %d：%s）→ 用内置模型\n",
                    g_sdFailAt, sdFailName(g_sdFailAt));
      return false;
    }
    File f = SD_MMC.open(SD_MODEL_PATH, FILE_READ);
    if (!f) {
      Serial.printf("[model] SD 已挂载，但打不开 %s（文件不存在？）→ 用内置模型\n", SD_MODEL_PATH);
      return false;
    }
    const size_t n = (size_t)f.size();
    if (n < 1024 || n > (size_t)SD_MODEL_MAX_BYTES) {
      Serial.printf("[model] %s 大小 %u B 不合理（允许 1 KB ~ %u B）→ 用内置模型\n",
                    SD_MODEL_PATH, (unsigned)n, (unsigned)SD_MODEL_MAX_BYTES);
      f.close();
      return false;
    }
    uint8_t *buf = (uint8_t *)heap_caps_aligned_alloc(16, n, MALLOC_CAP_SPIRAM);
    if (!buf) {
      Serial.printf("[model] PSRAM 申请 %u B 失败（psram_free=%u KB）→ 用内置模型\n",
                    (unsigned)n, (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024));
      f.close();
      return false;
    }
    // 循环读到满：FAT 层的 read() 允许短读（返回 < 请求长度是正常的），
    // 单次 read 读不满就判失败会误伤好卡；只有真的读不动（返回 0）才算失败。
    size_t got = 0;
    uint32_t tr = millis();
    while (got < n) {
      size_t r = f.read(buf + got, n - got);
      if (r == 0) break;
      got += r;
    }
    const uint32_t readMs = millis() - tr;
    f.close();
    if (got != n) {
      Serial.printf("[model] 只读到 %u/%u B（%u ms）→ 用内置模型\n",
                    (unsigned)got, (unsigned)n, (unsigned)readMs);
      heap_caps_free(buf);
      return false;
    }
    // flatbuffer 魔数在偏移 4..8
    if (memcmp(buf + 4, "TFL3", 4) != 0) {
      Serial.printf("[model] %s 不是 tflite：偏移 4 的 4 字节 = %02X %02X %02X %02X"
                    "（应为 \"TFL3\"）→ 用内置模型\n",
                    SD_MODEL_PATH, buf[4], buf[5], buf[6], buf[7]);
      heap_caps_free(buf);
      return false;
    }
    m_sdModelBuf = buf;
    m_modelName = SD_MODEL_PATH;
    *outData = buf;
    *outLen = (uint32_t)n;
    Serial.printf("[model] 从 SD 读到 %u B（读 %u ms，%.2f MB/s；总计 %lu ms）\n",
                  (unsigned)n, (unsigned)readMs,
                  readMs ? (float)n / 1048576.0f * 1000.0f / (float)readMs : 0.0f,
                  (unsigned long)(millis() - t0));
    return true;
  }

  // 释放解释器 + arena（换模型重来时用；幂等）
  void releaseInterpreter() {
    if (m_interp) { delete m_interp; m_interp = nullptr; }
    if (m_arena)  { heap_caps_free(m_arena); m_arena = nullptr; }
    m_arenaUsed = 0;
    m_arenaSize = 0;
    m_allocMs   = 0;
    m_model     = nullptr;
    m_in = nullptr;
    m_out = nullptr;
  }

  // 释放 SD 那份模型缓冲（只在"要放弃 SD 模型"时调；正常跑起来后它要一直被 TFLM 索引）
  void releaseSdModel() {
    if (m_sdModelBuf) { heap_caps_free(m_sdModelBuf); m_sdModelBuf = nullptr; }
    m_sdUsed = false;
  }

  //   row 0..3 = cx,cy,w,h（归一化到 320×320 网络输入，不是像素！）
  //   row 4,5  = 两类分数，模型里已经过 sigmoid/softmax，是概率
  // 贪心 NMS：每次取当前最高分 anchor，把同类里 IoU 超阈的分数**就地**改写成 zp
  //          抹掉，于是下一次扫描自然取到第二高 —— 不需要排序、不需要候选数组。
  int decode(Det *out, int maxOut) {
    int8_t *o = m_out->data.int8;
    const int S = (int)m_anchors;
    // 在 int8 域里直接比阈值：量化值是单调的，省掉 2100 次反量化
    // ★ 按类分开：蓝类用 CONF_MIN_BLUE（0.35），红类仍用 CONF_MIN（0.45）。
    //   实测依据（docs\硬负样本重训报告.md §7）：近中性的灰蓝垫在 int8 上只有 0.35~0.65，
    //   用 0.45 会把整块蓝垫丢掉；而红类只是显示用、放宽它只会多出假阳性，所以不放宽。
    int thrQBlue = (int)ceilf(CONF_MIN_BLUE / m_outScale) + m_outZp;
    if (thrQBlue < -128) thrQBlue = -128; else if (thrQBlue > 127) thrQBlue = 127;
    int thrQRed = (int)ceilf(CONF_MIN / m_outScale) + m_outZp;
    if (thrQRed < -128) thrQRed = -128; else if (thrQRed > 127) thrQRed = 127;
    const int8_t *sc0 = o + 4 * S, *sc1 = o + 5 * S;
    const int8_t zp = (int8_t)m_outZp;

    int cnt = 0;
    while (cnt < maxOut) {
      // ---- 找当前最高分（两类一起找，但各自过自己的门）----
      int bi = -1, bq = -128, bcls = 0;
      for (int i = 0; i < S; ++i) {
        int q0 = sc0[i], q1 = sc1[i];
        if (q0 >= thrQBlue && q0 > bq) { bq = q0; bi = i; bcls = 0; }
        if (q1 >= thrQRed && q1 > bq) { bq = q1; bi = i; bcls = 1; }
      }
      if (bi < 0) break;

      // ---- 反量化成 320×320 网络坐标（letterbox 空间）----
      float nx = ((o[0 * S + bi] - m_outZp) * m_outScale) * MODEL_INPUT;
      float ny = ((o[1 * S + bi] - m_outZp) * m_outScale) * MODEL_INPUT;
      float nw = ((o[2 * S + bi] - m_outZp) * m_outScale) * MODEL_INPUT;
      float nh = ((o[3 * S + bi] - m_outZp) * m_outScale) * MODEL_INPUT;
      float nx0 = nx - nw * 0.5f, ny0 = ny - nh * 0.5f;
      float nx1 = nx + nw * 0.5f, ny1 = ny + nh * 0.5f;

      // ---- 同类抑制（在 letterbox 坐标里算 IoU，跟坐标映射无关）----
      //   sc 是"被选中那一类"的分数行，所以这里用该类自己的门
      const int thrQSel = (bcls == 0) ? thrQBlue : thrQRed;
      int8_t *sc = o + (4 + bcls) * S;
      for (int j = 0; j < S; ++j) {
        if (j == bi || sc[j] < thrQSel) continue;
        float jx = ((o[0 * S + j] - m_outZp) * m_outScale) * MODEL_INPUT;
        float jy = ((o[1 * S + j] - m_outZp) * m_outScale) * MODEL_INPUT;
        float jw = ((o[2 * S + j] - m_outZp) * m_outScale) * MODEL_INPUT;
        float jh = ((o[3 * S + j] - m_outZp) * m_outScale) * MODEL_INPUT;
        if (iou(nx0, ny0, nx1, ny1, jx - jw * 0.5f, jy - jh * 0.5f,
                jx + jw * 0.5f, jy + jh * 0.5f) > NMS_IOU)
          sc[j] = zp;
      }
      sc[bi] = zp;              // 抹掉自己，避免同一 anchor 被反复选中

      // ---- 逆 letterbox 映射回采集分辨率，并夹到图像范围内 ----
      float x0 = (nx0 - m_lbOx) / m_lbS, y0 = (ny0 - m_lbOy) / m_lbS;
      float x1 = (nx1 - m_lbOx) / m_lbS, y1 = (ny1 - m_lbOy) / m_lbS;
      if (x1 <= 0 || y1 <= 0 || x0 >= m_srcW || y0 >= m_srcH) continue;  // 落在灰边里
      if (x0 < 0) x0 = 0;
      if (y0 < 0) y0 = 0;
      if (x1 > m_srcW - 1) x1 = m_srcW - 1;
      if (y1 > m_srcH - 1) y1 = m_srcH - 1;
      if (x1 - x0 < 1.0f || y1 - y0 < 1.0f) continue;                    // 压没了

      out[cnt].cls  = bcls;
      out[cnt].conf = (bq - m_outZp) * m_outScale;
      out[cnt].x0 = x0; out[cnt].y0 = y0;
      out[cnt].x1 = x1; out[cnt].y1 = y1;
      ++cnt;
    }
    return cnt;
  }

  static float iou(float ax0, float ay0, float ax1, float ay1,
                   float bx0, float by0, float bx1, float by1) {
    float ix0 = fmaxf(ax0, bx0), iy0 = fmaxf(ay0, by0);
    float ix1 = fminf(ax1, bx1), iy1 = fminf(ay1, by1);
    float iw = ix1 - ix0, ih = iy1 - iy0;
    if (iw <= 0 || ih <= 0) return 0.0f;
    float inter = iw * ih;
    float ua = (ax1 - ax0) * (ay1 - ay0) + (bx1 - bx0) * (by1 - by0) - inter;
    return ua > 0 ? inter / ua : 0.0f;
  }

  tflite::MicroMutableOpResolver<18> resolver;
  const tflite::Model *m_model = nullptr;
  tflite::MicroInterpreter *m_interp = nullptr;
  TfLiteTensor *m_in = nullptr, *m_out = nullptr;
  uint8_t *m_arena = nullptr;
  bool     m_arenaInternal = false;      // true = arena 在内部 SRAM（快），false = PSRAM
  uint32_t m_arenaSize = 0, m_arenaUsed = 0, m_allocMs = 0, m_parseMs = 0, m_lastMs = 0;
  int      m_ops = 0, m_rows = 0, m_anchors = 0;
  float    m_inScale = 0, m_outScale = 0;
  int      m_inZp = 0, m_outZp = 0;
  int8_t   m_lut[256];
  int8_t   m_padQ = 0;
  float    m_lbS = 1.0f;
  int      m_lbOx = 0, m_lbOy = 0;
  int      m_srcW = 320, m_srcH = 240;
  bool     m_firstRun = true;
  // ---- SD 模型加载相关 ----
  String   m_source = "内置flash";        // "SD" / "内置flash"
  String   m_modelName = "zone2_model_data.cpp";
  uint32_t m_modelLen = 0;
  uint32_t m_modelCrc = 0;                // 模型指纹（= PC 侧 zlib.crc32）
  bool     m_sdUsed = false;              // 本次 begin 用的模型是否来自 SD
  uint8_t *m_sdModelBuf = nullptr;        // PSRAM 里的 SD 模型（跑起来后不释放，TFLM 直接索引）
};

// =====================================================================
// 3. 全局状态
// =====================================================================
Infer *g_infer = nullptr;
TflmInfer g_tflm;               // 板端 YOLO 实例（setup 里 begin()）
bool   g_camOk = false;
File   g_logFh, g_cmdFh, g_ackFh, g_recFh;   // ack_*.jsonl 和 run_/cmd_ 同一轮（§5.1.1）
// $ACK 证据：cmdTask(core 0) 发完 E 帧置位 → 主循环 flush
// （文件句柄只由主循环碰：SD/LittleFS 并发写会写坏，见 §6）
volatile bool g_ackFlushReq = false;
bool   g_evidenceOpen = false;
int    g_runIndex = 0;
int    g_frameSeq = 0;
int    g_savedFrames = 0;
bool   g_running = false;
bool   g_finished = false;
bool   g_verboseDet = false;

// 决策状态
int    g_lastCmd = 0;           // 0=F 1=L 2=R 3=S（只用于日志/证据，真正发的是两段计划）
int    g_lastArg = 0;
// 进入判定：g_enterT0 是"进入判定第一次成立"的时间戳（毫秒）。
// 用时间戳而不是帧数，因为帧率会变（换输入尺寸/落盘开销都会变）。
uint32_t g_enterT0 = 0;
bool   g_stopping = false;      // 一旦成立过就再也不恢复行驶（开环漂移不可逆）
uint32_t g_lastSeenMs = 0;      // 上一次看见蓝区的时间（判断"丢了多久"）
uint32_t g_lastDecMs = 0;       // 上一次真推理的时间（算决策周期）
// 最近一次决策（跳帧期间沿用，供 [run] 打印与落盘）
Decision g_dec = {};

// 最近一次真推理的结果（跳帧期间沿用）
Det    g_lastDets[MAX_DET];
int    g_lastN = 0;
uint32_t g_lastInferMs = 0;
uint32_t g_inferCount = 0;

uint8_t *g_rgb = nullptr;       // 采集分辨率的 RGB 缓冲（PSRAM）
size_t   g_rgbBytes = 0;
uint8_t *g_upBuf = nullptr;     // 串口喂图接收缓冲（PSRAM）

// =====================================================================
// 4. 摄像头
// =====================================================================
bool cameraBegin() {
  camera_config_t c;
  // ★ 根因修复（2026 复现确认）：camera_config_t 结尾的 jpeg_buffer_size 和
  //   sccb_i2c_port 两个字段必须显式初始化，否则是栈上的随机值。
  //   实测 cameraBegin() 里没清零时 jpeg_buffer_size = 43（垃圾值），驱动就按
  //   43 字节去申请 JPEG 帧缓冲，而 QVGA 一帧约 4000 字节 → 每帧都写不下 →
  //   "cam_hal: FB-OVF" 以帧率刷屏、esp_camera_fb_get() 永远返回 NULL，
  //   但 esp_camera_init() 仍返回 OK、PID 和 framesize 也都正常，极难定位。
  //   fps_test 里 c 是 setup() 的局部变量、栈上恰好是 0，所以一直没暴露。
  memset(&c, 0, sizeof(c));
  c.sccb_i2c_port    = -1;    // 用 pin_sccb_sda/scl 新建 I2C
  c.jpeg_buffer_size = 0;     // 0 = 用驱动默认尺寸，绝不靠栈上恰好是 0
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer   = LEDC_TIMER_0;
  c.pin_pwdn     = CAM_PIN_PWDN;
  c.pin_reset    = CAM_PIN_RESET;
  c.pin_xclk     = CAM_PIN_XCLK;
  c.pin_sccb_sda = CAM_PIN_SIOD;
  c.pin_sccb_scl = CAM_PIN_SIOC;
  c.pin_d7 = CAM_PIN_D7; c.pin_d6 = CAM_PIN_D6; c.pin_d5 = CAM_PIN_D5;
  c.pin_d4 = CAM_PIN_D4; c.pin_d3 = CAM_PIN_D3; c.pin_d2 = CAM_PIN_D2;
  c.pin_d1 = CAM_PIN_D1; c.pin_d0 = CAM_PIN_D0;
  c.pin_vsync = CAM_PIN_VSYNC; c.pin_href = CAM_PIN_HREF; c.pin_pclk = CAM_PIN_PCLK;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size   = FRAME_SIZE;
  c.jpeg_quality = JPEG_QUALITY;
  c.fb_count     = 2;
  c.fb_location  = CAMERA_FB_IN_PSRAM;
  // GRAB_LATEST 在"消费得慢"时会连续 FB-OVF；WHEN_EMPTY 让驱动等我们取走
  c.grab_mode    = CAMERA_GRAB_WHEN_EMPTY;

  esp_err_t err = esp_camera_init(&c);
  if (err != ESP_OK) {
    Serial.printf("[cam] 初始化失败 0x%x\n", (unsigned)err);
    return false;
  }
  sensor_t *s = esp_camera_sensor_get();
  // 【实测修正】OV3660 在本板上的画面是左右镜像的（2026-11-24 用规则图对照确认：
  //   实际红区在左/蓝区在右，摄像头输出却是蓝左红右）。镜像会让 L/R 判断全反，
  //   必须在这里纠正。上下方向正确，不要开 vflip。
  s->set_hmirror(s, 1);
  s->set_vflip(s, 0);
  Serial.printf("[cam] 传感器 PID=0x%02x  framesize=%d\n", s->id.PID, (int)s->status.framesize);
  return true;
}

// =====================================================================
// 5. UART → STM32（独立任务，10 Hz）
//    为什么单独开任务：单帧推理要 ~1 秒，主循环在那 1 秒里完全停住；如果指令
//    还在主循环里发，STM32 会因为"300ms 没收到合法帧"而停车 —— 每次推理都停车，
//    车根本走不起来。把发送放到 core 0 的独立任务里，主循环卡多久都不影响 10 Hz。
// =====================================================================
// 协议 v1.1 §2：五个命令 F/L/R/S/E。**编号约定不能动**：
//   0=F 1=L 2=R 3=S 4=E
// c==3 的判断在全文件里有十几处（segSet(0,3,...)、c==3 → arg 归零、cmdTask 的
// 静止分支……），所以 3 必须继续是 S；E 只能新增到 4，且依旧走 default→"S" 的兜底，
// 这样任何"意料之外的编号"仍然安全地当成停车。
const char *cmdName(int c) {
  switch (c) {
    case 0: return "F";
    case 1: return "L";
    case 2: return "R";
    case CMD_B: return "B";      // 倒车（电控已实现：fwd = -arg）
    case CMD_E: return "E";      // 结束帧
    default:    return "S";      // 3 以及任何意外值都当停车（安全兜底）
  }
}

volatile int      g_txCmd = 3;          // 3=S：上电先停车
volatile int      g_txArg = 0;
volatile uint32_t g_runStartMs = 0;
volatile uint32_t g_cmdSent = 0;

// ---- 两段计划（"小步修正"的执行机构）----
// 主循环每次决策只写这两个段 + 起始时刻，10 Hz 任务按时序自己走：
//   段0（转向/直行，turnMs 或 runMs）→ 段1（直行）→ 剩下的时间一律 S
// 这样即使主循环卡在 2.1 秒的推理里，"转一小下就回直行"仍然精确执行。
// ★ 2026-12：段数从 2 扩到 3 —— mode 3 的"直角侧移"需要 转90° → 走Δx → 转回90°。
//   mode 1 / mode 2 只写 seg[0]/seg[1]，行为一个字没变；seg[2].ms 默认 0。
struct Seg { int8_t cmd; int8_t arg; uint32_t ms; };
volatile Seg      g_seg[3];
volatile uint32_t g_segT0 = 0;
float             g_cycleMs = CYCLE_MS_INIT;   // 决策周期（实测平滑值）

void segSet(int i, int cmd, int arg, uint32_t ms) {
  g_seg[i].cmd = (int8_t)cmd;
  g_seg[i].arg = (int8_t)arg;
  g_seg[i].ms  = ms;
}

// 发送记录：任务写、主循环读后落盘（LittleFS 只由主循环碰，避免并发写坏文件）
struct CmdRec { uint16_t seq; uint8_t cmd; uint8_t arg; uint32_t tMs; };
// 环形缓冲要能覆盖"主循环被推理卡住"的那段时间：离散模式的 S_INFER 有 1.9~2.1 s，
// 10 Hz 就是 ~21 条，16 条会在落盘前被覆盖 → cmd_*.jsonl 缺行。64 条 ≈ 6.4 s 足够。
#define CMD_RING 64
volatile CmdRec g_cmdRing[CMD_RING];
volatile uint8_t g_cmdHead = 0, g_cmdTail = 0;
// 最后一条**已发出**下行帧的 seq：$ACK 的匹配基准（回执 seq 比它新 = 这条动作之后的帧）
volatile uint16_t g_txSeqLast = 0;

// ---- 一轮结束的收尾（协议 v1.1 §2.1 的 E 帧）----
// 顺序写死：连发 E_PRE_STOP_MS 的 S,0（≥3 帧）→ 发**一帧** E,0 → 之后彻底停发。
// 为什么不能"直接停发"：STM32 侧 300 ms 收不到合法帧就判失联停车（赛规硬要求），
// 直接停会让对面记成 fault=1；E 的作用是告诉它"这是正常收尾"（协议 §6）。
// g_txEndPhase：0=正常 → 1=收尾发 S → 2=该发 E → 3=已停发
volatile int      g_txEndPhase = 0;
volatile uint32_t g_txEndT0    = 0;

void cmdTask(void *arg) {
  (void)arg;
  uint16_t seq = 0;
  for (;;) {
    // 收尾序列推进：S 发够 E_PRE_STOP_MS 就切到 E
    if (g_txEndPhase == 1 && (millis() - g_txEndT0) >= (uint32_t)E_PRE_STOP_MS) {
      g_txEndPhase = 2;
    }
    if (g_txEndPhase >= 3) {        // 已经发过 E → 彻底停发（不再占用 UART）
      vTaskDelay(pdMS_TO_TICKS(CMD_PERIOD_MS));
      continue;
    }
    const uint32_t t = millis() - g_segT0;
    int c, a;
    if (g_txEndPhase == 2) {
      c = CMD_E; a = 0;             // 只发这一帧，发完置 3
    } else if (g_txEndPhase == 1) {
      c = CMD_S; a = 0;
    } else if (g_planMode == 3) {
      // ---- 单拍规划（mode 3）：最多三段 原地转 → 直行 → 转回 → 停 ----
      // 和 mode 2 同一条铁律：只有状态机把 g_motionArmed 置 1 才允许发动作。
      // 推理/解算/规划期间（S_SOLVE、S_PLAN）它一定是 0，所以那段时间只可能发 S。
      const uint32_t t1 = g_seg[0].ms;
      const uint32_t t2 = t1 + g_seg[1].ms;
      const uint32_t t3 = t2 + g_seg[2].ms;
      if (!g_motionArmed)   { c = CMD_S; a = 0; }
      else if (t < t1)      { c = g_seg[0].cmd; a = g_seg[0].arg; }
      else if (t < t2)      { c = g_seg[1].cmd; a = g_seg[1].arg; }
      else if (t < t3)      { c = g_seg[2].cmd; a = g_seg[2].arg; }
      else                  { c = CMD_S; a = 0; }
    } else if (g_planMode == 2) {
      // ---- 离散模式：**只有**状态机把 g_motionArmed 置 1 时才允许发动作 ----
      // 推理（S_INFER）期间 g_motionArmed 一定是 0（planStep 里 planStopMotion()），
      // 所以这一段只可能发出 S —— 这就是"推理期间车必须绝对静止"的唯一保障点。
      // 别再往这里加别的分支：绕过这个闸门 = 车会带着推理延迟乱跑。
      if (!g_motionArmed)          { c = 3; a = 0; }
      else if (t < g_seg[0].ms)    { c = g_seg[0].cmd; a = g_seg[0].arg; }
      else                         { c = 3; a = 0; }        // 动作时长走完 → 立刻停
    } else {
      // ---- mode 1：老的"两段计划"（边走边算），原样保留做对照 ----
      const uint32_t m0 = g_seg[0].ms;
      const uint32_t m1 = g_seg[1].ms;
      if (t < m0)                     { c = g_seg[0].cmd; a = g_seg[0].arg; }
      else if (t < m0 + m1)           { c = g_seg[1].cmd; a = g_seg[1].arg; }
      else                            { c = 3;             a = 0; }   // 周期剩余 → 停
    }
    if (c == 3) a = 0;

    char body[48];
    snprintf(body, sizeof(body), "$CMD,%u,%s,%d", (unsigned)(seq++ & 0xFFFF), cmdName(c), a);
    uint8_t x = 0;
    for (char *p = body + 1; *p; ++p) x ^= (uint8_t)*p;      // $ 与 * 之间异或
    Serial1.printf("%s*%02X\n", body, x);                    // 真发
    g_txSeqLast = (uint16_t)(seq - 1);                       // $ACK 匹配基准（§5.1.1）
    // 指令流回显（USB CDC，独立于给 STM32 的那条 UART）：验收时要证明
    // "S_INFER 期间 10 Hz 全是 S"，靠的就是这一行。tx 0 可关。
    if (g_txLog && g_running) {
      const int32_t dtx = (int32_t)(millis() - g_runStartMs);
      // ★ 逐字节回显**真正发出去的那一帧**（body + '*' + xor，和 Serial1.printf 同一份字节）。
      //   这样"一轮结束时先 S,0 再 E,0 然后停发"在 USB CDC 上就能直接抓包对表，
      //   不需要额外的 UART 抓包硬件；也顺带让"$CMD 的 xor 算得对不对"可复核。
      Serial.printf("[tx] %ld %s %s*%02X\n", (long)(dtx < 0 ? 0 : dtx),
                    (g_planMode == 2 || g_planMode == 3) ? phaseName(g_smPhase) : "CONT",
                    body, x);
    }

    uint8_t nh = (uint8_t)((g_cmdHead + 1) & (CMD_RING - 1));
    if (nh != g_cmdTail) {
      int32_t dt = (int32_t)(millis() - g_runStartMs);
      g_cmdRing[g_cmdHead].seq = (uint16_t)(seq - 1);
      g_cmdRing[g_cmdHead].cmd = (uint8_t)c;
      g_cmdRing[g_cmdHead].arg = (uint8_t)a;
      g_cmdRing[g_cmdHead].tMs = (uint32_t)(dt < 0 ? 0 : dt);
      g_cmdHead = nh;
    }
    g_cmdSent++;
    if (c == CMD_E) {
      g_txEndPhase = 3;             // ★ E 只发一帧，之后彻底停发（协议 v1.1 §2.1）
      g_ackFlushReq = true;         // 收尾：让主循环把 ack_*.jsonl 收口（§5.1.1）
      Serial.printf("[tx] E 帧已发（seq=%u）→ 停发 UART（协议 v1.1 收尾完成）\n",
                    (unsigned)((seq - 1) & 0xFFFF));
    }
    vTaskDelay(pdMS_TO_TICKS(CMD_PERIOD_MS));
  }
}

// 触发收尾序列（由 loop 检测 g_finished 的上升沿调用）
static void planTxEndBegin() {
  if (g_txEndPhase != 0) return;
  g_txEndT0 = millis();
  g_txEndPhase = 1;
  Serial.println("[tx] 收尾：S,0 ×≥3 帧 → E,0 → 停发");
}

// =====================================================================
// 5.1 上行 $STS（协议 v1.1 §5）
// =====================================================================
//   格式：$STS,<seq>,<online>,<fault>,<ok>,<bad>,<drop>*<xor>\n    2 Hz
//   xor = '$' 与 '*' 之间所有字符逐字节异或（和下行帧同一套算法）
//   online = 最近 300 ms 内是否收到过合法下行帧；fault: 0 无 1 超时停车 2 校验错超限 3 初始化失败
//
// 解析放在**独立任务**（stsTask，core 0）：主循环可能卡在 1.9 s 的推理里，
// 2 Hz 的帧只有 ~20 字节，落一串还有串口 FIFO 兜着，但主循环一卡就会漏；
// 独立任务 20 ms 轮询一次，既不占 CPU 也不会漏帧。
struct StsState {
  uint32_t seq, online, fault, ok, bad, drop;
  uint32_t frames, xerr, lastMs;
  bool     have;
  char     last[64];
};
static StsState g_sts;

static const char *stsFaultName(unsigned f) {
  switch (f) {
    case 0: return "无";
    case 1: return "超时停车";
    case 2: return "校验错超限";
    case 3: return "初始化失败";
    default: return "未知";
  }
}

// 解析一行（不含 \r\n）。返回 1=合法 2=异或错 3=格式错
static int stsParseLine(const char *line, bool injected) {
#if !EVIDENCE_ALLOW_INJECT
  if (injected) { Serial.printf("[sts] 注入已禁用（EVIDENCE_ALLOW_INJECT=0）：%s\n", line ? line : ""); return 0; }
#endif
  if (!line || line[0] != '$') return 3;
  const char *star = strchr(line, '*');
  if (!star || star[1] == 0 || star[2] == 0) return 3;
  unsigned x = 0;
  for (const char *p = line + 1; p < star; ++p) x ^= (uint8_t)(*p);
  char hx[3] = {star[1], star[2], 0};
  const unsigned got = (unsigned)strtoul(hx, nullptr, 16);
  if (got != x) {
    g_sts.xerr++;
    Serial.printf("[sts] ✗ 异或校验错：帧内 0x%02X，帧尾 0x%02X（bad 帧不采信）%s\n",
                  x, got, injected ? "（注入）" : "");
    return 2;
  }
  unsigned s = 0, on = 0, fl = 0, ok = 0, bad = 0, dr = 0;
  if (strncmp(line, "$STS,", 5) != 0) return 3;
  if (sscanf(line + 5, "%u,%u,%u,%u,%u,%u", &s, &on, &fl, &ok, &bad, &dr) != 6) return 3;
  g_sts.seq = s; g_sts.online = on; g_sts.fault = fl;
  g_sts.ok = ok; g_sts.bad = bad; g_sts.drop = dr;
  g_sts.frames++;
  g_sts.lastMs = millis();
  g_sts.have = true;
  snprintf(g_sts.last, sizeof(g_sts.last), "%s", line);
  Serial.printf("[sts] seq=%u online=%u fault=%u ok=%u bad=%u drop=%u%s\n",
                s, on, fl, ok, bad, dr, injected ? "（注入）" : "");
  // ★ 高亮：online=0（对面 300 ms 没收到我们的帧）或 fault≠0（对面已经停车/自检失败）
  if (on == 0 || fl != 0) {
    Serial.printf("[sts] ⚠⚠⚠ 告警 online=%u fault=%u(%s) ok=%u bad=%u drop=%u"
                  " —— %s\n",
                  on, fl, stsFaultName(fl), ok, bad, dr,
                  (on == 0) ? "下行链路断了：STM32 已按 300 ms 超时停车"
                            : "STM32 报故障，车不会动");
  }
  return 1;
}

// =====================================================================
// 5.1.1 上行 $ACK / $STS —— 执行证据"边收边原样落盘" + 回执驱动流程
// =====================================================================
//   $ACK,<seq>,<done>,<cmd>,<arg>,<dur_ms>,<dist_mm>*<xor>\n
//   $STS,<seq>,<online>,<fault>,<ok>,<bad>,<drop>*<xor>\n
//   xor 与下行帧同一套：'$' 之后到 '*' 之前逐字节异或，两位大写十六进制。
//
// ★★ 2026-12 电控侧的事实（这一版就是为它改的）：STM32 板上有 **800 条执行证据缓存**，
//    动作结束后**一次性回传**；现场计划是"收到第一条就开始拍照+推理（2.5 s），这期间
//    不发下行，后面 799 条继续传"。115200 下 2.5 s ≈ 28.8 KB；每条 30 B 时 800 条
//    = 24 KB ≈ 2.1 s（刚够）。由此有三条硬要求：
//      ① **UART1 的 RX 环缓冲必须开大**（默认只有几百字节，24 KB 砸进来会被 ISR 无声丢掉，
//         丢了是不可恢复的）→ setup() 里 `Serial1.setRxBufferSize()`，参数 `set rxbuf <KB>`；
//      ② 上行帧必须**按原文落盘**（800 条里可能有我们还不认识的字段，先存原样事后分析），
//         而写文件**不能阻塞主循环**（主循环正卡在 1.9 s 的推理里，根本没空抽串口）；
//      ③ 触发拍照不能只认 done=1 —— "收到帧"本身已经证明对面空闲、正在吐数据。
//
//   分工（和 §6 的"SD/LittleFS 只由主循环碰"一致，绝不两个任务写同一个文件）：
//     stsTask(core 0)：收字节 → 拼行 → 校验/解析 → 把**原文**塞进证据环（PSRAM 1024 条）
//     主循环：每圈 drainAckEvidence() 把环里的行写进 ack_<run>.jsonl，每 32 行 flush 一次
//   1024 条 > 800 条，所以主循环卡在推理里 2.5 s 也不会丢行；真丢了会进 `drop` 计数。
//
//   ★ 触发模式（set acktrig any|ack，默认 any）只对 **$ACK** 生效：$STS 是 2 Hz 心跳，
//     如果它也能触发，真机上动作刚开始 0~500 ms 就被心跳点着、车会提前停 —— 那不是
//     "对面空闲"，那是"对面在报心跳"。这一点在报告里写明了。
#define ACK_RAW_MAX 96        // 一行原文最长（实测 $ACK 26~50 B；超长整行丢弃并记 trunc）

struct AckShared {
  // ---- 统计（stsTask 写、主循环/stat 读）----
  volatile uint32_t ok;        // 解析成功的上行帧
  volatile uint32_t bad;       // 校验错 / 格式错 / 字段不够
  volatile uint32_t unknown;   // $ 开头但不是 $ACK/$STS（先原样存，parsed=false）
  volatile uint32_t trunc;     // 超长行（行缓冲装不下）
  volatile uint32_t drops;     // **证据环满**丢掉的条数（溢出可观测）
  volatile uint32_t bytes;     // 上行字节数（给"每条平均多少字节"用）
  volatile uint32_t frames;    // 收到的上行帧总行数
  volatile uint32_t timeout;   // "等回执超时 → 退回定时"的次数
  volatile uint32_t nack;      // 收到 done=0 的次数
  volatile uint32_t lastOkMs;  // 最近一次合法 ACK 的 millis()
  volatile int32_t  lastDist;  // 最近一次的 dist_mm（-1 = 没给/没编码器）
  volatile bool     have;
  // ---- 一次动作的"等回执"闸门：planExecStep 开，stsTask 命中后置 hit ----
  volatile bool     armed;
  volatile uint32_t armMs;
  volatile uint32_t expectMs;
  volatile uint16_t armSeq;
  volatile int8_t   expCmd;
  volatile int8_t   expArg;
  volatile bool     hit;
  volatile int8_t   hitKind;   // 0=any（收到任意上行帧）1=done=1 2=done=0
  volatile int8_t   hitDone;
  volatile uint16_t hitSeq;
  volatile int32_t  hitDist;
  volatile uint32_t hitDur;
  volatile uint32_t hitMs;
};
static AckShared g_ack;
static char g_ackLast[ACK_RAW_MAX + 8];   // 最近一帧原文（stat/ack 用）
static int  g_ackModeShown = -1;          // 已打印过的流程模式

// ---- 证据环：stsTask 单生产者、主循环单消费者（和 cmdRing 同一个套路）----
struct AckEv {
  uint32_t tMs;        // 相对本轮开始
  uint16_t bytes;      // 这一行多少字节
  uint8_t  ok;         // 1 = parsed
  uint8_t  err;        // 失败原因（见 ackErrName）
  uint16_t seq;
  int8_t   done;       // -1 = 没解析到
  uint8_t  cmd;        // 0xFF = 没解析到
  int8_t   arg;
  uint32_t durMs;
  int32_t  distMm;
  uint8_t  mode;       // 0=ack（正常上行）1=timeout（兜底记录，没有 raw 行）
  char     raw[ACK_RAW_MAX];
};
static AckEv *g_ackRing = nullptr;
static int     g_ackRingN = 0;
static bool    g_ackRingPsram = false;
static volatile uint16_t g_ackHead = 0, g_ackTail = 0;

// 本轮开始时的计数快照（每轮结束打"本轮收到 N 条"用）
struct AckSnap {
  uint32_t ok, bad, unknown, trunc, drops, bytes, frames;
};
static AckSnap g_ackSnap;

static void ackStateInit() {
  g_ack.lastDist = -1;
  g_ack.expCmd   = -1;
  // 证据环必须能整批装下 800 条（推理期间主循环不抽）：1024 × sizeof(AckEv)
  g_ackRingN = 1024;
  g_ackRing = (AckEv *)heap_caps_malloc((size_t)sizeof(AckEv) * g_ackRingN, MALLOC_CAP_SPIRAM);
  g_ackRingPsram = (g_ackRing != nullptr);
  if (!g_ackRing) {                                  // PSRAM 不可用 → 内部 RAM 兜底
    g_ackRingN = 256;
    g_ackRing = (AckEv *)heap_caps_malloc(
        (size_t)sizeof(AckEv) * g_ackRingN, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  }
  if (!g_ackRing) {
    g_ackRingN = 0;
    Serial.println("[ack] ⚠ 证据环申请失败：上行帧只打印、不落盘");
    return;
  }
  Serial.printf("[ack] 证据环 %d 条 × %u B = %u KB（%s）；800 条突发靠它整批接住\n",
                g_ackRingN, (unsigned)sizeof(AckEv),
                (unsigned)((size_t)sizeof(AckEv) * g_ackRingN / 1024),
                g_ackRingPsram ? "PSRAM" : "内部 RAM");
}

static void ackSnapNow() {
  g_ackSnap.ok = g_ack.ok;           g_ackSnap.bad   = g_ack.bad;
  g_ackSnap.unknown = g_ack.unknown; g_ackSnap.trunc = g_ack.trunc;
  g_ackSnap.drops = g_ack.drops;     g_ackSnap.bytes = g_ack.bytes;
  g_ackSnap.frames = g_ack.frames;
}

static const char *ackErrName(uint8_t e) {
  switch (e) {
    case 0: return "ok";
    case 1: return "xor";
    case 2: return "format";
    case 3: return "fields";
    case 4: return "too_long";
    case 5: return "unknown_type";
    default: return "?";
  }
}

// 把一行**原文**塞进证据环（stsTask / 台架钩子调用；没解析成功的也塞，parsed=false）
static void ackPushRaw(const char *line, int ok, uint8_t err, uint16_t seq, int8_t done,
                       int8_t cmd, int8_t arg, uint32_t durMs, int32_t distMm,
                       uint16_t nbytes, uint8_t mode) {
  if (!g_ackRing || g_ackRingN <= 0) return;
  const uint16_t nh = (uint16_t)((g_ackHead + 1) % (uint16_t)g_ackRingN);
  if (nh == g_ackTail) {                    // 环满：丢掉并计数（溢出可观测）
    g_ack.drops++;
    return;
  }
  AckEv *e = &g_ackRing[g_ackHead];
  int32_t dt = (int32_t)(millis() - g_runStartMs);
  if (dt < 0) dt = 0;
  e->tMs    = (uint32_t)dt;
  e->bytes  = nbytes;
  e->ok     = (uint8_t)(ok ? 1 : 0);
  e->err    = err;
  e->seq    = seq;
  e->done   = done;
  e->cmd    = (uint8_t)cmd;
  e->arg    = arg;
  e->durMs  = durMs;
  e->distMm = distMm;
  e->mode   = mode;
  snprintf(e->raw, sizeof(e->raw), "%s", line ? line : "");
  g_ackHead = nh;
}

// cmd 字段：既认字母（F/L/R/S/B/E）也认编号（0..5），认不出来就当"没给"
static bool ackCmdFromToken(const char *t, int8_t *out) {
  if (!t || !t[0]) return false;
  if (t[1] == 0) {
    switch (t[0]) {
      case 'F': *out = 0; return true;
      case 'L': *out = 1; return true;
      case 'R': *out = 2; return true;
      case 'S': *out = 3; return true;
      case 'B': *out = 4; return true;
      case 'E': *out = 5; return true;
      default: break;
    }
    if (t[0] >= '0' && t[0] <= '5') { *out = (int8_t)(t[0] - '0'); return true; }
    return false;
  }
  if (t[0] >= '0' && t[0] <= '9') {
    const long v = strtol(t, nullptr, 10);
    if (v >= 0 && v <= 5) { *out = (int8_t)v; return true; }
  }
  return false;
}

// 解析一行 $ACK（不含 \r\n）。返回 1=合法 2=异或错 3=格式错
// ★ 不论成败都先把**原文**塞进证据环（失败带 why），再决定要不要当回执用。
static int ackParseLine(const char *line, bool injected) {
#if !EVIDENCE_ALLOW_INJECT
  if (injected) { Serial.printf("[ack] 注入已禁用（EVIDENCE_ALLOW_INJECT=0）：%s\n", line ? line : ""); return 0; }
#endif
  const char *inj = injected ? "（注入）" : "";
  const uint16_t nb = (uint16_t)(strlen(line) + 2);
  g_ack.frames++;
  g_ack.bytes += nb;
  if (!line || line[0] != '$') {
    g_ack.bad++;
    ackPushRaw(line, 0, 2, 0, -1, -1, 0, 0, -1, nb, 0);
    return 3;
  }
  const char *star = strchr(line, '*');
  if (!star || star[1] == 0 || star[2] == 0) {
    g_ack.bad++;
    ackPushRaw(line, 0, 2, 0, -1, -1, 0, 0, -1, nb, 0);
    Serial.printf("[ack] ✗ 少了帧尾 *XX（整帧丢弃、不采信，原文已落盘）%s\n", inj);
    return 3;
  }
  // ---- xor：与 $STS 同一套（'$' 后到 '*' 前逐字节异或）----
  unsigned x = 0;
  for (const char *p = line + 1; p < star; ++p) x ^= (uint8_t)(*p);
  char hx[3] = {star[1], star[2], 0};
  const unsigned got = (unsigned)strtoul(hx, nullptr, 16);
  if (got != x) {
    g_ack.bad++;
    ackPushRaw(line, 0, 1, 0, -1, -1, 0, 0, -1, nb, 0);
    Serial.printf("[ack] ✗ 异或校验错：帧内 0x%02X，帧尾 0x%02X（bad 帧丢弃、不采信，"
                  "原文已落盘）%s\n", x, got, inj);
    return 2;
  }
  if (strncmp(line, "$ACK,", 5) != 0) {
    g_ack.bad++;
    ackPushRaw(line, 0, 5, 0, -1, -1, 0, 0, -1, nb, 0);
    return 3;
  }
  // ---- 字段数不固定：顺序取，够几个用几个 ----
  const size_t blen = (size_t)(star - (line + 5));
  if (blen == 0 || blen >= 96) {
    g_ack.bad++;
    ackPushRaw(line, 0, 3, 0, -1, -1, 0, 0, -1, nb, 0);
    Serial.printf("[ack] ✗ 字段区长度 %u 不合法（丢弃）%s\n", (unsigned)blen, inj);
    return 3;
  }
  char body[96];
  memcpy(body, line + 5, blen);
  body[blen] = 0;
  char *fields[8];
  int nf = 0;
  {
    char *sv = nullptr;
    for (char *t = strtok_r(body, ",", &sv); t && nf < 8; t = strtok_r(nullptr, ",", &sv))
      fields[nf++] = t;
  }
  if (nf < 2) {
    g_ack.bad++;
    ackPushRaw(line, 0, 3, 0, -1, -1, 0, 0, -1, nb, 0);
    Serial.printf("[ack] ✗ 字段不够（%d 个，至少要 seq,done）%s\n", nf, inj);
    return 3;
  }
  const long seq  = strtol(fields[0], nullptr, 10);
  const long done = strtol(fields[1], nullptr, 10);
  if (seq < 0 || seq > 65535 || done < 0 || done > 1) {
    g_ack.bad++;
    ackPushRaw(line, 0, 3, 0, -1, -1, 0, 0, -1, nb, 0);
    Serial.printf("[ack] ✗ seq=%ld done=%ld 不合法（丢弃）%s\n", seq, done, inj);
    return 3;
  }
  int8_t   cmd = -1, arg = 0;
  bool     hasCmd = false, hasDur = false, hasDist = false;
  uint32_t dur  = 0;
  int32_t  dist = -1;
  if (nf >= 3) hasCmd = ackCmdFromToken(fields[2], &cmd);
  if (nf >= 4 && fields[3][0]) arg = (int8_t)strtol(fields[3], nullptr, 10);
  if (nf >= 5 && fields[4][0]) { dur = (uint32_t)strtoul(fields[4], nullptr, 10); hasDur = true; }
  if (nf >= 6 && fields[5][0]) { dist = (int32_t)strtol(fields[5], nullptr, 10); hasDist = true; }
  // ---- 统计 + 证据（**成功也存原文**）----
  g_ack.ok++;
  g_ack.lastOkMs = millis();
  g_ack.lastDist = dist;
  g_ack.have     = true;
  snprintf(g_ackLast, sizeof(g_ackLast), "%s", line);
  ackPushRaw(line, 1, 0, (uint16_t)seq, (int8_t)done, cmd, arg, dur, dist, nb, 0);
  if (injected) {                 // 800 条突发时逐条打印会把串口刷爆 → 只有注入才打
    char bd[16], bdst[16];
    if (hasDur) snprintf(bd, sizeof(bd), "%lu", (unsigned long)dur);
    else        snprintf(bd, sizeof(bd), "-");
    if (hasDist) snprintf(bdst, sizeof(bdst), "%ld", (long)dist);
    else         snprintf(bdst, sizeof(bdst), "-");
    Serial.printf("[ack] seq=%ld done=%ld cmd=%s arg=%d dur=%s dist=%s（字段 %d 个%s）\n",
                  seq, done, hasCmd ? cmdName((int)cmd) : "-", (int)(hasCmd ? arg : 0),
                  bd, bdst, nf, inj);
  }
  // ---- 这条回执是不是"我这次动作"的？----
  //   acktrig=any（默认）：**任何一条合法 $ACK** 都算"对面已空闲、在吐数据" → 立刻放行。
  //                        理由：800 条里的第一条可能只是"开始"，对方也可能不实现 done。
  //   acktrig=ack        ：仍只认 done=1（原来那套，带 cmd/seq 复核）。
  if (g_ack.armed && !g_ack.hit) {
    if (g_pp.acktrig == 0) {
      g_ack.hitKind = 0;
      g_ack.hitDone = (int8_t)done;
      g_ack.hitSeq  = (uint16_t)seq;
      g_ack.hitDist = dist;
      g_ack.hitDur  = dur;
      g_ack.hitMs   = millis();
      g_ack.hit     = true;
    } else {
      const bool newer = ((int16_t)((uint16_t)seq - g_ack.armSeq) > 0);
      const bool cmdOk = !hasCmd || (g_ack.expCmd < 0) || (cmd == g_ack.expCmd);
      if (!cmdOk) {
        Serial.printf("[ack] （这是中间段的回执 cmd=%s，本次动作最后一段是 %s → 不算完成）\n",
                      cmdName((int)cmd),
                      (g_ack.expCmd < 0) ? "-" : cmdName((int)g_ack.expCmd));
      } else if (newer || done == 1) {
        g_ack.hitKind = (int8_t)((done == 1) ? 1 : 2);
        g_ack.hitDone = (int8_t)done;
        g_ack.hitSeq  = (uint16_t)seq;
        g_ack.hitDist = dist;
        g_ack.hitDur  = dur;
        g_ack.hitMs   = millis();
        g_ack.hit     = true;
      }
    }
  }
  return 1;
}

// $ 开头但不是 $ACK / $STS 的行：认不出也**先按原文存下来**（事后分析用）
static void ackStoreUnknown(const char *line, bool injected) {
  const uint16_t nb = (uint16_t)(strlen(line) + 2);
  g_ack.frames++;
  g_ack.bytes += nb;
  g_ack.unknown++;
  ackPushRaw(line, 0, 5, 0, -1, -1, 0, 0, -1, nb, 0);
  if (injected) Serial.printf("[ack] （未知上行帧，原文已落盘）%s\n", line);
}

// ---- 自适应：最近 ACK_FRESH_MS 内有合法 ACK → "等回执"，否则 → "定时" ----
static bool ackModeOn(uint32_t now) {
  if (g_pp.ackauto == 0) return false;                          // set ackauto 0 = 强制定时
  return g_ack.have && (uint32_t)(now - g_ack.lastOkMs) <= (uint32_t)ACK_FRESH_MS;
}
static const char *ackModeName(uint32_t now) { return ackModeOn(now) ? "ack" : "timer"; }
static const char *ackTrigName() { return (g_pp.acktrig == 0) ? "any" : "ack"; }

// 启动时打一行 + 每次模式切换打一行（要求：运行时自适应，不用编译宏切换）
static void ackModeLog(uint32_t now, const char *why) {
  const int m    = ackModeOn(now) ? 1 : 0;
  const int prev = g_ackModeShown;
  if (m == prev) return;
  g_ackModeShown = m;
  if (prev < 0) {
    Serial.printf("[ack] 流程模式 = %s：%s（ackauto=%d 新鲜窗口 %dms 超时余量 %dms 触发=%s）\n",
                  m ? "ack" : "timer",
                  m ? "最近 3 s 内有合法 $ACK → S_EXEC/S_EXEC2 等回执"
                    : "还没收到合法 $ACK → 等于原来的定时行为",
                  g_pp.ackauto, ACK_FRESH_MS, g_pp.ackmargin, ackTrigName());
  } else {
    Serial.printf("[ack] 模式切换 %s → %s（%s；最近 ACK 距今 %ldms）\n",
                  prev ? "ack" : "timer", m ? "ack" : "timer", why ? why : "-",
                  g_ack.have ? (long)(int32_t)(now - g_ack.lastOkMs) : -1L);
  }
}

// ---------------------------------------------------------------------
// 证据落盘（**只由主循环碰文件句柄**）
// ---------------------------------------------------------------------
static void ackJsonEsc(char *dst, size_t cap, const char *src) {
  size_t j = 0;
  for (size_t i = 0; src && src[i] && j + 2 < cap; ++i) {
    const char c = src[i];
    if (c == '"' || c == '\\') { dst[j++] = '\\'; dst[j++] = c; }
    else if ((unsigned char)c < 0x20) { dst[j++] = ' '; }
    else dst[j++] = c;
  }
  if (cap) dst[j < cap ? j : cap - 1] = 0;
}

// 写一行证据。统一格式（解析成不成功都一样，方便事后脚本一锅端）：
//   {"t":..,"bytes":..,"raw":"<原样一行>","parsed":bool,"why":"..","seq":..,"done":..,
//    "cmd":"..","arg":..,"dur_ms":..,"dist_mm":..,"mode":"ack|timeout"}
static bool ackEvWriteRaw(uint32_t tMs, uint16_t nbytes, bool ok, uint8_t err,
                          uint16_t seq, int8_t done, uint8_t cmd, int8_t arg,
                          uint32_t durMs, int32_t distMm, const char *raw,
                          bool timeout) {
  if (!g_evidenceOpen || !g_ackFh) return false;
  char esc[ACK_RAW_MAX * 2 + 8];
  ackJsonEsc(esc, sizeof(esc), raw ? raw : "");
  g_ackFh.printf("{\"t\":%lu,\"bytes\":%u,\"raw\":\"%s\",\"parsed\":%s,\"why\":\"%s\","
                 "\"seq\":%u,\"done\":%d,\"cmd\":\"%s\",\"arg\":%d,"
                 "\"dur_ms\":%lu,\"dist_mm\":%ld,\"mode\":\"%s\"}\n",
                 (unsigned long)tMs, (unsigned)nbytes, esc,
                 ok ? "true" : "false", ackErrName(err),
                 (unsigned)seq, (int)done,
                 (cmd <= 5) ? cmdName((int)cmd) : "-", (int)arg,
                 (unsigned long)durMs, (long)distMm,
                 timeout ? "timeout" : "ack");
  return true;
}

// 窄接口（planExecStep 的"超时兜底"还在用）：没有 raw 行
static void ackEvWrite(uint32_t tMs, uint16_t seq, int8_t done, uint8_t cmd, int8_t arg,
                       uint32_t durMs, int32_t distMm, bool timeout) {
  ackEvWriteRaw(tMs, 0, false, 0, seq, done, cmd, arg, durMs, distMm, "", timeout);
}

// 主循环每圈调：把证据环里的行写进 ack_<run>.jsonl，**每 32 行 flush 一次**
void drainAckEvidence() {
  uint32_t pend = 0;
  while (g_ackTail != g_ackHead && g_ackRing) {
    const uint16_t t = g_ackTail;
    AckEv *e = &g_ackRing[t];
    if (e->mode == 0) {
      if (ackEvWriteRaw(e->tMs, e->bytes, e->ok != 0, e->err, e->seq, e->done,
                        e->cmd, e->arg, e->durMs, e->distMm, e->raw, false))
        pend++;
    } else {
      ackEvWrite(e->tMs, e->seq, e->done, e->cmd, e->arg, e->durMs, e->distMm, true);
      pend++;
    }
    g_ackTail = (uint16_t)((t + 1) % (uint16_t)g_ackRingN);
    if (pend >= 32) { if (g_ackFh) g_ackFh.flush(); pend = 0; }   // 批量落盘，别每条都 flush
  }
  if (pend) { if (g_ackFh) g_ackFh.flush(); }                     // 尾批：环空了就落一次
  if (g_ackFlushReq) {              // 收尾 E 帧已发 → 把 ack_*.jsonl 收口
    g_ackFlushReq = false;
    if (g_ackFh) g_ackFh.flush();
  }
  ackModeLog(millis(), "自适应");
}

// =====================================================================
// 5.1.4 E8 执行日志 —— $REC / $RECBATCH / $RECDONE 接收侧（回 $RECACK）
// =====================================================================
//   电控（STM32）把"实际收到的指令"逐条缓存（最多 800 条 × 8 B），分队回传给
//   ESP32，由 ESP32 写 SD 卡并回执。上行帧（ASCII，`\n` 结束，**没有 xor**）：
//     $REC,<i>,<seq>,<cmd>,<arg>,<ms>,<ok|bad>     逐条记录（i 从 0 起、本轮唯一）
//     $RECBATCH,<start_i>,<end_i>,<n>              一批发完的批尾标记（起止都含）
//     $RECDONE,<total>                             本轮所有记录发完（≠ 已存卡）
//   我们回（下行，**也没有 xor**）：
//     $RECACK,<got>,<total>,ok|bad                 bad = 对账失败，触发整批重发
//
//   ★ 四条最容易踩的坑（写在这里免得后人改坏）：
//   ① **这一套没有 xor**。绝不能复用 stsParseLine()/ackParseLine() 里那套 "*XX"
//      校验 —— 那样每一条 $REC 都会被判成"异或校验错"扔掉。
//   ② **300 ms 失联计时只认校验通过的 $CMD**：$REC/$RECBATCH/$RECDONE/$RECACK
//      一律不刷新它（那一侧在 STM32 上实现；我们这边只是别在这些分支里动任何
//      "对面还活着"的标志）。
//   ③ **E 的语义以本协议为准**：$REC 里 cmd=E 只是"一条被记录的指令"，不触发收尾；
//      $RECDONE 才是"发送侧说完了"。$ACK 那套 E 收尾逻辑原样保留、互不干扰。
//   ④ **bad 记录也必须入账**（"ok":false）—— 它是证据链的一部分；只有字段都认不
//      出的输入（字段数不符/非数字/i 超范围/超长）才单独计数、不写卡。
//
//   分工（和 §5.1.1 的证据环同一个套路，SD 句柄**只由主循环碰**）：
//     stsTask(core 0)：拼行 → 解析 → 位图去重（800 位 = 100 B）→ 计数 → 记录进环
//     主循环：drainRec() 逐条写 /logs/rec_<run>.jsonl（**每 32 行** flush）；
//             收到 $RECDONE 后等 recwait ms（默认 1000）→ 对账 → flush → 发 $RECACK
//   ★ 为什么要环：主循环会卡在 1.9 s 推理里，这期间 800 条必须一条不丢地待在
//     PSRAM 里（1024 条 × 12 B = 12 KB），推理结束后一次性落盘。
#define REC_MAX          800                     // 电控缓存上限；$REC 的 i 合法 0..799
#define REC_SEEN_BYTES   ((REC_MAX + 7) / 8)     // 800 位 = 100 字节位图
#define REC_RETRY_MAX    2                       // 对账失败最多要电控整批重发几次
#define REC_LINE_MAX     128                     // 一行原文最长（$REC 实测 ~30 B）

struct RecEv {              // 环里一条：只留落盘要用的字段
  uint32_t ms;
  uint16_t i;
  uint16_t seq;
  uint8_t  cmd;             // 0..5（cmdName 的编号：F/L/R/S/B/E）
  uint8_t  arg;
  uint8_t  ok;              // 1=ok 0=bad
  uint8_t  pad;
};

struct RecState {
  // ---- 计数（stsTask 写，stat / 主循环读）----
  volatile uint32_t frames;      // 收到的 $REC 行数（含重复、不可解析）
  volatile uint32_t got;         // 位图里置位的条数（去重后的"实收"）
  volatile uint32_t total;       // $RECDONE 报的 total
  volatile uint32_t miss;        // 缺号数（按 [0,total) 数）
  volatile uint32_t dup;         // 重复 i 丢弃数
  volatile uint32_t badrec;      // ok|bad = bad 的条数（坏帧也入账）
  volatile uint32_t unparsable;  // 不可解析行数（字段数/非数字/i 超范围/超长）
  volatile uint32_t retry;       // 已发出的 $RECACK,bad 次数（≤ REC_RETRY_MAX）
  volatile uint32_t batches;     // 收到的 $RECBATCH 数
  volatile uint32_t batchGap;    // 批区间里的缺号合计（UART 丢字节的直接证据）
  volatile uint32_t written;     // 已成功写进 rec_*.jsonl 的行数
  volatile uint32_t bytes;       // 已写字节数（对账时和 size() 复核）
  volatile uint32_t drops;       // 记录环满丢掉的条数（溢出可观测）
  volatile uint32_t doneCount;   // 收到几次 $RECDONE
  volatile uint32_t doneMs;      // 最近一次 $RECDONE 的 millis()
  volatile uint32_t ackGot;      // 最近一次 $RECACK 里的 got
  volatile uint32_t ackTotal;    // 最近一次 $RECACK 里的 total
  volatile int32_t  ackState;    // 0=none 1=ok 2=bad（最近一次对账结论）
  volatile int32_t  lastI;       // 最近一条 $REC 的 i（-1 = 还没有）
  volatile bool     wantDone;    // 收到 $RECDONE、还没对账
  volatile bool     confirmed;   // 本轮已对账成功
  volatile bool     gaveUp;      // 重试用完 → 不再来回，标「未确认」
};
static RecState g_rec;
static uint8_t  g_recSeen[REC_SEEN_BYTES];     // 去重位图（i 已入账 = 1）
static RecEv   *g_recRing = nullptr;
static int      g_recRingN = 0;
static bool     g_recRingPsram = false;
static volatile uint16_t g_recHead = 0, g_recTail = 0;
static bool     g_recFileOpen = false;
static uint32_t g_recNoFile = 0;
static TaskHandle_t g_stsTaskH = nullptr;      // stsTask 句柄（只给「rec stall」台架用）

static const char *recAckName() {
  switch ((int)g_rec.ackState) {
    case 1:  return "ok";
    case 2:  return "bad";
    default: return "none";
  }
}

// 统计/位图/环复位（**不动文件**；新一轮开始、手工 rec reset 都走这里）
static void recResetState(const char *why) {
  const uint32_t prevGot = g_rec.got, prevTotal = g_rec.total;
  g_rec.frames = 0; g_rec.got = 0; g_rec.total = 0; g_rec.miss = 0;
  g_rec.dup = 0; g_rec.badrec = 0; g_rec.unparsable = 0; g_rec.retry = 0;
  g_rec.batches = 0; g_rec.batchGap = 0; g_rec.written = 0; g_rec.bytes = 0;
  g_rec.drops = 0; g_rec.doneCount = 0; g_rec.doneMs = 0;
  g_rec.ackGot = 0; g_rec.ackTotal = 0; g_rec.ackState = 0;
  g_rec.lastI = -1;
  g_rec.wantDone = false; g_rec.confirmed = false; g_rec.gaveUp = false;
  memset(g_recSeen, 0, sizeof(g_recSeen));
  // 环下标只在"环是空的"时复位：主循环可能正在抽，硬复位会读到最后一条脏数据
  if (g_recHead == g_recTail) g_recHead = g_recTail = 0;
  if (why)
    Serial.printf("[rec] 状态清零（%s）：上一轮 got=%lu total=%lu\n",
                  why, (unsigned long)prevGot, (unsigned long)prevTotal);
}

static void recStateInit() {
  memset((void *)&g_rec, 0, sizeof(g_rec));
  g_rec.lastI = -1;
  memset(g_recSeen, 0, sizeof(g_recSeen));
  g_recRingN = 1024;                   // ≥ 800：推理期间主循环不抽也不会丢
  g_recRing = (RecEv *)heap_caps_malloc((size_t)sizeof(RecEv) * g_recRingN,
                                       MALLOC_CAP_SPIRAM);
  g_recRingPsram = (g_recRing != nullptr);
  if (!g_recRing) {                    // PSRAM 不可用 → 内部 RAM 兜底
    g_recRingN = 256;
    g_recRing = (RecEv *)heap_caps_malloc((size_t)sizeof(RecEv) * g_recRingN,
                                         MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  }
  if (!g_recRing) {
    g_recRingN = 0;
    Serial.println("[rec] ⚠ 记录环申请失败：$REC 只计数、不落盘");
    return;
  }
  Serial.printf("[rec] 记录环 %d 条 × %u B = %u KB（%s）+ 去重位图 %d B；"
                "800 条突发靠 UART RX 环 + 它两层接住\n",
                g_recRingN, (unsigned)sizeof(RecEv),
                (unsigned)(((size_t)sizeof(RecEv) * (size_t)g_recRingN) / 1024),
                g_recRingPsram ? "PSRAM" : "内部 RAM", (int)sizeof(g_recSeen));
}

// 严格十进制：只认 0..9（sscanf("%u") 会放过 "12abc"/"-1" 这类，不能拿来判"非数字"）
static bool recTokU32(const char *t, uint32_t *out) {
  if (!t || !*t) return false;
  if (strlen(t) > 10) return false;
  uint32_t v = 0;
  for (const char *p = t; *p; ++p) {
    if (*p < '0' || *p > '9') return false;
    const uint32_t d = (uint32_t)(*p - '0');
    if (v > (0xFFFFFFFFu - d) / 10u) return false;
    v = v * 10u + d;
  }
  *out = v;
  return true;
}

// 逗号切分（就地改字符串）。返回字段数；超过 max 个时返回 max+1（= 字段太多）
static int recSplit(char *s, char **out, int max) {
  int n = 0;
  char *p = s;
  for (;;) {
    if (n >= max) return max + 1;
    out[n++] = p;
    char *c = strchr(p, ',');
    if (!c) break;
    *c = 0;
    p = c + 1;
  }
  return n;
}

// 「不可解析」：计数 + 打印（**不写卡**）。坏行成片时别刷屏：前 20 条全打，之后每 50 条打一条
static void recUnparsable(const char *raw, const char *why, bool injected) {
  g_rec.unparsable++;
  const uint32_t n = g_rec.unparsable;
  if (n <= 20 || (n % 50u) == 0u)
    Serial.printf("[rec] ✗ 不可解析（%s）：%s%s\n", why, raw ? raw : "",
                  injected ? "（注入）" : "");
}

static void recPrintStat() {
  Serial.printf("[rec] got=%lu total=%lu miss=%lu dup=%lu bad=%lu retry=%lu ack=%s\n",
                (unsigned long)g_rec.got, (unsigned long)g_rec.total,
                (unsigned long)g_rec.miss, (unsigned long)g_rec.dup,
                (unsigned long)g_rec.badrec, (unsigned long)g_rec.retry,
                recAckName());
  Serial.printf("[rec] rx=%lu unparsable=%lu batches=%lu batchgap=%lu written=%lu "
                "bytes=%lu drops=%lu done=%lu file=%d confirmed=%d gaveup=%d "
                "wantdone=%d recfile=%d recwait=%dms ring=%d psram=%d\n",
                (unsigned long)g_rec.frames, (unsigned long)g_rec.unparsable,
                (unsigned long)g_rec.batches, (unsigned long)g_rec.batchGap,
                (unsigned long)g_rec.written, (unsigned)g_rec.bytes,
                (unsigned long)g_rec.drops, (unsigned long)g_rec.doneCount,
                g_recFileOpen ? 1 : 0, g_rec.confirmed ? 1 : 0, g_rec.gaveUp ? 1 : 0,
                g_rec.wantDone ? 1 : 0, g_pp.recfile, g_pp.recwait, g_recRingN,
                g_recRingPsram ? 1 : 0);
}

// ---------------------------------------------------------------------
// 三个帧的解析（stsTask 调用；台架注入也走这里，保证同一条路径）
// ---------------------------------------------------------------------
// $REC,<i>,<seq>,<cmd>,<arg>,<ms>,<ok|bad> —— 逐条记录（**无 xor**）
static void recLine(const char *line, bool injected) {
  const char *inj = injected ? "（注入）" : "";
  g_rec.frames++;
  char body[REC_LINE_MAX];
  snprintf(body, sizeof(body), "%s", line + 5);          // 跳过 "$REC,"
  char *f[10];
  const int nf = recSplit(body, f, 8);
  uint32_t iv = 0, seqv = 0, argv = 0, msv = 0;
  if (nf != 6) {
    recUnparsable(line, "字段数不是 6（应为 i,seq,cmd,arg,ms,ok|bad）", injected);
    return;
  }
  if (!recTokU32(f[0], &iv) || iv >= REC_MAX) {
    recUnparsable(line, "i 不是数字或超范围（0..799）", injected);
    return;
  }
  if (!recTokU32(f[1], &seqv) || seqv > 65535u) {
    recUnparsable(line, "seq 不是数字或超范围", injected);
    return;
  }
  int8_t cmdidx = -1;
  if (!ackCmdFromToken(f[2], &cmdidx)) {
    recUnparsable(line, "cmd 不是 F/B/L/R/S/E", injected);
    return;
  }
  if (!recTokU32(f[3], &argv) || argv > 100u) {
    recUnparsable(line, "arg 不是数字或超范围（0..100）", injected);
    return;
  }
  if (!recTokU32(f[4], &msv)) {
    recUnparsable(line, "ms 不是数字", injected);
    return;
  }
  bool okv;
  if (!strcmp(f[5], "ok"))       okv = true;
  else if (!strcmp(f[5], "bad")) okv = false;
  else {
    recUnparsable(line, "ok|bad 字段既不是 ok 也不是 bad", injected);
    return;
  }
  // ---- 同一轮里的"新一轮"：上一轮已对账 ok，又从头来一遍 i=0 → 状态清零 ----
  //   ★ 只在 ackState==ok 时清：ackState==bad 的 i=0 是"重发"，必须继续按 i 去重
  if (iv == 0 && g_rec.got > 0 && g_rec.ackState == 1)
    recResetState("又收到 i=0（上一轮已 ok）");
  // ---- 去重：位图（800 位 = 100 B），重复 i 直接丢弃并计数 ----
  const uint32_t by = iv >> 3, bit = 1u << (iv & 7u);
  if (g_recSeen[by] & (uint8_t)bit) {
    g_rec.dup++;
    if (injected)
      Serial.printf("[rec] i=%lu 重复 → 丢弃（dup 累计 %lu）%s\n",
                    (unsigned long)iv, (unsigned long)g_rec.dup, inj);
    return;
  }
  g_recSeen[by] |= (uint8_t)bit;
  g_rec.got++;
  if (!okv) g_rec.badrec++;
  g_rec.lastI = (int32_t)iv;
  // ---- 进环（落盘交给主循环）----
  if (!g_recRing || g_recRingN <= 0) {
    g_rec.written++;                 // 环都没有：只计数，别让对账永远失败
  } else {
    const uint16_t nh = (uint16_t)((g_recHead + 1) % (uint16_t)g_recRingN);
    if (nh == g_recTail) {
      g_rec.drops++;                 // 环满：丢并计数（溢出可观测）
    } else {
      RecEv *e = &g_recRing[g_recHead];
      e->i   = (uint16_t)iv;
      e->seq = (uint16_t)seqv;
      e->cmd = (uint8_t)cmdidx;
      e->arg = (uint8_t)argv;
      e->ms  = msv;
      e->ok  = (uint8_t)(okv ? 1 : 0);
      e->pad = 0;
      g_recHead = nh;
    }
  }
  if (injected)
    Serial.printf("[rec] i=%lu seq=%lu cmd=%s arg=%lu ms=%lu %s → 入账（got=%lu）%s\n",
                  (unsigned long)iv, (unsigned long)seqv, cmdName((int)cmdidx),
                  (unsigned long)argv, (unsigned long)msv, okv ? "ok" : "bad",
                  (unsigned long)g_rec.got, inj);
}

// $RECBATCH,<start_i>,<end_i>,<n> —— 一批发完的批尾标记（起止都含）。
// 用处：① 计数；② **批内缺号检查** —— 一批里的 i 本来连续，缺号就是 UART/RX 环
// 丢字节的直接证据（比等 RECDONE 对账更早、更准）。
static void recBatchLine(const char *line, bool injected) {
  char body[REC_LINE_MAX];
  snprintf(body, sizeof(body), "%s", line + 10);         // 跳过 "$RECBATCH,"
  char *f[5];
  const int nf = recSplit(body, f, 4);
  uint32_t s0 = 0, e0 = 0, n = 0;
  if (nf != 3 || !recTokU32(f[0], &s0) || !recTokU32(f[1], &e0) ||
      !recTokU32(f[2], &n)) {
    recUnparsable(line, "RECBATCH 字段不是 3 个数字", injected);
    return;
  }
  if (s0 >= REC_MAX || e0 >= REC_MAX || s0 > e0 || n != (e0 - s0 + 1)) {
    recUnparsable(line, "RECBATCH 起止/n 不合法", injected);
    return;
  }
  g_rec.batches++;
  uint32_t missIn = 0, firstMiss = 0;
  bool haveFirst = false;
  for (uint32_t k = s0; k <= e0; ++k) {
    if (!(g_recSeen[k >> 3] & (1u << (k & 7u)))) {
      if (!haveFirst) { firstMiss = k; haveFirst = true; }
      missIn++;
    }
  }
  g_rec.batchGap += missIn;
  Serial.printf("[rec] BATCH [%lu..%lu] n=%lu 批内缺=%lu 累计实收=%lu%s\n",
                (unsigned long)s0, (unsigned long)e0, (unsigned long)n,
                (unsigned long)missIn, (unsigned long)g_rec.got,
                injected ? "（注入）" : "");
  if (missIn)
    Serial.printf("[rec] ⚠ 批内缺号 %lu 条（首个 i=%lu）→ UART/RX 环丢了字节，查 rxbuf\n",
                  (unsigned long)missIn, (unsigned long)firstMiss);
}

// $RECDONE,<total> —— 发送侧说完了（**不代表已存卡**）。从这一刻起等 recwait ms：
// 窗口内凑齐就立刻对账，凑不齐就按缺号处理（判在 drainRec 里）。
static void recDoneLine(const char *line, bool injected) {
  const char *p = line + 8;                              // 跳过 "$RECDONE"
  if (*p == ',') ++p;
  char body[REC_LINE_MAX];
  snprintf(body, sizeof(body), "%s", p);
  char *f[4];
  const int nf = recSplit(body, f, 2);
  uint32_t total = 0;
  if (nf != 1 || !recTokU32(f[0], &total) || total > REC_MAX) {
    recUnparsable(line, "RECDONE 的 total 不是 0..800 的数字", injected);
    return;
  }
  g_rec.total = total;
  g_rec.doneCount++;
  g_rec.doneMs = millis();
  g_rec.wantDone = true;
  uint32_t have = 0;
  for (uint32_t k = 0; k < total; ++k)
    if (g_recSeen[k >> 3] & (1u << (k & 7u))) have++;
  g_rec.miss = (total > have) ? (total - have) : 0;
  Serial.printf("[rec] ⏹ RECDONE total=%lu 已收=%lu 缺=%lu（dup=%lu bad=%lu）"
                "→ 等 %d ms 对账%s\n",
                (unsigned long)total, (unsigned long)g_rec.got,
                (unsigned long)g_rec.miss, (unsigned long)g_rec.dup,
                (unsigned long)g_rec.badrec, g_pp.recwait,
                injected ? "（注入）" : "");
}

// 回执（下行，**无 xor**）。★ 调用前必须已经 flush 过 SD（见 recReconcile）
static void recSendAck(uint32_t got, uint32_t total, bool ok) {
  char b[64];
  const int n = snprintf(b, sizeof(b), "$RECACK,%lu,%lu,%s\n",
                         (unsigned long)got, (unsigned long)total,
                         ok ? "ok" : "bad");
  if (n > 0) {
    Serial1.write((const uint8_t *)b, (size_t)n);
    Serial1.flush();               // 115200 下 ~3 ms；别让回执排在后头
  }
  g_rec.ackGot = got;
  g_rec.ackTotal = total;
  Serial.printf("[rec] → $RECACK,%lu,%lu,%s\n",
                (unsigned long)got, (unsigned long)total, ok ? "ok" : "bad");
}

// 对账（**主循环**调，只有它碰 SD 句柄）：
//   ① i 从 0 连续、无缺号（以 total 为准）  ② 实存条数 == total
//   ③ flush + 落盘字节数复核               ④ 全对 → ok / 不对 → bad（触发整批重发）
static void recReconcile(uint32_t waited) {
  g_rec.wantDone = false;
  const uint32_t total = g_rec.total;
  uint32_t have = 0;
  for (uint32_t k = 0; k < total && k < REC_MAX; ++k)
    if (g_recSeen[k >> 3] & (1u << (k & 7u))) have++;
  const uint32_t miss  = (total > have) ? (total - have) : 0;
  const uint32_t extra = (g_rec.got > have) ? (g_rec.got - have) : 0;
  g_rec.miss = miss;

  // ③ flush + 确保真的落盘（行数和字节数都要和盘上 size() 对得上）
  bool diskOk = true;
  uint32_t fsz = 0;
  if (g_recFileOpen) {
    g_recFh.flush();
    fsz = (uint32_t)g_recFh.size();
    diskOk = (g_rec.written == total) && (fsz == g_rec.bytes);
  } else if (g_pp.recfile) {
    diskOk = false;                // 该落盘却没开文件 → 不能报 ok
  }
  const bool ok = (miss == 0) && (extra == 0) && (g_rec.got == total) && diskOk;

  if (ok) {
    g_rec.ackState  = 1;
    g_rec.confirmed = true;
    g_rec.gaveUp    = false;
    Serial.printf("[rec] ok got=%lu total=%lu（行=%lu 字节=%lu 等=%lums）\n",
                  (unsigned long)g_rec.got, (unsigned long)total,
                  (unsigned long)g_rec.written, (unsigned long)fsz,
                  (unsigned long)waited);
    recSendAck(g_rec.got, total, true);
    return;
  }

  g_rec.ackState = 2;
  Serial.printf("[rec] ⚠ 不完整 got=%lu total=%lu 缺=%lu\n",
                (unsigned long)g_rec.got, (unsigned long)total,
                (unsigned long)miss);
  if (miss) {                      // 缺号明细：最多列 8 个 i，方便和电控日志对表
    char gap[128];
    int gl = 0;
    int cnt = 0;
    gap[0] = 0;
    for (uint32_t k = 0; k < total && cnt < 8; ++k) {
      if (!(g_recSeen[k >> 3] & (1u << (k & 7u)))) {
        gl += snprintf(gap + gl, sizeof(gap) - (size_t)gl, "%s%lu",
                       cnt ? "," : "", (unsigned long)k);
        cnt++;
        if (gl >= (int)sizeof(gap) - 8) break;
      }
    }
    Serial.printf("[rec]   缺号明细：%s%s\n", gap, (miss > 8) ? " …" : "");
  }
  if (extra)
    Serial.printf("[rec]   多出 %lu 条（i≥total，或 total 报小了）\n",
                  (unsigned long)extra);
  if (!diskOk)
    Serial.printf("[rec]   落盘不符：行=%lu/%lu 字节=%lu（应为 %lu）file=%d\n",
                  (unsigned long)g_rec.written, (unsigned long)total,
                  (unsigned long)fsz, (unsigned long)g_rec.bytes,
                  g_recFileOpen ? 1 : 0);
  if (g_rec.retry < REC_RETRY_MAX && !g_rec.gaveUp) {
    g_rec.retry++;
    Serial.printf("[rec] → %d ms 窗口内没凑齐，要电控整批重发（第 %lu/%d 次）\n",
                  g_pp.recwait, (unsigned long)g_rec.retry, REC_RETRY_MAX);
    recSendAck(g_rec.got, total, false);
  } else {
    g_rec.gaveUp = true;
    Serial.printf("[rec] ⚠⚠ 重试 %d 次用完 → 不再来回；保留可用记录并标「未确认」"
                  "（got=%lu total=%lu 缺=%lu）\n",
                  REC_RETRY_MAX, (unsigned long)g_rec.got, (unsigned long)total,
                  (unsigned long)miss);
  }
}

// 主循环每圈调（和 drainAckEvidence 并排）：$REC 落盘 + $RECDONE 后的对账。
// ★ 顺序很关键：先把环里剩的记录写进文件，再判要不要对账 —— 这样对账时
//   written/bytes/文件 size() 一定是最新的（"实存条数"才查得准）。
void drainRec() {
  // ---- 1) 落盘：每 32 行 flush 一次，别每条都刷 SD ----
  uint32_t pend = 0;
  while (g_recRing && g_recRingN > 0 && g_recTail != g_recHead) {
    const uint16_t t = g_recTail;
    RecEv *e = &g_recRing[t];
    if (g_recFileOpen) {
      const int n = g_recFh.printf(
          "{\"i\":%u,\"seq\":%u,\"cmd\":\"%s\",\"arg\":%u,\"ms\":%lu,"
          "\"ok\":%s}\n",
          (unsigned)e->i, (unsigned)e->seq, cmdName((int)e->cmd),
          (unsigned)e->arg, (unsigned long)e->ms, e->ok ? "true" : "false");
      if (n > 0) {
        g_rec.written++;
        g_rec.bytes += (uint32_t)n;
      }
      pend++;
      if (pend >= 32) { g_recFh.flush(); pend = 0; }
    } else if (g_pp.recfile) {
      if ((g_recNoFile++ % 200u) == 0u)
        Serial.printf("[rec] ⚠ 没有 rec 文件（本轮没开记录 / SD 打不开）→ 到目前 "
                      "%lu 条没落盘\n", (unsigned long)g_recNoFile);
    }
    g_recTail = (uint16_t)((t + 1) % (uint16_t)g_recRingN);
  }
  if (g_recFileOpen && pend) g_recFh.flush();       // 尾批：环空了再落一次

  // ---- 2) 对账（凑齐了就立刻判；没凑齐就等满 recwait）----
  if (!g_rec.wantDone) return;
  const uint32_t waited = (uint32_t)(millis() - g_rec.doneMs);
  const bool allIn = (g_rec.got >= g_rec.total) && (g_recHead == g_recTail);
  if (!allIn && waited < (uint32_t)g_pp.recwait) return;
  recReconcile(waited);
}

// ---------------------------------------------------------------------
// 台架钩子（只给验收用，比赛绝不调用）
// ---------------------------------------------------------------------
// UART1 打成本地环回 → 把 n 条 $REC 真写进 TX → 从 RX 回来：UART 驱动 + 32 KB RX
// 环 → stsTask → 记录环 → rec_*.jsonl + $RECACK，**整条链路真的走一遍**。
static int  g_recBlastN = 0, g_recBlastSkip = -1, g_recBlastBad = 0;
static int  g_recBlastDup = 1, g_recBlastStallMs = 0;
static bool g_recBlastBusy = false;
static volatile uint32_t g_recBlastGen = 0;   // 每起一批 +1（尾部的统计打印靠它防串台）

static void recBlastTask(void *arg) {
  (void)arg;
  const uint32_t myGen = g_recBlastGen;      // 自己这一批的代号
  const int n     = g_recBlastN;
  const int skip  = g_recBlastSkip;
  const int badK  = g_recBlastBad;
  const int dupN  = g_recBlastDup;
  const int stall = g_recBlastStallMs;
  uart_set_loop_back(UART_NUM_1, true);
  if (stall > 0 && g_stsTaskH) {
    vTaskSuspend(g_stsTaskH);
    Serial.printf("[rec] 台架：stsTask 已挂起（模拟解析任务被卡住，整批数据只能先落在"
                  " UART RX 环里）\n");
  }
  char buf[96];
  uint32_t sent = 0;
  size_t bytes = 0;
  const uint32_t t0 = millis();
  for (int pass = 0; pass < dupN; ++pass) {
    for (int i = 0; i < n; ++i) {
      if (i == skip) continue;
      const char *cm = "F";
      int arg = 40;
      if (i % 17 == 0)      { cm = "L"; arg = 50; }
      else if (i % 23 == 0) { cm = "R"; arg = 50; }
      else if (i % 31 == 0) { cm = "S"; arg = 0;  }
      if (i == n - 1)       { cm = "E"; arg = 0;  }     // 最后一条是收尾指令 E
      const bool okv = !((badK > 0) && (i >= n - badK));  // 末 badK 条标 bad，其余 ok
      const int len = snprintf(buf, sizeof(buf), "$REC,%d,%u,%s,%d,%lu,%s\n",
                               i, (unsigned)(1000u + (unsigned)i), cm, arg,
                               (unsigned long)(1000UL + (unsigned long)i * 13UL),
                               okv ? "ok" : "bad");
      if (len <= 0) continue;
      Serial1.write((const uint8_t *)buf, (size_t)len);
      bytes += (size_t)len;
      ++sent;
      if ((i & 31) == 0) vTaskDelay(1);                 // 别把 TX FIFO 打满卡死
    }
    if (pass + 1 < dupN) vTaskDelay(pdMS_TO_TICKS(30));
  }
  // 批尾：起止都含（dupi 时只发一条，覆盖整批）
  int len = snprintf(buf, sizeof(buf), "$RECBATCH,%d,%d,%d\n", 0, n - 1, n);
  if (len > 0) { Serial1.write((const uint8_t *)buf, (size_t)len); bytes += (size_t)len; }
  // 本轮结束（**必须在关环回之前发**，否则我们自己收不到）
  len = snprintf(buf, sizeof(buf), "$RECDONE,%d\n", n);
  if (len > 0) { Serial1.write((const uint8_t *)buf, (size_t)len); bytes += (size_t)len; }
  Serial1.flush();                                      // 等 TX 真发完（环回 = 已进 RX）
  const uint32_t ms = millis() - t0;
  if (stall > 0 && g_stsTaskH) vTaskDelay(pdMS_TO_TICKS(30));
  uart_set_loop_back(UART_NUM_1, false);
  if (stall > 0 && g_stsTaskH) {
    vTaskResume(g_stsTaskH);
    Serial.printf("[rec] 台架：stsTask 已恢复 → 开始消化 RX 环里积压的 %u B\n",
                  (unsigned)bytes);
  }
  Serial.printf("[rec] 台架：灌完 %lu 条 / %u B，用时 %lu ms（%.0f B/s）\n",
                (unsigned long)sent, (unsigned)bytes, (unsigned long)ms,
                (ms > 0) ? ((double)bytes * 1000.0 / (double)ms) : 0.0);
  g_recBlastBusy = false;               // ★ 立刻放开：下一批（比如"整批重发"）可以马上开始
  vTaskDelay(pdMS_TO_TICKS(2500));      // 等 stsTask 解析 + 主循环对账，日志里留一份统计
  if (myGen == g_recBlastGen) recPrintStat();   // 期间起了新的一批就别串台
  vTaskDelete(nullptr);
}

static void recBlastBegin(int n, int skip, int badK, int dupN, int stallMs) {
  if (!EVIDENCE_ALLOW_INJECT) {   // 比赛固件：不造任何假 ACK/REC
    Serial.println("[台架] 注入已禁用（EVIDENCE_ALLOW_INJECT=0）");
    return;
  }
  if (g_recBlastBusy) { Serial.println("[rec] 台架：上一批还在灌，等它完"); return; }
  if (n <= 0 || n > REC_MAX) {
    Serial.printf("[rec] 台架：n 只认 1..%d\n", REC_MAX);
    return;
  }
  if (skip >= n) skip = -1;
  if (badK < 0) badK = 0;
  if (badK > n) badK = n;
  if (dupN < 1) dupN = 1;
  g_recBlastN = n; g_recBlastSkip = skip; g_recBlastBad = badK;
  g_recBlastDup = dupN; g_recBlastStallMs = stallMs;
  ++g_recBlastGen;
  g_recBlastBusy = true;
  Serial.printf("[rec] 台架：UART1 环回灌 %d 条 × %d 遍（跳过 i=%d，bad=%d）%s\n",
                n, dupN, skip, badK,
                (stallMs > 0) ? "，期间挂起 stsTask（测 RX 环吃不吃得下整批）" : "");
  xTaskCreatePinnedToCore(recBlastTask, "recblast", 4096, nullptr, 1, nullptr, 1);
}

// =====================================================================
// 5.1.2 上行行分发（stsTask 用；台架钩子也走这里，保证同一条路径）
// =====================================================================
static void stsDispatchLine(const char *line, bool injected) {
#if !EVIDENCE_ALLOW_INJECT
  if (injected) { Serial.printf("[sts] 注入已禁用（EVIDENCE_ALLOW_INJECT=0）：%s\n", line ? line : ""); return; }
#endif
  if (!line || !line[0]) return;
  if (strncmp(line, "$CMD,", 5) == 0) return;      // 自己的下行帧（只在环回测试里会回来）
  // ---- §5.1.4 E8 执行日志：**没有 xor**，绝不能落到下面 $ACK 的异或分支 ----
  //   顺序有讲究：$RECDONE / $RECBATCH 必须先判（$REC 是它们的前缀）
  if (strncmp(line, "$RECACK,", 8) == 0) return;   // 我们自己发的回执（环回测试会回来）
  if (strncmp(line, "$RECDONE", 8) == 0) { recDoneLine(line, injected); return; }
  if (strncmp(line, "$RECBATCH,", 10) == 0) { recBatchLine(line, injected); return; }
  if (strncmp(line, "$REC,", 5) == 0) { recLine(line, injected); return; }
  if (strncmp(line, "$ACK,", 5) == 0) { ackParseLine(line, injected); return; }
  if (strncmp(line, "$STS,", 5) == 0) { stsParseLine(line, injected); return; }
  if (line[0] == '$') { ackStoreUnknown(line, injected); return; }   // 未知上行帧：原样存
  // 非 $ 开头的噪声行：忽略（不计数，免得把"800 条"算花）
}

// 上行解析任务（协议 v1.1 §5）：2 Hz 的 $STS 和 800 条的 $ACK 突发都在这条 UART 上。
// ★ 这里的 20 ms 轮询 + 开大的 RX 环才是"24 KB 砸进来不丢"的关键：环缓冲吸收 UART 到达
//   和本任务被调度之间的抖动，本任务只管尽快把字节搬进证据环。
static void stsTask(void *arg) {
  (void)arg;
  static char line[ACK_RAW_MAX + 4];
  int n = 0;
  bool over = false;                 // 超长行：丢到下一个换行为止（别把尾巴当新行解析）
  for (;;) {
    while (Serial1.available()) {
      const int ch = Serial1.read();
      if (ch < 0) break;
      if (ch == '\n' || ch == '\r') {
        if (over) { over = false; n = 0; }
        else if (n > 0) { line[n] = 0; stsDispatchLine(line, false); n = 0; }
      } else if (over) {
        // 继续丢
      } else if (n < (int)sizeof(line) - 1) {
        line[n++] = (char)ch;
      } else {
        over = true;
        n = 0;
        g_ack.trunc++;
        g_rec.unparsable++;          // §5.1.4：超长/截断单独计数，不写卡
        Serial.printf("[rec] ✗ 不可解析（行超长 >%d B，截断丢弃）→ 查 RX 环/波特率\n",
                      (int)sizeof(line) - 2);
        g_ack.frames++;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ---------------------------------------------------------------------
// 5.1.3 台架钩子（**只给验收用，比赛绝不调用**）
// ---------------------------------------------------------------------
// 把 UART1 打成本地环回，起一个一次性任务把 n 条合成 $ACK 真写进 TX → 从 RX 回来：
// UART 环缓冲 → stsTask → 证据环 → 文件 整条链路都被真的走一遍，而主循环此时正卡在推理里。
static void ackBlastTask(void *arg) {
  const int n = (int)(intptr_t)arg;
  uart_set_loop_back(UART_NUM_1, true);
  char buf[ACK_RAW_MAX];
  int sent = 0;
  int total = 0;
  for (int i = 0; i < n; ++i) {
    int len = snprintf(buf, sizeof(buf), "$ACK,%u,1,F,40,350,-1",
                       (unsigned)((g_txSeqLast + 1u + (unsigned)i) & 0xFFFFu));
    unsigned x = 0;
    for (int k = 1; k < len; ++k) x ^= (uint8_t)buf[k];
    len += snprintf(buf + len, sizeof(buf) - (size_t)len, "*%02X\n", x);
    Serial1.write((const uint8_t *)buf, (size_t)len);     // 115200 下自然限速
    total += len;
    ++sent;
    if ((i & 31) == 0) vTaskDelay(1);                     // 别把 TX FIFO 打满卡死
  }
  Serial1.flush();
  vTaskDelay(pdMS_TO_TICKS(80));
  uart_set_loop_back(UART_NUM_1, false);
  Serial.printf("[ack] 台架：环回注入完成 %d 条 / %d B（平均 %.1f B/条）\n",
                sent, total, sent ? (double)total / (double)sent : 0.0);
  vTaskDelete(nullptr);
}

static void ackBlastBegin(int n) {
  if (!EVIDENCE_ALLOW_INJECT) {   // 比赛固件：不造任何假 ACK/REC
    Serial.println("[台架] 注入已禁用（EVIDENCE_ALLOW_INJECT=0）");
    return;
  }
  if (n <= 0 || n > 4000) { Serial.println("[ack] blast 只认 1..4000 条"); return; }
  Serial.printf("[ack] 台架：UART1 环回注入 %d 条 $ACK（30 B/条 → 约 %d B，115200 下约 %.1f s）\n",
                n, n * 30, (double)(n * 30 * 10) / 115200.0);
  xTaskCreatePinnedToCore(ackBlastTask, "ackblast", 4096, (void *)(intptr_t)n, 1, nullptr, 0);
}

// 主循环直接把 n 行灌进证据环且**不抽**（故意把环撑满，证明"溢出可观测"）
static void ackFillSync(int n) {
  if (!EVIDENCE_ALLOW_INJECT) {   // 比赛固件：不造任何假 ACK/REC
    Serial.println("[台架] 注入已禁用（EVIDENCE_ALLOW_INJECT=0）");
    return;
  }
  if (n <= 0 || n > 4000) { Serial.println("[ack] fillsync 只认 1..4000 条"); return; }
  char buf[ACK_RAW_MAX];
  const int before = (int)g_ack.drops;
  for (int i = 0; i < n; ++i) {
    int len = snprintf(buf, sizeof(buf), "$ACK,%u,1,F,40,350,-1",
                       (unsigned)((g_txSeqLast + 1u + (unsigned)i) & 0xFFFFu));
    unsigned x = 0;
    for (int k = 1; k < len; ++k) x ^= (uint8_t)buf[k];
    snprintf(buf + len, sizeof(buf) - (size_t)len, "*%02X", x);
    ackParseLine(buf, true);
  }
  Serial.printf("[ack] 台架：灌了 %d 行（环容量 %d），本批新丢 %d 条（drop 累计 %lu）\n",
                n, g_ackRingN, (int)g_ack.drops - before, (unsigned long)g_ack.drops);
}
// 主循环把这批"已发出"的指令写进 cmd_*.jsonl
void drainCmdEvidence() {
  static uint8_t flushCnt = 0;
  while (g_cmdTail != g_cmdHead) {
    uint8_t t = g_cmdTail;
    uint16_t seq = g_cmdRing[t].seq;
    uint8_t c = g_cmdRing[t].cmd, a = g_cmdRing[t].arg;
    uint32_t tMs = g_cmdRing[t].tMs;
    g_cmdTail = (uint8_t)((t + 1) & (CMD_RING - 1));
    if (g_evidenceOpen && g_cmdFh) {
      g_cmdFh.printf("{\"t\":%lu,\"line\":\"$CMD,%u,%s,%d\"}\n",
                     (unsigned long)tMs, (unsigned)seq, cmdName(c), (int)a);
      // 不 flush 的话断电/复位后 cmd_*.jsonl 就是 0 字节；但每条都 flush 会拖帧率，
      // 所以每 5 条（0.5 秒）落一次盘。
      if (++flushCnt >= 5) { flushCnt = 0; g_cmdFh.flush(); }
    }
  }
}

// =====================================================================
// 6. 证据落盘 —— SD 优先，LittleFS 兜底
// =====================================================================
// ★★ 为什么必须挪到 SD（2026-11-25 实测事故，别再改回小分区）：
//   内部 LittleFS 只有 1 MB，而 /logs/cmd_*.jsonl + run_*.jsonl 是**一直追加**的
//   （实测 253 KB + 212 KB，约 250 B/s 在长），加 60 张 f*.jpg 就到 606 KB。
//   写满后 lfs 报 "No more free space"，**连存图都会失败**：快门写 /frames/shot.jpg 时
//   f.write() 返回满额、但 close() 里 flush 只落下一块 4096 B → 卡上是截断的坏 JPEG，
//   电脑侧 p 回来永远缺 EOI，表现为"取图不完整 / 100% 失败"。
//   证据不是"顺便存"，它能把整个分区写死，所以：
//       SD 可用   → 证据根目录 = "/sdcard"（SD 上 /logs /frames，15 GB 用不完）
//       SD 不可用 → 退回内部 LittleFS（""，也就是原来的行为），并且带空间护栏
//   `d` / `p` / `c` 三条命令同时认这两个根，老的 pc\export_evidence.py 不用改。
static bool g_evOnSd     = false;   // 本次上电证据到底落在哪
static bool g_evRootDone = false;   // evPickRoot() 只跑一次（SD 掉了也别反复重挂）

const char *evRoot() { return g_evOnSd ? "/sdcard" : ""; }

// 当前证据根的剩余字节（粗算，用来做护栏；不追求精确）
static size_t evFreeBytes() {
  if (g_evOnSd) {
    if (!g_sdMounted || SD_MMC.cardType() == CARD_NONE) return 0;
    uint64_t t = SD_MMC.totalBytes(), u = SD_MMC.usedBytes();
    return (size_t)(t > u ? (t - u) : 0);
  }
  const size_t t = (size_t)LittleFS.totalBytes(), u = (size_t)LittleFS.usedBytes();
  return t > u ? (t - u) : 0;
}

// 选证据根：SD 挂得上、能建目录、能打开目录 → 用 SD
static void evPickRoot() {
  g_evOnSd = false;
  if (sdMount(false)) {
    SD_MMC.mkdir("/logs");
    SD_MMC.mkdir("/frames");
    File t = SD_MMC.open("/frames");        // 卡只读/坏块时这里才会失败
    if (t) { t.close(); g_evOnSd = true; }
  }
  Serial.printf("[ev] 证据根目录 = %s（%s）  LittleFS 已用 %u/%u B，SD 已用 %llu/%llu MB\n",
                g_evOnSd ? "/sdcard" : "内部 LittleFS",
                g_evOnSd ? "SD 可用，日志/原帧/快门图都写到卡上" :
                           "SD 不可用 → 退回内部 flash（带 128 KB 空间护栏）",
                (unsigned)LittleFS.usedBytes(), (unsigned)LittleFS.totalBytes(),
                (unsigned long long)(g_sdMounted ? SD_MMC.usedBytes() / (1024ULL * 1024ULL) : 0ULL),
                (unsigned long long)(g_sdMounted ? SD_MMC.totalBytes() / (1024ULL * 1024ULL) : 0ULL));
}

static void evEnsureRoot() {
  if (g_evRootDone) return;
  g_evRootDone = true;
  evPickRoot();
}

// 按路径前缀选文件系统。★ SD_MMC 的挂载点前缀（"/sdcard"）是库自己加的，
// 所以传进 SD_MMC.open() 之前必须把 "/sdcard" 剥掉，否则会变成 /sdcard/sdcard/...
static File evOpen(const char *path, bool write) {
  if (strncmp(path, "/sdcard", 7) == 0) {
    if (!sdMount(false)) return File();
    return SD_MMC.open(path + 7, write ? FILE_WRITE : FILE_READ);
  }
  return LittleFS.open(path, write ? FILE_WRITE : FILE_READ);
}

// 列一个证据目录。onSd=true 时打印 "/sdcard/..." 全路径（p 命令要用这个路径）
static void listDirEv(bool onSd, const char *dir, const char *tag) {
  File root = onSd ? SD_MMC.open(dir) : LittleFS.open(dir);
  if (!root) return;
  for (File f = root.openNextFile(); f; f = root.openNextFile()) {
    if (onSd) Serial.printf("%s /sdcard%s/%s %u\n", tag, dir, f.name(), (unsigned)f.size());
    else      Serial.printf("%s %s %u\n", tag, f.name(), (unsigned)f.size());
    f.close();
  }
  root.close();
}

// 清一个证据目录，返回删掉的文件数
static int clearDirEv(bool onSd, const char *dir) {
  File d = onSd ? SD_MMC.open(dir) : LittleFS.open(dir);
  if (!d) return 0;
  int n = 0;
  for (File f = d.openNextFile(); f; f = d.openNextFile()) {
    String name = f.name();
    f.close();
    String p = String(dir) + "/" + name;
    const bool ok = onSd ? SD_MMC.remove(p.c_str()) : LittleFS.remove(p);
    if (ok) n++;
  }
  d.close();
  return n;
}

// ---- 5.1.4 一轮的开始/收尾（**只在主循环里调**，和 evidenceOpen/Close 同处）----
//   ★ 文件句柄只由主循环碰：stsTask 只解析/计数，落盘和收口都在这里。
static void recRoundBegin() {
  recResetState(nullptr);
  if (g_recFileOpen) { g_recFh.close(); g_recFileOpen = false; }
  g_recFh = File();
  if (!g_pp.recfile) {
    Serial.println("[rec] recfile=0 → 本轮 $REC 只计数、不落盘（$RECACK 照发）");
    return;
  }
  char p[80];
  snprintf(p, sizeof(p), "%s/logs/rec_%03d.jsonl", evRoot(), g_runIndex);
  g_recFh = evOpen(p, true);
  g_recFileOpen = (bool)g_recFh;
  if (!g_recFileOpen) {
    Serial.printf("[rec] ⚠ 打不开 %s → 本轮 $REC 只计数、不落盘\n", p);
    return;
  }
  Serial.printf("[rec] 开始记录 → %s（$REC 逐条一行，每 32 行 flush；"
                "$RECDONE 后等 %d ms 对账）\n", p, g_pp.recwait);
}

static void recRoundEnd() {
  if (!g_recFileOpen && g_rec.frames == 0 && g_rec.total == 0) return;   // 本轮没它的事
  uint32_t sz = 0;
  if (g_recFileOpen) {
    g_recFh.flush();
    sz = (uint32_t)g_recFh.size();
    g_recFh.close();
    g_recFileOpen = false;
  }
  g_recFh = File();
  Serial.printf("[rec] 本轮收尾：got=%lu total=%lu miss=%lu dup=%lu bad=%lu "
                "unparsable=%lu retry=%lu ack=%s 落盘=%lu 行/%lu 字节（盘上 %lu）\n",
                (unsigned long)g_rec.got, (unsigned long)g_rec.total,
                (unsigned long)g_rec.miss, (unsigned long)g_rec.dup,
                (unsigned long)g_rec.badrec, (unsigned long)g_rec.unparsable,
                (unsigned long)g_rec.retry, recAckName(),
                (unsigned long)g_rec.written, (unsigned long)g_rec.bytes,
                (unsigned long)sz);
  g_rec.wantDone = false;
}

// 把 rec_<run>.jsonl 从卡上**回读**一遍：行数 / 坏行 / 首行 / 末行（落盘复核）
static void recVerifyFile() {
  if (g_recFileOpen) g_recFh.flush();
  char p[80];
  snprintf(p, sizeof(p), "%s/logs/rec_%03d.jsonl", evRoot(), g_runIndex);
  File f = evOpen(p, false);
  if (!f) {
    Serial.printf("[rec] NG 打不开 %s（没落盘？）\n", p);
    return;
  }
  uint32_t lines = 0, badLines = 0;
  char first[200] = {0}, last[200] = {0}, ln[220];
  while (f.available()) {
    size_t k = f.readBytesUntil('\n', ln, sizeof(ln) - 1);
    if (k == 0) break;
    ln[k] = 0;
    while (k && (ln[k - 1] == '\r')) ln[--k] = 0;
    if (!k) continue;
    ++lines;
    if (strncmp(ln, "{\"i\":", 5) != 0) ++badLines;
    if (lines == 1) snprintf(first, sizeof(first), "%s", ln);
    snprintf(last, sizeof(last), "%s", ln);
  }
  const unsigned fsz = (unsigned)f.size();
  f.close();
  Serial.printf("[rec] 文件 %s %u 字节 行数=%lu 坏行=%lu\n",
                p, fsz, (unsigned long)lines,
                (unsigned long)badLines);
  Serial.printf("[rec] 首行 %s\n", first);
  Serial.printf("[rec] 末行 %s\n", last);
}

// 打印 rec_<run>.jsonl 的前 n 行原文
static void recPrintHead(int n) {
  if (n <= 0) n = 3;
  if (g_recFileOpen) g_recFh.flush();
  char p[80];
  snprintf(p, sizeof(p), "%s/logs/rec_%03d.jsonl", evRoot(), g_runIndex);
  File f = evOpen(p, false);
  if (!f) { Serial.printf("[rec] NG 打不开 %s\n", p); return; }
  char ln[220];
  int cnt = 0;
  while (f.available() && cnt < n) {
    size_t k = f.readBytesUntil('\n', ln, sizeof(ln) - 1);
    if (k == 0) break;
    ln[k] = 0;
    while (k && (ln[k - 1] == '\r')) ln[--k] = 0;
    if (!k) continue;
    Serial.printf("[rec] L%d %s\n", ++cnt, ln);
  }
  f.close();
}

void evidenceOpen() {
  if (g_evidenceOpen) return;
  evEnsureRoot();
  // 护栏：只有退到 LittleFS 时才需要（SD 上 15 GB，用不着）
  if (!g_evOnSd && evFreeBytes() < (128u << 10)) {
    Serial.printf("[ev] ⚠ LittleFS 只剩 %u KB（<128 KB）→ 本轮不落日志，"
                  "免得写满分区把存图也堵死（敲 c 清证据）\n",
                  (unsigned)(evFreeBytes() / 1024));
    return;
  }
  g_runIndex++;
  char p[80];
  snprintf(p, sizeof(p), "%s/logs/run_%03d.jsonl", evRoot(), g_runIndex);
  g_logFh = evOpen(p, true);
  snprintf(p, sizeof(p), "%s/logs/cmd_%03d.jsonl", evRoot(), g_runIndex);
  g_cmdFh = evOpen(p, true);
  // ★ ack_*.jsonl 必须**在 cmd 的 open 之后**再改 p（否则 g_cmdFh 打开的是 ack 路径，
  //   10 Hz 指令证据会写进 ack 文件 —— 2026-12 实测踩过，别把这两行顺序倒回来）
  snprintf(p, sizeof(p), "%s/logs/ack_%03d.jsonl", evRoot(), g_runIndex);
  g_ackFh = evOpen(p, true);
  g_evidenceOpen = (bool)g_logFh;
  g_evidenceOpen = (bool)g_logFh;
  ackSnapNow();                     // 本轮上行计数从 0 开始算
  recRoundBegin();   // §5.1.4：开 /logs/rec_<run>.jsonl + 位图清零

  char meta[80];
  snprintf(meta, sizeof(meta), "%s/logs/meta_%03d.json", evRoot(), g_runIndex);
  File mf = evOpen(meta, true);
  if (mf) {
    mf.printf("{\"run\":%d,\"infer\":\"%s\",\"model\":\"zone2_int8_tflm\",\"input\":%d,"
              "\"arena_at\":\"%s\",\"psram\":%u,\"fw_build\":\"%s %s\",\"start_ms\":%lu,"
              "\"infer_every\":%d,\"arena\":%u}\n",
              g_runIndex, g_infer ? g_infer->name() : "none",
              MODEL_INPUT, g_infer ? g_infer->arenaLoc() : "-",
              (unsigned)ESP.getPsramSize(), __DATE__, __TIME__,
              (unsigned long)millis(), INFER_EVERY_FRAMES,
              (unsigned)(g_infer ? g_infer->arenaUsed() : 0));
    mf.close();
  }
  Serial.printf("[ev] 开始记录 run %d（%s/logs/run_%03d.jsonl，%s）\n",
                g_runIndex, evRoot(), g_runIndex, g_evOnSd ? "SD" : "LittleFS");
}

void evidenceClose() {
  recRoundEnd();                 // §5.1.4：rec_<run>.jsonl flush+close+本轮统计
  if (g_logFh) g_logFh.close();
  if (g_cmdFh) g_cmdFh.close();
  if (g_ackFh) { g_ackFh.flush(); g_ackFh.close(); }
  g_evidenceOpen = false;
  // ---- 每轮结束打一行：本轮到底收到多少条（和 800 条对不上就一眼看出来）----
  {
    const uint32_t nOk    = g_ack.ok - g_ackSnap.ok;
    const uint32_t nBad   = g_ack.bad - g_ackSnap.bad;
    const uint32_t nUnk   = g_ack.unknown - g_ackSnap.unknown;
    const uint32_t nTrunc = g_ack.trunc - g_ackSnap.trunc;
    const uint32_t nDrop  = g_ack.drops - g_ackSnap.drops;
    const uint32_t nBytes = g_ack.bytes - g_ackSnap.bytes;
    const uint32_t nAll   = nOk + nBad + nUnk + nTrunc;
    Serial.printf("[ack] 本轮收到 %lu 条（%lu B，平均 %.1f B/条）：parsed=%lu bad=%lu "
                  "未知=%lu 超长=%lu 溢出(环满)=%lu timeout=%lu nack=%lu\n",
                  (unsigned long)nAll, (unsigned long)nBytes,
                  nAll ? (double)nBytes / (double)nAll : 0.0,
                  (unsigned long)nOk, (unsigned long)nBad, (unsigned long)nUnk,
                  (unsigned long)nTrunc, (unsigned long)nDrop,
                  (unsigned long)g_ack.timeout, (unsigned long)g_ack.nack);
    if (nAll > 0 && nAll < 700)
      Serial.printf("[ack] ⚠ 本轮只有 %lu 条（电控缓存最多 800 条）→ 查 rxbuf/KB、"
                    "drop=%lu、trunc=%lu\n", (unsigned long)nAll,
                    (unsigned long)nDrop, (unsigned long)nTrunc);
  }
  g_evidenceOpen = false;
}

void evidenceFrame(const camera_fb_t *fb) {
  if (g_savedFrames >= MAX_SAVED_FRAMES) return;
  evEnsureRoot();
  // 护栏：退到 LittleFS 时留 32 KB 余量，绝不让"写原帧"把分区写死（写死之后
  // 连快门存图都会失败，这条连锁 2026-11-25 踩过）
  if (!g_evOnSd && evFreeBytes() < (32u << 10)) {
    static bool warned = false;
    if (!warned) { warned = true;
      Serial.printf("[ev] ⚠ LittleFS 只剩 %u KB → 停止存原帧（敲 c 清证据）\n",
                    (unsigned)(evFreeBytes() / 1024)); }
    return;
  }
  char p[80];
  snprintf(p, sizeof(p), "%s/frames/f%05d.jpg", evRoot(), g_frameSeq);
  File f = evOpen(p, true);
  if (!f) { Serial.printf("[ev] 写原帧失败（%s 空间不足？）\n", p); return; }
  f.write(fb->buf, fb->len);
  f.close();
  g_savedFrames++;
}

// =====================================================================
// 7. 决策
// =====================================================================
// 与旧版的差别（全部有数据支撑，见 docs\阈值标定记录.md）：
//   1. 进入判定不再用"像素数/单一面积阈值"，改成
//        y_est(物理位置) + 底边比例 + 面积比例(仅做下限)，
//      全部是**比例量**，与分辨率无关；连续满足 ≥2 s 用时间戳累加。
//   2. 转向死区改成滞环（DEAD_ON / DEAD_OFF），单次转角由 turnMs 时间截断。
//   3. 直行强度由"每帧位移预算 ÷ 实测帧周期"算出，arg 托底后用占空比补。
Decision decide(const Det *dets, int n, int w, int h, float cycleMs) {
  Decision d;
  memset(&d, 0, sizeof(d));
  d.cmd = 0; d.arg = FWD_ARG_MIN; d.turnCmd = 3; d.turnArg = 0;
  d.turnMs = 0; d.runMs = 0; d.yEst = -1.0e6f;

  const Det *blue = nullptr;
  float best = 0.0f;
  for (int i = 0; i < n; ++i) {
    if (dets[i].cls == 0 && dets[i].conf > best) { best = dets[i].conf; blue = &dets[i]; }
  }
  d.conf = best;
  if (!blue || blue->conf < CONF_MIN_ENTER) {
    // 没看见蓝区（连进入判定的宽松门都过不了）：慢速爬行找目标
    int a = FWD_ARG_MIN;
    float duty = 1.0f;
    speedForBudget(STEP_MM_FAR, cycleMs, &a, &duty);
    d.cmd = 0; d.arg = a;
    d.runMs = (uint32_t)(duty * cycleMs);
    d.turnCmd = 3; d.turnArg = 0; d.turnMs = 0;
    return d;                                   // hasBlue=false
  }

  d.hasBlue = true;
  const float cx = (blue->x0 + blue->x1) * 0.5f;
  d.e         = (cx - w * 0.5f) / (w * 0.5f);
  d.areaRatio = ((blue->x1 - blue->x0) * (blue->y1 - blue->y0)) / (float)(w * h);
  d.bottomY   = blue->y1 / (float)h;
  d.topY      = blue->y0 / (float)h;
  d.yEst      = estYFromTop(d.topY, w, h);

  // ---- 速度：按"每帧位移预算"给 (arg, 占空比) ----
  const bool near = (d.yEst >= NEAR_Y_MM);
  int   fwdArg = FWD_ARG_MIN;
  float duty   = 1.0f;
  speedForBudget(near ? STEP_MM_NEAR : STEP_MM_FAR, cycleMs, &fwdArg, &duty);

  // ---- 转向：滞环决定转不转，转角由时间截断 ----
  // 滞环状态放在静态变量里（开环底盘最怕的就是"转一下再转回来"）
  // 置信度低于 CONF_MIN 时只用于进入判定，不用它的 e 去转向（e 不可信）。
  static bool latch = false;
  const float ae = fabsf(d.e);
  const bool steerOk = (blue->conf >= CONF_MIN);
  if (!steerOk) latch = false;
  if (steerOk && !latch && ae > DEAD_ON)  latch = true;
  if (latch  && (!steerOk || ae < DEAD_OFF)) latch = false;

  uint32_t turnMs = 0;
  if (latch) {
    float deg = TURN_GAIN_DEG_PER_E * (ae - DEAD_OFF);
    const float dmax = near ? TURN_MAX_DEG_NEAR : TURN_MAX_DEG_FAR;
    if (deg < TURN_MIN_DEG) deg = TURN_MIN_DEG;
    if (deg > dmax)         deg = dmax;
    // 原地旋转：速率 = 满力偏航速率 × arg/100（底盘只会自转，没有前进耦合）
    const float rate = YAW_DEG_S_AT_ARG100 * (TURN_ARG / 100.0f);   // °/s（推算）
    turnMs = (uint32_t)(deg / rate * 1000.0f);
    if (turnMs < 150) turnMs = 150;
    if (turnMs > (uint32_t)(0.60f * cycleMs)) turnMs = (uint32_t)(0.60f * cycleMs);
    d.turnCmd = (d.e < 0) ? 1 : 2;         // e<0 蓝区在左 → L
    d.turnArg = TURN_ARG;
  }
  d.turnMs = turnMs;

  // ---- 直行段：周期里剩下的时间按占空比走，走完停车等下一次决策 ----
  const float span = (cycleMs > (float)turnMs) ? (cycleMs - (float)turnMs) : 0.0f;
  d.runMs = (uint32_t)(fminf(1.0f, duty) * span);
  d.cmd = 0; d.arg = fwdArg;
  return d;
}

// 把一次决策翻译成 10 Hz 指令任务要发的"两段计划"：
//   [转向 turnMs] → [直行 runMs] → 剩下的一律 S
// 为什么必须这样：主循环每次决策要 2.6 秒，光把 arg 调小限不住"一次转过头"；
// 只有把转向限制成一小段时间，单次转角的**上界**才与转速估算准不准无关。
void applyDecision(const Decision &d) {
  if (d.turnMs > 0) {
    segSet(0, d.turnCmd, d.turnArg, d.turnMs);   // 先转一小段（小步修正）
    segSet(1, 0, d.arg, d.runMs);                // 再按占空比走一段
  } else {
    segSet(0, 0, d.arg, d.runMs);                // 只走，不转
    segSet(1, 3, 0, 0);
  }
  g_txCmd = d.cmd; g_txArg = d.arg;
}

// =====================================================================
// 8.2 离散模式（mode 2）状态机 —— 拍一张 → 静止推理 → 精确动作 → 停 → 再拍
// =====================================================================
// 用户的核心要求，逐条落到代码里：
//   ① "三张照片是理想情况" —— 每转完一次都回 S_SNAP **重新拍**，第 2 张及以后
//      就是用来再修一次的（现场转多/转少都会被下一张看到）；只有 |Δθ| ≤ align 的
//      **那一张**照片才允许拿去算前进时长（planDecide 的 aligned 分支）。
//   ② "推理期间车必须绝对静止" —— g_motionArmed 是唯一闸门：S_INFER 里清零，10 Hz
//      任务的 mode 2 分支只看它，因此这段时间只可能发 S；进 S_INFER 之前还会把两段
//      计划显式写成 S，防止上一次动作的尾巴漏出去。
//   ③ 预防措施 —— 旋转阶段蓝区消失 → 左转 90°（BLIND_FIX）；只见红不见蓝 → 右转 45°
//      （RED_ONLY_FIX）；两者单次都被截到 SINGLE_TURN_MAX_DEG(45°)。
//   ④ "确认转对角度后要记下相对出发累计转了多少度" —— g_pl.cumDeg（右正左负），
//      每次转向动作**发出时**累加，[plan] / run jsonl / plan 命令里都能看到。
//
// 迁移图（和用户给的图一一对应）：
//   S_IDLE → S_SNAP → S_INFER → S_DECIDE
//     S_DECIDE ├ 蓝区 conf ≥ CONF_MIN_BLUE 且 |Δθ| ≤ align → aligned=1 → S_DRIVE / S_VERIFY
//              ├ 蓝区 conf ≥ CONF_MIN_BLUE 但没对准          → S_TURN(Δθ)
//              ├ 没蓝、有红（conf ≥ CONF_MIN）               → S_TURN(右 45°)
//              └ 蓝红都没有                                  → S_TURN(左 90°)
//     S_TURN / S_DRIVE 时长到 → 强制 S → 回 S_SNAP 再拍
//     S_VERIFY 满足 → S（停稳 STOP_CONFIRM_MS=2s）→ S_DONE；不满足 → 回 S_SNAP
//   超限 → S_FAIL（单次 45° / 累计 ±180° / BLIND≤2 / RED≤3 / 拍照≤8）

// ---- 参数：默认值 / 打印 / 赋值 / 存盘 / 读回 ----
#define PLAN_PARAM_PATH_SD   "/zone2/params.txt"   // SD 上的固定位置（现场换卡也找得到）
#define PLAN_PARAM_PATH_LFS  "/zone2_params.txt"   // SD 不可用时的兜底

static void planParamsDefault() {
  g_pp.degps = 35.0f; g_pp.mmps = 600.0f; g_pp.lag = 150;
  g_pp.align = 11.0f; g_pp.turnarg = 50; g_pp.fwdarg = 40;
  g_pp.gain = 30.0f;  g_pp.ytarget = 1050.0f; g_pp.pitch = CAM_PITCH_DEG;
  // mode 3
  g_pp.padnear = TS_PAD_NEAR_DEF; g_pp.padfar = TS_PAD_FAR_DEF;
  g_pp.ytx = TS_YTARGET_X_DEF;    g_pp.yty = TS_YTARGET_Y_DEF;
  g_pp.tspitch = TS_PITCH_FIX_DEF; g_pp.ubias = TS_U_BIAS_DEF;
  g_pp.useyolo = 1;
  g_pp.rarg = g_pp.fwdarg;
  g_pp.revmax = TS_REV_MAX_DEF;
  g_pp.vfrac = TS_VFRAC_DEF;
  g_pp.ackmargin = ACK_MARGIN_DEF;
  g_pp.ackauto   = 1;
  g_pp.rxbuf     = 32;              // UART1 RX 环缓冲 KB（重启生效）
  g_pp.acktrig   = 0;               // 0=any 1=ack                 // 1=自适应（默认）0=强制定时
  g_pp.recfile   = 1;               // $REC 逐条落盘（默认开）
  g_pp.recwait   = 1000;            // $RECDONE 后等 1 s 再对账
}

static void planPrintParams(const char *tag) {
  Serial.printf("%s degps=%.2f mmps=%.1f lag=%d align=%.2f turnarg=%d fwdarg=%d "
                "gain=%.2f ytarget=%.1f pitch=%.2f\n",
                tag, (double)g_pp.degps, (double)g_pp.mmps, g_pp.lag, (double)g_pp.align,
                g_pp.turnarg, g_pp.fwdarg, (double)g_pp.gain, (double)g_pp.ytarget,
                (double)g_pp.pitch);
  // 折算后的**实际**速率：改完参数一眼能看出"到底会转多快、走多快"
  // ★ 底盘只会原地转：转向速率 = degps × turnarg/100，转向段不走直线。
  Serial.printf("%s 实际速率：原地转 %.2f°/s（= degps %.2f × turnarg %d/100）  "
                "直行 %.1f mm/s（= mmps %.1f × fwdarg %d/100）\n",
                tag, (double)rotRate((float)g_pp.turnarg), (double)g_pp.degps,
                g_pp.turnarg, (double)fwdRate((float)g_pp.fwdarg),
                (double)g_pp.mmps, g_pp.fwdarg);
  Serial.printf("%s mode3 padnear=%.2f padfar=%.2f ytx=%.0f yty=%.0f "
                "tspitch=%.3f ubias=%.3f useyolo=%d fixes<=%d rarg=%d revmax=%.0f "
                "vfrac=%.2f\n",
                tag, (double)g_pp.padnear, (double)g_pp.padfar,
                (double)g_pp.ytx, (double)g_pp.yty, (double)g_pp.tspitch,
                (double)g_pp.ubias, g_pp.useyolo, TS_MAX_FIXES, g_pp.rarg,
                (double)g_pp.revmax, (double)g_pp.vfrac);
  Serial.printf("%s ack ackmargin=%dms ackauto=%d acktrig=%s rxbuf=%dKB"
                "（acktrig: any=收到任何合法 $ACK 就放行 / ack=只认 done=1）\n",
                tag, g_pp.ackmargin, g_pp.ackauto, ackTrigName(), g_pp.rxbuf);
  Serial.printf("%s rec recfile=%d（1=$REC 逐条落盘 /logs/rec_<run>.jsonl）"
                " recwait=%dms（$RECDONE 后对账窗口）\n", tag, g_pp.recfile, g_pp.recwait);
}

// set 的值不一定是数字（acktrig 要写 any / ack）—— 统一在这里翻译成数值，
// 这样 planParamApply 仍然只有一套数值校验。
static float planParamValue(const String &k, const String &v) {
  if (k == "acktrig") {
    String s = v;
    s.toLowerCase();
    if (s == "any") return 0.0f;
    if (s == "ack") return 1.0f;
  }
  return v.toFloat();
}

// 只读 params.txt 里的 rxbuf（**必须在 Serial1.begin() 之前**跑，所以单独一个函数：
// 这时 planParamsLoad() 还没执行、摄像头/模型都没起来，能用的只有 SD / LittleFS）
static int planParamEarlyRxbufKB() {
  static char buf[1024];
  int n = -1;
  if (sdMount(false)) {
    File f = SD_MMC.open(PLAN_PARAM_PATH_SD, FILE_READ);
    if (f) { n = (int)f.read((uint8_t *)buf, sizeof(buf) - 1); f.close(); }
  }
  if (n <= 0) {
    File f = LittleFS.open(PLAN_PARAM_PATH_LFS, FILE_READ);
    if (f) { n = (int)f.read((uint8_t *)buf, sizeof(buf) - 1); f.close(); }
  }
  if (n <= 0) return -1;
  buf[n] = 0;
  char *save = nullptr;
  for (char *ln = strtok_r(buf, "\r\n", &save); ln; ln = strtok_r(nullptr, "\r\n", &save)) {
    if (ln[0] == '#' || ln[0] == 0) continue;
    char k[24] = {0};
    int v = 0;
    if (sscanf(ln, "%23s %d", k, &v) == 2 && !strcmp(k, "rxbuf")) return v;
  }
  return -1;
}

// 0 = 已应用；1 = 未知参数；2 = 数值超范围。
// 串口 set 与 params.txt 走同一个函数，避免两套解析对不上。
static int planParamApply(const char *k, float v) {
  if (!strcmp(k, "degps"))   { if (v >= 1.0f && v <= 2000.0f)   { g_pp.degps = v; return 0; } return 2; }
  if (!strcmp(k, "mmps"))    { if (v >= 10.0f && v <= 20000.0f) { g_pp.mmps = v; return 0; } return 2; }
  if (!strcmp(k, "lag"))     { if (v >= -2000.0f && v <= 3000.0f) { g_pp.lag = (int)lroundf(v); return 0; } return 2; }
  if (!strcmp(k, "align"))   { if (v >= 0.0f && v <= 90.0f)     { g_pp.align = v; return 0; } return 2; }
  if (!strcmp(k, "turnarg")) { if (v >= 1.0f && v <= 100.0f)    { g_pp.turnarg = (int)lroundf(v); return 0; } return 2; }
  if (!strcmp(k, "fwdarg"))  { if (v >= 1.0f && v <= 100.0f)    { g_pp.fwdarg = (int)lroundf(v); return 0; } return 2; }
  if (!strcmp(k, "gain"))    { if (v >= 1.0f && v <= 200.0f)    { g_pp.gain = v; return 0; } return 2; }
  if (!strcmp(k, "ytarget")) { if (v >= 0.0f && v <= 1500.0f)   { g_pp.ytarget = v; return 0; } return 2; }
  // 俯角：允许 5~30°。>30° 蓝区远边会出画面上沿（top 被钳到 0 → yest 偏 +100 mm 以上），
  // 所以这里直接挡住，而不是让人现场试出来（sim\report.md 3.2 的硬上限）。
  if (!strcmp(k, "pitch"))   { if (v >= 5.0f && v <= 30.0f)     { g_pp.pitch = v; return 0; } return 2; }
  // ---- mode 3 ----
  // padnear/padfar：色垫**可见彩色边界**的实测世界 y（标定 762.05 / 1482.50）。
  // 留出 ±120 mm 的调整范围：现场重标一次就能改，不许为了这两个数重编译。
  if (!strcmp(k, "padnear")) { if (v >= 600.0f && v <= 900.0f)  { g_pp.padnear = v; return 0; } return 2; }
  if (!strcmp(k, "padfar"))  { if (v >= 1300.0f && v <= 1600.0f){ g_pp.padfar = v; return 0; } return 2; }
  if (!strcmp(k, "ytarget_x")) { if (v >= 0.0f && v <= 1500.0f) { g_pp.ytx = v; return 0; } return 2; }
  if (!strcmp(k, "ytarget_y")) { if (v >= 0.0f && v <= 1500.0f) { g_pp.yty = v; return 0; } return 2; }
  // 老名字 ytarget 仍可用：mode 3 里它就是 ytarget_y（mode 2 的 ytarget 语义不变）
  if (!strcmp(k, "tspitch")) { if (v >= 5.0f && v <= 55.0f)     { g_pp.tspitch = v; return 0; } return 2; }
  if (!strcmp(k, "ubias"))   { if (v >= -20.0f && v <= 20.0f)   { g_pp.ubias = v; return 0; } return 2; }
  if (!strcmp(k, "useyolo")) { if (v >= 0.0f && v <= 1.0f)      { g_pp.useyolo = (int)lroundf(v); return 0; } return 2; }
  // 倒车：力度（z 已实现 'B' fwd=-arg，占空比上限 40% 由电控兜）与最大距离
  if (!strcmp(k, "rarg"))    { if (v >= 1.0f && v <= 100.0f)    { g_pp.rarg = (int)lroundf(v); return 0; } return 2; }
  if (!strcmp(k, "revmax"))  { if (v >= 10.0f && v <= 500.0f)   { g_pp.revmax = v; return 0; } return 2; }
  // 验证拍位置（总行程的百分之几）。0.3 = 车头 y≈510 处，三条线全可见（仿真结论）
  if (!strcmp(k, "vfrac"))   { if (v >= 0.05f && v <= 1.0f)     { g_pp.vfrac = v; return 0; } return 2; }
  // ---- 动作完成回执（$ACK 驱动的流程，§5.1.1）----
  if (!strcmp(k, "ackmargin")) { if (v >= 0.0f && v <= 10000.0f) { g_pp.ackmargin = (int)lroundf(v); return 0; } return 2; }
  if (!strcmp(k, "ackauto"))   { if (v >= 0.0f && v <= 1.0f)     { g_pp.ackauto = (int)lroundf(v); return 0; } return 2; }
  // UART1 RX 环缓冲（KB）：1~64。**重启生效**（setRxBufferSize 必须在 begin 之前）
  if (!strcmp(k, "rxbuf"))    { if (v >= 1.0f && v <= 64.0f)    { g_pp.rxbuf = (int)lroundf(v); return 0; } return 2; }
  // 触发模式：0=any（默认）1=ack
  if (!strcmp(k, "acktrig"))  { if (v >= 0.0f && v <= 1.0f)     { g_pp.acktrig = (int)lroundf(v); return 0; } return 2; }
  // ---- E8 执行日志（§5.1.4）----
  if (!strcmp(k, "recfile"))   { if (v >= 0.0f && v <= 1.0f)     { g_pp.recfile = (int)lroundf(v); return 0; } return 2; }
  if (!strcmp(k, "recwait"))   { if (v >= 0.0f && v <= 10000.0f) { g_pp.recwait = (int)lroundf(v); return 0; } return 2; }
  return 1;
}

// 存盘：SD 优先（LittleFS 只有 1 MB，实测常被证据写满，所以只做兜底）。
// 返回 1=SD 2=LittleFS 0=都没写进（只在本机内存里）。
static int planParamsSave(const char *why) {
  char buf[1024];
  const int n = snprintf(buf, sizeof(buf),
      "# zone2_nav 离散/单拍参数（串口 set 自动写这里；删掉即恢复默认）\n"
      "degps %.3f\nmmps %.3f\nlag %d\nalign %.3f\nturnarg %d\nfwdarg %d\ngain %.3f\n"
      "ytarget %.1f\npitch %.3f\n"
      "padnear %.3f\npadfar %.3f\nytarget_x %.1f\nytarget_y %.1f\n"
      "tspitch %.4f\nubias %.4f\nuseyolo %d\nrarg %d\nrevmax %.1f\nvfrac %.3f\n"
      "ackmargin %d\nackauto %d\n"
      "rxbuf %d\nacktrig %d\nrecfile %d\nrecwait %d\n",
      (double)g_pp.degps, (double)g_pp.mmps, g_pp.lag, (double)g_pp.align,
      g_pp.turnarg, g_pp.fwdarg, (double)g_pp.gain, (double)g_pp.ytarget,
      (double)g_pp.pitch,
      (double)g_pp.padnear, (double)g_pp.padfar,
      (double)g_pp.ytx, (double)g_pp.yty, (double)g_pp.tspitch,
      (double)g_pp.ubias, g_pp.useyolo, g_pp.rarg, (double)g_pp.revmax,
      (double)g_pp.vfrac, g_pp.ackmargin, g_pp.ackauto, g_pp.rxbuf, g_pp.acktrig, g_pp.recfile, g_pp.recwait);
  const char *where = "SD/LittleFS 都写不进（只在本机内存里，重启丢）";
  int whereId = 0;

  if (sdMount(false)) {
    SD_MMC.mkdir("/zone2");
    File f = SD_MMC.open(PLAN_PARAM_PATH_SD, FILE_WRITE);
    if (f) {
      const size_t w = f.print(buf);
      f.flush();
      f.close();
      File chk = SD_MMC.open(PLAN_PARAM_PATH_SD, FILE_READ);
      const size_t sz = chk ? (size_t)chk.size() : 0;
      if (chk) chk.close();
      if (w == (size_t)n && sz == (size_t)n) { where = PLAN_PARAM_PATH_SD "（SD）"; whereId = 1; }
      else Serial.printf("[plan] ⚠ 参数落盘复核不符（写 %u，卡上 %u，应为 %d）\n",
                         (unsigned)w, (unsigned)sz, n);
    }
  }
  if (whereId == 0) {
    // LittleFS 兜底：先看余量，别把分区写死（写死之后连存图都会失败）
    const size_t tot = (size_t)LittleFS.totalBytes(), used = (size_t)LittleFS.usedBytes();
    if (tot > used && (tot - used) > (8u << 10)) {
      File f = LittleFS.open(PLAN_PARAM_PATH_LFS, FILE_WRITE);
      if (f) { f.print(buf); f.flush(); f.close(); where = PLAN_PARAM_PATH_LFS "（LittleFS）"; whereId = 2; }
    }
  }
  Serial.printf("[plan] 参数已保存（%s）→ %s\n", why, where);
  return whereId;
}

// 读回：返回应用了几项；-1 = 没有文件（用默认值）
static int planParamsLoad() {
  char buf[1024];
  int n = -1;
  if (sdMount(false)) {
    File f = SD_MMC.open(PLAN_PARAM_PATH_SD, FILE_READ);
    if (f) { n = (int)f.read((uint8_t *)buf, sizeof(buf) - 1); f.close(); }
  }
  if (n <= 0) {
    File f = LittleFS.open(PLAN_PARAM_PATH_LFS, FILE_READ);
    if (f) { n = (int)f.read((uint8_t *)buf, sizeof(buf) - 1); f.close(); }
  }
  if (n <= 0) return -1;
  buf[n] = 0;
  int ok = 0;
  char *save = nullptr;
  for (char *ln = strtok_r(buf, "\r\n", &save); ln; ln = strtok_r(nullptr, "\r\n", &save)) {
    if (ln[0] == '#' || ln[0] == 0) continue;
    char k[24] = {0};
    float v = 0.0f;
    if (sscanf(ln, "%23s %f", k, &v) != 2) continue;
    if (planParamApply(k, v) == 0) ok++;
  }
  return ok;
}

// ---------------------------------------------------------------------
// 8.2.1 仿真台（**只给验收/回归用，比赛绝不打开**）
// ---------------------------------------------------------------------
// 离散模式最关键的几件事（转一次就对准 / 见红不见蓝右转 45° / 全盲左转 90° 且超限
// S_FAIL）都要"车真的转了、画面真的变了"才验得出来。手上没有会动的底盘时画面永远
// 不变，闭环闭合不了，那几条就只能靠嘴说。所以这里做一个**极简被控对象**：
//   * 采集、推理（照跑，耗时还是 1.9 s）、10 Hz 指令、落盘、状态机 —— 全是真的；
//   * 只有"检测框"改成按当前位姿算出来（`sim on` 才生效，默认关）。
// 这点很重要：如果连推理都换成假的，"推理期间是否静止"就没意义了。
struct SimPlant {
  bool    on;
  float   yawDeg;      // 车头（右正）
  float   yMm;         // 车中心在场地 y 上的位置
  float   xMm;         // 横向（0 = 红蓝分界线，红区在左 x<0、蓝区在右 x>0）
  float   turnErrDeg;  // 每次转向的**固定**额外误差（度）
  float   turnErrPct;  // 转向角的**比例**误差（%）：实际转 (1+pct/100)×指令角 → 模拟 degps 标定偏了
  float   drvErrPct;   // 直行距离的比例误差（%）：模拟 mmps 标定偏了
  uint8_t hide;        // bit0=隐藏蓝区 bit1=隐藏红区
};
static SimPlant g_sim = {false, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0};

// 按当前位姿把两块垫子投成检测框。e / top / btm 的定义与真机完全一致，
// 因此 yest 反推回来正好等于 g_sim.yMm（这条顺带验证"照片→距离"那段算法）。
static int simDets(int w, int h, Det *out, int maxOut) {
  if (!g_sim.on) return 0;
  const float halfW = 0.5f * CAM_FOV_H_DEG * DEG2RAD;
  const float k = ((float)h / (float)w) * 2.0f * tanf(halfW);
  const float tanHalfW = tanf(halfW);
  const float th = g_sim.yawDeg * DEG2RAD;
  int n = 0;
  for (int i = 0; i < 2 && n < maxOut; ++i) {
    if (i == 0 && (g_sim.hide & 1)) continue;          // 蓝
    if (i == 1 && (g_sim.hide & 2)) continue;          // 红
    const float px = (i == 0) ? 375.0f : -375.0f;      // 垫子中心 x
    const float py = 1125.0f;                          // 垫子中心 y（红蓝同 y 范围 750~1500）
    const float dx = px - g_sim.xMm;
    const float dy = py - g_sim.yMm;
    const float fwd   = dy * cosf(th) + dx * sinf(th); // 沿车头方向
    const float right = dx * cosf(th) - dy * sinf(th); // 横向（右正）
    // ★ 可见性按**远边**判，不按垫子中心判：车头走到 y≈1050 时（ytarget 现在就是 1050）
    //   垫子中心只在车前 75 mm，但垫子仍然占满画面下半部分（top≈0.574、btm 被裁到 1.0）。
    //   原来那句 `if (fwd < 120) continue;` 会把这种情况误判成"看不见"。
    if (1500.0f - g_sim.yMm < 150.0f) continue;        // 远边都到身后了 → 真看不见
    float e = tanf(atan2f(right, fwd)) / tanHalfW;
    // 车已经压在垫子上时，远场近似 atan2 会退化成噪声 → 夹住（只影响仿真台判据）
    if (fwd < 250.0f) { if (e > 1.2f) e = 1.2f; if (e < -1.2f) e = -1.2f; }
    if (fabsf(e) > 1.5f) continue;                     // 出视场
    // 纵向：远边 y=1500 / 近边 y=750 各投一次（与 estYFromTop 完全互逆）
    float top = -0.5f, btm = 1.0f;
    if (1500.0f > g_sim.yMm + 60.0f) {
      const float thf = atan2f(CAM_HEIGHT_MM, 1500.0f - g_sim.yMm);
      top = 0.5f + tanf(thf - g_pp.pitch * DEG2RAD) / k;
    }
    if (750.0f > g_sim.yMm + 60.0f) {
      const float thn = atan2f(CAM_HEIGHT_MM, 750.0f - g_sim.yMm);
      btm = 0.5f + tanf(thn - g_pp.pitch * DEG2RAD) / k;
    }
    if (btm > 1.0f) btm = 1.0f;
    if (top < -0.5f) top = -0.5f;
    if (btm <= top + 0.02f) continue;                  // 只剩一条线 → 当没看见
    const float span = atanf(375.0f / fwd);            // 垫子半宽张角
    float wr = tanf(span) / tanHalfW;                  // 占画面半宽的比例
    if (wr > 1.6f) wr = 1.6f;
    const float cx = w * 0.5f * (1.0f + e);
    const float hw = w * 0.5f * wr;
    Det d;
    d.cls  = i;
    d.conf = (i == 0) ? 0.80f : 0.60f;
    d.x0 = cx - hw; d.x1 = cx + hw;
    d.y0 = top * h; d.y1 = btm * h;
    out[n++] = d;
  }
  return n;
}

// ---------------------------------------------------------------------
// 5.2 L / R = **原地旋转**（不做弧线，底盘没有"边走边转"这个能力）
// ---------------------------------------------------------------------
// 底盘的真实能力（电控确认）：`Chassis_Drive(forward, left, right_turn)` 里
// right_turn 是**纯自转**（左前右后），forward 是纯平移。两者互不耦合。所以：
//
//     L / R : 原地转，arg = 角速度百分比     ω[°/s]  = degps × arg/100
//     F     : 直行，  arg = 线速度百分比     v[mm/s] = mmps  × arg/100
//     S / E : 停车 / 收尾帧（arg = 0）
//
//   转向段时长 = |Δθ| / ω × 1000 − lag      直行段时长 = d / v × 1000 − lag
//
// ★★ 协议 v1.1 §4 原本写的是"边走边转（forward=arg, right_turn=±k·arg）"，
//    固件曾按弧线模型（ARC_K=0.7、半径≈1403 mm）实现过一版，2026-12 按要求
//    **整段删除**（连宏一起），不留第二条语义。Z 的文档会同步改成"原地转"。
//
//    好处很实在：能原地转 ⇒ **横向偏差真的能修**。mode 3 的修正轮用
//    "转 ±90° → 直行 |Δx| → 转回 ∓90°"把车横着挪过去，朝向一点不用变。
//
//   ⚠ 全文件"把 L/R 折算成时长"的地方都必须走下面两个 inline（planTurn、decide、
//     simApplyTurn、mode 3 的 planPlanOnce 都在用），不要再自己写 rate。
static inline float rotRate(float arg) {             // °/s（原地旋转）
  return g_pp.degps * arg / 100.0f;
}
static inline float fwdRate(float arg) {             // mm/s（直行）
  return g_pp.mmps * arg / 100.0f;
}

// 动作发出时按参数模型推进**仿真被控对象**（和固件自己的折算完全一致 →
// "转一次就对准"可验证；turnErrDeg/turnErrPct 用来故意制造残余角）。
// ★ 原地旋转：只改 yaw、**不改位置**（位置由随后的 F 段改）。
static void simApplyTurn(int cmd, int arg, uint32_t durMs) {
  if (!g_sim.on) return;
  const float w = rotRate((float)arg);                                   // °/s
  float deg = w * ((float)durMs + (float)g_pp.lag) / 1000.0f;            // 停指令后还会多转 lag ms
  // 比例误差 = 底盘 degps 标定偏了（例如 -60 = 实际只有 40% 转速）→ 转向永远转不够，
  // 只能靠下一张照片继续修，这正是"第 2 张不只是备胎"要演示的场景。
  deg = deg * (1.0f + g_sim.turnErrPct / 100.0f) + g_sim.turnErrDeg;
  g_sim.yawDeg += (cmd == 2) ? deg : -deg;
}

// dirLine = +1 前进（F）/ −1 倒车（B）。倒车方向上的里程标定和前进共用 mmps。
static void simApplyDrive(int arg, uint32_t durMs, int dirLine = 1) {
  if (!g_sim.on) return;
  const float rate = fwdRate((float)arg);                                // mm/s
  const float d = rate * ((float)durMs + (float)g_pp.lag) / 1000.0f *
                  (1.0f + g_sim.drvErrPct / 100.0f) * (float)dirLine;    // mmps 标定偏了
  const float th = g_sim.yawDeg * DEG2RAD;
  g_sim.yMm += d * cosf(th);
  g_sim.xMm += d * sinf(th);
}

static void simPrint() {
  Serial.printf("[sim] %s yaw=%+.1f° y=%.0fmm x=%+.0fmm hide=%d turnErr=%+.1f° "
                "turnErrPct=%+.0f%% drvErrPct=%+.0f%%（红区在左 x<0，蓝区在右 x>0）\n",
                g_sim.on ? "ON" : "OFF", (double)g_sim.yawDeg, (double)g_sim.yMm,
                (double)g_sim.xMm, (int)g_sim.hide, (double)g_sim.turnErrDeg,
                (double)g_sim.turnErrPct, (double)g_sim.drvErrPct);
}

// ---------------------------------------------------------------------
// 8.1.9 三阶段定位（ts_port）在固件里的接线
// ---------------------------------------------------------------------
// 算法本体在 ts_port.cpp（sim\three_stage.py 的逐行移植）。PC 上用同一份 .cpp
// 和 Python 逐张对过（sim\ts_host\ALIGN_REPORT.md：φ 差 <0.03°、x 差 <0.9 mm、
// y 差 <4 mm，980 张里阶段判定 0 张不一致），这里只做四件事：
//   ① 把运行期参数（padnear/padfar/tspitch/ubias）灌进 TsParams
//   ② 在 g_rgb 上跑 detect+solve 并计时（目标 ≤50 ms/帧）
//   ③ 支持从 SD 读 jpg 当"相机帧"（simframe/simseq），离线复验 + mode 3 全流程用
//   ④ 打印统一格式的 [ts] 行，PC 侧脚本按这一行和 Python 对表
//
// ⚠ jpegDims 的实现远在 §8.0 之后，这里必须先声明（Arduino 会自动生成函数原型，
//   但显式声明不依赖那个机制，出问题的时候好查）。
bool jpegDims(const uint8_t *b, int n, int *w, int *h);

#define SIMFRAME_MAX      12     // 一次最多排 12 张（正好等于 PLAN_MAX_SHOTS）
#define SIMFRAME_PATH_MAX 72

static char  g_simFrames[SIMFRAME_MAX][SIMFRAME_PATH_MAX];
static int   g_simFrameN    = 0;
static int   g_simFrameIdx  = 0;
static bool  g_simFrameLoop = false;     // 用完是否回到第一张
static uint8_t *g_tsWork    = nullptr;   // 320x240 掩码暂存（PSRAM 里申请）

static TsDet    g_tsDet;
static TsPose   g_tsPose;     // 最近一次三阶段解算结果（stat / ts 命令看它）
static uint32_t g_tsDetUs = 0, g_tsSolveUs = 0;

// 运行期参数 → TsParams。内参跟着 FOV 走（fx=fy=(W/2)/tan(FOV/2)，与 Python 完全一致）。
static void tsFillParams(TsParams *p) {
  tsParamsDefault(p);
  p->fx = p->fy = (320.0f * 0.5f) / tanf(0.5f * CAM_FOV_H_DEG * DEG2RAD);
  p->cx = 160.0f; p->cy = 120.0f;
  p->h = CAM_HEIGHT_MM;
  p->edge_near = g_pp.padnear;      // 标定值 762.05（不是名义 750）
  p->edge_far  = g_pp.padfar;       // 标定值 1482.50（不是名义 1500）
  p->u_bias    = g_pp.ubias;
}

static const char *tsNum(char *buf, int n, bool has, float v, int nd) {
  if (has) snprintf(buf, n, "%.*f", nd, (double)v);
  else     snprintf(buf, n, "nan");
  return buf;
}

// 在 g_rgb 上跑一次三阶段（两遍解算：先 yaw=0，再用 V750 自估的 ψ 重解一次）。
// 返回 true = 解出了可用位姿。**调用方必须保证车是静止的**（不静止 = 拖影 = 线歪）。
static bool tsRunOnRgb(int w, int h, TsPose *out, const char *tag) {
  if (!g_rgb || w != 320 || h != 240) {
    Serial.printf("[ts] NG 帧尺寸 %dx%d（三阶段只吃 320x240）\n", w, h);
    return false;
  }
  TsParams p;
  tsFillParams(&p);
  const uint32_t t0 = micros();
  tsDetect(g_rgb, w, h, &p, &g_tsDet, g_tsWork, nullptr, nullptr);
  const uint32_t t1 = micros();
  tsSolveAuto(&g_tsDet, &p, g_pp.tspitch, out);
  const uint32_t t2 = micros();
  g_tsDetUs = t1 - t0;
  g_tsSolveUs = t2 - t1;

  // ★ 每个字段一个**独立**缓冲区：C 的实参求值顺序未定义，同一个 buffer 用两次
  //   会打印出错位的数据（第一版就踩了：φ/x/y 被 h750/h1500/v750 覆盖）。
  char b_phi[20], b_x[20], b_y[20], b_psi[20];
  char b_h7[20], b_h15[20], b_v7[20];
  Serial.printf("[ts] %s stage=%s note=%s phi=%s x=%s y=%s psi=%s ysrc=%s xsrc=%s "
                "h750=%s h1500=%s v750=%s tilt750=%+.4f tilt1500=%+.4f uc=%.2f "
                "det=%.1fms solve=%.2fms（%.2fms/帧）\n",
                (tag && tag[0]) ? tag : "-", out->stage, g_tsDet.note,
                tsNum(b_phi, sizeof(b_phi), out->has_phi, out->phi, 3),
                tsNum(b_x, sizeof(b_x), out->has_x, out->x, 1),
                tsNum(b_y, sizeof(b_y), out->has_y, out->y, 1),
                tsNum(b_psi, sizeof(b_psi), out->has_psi, out->psi, 2),
                out->ysrc, out->xsrc,
                tsNum(b_h7, sizeof(b_h7), g_tsDet.h750.ok, g_tsDet.h750.pos, 2),
                tsNum(b_h15, sizeof(b_h15), g_tsDet.h1500.ok, g_tsDet.h1500.pos, 2),
                tsNum(b_v7, sizeof(b_v7), g_tsDet.v750.ok, g_tsDet.v750.pos, 2),
                (double)g_tsDet.h750.tilt, (double)g_tsDet.h1500.tilt,
                (double)g_tsDet.band_uc,
                (double)g_tsDetUs / 1000.0, (double)g_tsSolveUs / 1000.0,
                (double)(g_tsDetUs + g_tsSolveUs) / 1000.0);
  return out->ok;
}

// ---- 从 SD 读 jpg 当"相机帧" ----
static void simFrameClear() {
  g_simFrameN = 0;
  g_simFrameIdx = 0;
  g_simFrameLoop = false;
}

static bool simFrameAdd(const char *path) {
  if (g_simFrameN >= SIMFRAME_MAX) return false;
  snprintf(g_simFrames[g_simFrameN], SIMFRAME_PATH_MAX, "%s", path);
  g_simFrameN++;
  return true;
}

static void simFramePrint() {
  Serial.printf("[simf] %d 张，下一张 #%d，loop=%d\n",
                g_simFrameN, g_simFrameIdx, g_simFrameLoop ? 1 : 0);
  for (int i = 0; i < g_simFrameN; ++i)
    Serial.printf("[simf]   #%d %s%s\n", i, g_simFrames[i],
                  (i == g_simFrameIdx) ? "  ← 下一张" : "");
  if (g_simFrameN == 0)
    Serial.println("[simf] 用法：simframe <sd 上的 jpg 路径> | simseq <目录> | "
                   "simframe loop on|off | simframe clear");
}

// 取下一张：读 SD 上的 jpg → 解码进 g_rgb（和摄像头帧完全同一条下游路径）
static bool simFrameGrab(int *outW, int *outH) {
  if (g_simFrameN <= 0) return false;
  if (g_simFrameIdx >= g_simFrameN) {
    if (!g_simFrameLoop) {
      Serial.printf("[simf] 序列用完（%d 张）—— 不再有帧\n", g_simFrameN);
      return false;
    }
    g_simFrameIdx = 0;
  }
  if (!g_upBuf) { Serial.println("[simf] NG 上传缓冲没准备好"); return false; }
  if (!sdMount(false)) { Serial.println("[simf] NG SD 没挂上"); return false; }
  const char *path = g_simFrames[g_simFrameIdx];
  File f = SD_MMC.open(path, FILE_READ);
  if (!f) { Serial.printf("[simf] NG 打不开 %s\n", path); return false; }
  const size_t n = (size_t)f.size();
  if (n == 0 || n > UPLOAD_MAX_BYTES) {
    f.close();
    Serial.printf("[simf] NG %s 大小 %u 不合法（上限 %u）\n", path, (unsigned)n,
                  (unsigned)UPLOAD_MAX_BYTES);
    return false;
  }
  const size_t got = f.read(g_upBuf, n);
  f.close();
  if (got != n) { Serial.printf("[simf] NG 只读到 %u/%u B\n", (unsigned)got, (unsigned)n); return false; }
  int w = 0, h = 0;
  if (!jpegDims(g_upBuf, (int)n, &w, &h)) {
    Serial.printf("[simf] NG 不是合法 JPEG：%s\n", path);
    return false;
  }
  if (w != 320 || h != 240) {
    Serial.printf("[simf] NG 尺寸 %dx%d（只吃 320x240）：%s\n", w, h, path);
    return false;
  }
  const uint32_t t0 = millis();
  if (!fmt2rgb888(g_upBuf, n, PIXFORMAT_JPEG, g_rgb)) {
    Serial.printf("[simf] NG JPEG 解码失败：%s\n", path);
    return false;
  }
  Serial.printf("[simf] #%d %s → %dx%d %u B（解码 %lums，当相机帧用）\n",
                g_simFrameIdx, path, w, h, (unsigned)n, (unsigned long)(millis() - t0));
  g_simFrameIdx++;
  *outW = w; *outH = h;
  return true;
}

// 列 SD 目录里所有 .jpg（按名字排序 = 位姿字典序），填进序列
static int simFrameScanDir(const char *dir) {
  if (!sdMount(false)) { Serial.println("[simf] NG SD 没挂上"); return 0; }
  File d = SD_MMC.open(dir);
  if (!d || !d.isDirectory()) {
    Serial.printf("[simf] NG 目录打不开：%s\n", dir);
    if (d) d.close();
    return 0;
  }
  String names[SIMFRAME_MAX * 4];
  int nn = 0;
  File e = d.openNextFile();
  while (e && nn < SIMFRAME_MAX * 4) {
    if (!e.isDirectory()) {
      String nm = e.name();
      String low = nm; low.toLowerCase();
      if (low.endsWith(".jpg") || low.endsWith(".jpeg")) names[nn++] = nm;
    }
    e = d.openNextFile();
  }
  d.close();
  // 名字排序（字典序；位姿库里 x0620_y0100_yaw-20 会排在 yaw-10 前面）
  for (int i = 0; i < nn; ++i)
    for (int j = i + 1; j < nn; ++j)
      if (names[j] < names[i]) { String t = names[i]; names[i] = names[j]; names[j] = t; }
  simFrameClear();
  for (int i = 0; i < nn && g_simFrameN < SIMFRAME_MAX; ++i) {
    char full[SIMFRAME_PATH_MAX];
    if (names[i].startsWith("/")) snprintf(full, sizeof(full), "%s", names[i].c_str());
    else snprintf(full, sizeof(full), "%s/%s", dir, names[i].c_str());
    simFrameAdd(full);
  }
  Serial.printf("[simf] 从 %s 收到 %d 张 jpg（最多排 %d 张）\n", dir, g_simFrameN, SIMFRAME_MAX);
  simFramePrint();
  return g_simFrameN;
}

// ---------------------------------------------------------------------
// 8.2.2 状态机本体
// ---------------------------------------------------------------------
struct PlanState {
  int      phase;
  uint32_t tPhase;        // 进入本阶段的 millis
  uint32_t tMotionEnd;    // 动作预计结束时刻
  uint32_t verifyT0;      // S_VERIFY 开始计时的时刻（"连续停稳 2 s"）
  uint32_t tVerify;       // S_VERIFY 里上一次复核的时刻
  bool     motionLive;    // 动作已经发出去了
  bool     terminalLogged;
  int      shots, blindFixes, redFixes, yestNg, snapFail;
  float    cumDeg;        // 带符号累计转角（右正左负）
  bool     aligned;       // 当前这张照片是否已确认对准
  bool     hasBlue, hasRed;
  float    conf, redConf, e, area, top, btm, yest;
  int      yestSrc;       // 这张照片的 yest 是近边还是远边反推的（YEST_SRC_NEAR/FAR）
  int      shotW, shotH;
  uint32_t decMs;
  float    distMm, durMs, turnDeg, turnReqDeg;
  int      lastCmd, lastArg;

  // ---- mode 3（单拍规划）----
  bool     poseOk;        // 这张照片的三阶段解算是否可用
  char     stage[8];      // 解算阶段名：A+B / A / B / C / REJECT / FAIL
  float    x0, y0;        // 车头（=相机）场地位置 mm
  float    phi;           // 相机俯角 deg（阶段 A 解出来；解不出时用 tspitch）
  float    psi;           // 航向 deg（V750 自估，右正；0 = 正对 +y）
  float    dtheta;        // 规划的转向角（右正）
  float    dist;          // 规划的直行距离 mm
  float    durA, durF;    // 两段时长 ms
  int      argA, argF;
  bool     verifyShotDone;   // 本轮验证照片已经拍完
  bool     verifyOk;         // 验证结果
  int      m3Fixes;          // 已修正次数（0/1）
  uint32_t tsDetUs, tsSolveUs;   // 三阶段检测/解算耗时
  // ---- 可观性（哪条线看得见，才谈得上判哪个量）----
  bool     hasX, hasY, hasPsi;   // x 只有阶段 B 可观；psi 只有 V750 在时才有；y 恒有
  // ---- 段计划（原地转最多 3 段：转 → 走 → 转回）----
  int      nseg;                 // 本次规划用了几段
  int      segCmd[3], segArg[3];
  uint32_t segMs[3];
  float    turnMs3, driveMs3;    // 日志用：转向段 / 直行段时长
  float    verify_x, verify_y;   // 验证那张解出来的位置（看差多少）
  bool     verifyXOk, verifyYOk, verifyPsiOk;
  // ---- 30% 验证点 + 在线重标 ----
  float    y_start;              // 第一张解出来的车头 y（重标的基准）
  float    d0cmd;                // 上一段直行的**指令**距离 mm
  float    dtotal;               // 本次从起点到目标的总行程 mm
  float    mmpsScale;            // 在线标定出来的 mmps 比例（实测/指令）
};

static PlanState g_pl;

static void planStateDefaults() {
  memset(&g_pl, 0, sizeof(g_pl));
  g_pl.phase = PH_IDLE;
  g_pl.yest  = -1.0e6f;
  g_pl.shotW = 320;
  g_pl.shotH = 240;
  g_pl.lastCmd = 3;
  g_pl.stage[0] = 0;
  g_pl.phi = CAM_PITCH_DEG;
  g_pl.poseOk = g_pl.verifyOk = g_pl.verifyShotDone = false;
  g_pl.hasX = g_pl.hasY = g_pl.hasPsi = false;
  g_pl.m3Fixes = 0;
  g_smPhase = PH_IDLE;
}

// "动作闸门"归零 + 两段计划写成 S。**每一次动作前后都必须调它**
// （动作前：显式发 S 停稳；动作后：强制 S）。
static void planStopMotion() {
  g_motionArmed = false;
  g_ack.armed   = false;   // $ACK 只认"正在等的那一次动作"（§5.1.1）
  segSet(0, 3, 0, 0xFFFFFFFFu);
  segSet(1, 3, 0, 0);
  segSet(2, 3, 0, 0);
  g_pl.motionLive = false;
}

// 阶段名（实现放在这里的原因见 §1.5 的注释：不能让 §1.5 出现函数定义）
const char *phaseName(int p) {
  switch (p) {
    case PH_IDLE:   return "S_IDLE";
    case PH_SNAP:   return "S_SNAP";
    case PH_INFER:  return "S_INFER";
    case PH_DECIDE: return "S_DECIDE";
    case PH_TURN:   return "S_TURN";
    case PH_DRIVE:  return "S_DRIVE";
    case PH_VERIFY: return "S_VERIFY";
    case PH_DONE:   return "S_DONE";
    case PH_SOLVE:  return "S_SOLVE";
    case PH_PLAN:   return "S_PLAN";
    case PH_EXEC:   return "S_EXEC";
    case PH_SNAP2:  return "S_SNAP2";
    case PH_SOLVE2: return "S_SOLVE2";
    case PH_REPLAN: return "S_REPLAN";
    case PH_EXEC2:  return "S_EXEC2";
    default:        return "S_FAIL";
  }
}

// [plan] 迁移行 —— 验收要求"每次状态切换打一行"，字段固定：
//   [plan] <from>-><to> reason=<..> deg=<..> cum=<..> shots=<..>
static void planGo(int to, const char *reason, float deg) {
  const int from = g_pl.phase;
  if (from == to) return;
  g_pl.phase  = to;
  g_pl.tPhase = millis() ? millis() : 1;
  if (to == PH_VERIFY) { g_pl.verifyT0 = 0; g_pl.tVerify = 0; }
  if (to == PH_SNAP)   { g_pl.snapFail = 0; }
  if (to == PH_TURN || to == PH_DRIVE) { g_pl.motionLive = false; }
  g_smPhase = to;
  Serial.printf("[plan] %s->%s reason=%s deg=%+.1f cum=%+.1f shots=%d\n",
                phaseName(from), phaseName(to), reason ? reason : "-",
                (double)deg, (double)g_pl.cumDeg, g_pl.shots);
}

static void planFail(const char *why) {
  Serial.printf("[plan] FAIL reason=%s → 停车（cum=%+.1f° shots=%d blind=%d red=%d）\n",
                why, (double)g_pl.cumDeg, g_pl.shots, g_pl.blindFixes, g_pl.redFixes);
  g_finished = true;
  planStopMotion();
  planGo(PH_FAIL, why, 0);
}

// 把这一张照片的测量算出来（公式与 decide() 完全一致，只是换成离散模式的状态）
static void planMeasure(const Det *dets, int n) {
  g_pl.hasBlue = false;
  g_pl.hasRed  = false;
  g_pl.conf    = 0.0f;
  g_pl.redConf = 0.0f;
  g_pl.e = 0.0f; g_pl.area = 0.0f; g_pl.top = 0.0f; g_pl.btm = 0.0f;
  g_pl.yest = -1.0e6f;
  const Det *blue = nullptr, *red = nullptr;
  float bc = 0.0f, rc = 0.0f;
  for (int i = 0; i < n; ++i) {
    if (dets[i].cls == 0 && dets[i].conf > bc) { bc = dets[i].conf; blue = &dets[i]; }
    if (dets[i].cls == 1 && dets[i].conf > rc) { rc = dets[i].conf; red  = &dets[i]; }
  }
  g_pl.conf    = bc;
  g_pl.redConf = rc;
  g_pl.hasRed  = (red != nullptr && rc >= CONF_MIN);
  if (!blue || bc < CONF_MIN_BLUE) return;
  g_pl.hasBlue = true;
  const int w = g_pl.shotW, h = g_pl.shotH;
  const float cx = (blue->x0 + blue->x1) * 0.5f;
  g_pl.e    = (cx - w * 0.5f) / (w * 0.5f);
  g_pl.area = ((blue->x1 - blue->x0) * (blue->y1 - blue->y0)) / (float)(w * h);
  g_pl.btm  = blue->y1 / (float)h;
  g_pl.top  = blue->y0 / (float)h;
  // ★ 近边优先（btm<0.97），近边被画面裁掉才回落远边；estYFromTop 原样留着
  g_pl.yest = estYAuto(g_pl.top, g_pl.btm, w, h, &g_pl.yestSrc);
}

// run_*.jsonl 追一行：**老字段一个不动**，只往后追加离散模式的字段
static void planLogJson(const char *reason) {
  if (!g_evidenceOpen || !g_logFh) return;
  char json[512];
  const int n = g_lastN;
  const Det *dets = g_lastDets;
  int32_t el = (int32_t)(millis() - g_runStartMs);
  if (el < 0) el = 0;
  snprintf(json, sizeof(json),
           "{\"t\":%ld,\"f\":%d,\"n\":%d,\"cls\":%d,\"conf\":%.2f,"
           "\"box\":[%.0f,%.0f,%.0f,%.0f],\"e\":%.2f,\"area\":%.3f,"
           "\"top\":%.3f,\"btm\":%.3f,\"yest\":%.0f,\"yest_src\":\"%s\","
           "\"cmd\":\"%s\",\"arg\":%d,\"enter\":%d,\"stop\":%d,\"inf\":1,\"ims\":%lu,"
           "\"phase\":\"%s\",\"cum_deg\":%.1f,\"shots\":%d,\"aligned\":%d,"
           "\"dist_mm\":%.0f,\"dur_ms\":%lu,\"reason\":\"%s\"}",
           (long)el, g_frameSeq, n,
           n > 0 ? dets[0].cls : -1, n > 0 ? dets[0].conf : 0.0f,
           n > 0 ? dets[0].x0 : 0.0f, n > 0 ? dets[0].y0 : 0.0f,
           n > 0 ? dets[0].x1 : 0.0f, n > 0 ? dets[0].y1 : 0.0f,
           (double)g_pl.e, (double)g_pl.area, (double)g_pl.top, (double)g_pl.btm,
           (double)g_pl.yest,
           (g_pl.yestSrc == YEST_SRC_NEAR) ? "near" : "far",
           cmdName(g_pl.lastCmd), g_pl.lastArg,
           (g_pl.phase == PH_VERIFY || g_pl.phase == PH_DONE) ? 1 : 0,
           (g_pl.phase == PH_DONE) ? 1 : 0,
           (unsigned long)g_lastInferMs, phaseName(g_pl.phase), (double)g_pl.cumDeg,
           g_pl.shots, g_pl.aligned ? 1 : 0, (double)g_pl.distMm,
           (unsigned long)g_pl.durMs, reason ? reason : "-");
  g_logFh.println(json);
  g_logFh.flush();
}

// 转向：请求角 → 截到单次上限 → 查累计上限 → 按 degps×arg/100 算时长（扣 LAG）
static void planTurn(float reqDeg, const char *reason) {
  float d = reqDeg;
  if (d >  SINGLE_TURN_MAX_DEG) d =  SINGLE_TURN_MAX_DEG;
  if (d < -SINGLE_TURN_MAX_DEG) d = -SINGLE_TURN_MAX_DEG;
  if (fabsf(g_pl.cumDeg + d) > CUM_TURN_MAX_DEG) {
    Serial.printf("[plan] NG 累计转角会超 ±%.0f°（现在 %+.1f°，再加 %+.1f°）→ 不转，停车\n",
                  (double)CUM_TURN_MAX_DEG, (double)g_pl.cumDeg, (double)d);
    planFail("cum_limit");
    return;
  }
  // ★ 底盘只会原地转：L/R 不前进，只改航向。时长 = |Δθ| / (degps×arg/100) − lag。
  const float rate = rotRate((float)g_pp.turnarg);               // °/s（原地旋转）
  float dur = (rate > 0.2f) ? (fabsf(d) / rate * 1000.0f - (float)g_pp.lag) : 0.0f;
  if (dur < 60.0f)   dur = 60.0f;
  if (dur > 6000.0f) dur = 6000.0f;
  g_pl.turnReqDeg = reqDeg;
  g_pl.turnDeg    = d;
  g_pl.durMs      = dur;
  g_pl.lastCmd    = (d > 0.0f) ? 2 : 1;                          // 右=R(2) 左=L(1)
  g_pl.lastArg    = g_pp.turnarg;
  Serial.printf("[plan] 原地转请求 %+.1f°（截到 %+.1f°）@%.2f°/s → dur=%.0fms cmd=%s%d\n",
                (double)reqDeg, (double)d, (double)rate, (double)dur,
                cmdName(g_pl.lastCmd), g_pl.lastArg);
  planGo(PH_TURN, reason, d);
}

// 用这一张已经"确认对准"的照片决定下一步
static void planDecide() {
  if (g_pl.hasBlue) {
    // 车头修正角：Δθ = e × gain（gain 默认 30°/e ≈ FOV_H/2 = 32.5°/e）
    const float dTheta = g_pl.e * g_pp.gain;
    if (fabsf(dTheta) > g_pp.align) {
      Serial.printf("[plan] 未对准：e=%+.2f → Δθ=%+.1f°（容差 %.1f°）→ 转一次再看\n",
                    (double)g_pl.e, (double)dTheta, (double)g_pp.align);
      planTurn(dTheta, "align");
      return;
    }
    // ★ 这张照片已确认对准 —— 只有到这一步才允许拿它算前进多少毫秒
    g_pl.aligned = true;
    if (g_pl.yest <= -1.0e5f) {
      Serial.printf("[plan] NG yest 无效（top=%.3f 反推到地平线以上；俯角/框不对）→ 不盲走，原地停\n",
                    (double)g_pl.top);
      g_pl.distMm = 0.0f;
      if (g_pl.yestNg < YEST_INVALID_RETRY) {
        g_pl.yestNg++;
        planGo(PH_SNAP, "yest_invalid_retry", 0);
      } else {
        planFail("yest_invalid");
      }
      return;
    }
    // ★★ 距离符号（2026-11-25 修正，sim\report.md 6.1）：yest 是相机在场地上的
    //    **绝对** y（见 estYFromTop 的推导），所以要走的距离是 ytarget − yest。
    //    第一版写成 yest − ytarget，起点 yest≈270 < ytarget → dist<0 → 直接进
    //    S_VERIFY → 没进区 → 回 SNAP → 烧完 8 张 → S_FAIL（仿真 100/100 死在这）。
    g_pl.distMm = g_pp.ytarget - g_pl.yest;
    if (g_pl.distMm <= PLAN_ARRIVE_TOL_MM) {     // 含 40 mm 容差（见 PLAN_ARRIVE_TOL_MM）
      // ★ 死锁带（sim\VIRTUAL_REPORT.md §0.4）：align/gain = 11/30 = 0.367 > e_max = 0.30，
      //   落在 (0.30, 0.367] 的 |e| 会"自认为对准 → 去 VERIFY → 进区门不过 → 回 SNAP"空转，
      //   把 12 张照片耗在同一个位姿上。到目标位置时若横向门还不过，就**再转一次**。
      if (fabsf(g_pl.e) > ENTER_E_MAX) {
        Serial.printf("[plan] 到目标位置但 |e|=%.2f>%.2f（进区横向门）→ 再修一次角\n",
                      (double)fabsf(g_pl.e), (double)ENTER_E_MAX);
        planTurn(g_pl.e * g_pp.gain, "align_gate");
        return;
      }
      planGo(PH_VERIFY, "at_target", 0);
      return;
    }
    const float rate = g_pp.mmps * (g_pp.fwdarg / 100.0f);       // mm/s（按 arg 线性折算）
    // 累计转过 cumDeg 之后车头不一定正对 +y：沿车头走 d，只有 d·cos(yaw) 落在 y 上，
    // 不补就系统性少走（起步 e=0.5 时对准要转 ~15°，约少走 3%；转过 45° 时少走 29%）。
    // 下限 0.5：别在 ±60° 以上把时长放大到离谱（那时蓝区也早不在正前方了）。
    float cy = cosf(g_pl.cumDeg * DEG2RAD);
    if (cy < 0.5f) cy = 0.5f;
    const float travel = g_pl.distMm / cy;                       // 车头方向实际要走的距离
    float dur = (rate > 1.0f) ? (travel / rate * 1000.0f - (float)g_pp.lag) : 60.0f;
    if (dur < 60.0f)   dur = 60.0f;
    if (dur > 8000.0f) dur = 8000.0f;
    g_pl.durMs   = dur;
    g_pl.lastCmd = 0;                                            // F
    g_pl.lastArg = g_pp.fwdarg;
    Serial.printf("[plan] 已对准 → 前进 %.0f mm（yest %+.0f → 目标 %.0f；cum=%+.1f° → "
                  "车头方向 %.0f mm）@%.0fmm/s dur=%.0fms\n",
                  (double)g_pl.distMm, (double)g_pl.yest, (double)g_pp.ytarget,
                  (double)g_pl.cumDeg, (double)travel, (double)rate, (double)dur);
    planGo(PH_DRIVE, "aligned_drive", 0);
    return;
  }

  g_pl.aligned = false;
  if (g_pl.hasRed) {
    // 见红不见蓝 → 说明往左歪了 → 右转 45°
    if (g_pl.redFixes >= RED_ONLY_FIX_MAX) { planFail("red_fix_limit"); return; }
    g_pl.redFixes++;
    Serial.printf("[plan] 见红不见蓝 → 判定往左歪，右转 %.0f°（第 %d/%d 次）\n",
                  (double)RED_ONLY_FIX_DEG, g_pl.redFixes, RED_ONLY_FIX_MAX);
    planTurn(+RED_ONLY_FIX_DEG, "RED_ONLY_FIX");
    return;
  }
  // 蓝红都没有 → 盲区 → 左转 90°（单次被截到 45°）
  if (g_pl.blindFixes >= BLIND_FIX_MAX) { planFail("blind_fix_limit"); return; }
  g_pl.blindFixes++;
  Serial.printf("[plan] 蓝红都没有 → 盲区，左转 %.0f°（第 %d/%d 次，单次截到 %.0f°）\n",
                (double)BLIND_FIX_DEG, g_pl.blindFixes, BLIND_FIX_MAX,
                (double)SINGLE_TURN_MAX_DEG);
  planTurn(-BLIND_FIX_DEG, "BLIND_FIX");
}

// 拍一张（**调用前必须已经停稳**）。成功返回 true，并已经把原帧留证。
static bool planSnap() {
  // ★ 离线/验收路径：SD 上排好图时就用它当"相机帧"（simframe / simseq）。
  //   下游（解算、YOLO 推理、状态机、10 Hz、落盘）一个字都不变 —— 这是
  //   "同一张图 Python 解出什么，C++ 也解出什么"能在**板子上**复验的前提。
  if (g_simFrameN > 0) {
    if (!g_rgb) { Serial.println("[plan] NG RGB 缓冲没准备好"); return false; }
    int sw = 0, sh = 0;
    if (!simFrameGrab(&sw, &sh)) return false;
    g_frameSeq++;
    g_pl.shotW  = sw;
    g_pl.shotH  = sh;
    g_pl.decMs  = 0;
    g_pl.shots++;
    return true;
  }
  if (!g_camOk || !g_rgb || !g_infer) return false;
  // fb_count=2 + CAMERA_GRAB_WHEN_EMPTY：直接取会拿到驱动里排队的旧帧（~200 ms 前），
  // 而离散模式的全部前提是"照片 = 当前静止位置"，所以先丢两帧再取新的。
  for (int i = 0; i < 2; ++i) {
    camera_fb_t *old = esp_camera_fb_get();
    if (old) esp_camera_fb_return(old);
  }
  camera_fb_t *fb = nullptr;
  for (int i = 0; i < 3 && !fb; ++i) {
    fb = esp_camera_fb_get();
    if (!fb) delay(40);
  }
  if (!fb) { Serial.println("[plan] NG 取帧失败（esp_camera_fb_get 返回 NULL）"); return false; }
  g_frameSeq++;
  g_pl.shotW = (int)fb->width;
  g_pl.shotH = (int)fb->height;
  const uint32_t td = millis();
  const bool ok = fmt2rgb888(fb->buf, fb->len, fb->format, g_rgb);
  g_pl.decMs = millis() - td;
  if (!ok) {
    esp_camera_fb_return(fb);
    Serial.println("[plan] NG JPEG 解码失败（fmt2rgb888）");
    return false;
  }
  evidenceFrame(fb);                 // 每张都留原帧（一轮最多 8 张，正好是规则要的证据）
  esp_camera_fb_return(fb);          // 先还帧：推理要 ~1.9 s，别占着驱动缓冲
  g_pl.shots++;
  return true;
}

// 推理一张。**调用期间车必须静止**：调用方（S_INFER / S_VERIFY 复核）都已 planStopMotion()。
static void planInferOnce() {
  g_lastN = g_infer ? g_infer->run(g_rgb, g_pl.shotW, g_pl.shotH, g_lastDets, MAX_DET) : 0;
  g_lastInferMs = g_infer ? g_infer->lastMs() : 0;
  g_inferCount++;
  if (g_sim.on) {
    // sim：真推理照跑（耗时/CPU 与正式完全一致），跑完再用仿真框覆盖结果
    g_lastN = simDets(g_pl.shotW, g_pl.shotH, g_lastDets, MAX_DET);
    Serial.printf("[sim] 位姿 yaw=%+.1f° y=%.0fmm x=%+.0fmm hide=%d → 仿真框 %d 个（覆盖真检测）\n",
                  (double)g_sim.yawDeg, (double)g_sim.yMm, (double)g_sim.xMm,
                  (int)g_sim.hide, g_lastN);
  }
  planMeasure(g_lastDets, g_lastN);
  Serial.printf("[plan] shot=%d/%d n=%d infer=%lums decMs=%lu | blue=%d cf=%.2f "
                "red=%d cf=%.2f | e=%+.2f area=%.3f top=%.3f btm=%.3f yest=%+.0f(%s)\n",
                g_pl.shots, PLAN_MAX_SHOTS, g_lastN, (unsigned long)g_lastInferMs,
                (unsigned long)g_pl.decMs, g_pl.hasBlue ? 1 : 0, (double)g_pl.conf,
                g_pl.hasRed ? 1 : 0, (double)g_pl.redConf, (double)g_pl.e,
                (double)g_pl.area, (double)g_pl.top, (double)g_pl.btm, (double)g_pl.yest,
                (g_pl.yestSrc == YEST_SRC_NEAR) ? "near" : "far");
  planLogJson("shot");
}

// "进区"判定。★★ 2026-11-25 加的 yest 守卫（依据 sim\report.md 3.1①、5.2、6.3①）：
//   btm≥0.95 只在"蓝区近边掉进画面前端盲区"时成立，那时车心 y 只有 ~524 ——
//   也就是**车身完全还在白区里**，可 btm/area/e 三个条件已经全绿了。
//   这种"板上判成功、裁判判 0 分"的静默失败，只能靠一条物理位置守卫兜住：
//   MMPS 偏小 40% 时假成功从 13% → 94%，俯角 −3° 时 12% → 94%。
//   代价是吃时间预算（张数 4.8→6.9），所以 align 放宽（④）要同时上。
//   蓝框整个消失时（车已压到垫子上、近场看不到蓝区）用老逻辑：**之前成立过**就算成立。
static bool planEnterOk() {
  if (!g_pl.hasBlue) return g_pl.verifyT0 != 0;
  if (!(g_pl.yest >= PLAN_ENTER_Y_MIN)) return false;   // yest 无效或还没走到 800 → 不算进
  return g_pl.btm >= ENTER_BOTTOM_MIN && g_pl.area >= ENTER_AREA_MIN &&
         fabsf(g_pl.e) <= ENTER_E_MAX;
}

// 状态机一步（主循环每圈调一次；除推理那 1.9 s 外都不阻塞）
static void planStepSingle();     // 实现在 §8.2.5（mode 3）

static void planStep() {
  if (g_planMode == 3) { planStepSingle(); return; }
  const uint32_t now = millis();
  g_smPhase = g_pl.phase;

  // 60 秒到 / 别处已判结束 → 一律进 S_FAIL（发 S）
  if (g_finished && g_pl.phase != PH_FAIL && g_pl.phase != PH_DONE) {
    planGo(PH_FAIL, "timeout_or_stop", 0);
  }

  switch (g_pl.phase) {
    case PH_IDLE:
      planStopMotion();
      planGo(PH_SNAP, "start", 0);
      return;

    case PH_SNAP:
      planStopMotion();                              // 拍照前必须是停的
      if (now - g_pl.tPhase < (uint32_t)SNAP_SETTLE_MS) return;
      if (g_pl.shots >= PLAN_MAX_SHOTS) { planFail("shot_limit"); return; }
      if (!planSnap()) {
        if (++g_pl.snapFail >= 3) { planFail("snap_fail"); return; }
        g_pl.tPhase = now;                           // 再等一个 SNAP_SETTLE_MS 重试
        return;
      }
      planGo(PH_INFER, "snap_ok", 0);
      return;

    case PH_INFER:
      planStopMotion();                              // ★ 推理期间绝对静止
      planInferOnce();
      planGo(PH_DECIDE, "infer_done", 0);
      return;

    case PH_DECIDE:
      planStopMotion();
      planDecide();
      return;

    case PH_TURN:
    case PH_DRIVE: {
      if (!g_pl.motionLive) {
        planStopMotion();                            // 动作前显式发 S（PRE_MOVE_STOP_MS）
        if (now - g_pl.tPhase < (uint32_t)PRE_MOVE_STOP_MS) return;
        if (g_pl.durMs < 1.0f) { planGo(PH_SNAP, "no_motion", 0); return; }
        g_segT0 = now;
        segSet(0, g_pl.lastCmd, g_pl.lastArg, (uint32_t)g_pl.durMs);
        segSet(1, 3, 0, 0);
        g_pl.tMotionEnd = now + (uint32_t)g_pl.durMs;
        if (g_pl.phase == PH_TURN) {
          g_pl.cumDeg += g_pl.turnDeg;               // ★ 累计角在动作发出时记
          simApplyTurn(g_pl.lastCmd, g_pl.lastArg, (uint32_t)g_pl.durMs);
        } else {
          simApplyDrive(g_pl.lastArg, (uint32_t)g_pl.durMs);
        }
        g_pl.motionLive = true;
        g_motionArmed   = true;
        Serial.printf("[plan] ACT %s arg=%d dur=%lums %s deg=%+.1f cum=%+.1f\n",
                      (g_pl.phase == PH_TURN) ? "TURN" : "FWD", g_pl.lastArg,
                      (unsigned long)g_pl.durMs,
                      (g_pl.phase == PH_TURN) ? (g_pl.lastCmd == 1 ? "L" : "R") : "F",
                      (double)g_pl.turnDeg, (double)g_pl.cumDeg);
        return;
      }
      if ((int32_t)(now - g_pl.tMotionEnd) < 0) return;   // 动作还没走完
      planStopMotion();                              // 动作后强制 S
      if (g_pl.phase == PH_TURN) planGo(PH_SNAP, "turn_done", g_pl.turnDeg);
      else                       planGo(PH_SNAP, "drive_done", 0.0f);
      return;
    }

    case PH_VERIFY: {
      planStopMotion();                              // 确认期间一直停着
      if (g_pl.verifyT0 == 0) {
        // 用"刚刚确认对准的那张照片"做第一次进入判定
        if (!planEnterOk()) {
          Serial.printf("[plan] 未进入蓝区（btm=%.3f<%.2f 或 area=%.3f<%.2f 或 |e|=%.2f>%.2f）→ 回去重拍/微调\n",
                        (double)g_pl.btm, (double)ENTER_BOTTOM_MIN, (double)g_pl.area,
                        (double)ENTER_AREA_MIN, (double)fabsf(g_pl.e), (double)ENTER_E_MAX);
          planGo(PH_SNAP, "verify_not_enter", 0);
          return;
        }
        g_pl.verifyT0 = now ? now : 1;
        g_pl.tVerify  = now;
        Serial.printf("[plan] 进入判定成立（yest=%+.0f area=%.3f btm=%.3f |e|=%.2f）"
                      "→ 停车确认 %d ms\n",
                      (double)g_pl.yest, (double)g_pl.area, (double)g_pl.btm,
                      (double)fabsf(g_pl.e), STOP_CONFIRM_MS);
        planLogJson("verify_enter");
        return;
      }
      if (now - g_pl.tVerify < (uint32_t)VERIFY_CONFIRM_MS) return;
      // 复核：再拍一张 + 推理（仍然是静止的），确认"仍然进入"
      if (g_pl.shots >= PLAN_MAX_SHOTS) {
        // 拍照额度用完：不再复核，但"停稳 2 秒"必须真的等满（车一直是停的）
        if ((int32_t)(now - g_pl.verifyT0) >= (int32_t)STOP_CONFIRM_MS) {
          planGo(PH_DONE, "stopped_2s_no_shot_budget", 0);
        }
        return;
      }
      if (!planSnap()) return;
      planStopMotion();
      planInferOnce();
      g_pl.tVerify = millis();
      if (!planEnterOk()) { planGo(PH_SNAP, "verify_lost", 0); return; }
      if ((int32_t)(millis() - g_pl.verifyT0) >= (int32_t)STOP_CONFIRM_MS) {
        planGo(PH_DONE, "stopped_2s", 0);
        return;
      }
      return;
    }

    case PH_DONE:
    case PH_FAIL:
    default:
      planStopMotion();
      // ★ 一轮真的结束了：置 g_finished —— 协议 v1.1 的 E 帧收尾就挂在这个标志的
      //   上升沿上（loop 顶层）。以前只有 planFail 置它，所以 S_DONE 之后永远不发 E。
      g_finished = true;
      if (!g_pl.terminalLogged) {
        g_pl.terminalLogged = true;
        Serial.printf("[plan] %s 本轮结束：cum=%+.1f° shots=%d aligned=%d blind=%d/%d red=%d/%d\n",
                      (g_pl.phase == PH_DONE) ? "S_DONE（已进入蓝区并停稳 2 s）"
                                               : "S_FAIL（已停车，等人工/下一轮）",
                      (double)g_pl.cumDeg, g_pl.shots, g_pl.aligned ? 1 : 0,
                      g_pl.blindFixes, BLIND_FIX_MAX, g_pl.redFixes, RED_ONLY_FIX_MAX);
        planLogJson((g_pl.phase == PH_DONE) ? "done" : "fail");
        evidenceClose();
      }
      return;
  }
}

// plan 命令：当前阶段 / 累计角 / 已拍张数 / 剩余重试次数
static void planPrintState() {
  const uint32_t now = millis();
  Serial.printf("[plan] state phase=%s mode=%d tInPhase=%lums shots=%d/%d cum=%+.1f°(/±%.0f) aligned=%d\n",
                phaseName(g_pl.phase), (int)g_planMode,
                (unsigned long)(g_pl.tPhase ? (now - g_pl.tPhase) : 0),
                g_pl.shots, PLAN_MAX_SHOTS, (double)g_pl.cumDeg,
                (double)CUM_TURN_MAX_DEG, g_pl.aligned ? 1 : 0);
  Serial.printf("[plan] retry 剩余：BLIND_FIX 用了 %d/%d → 剩 %d；RED_ONLY_FIX 用了 %d/%d → 剩 %d；"
                "拍照 %d/%d → 剩 %d；yest 重拍 %d/%d；重复取帧失败 %d\n",
                g_pl.blindFixes, BLIND_FIX_MAX, BLIND_FIX_MAX - g_pl.blindFixes,
                g_pl.redFixes, RED_ONLY_FIX_MAX, RED_ONLY_FIX_MAX - g_pl.redFixes,
                g_pl.shots, PLAN_MAX_SHOTS, PLAN_MAX_SHOTS - g_pl.shots,
                g_pl.yestNg, YEST_INVALID_RETRY, g_pl.snapFail);
  Serial.printf("[plan] last e=%+.2f area=%.3f top=%.3f btm=%.3f yest=%+.0f(%s) blue=%d(cf=%.2f) "
                "red=%d(cf=%.2f) dist=%+.0fmm dur=%lums turn=%+.1f°(请求 %+.1f°) cmd=%s%d armed=%d\n",
                (double)g_pl.e, (double)g_pl.area, (double)g_pl.top, (double)g_pl.btm,
                (double)g_pl.yest, (g_pl.yestSrc == YEST_SRC_NEAR) ? "near" : "far",
                g_pl.hasBlue ? 1 : 0, (double)g_pl.conf,
                g_pl.hasRed ? 1 : 0, (double)g_pl.redConf, (double)g_pl.distMm,
                (unsigned long)g_pl.durMs, (double)g_pl.turnDeg, (double)g_pl.turnReqDeg,
                cmdName(g_pl.lastCmd), g_pl.lastArg, g_motionArmed ? 1 : 0);
  planPrintParams("[plan] params");
  simPrint();
}

static void planReset(const char *why) {
  planStateDefaults();
  planStopMotion();
  g_segT0 = millis();
  Serial.printf("[plan] 状态机复位（%s）：cum=0 shots=0 BLIND=0 RED=0\n", why);
}

// =====================================================================
// 8.2.5 单拍规划（mode 3）：一拍 → 解算 → 一次规划 → 一气呵成 → 一次验证
// =====================================================================
// 为什么要有 mode 3（和 mode 2 的分工）
//   mode 2 是"拍一张挪一小步再拍"，一轮 6~10 张照片、十几秒：每一小步都在用
//   新照片补开环底盘的误差。它稳，但慢，而且大部分照片只是补丁。
//   mode 3 承认底盘开环，但把误差**一次性算完**：
//     ① S_SNAP   起点拍**一张**（车必须已停稳）
//     ② S_SOLVE  三阶段解出车头位姿 (x0,y0) + 俯角 φ + 航向 ψ（V750 自估）
//     ③ S_PLAN   按 degps/mmps 换成**两段时长**：原地转 Δθ + 直行 d
//     ④ S_EXEC   一口气执行完（中间不拍、不推理、不决策）
//     ⑤ S_VERIFY 再拍**一张**：达标 → 显式发 S 停 2 s → S_DONE
//                            不达标 → 用这张的位姿修正 → 再验 → 还不达标 → S_FAIL
//
// 静止铁律（和 mode 2 同一条）：S_SOLVE / S_PLAN 里 g_motionArmed 一定是 0，
// 10 Hz 任务只看它，所以推理那 1.9 s 里发出去的一定全是 S。
//
// ★ 底盘**只会原地转**（电控确认），所以规划是"纯旋转 + 纯平移"解耦的：
//   ① Δθ = 目标朝向 − 当前朝向 = −ψ      → 转向段时长 = |Δθ| / (degps×turnarg/100)
//   ② d  = 目标距离（沿 +y）= yty − y0    → 直行段时长 = d / (mmps×fwdarg/100)
//   ③ 横向偏差 Δx：首轮不修（走过去让 S_VERIFY 用新照片判）；
//      修正轮用"转 ±90° → 直行 |Δx| → 转回 ∓90°"的直角侧移，**朝向保持不变**。
//      能原地转 ⇒ 横向真的能修，这是这一版和"弧线版"最大的区别。
//   保护：修正 ≤ TS_MAX_FIXES(2) 次、累计转角 ≤ ±180°、侧移 ≤ 400 mm 且不出场地。
// 段时长换算（原地转 / 直行）。lag 的处理和 mode 2 一致：
//   lag>0 = 停指令后还会多走/多转 lag ms → 指令时长要**扣掉**它。
static uint32_t m3TurnMs(float deg) {
  const float w = rotRate((float)g_pp.turnarg);
  if (w < 0.2f) return 0;
  float ms = fabsf(deg) / w * 1000.0f - (float)g_pp.lag;
  if (ms < 0.0f) ms = 0.0f;
  if (ms > 6000.0f) ms = 6000.0f;
  return (uint32_t)ms;
}

static uint32_t m3DriveMs(float d) {
  const float v = fwdRate((float)g_pp.fwdarg);
  if (v < 1.0f) return 0;
  float ms = fabsf(d) / v * 1000.0f - (float)g_pp.lag;
  if (ms < 0.0f) ms = 0.0f;
  if (ms > 12000.0f) ms = 12000.0f;
  return (uint32_t)ms;
}

// 倒车段时长：用 rarg 的线速度（mmps 对正反两个方向共用一套标定）
static uint32_t m3ReverseMs(float back) {
  const float v = fwdRate((float)g_pp.rarg);
  if (v < 1.0f) return 0;
  float ms = fabsf(back) / v * 1000.0f - (float)g_pp.lag;
  if (ms < 0.0f) ms = 0.0f;
  if (ms > 6000.0f) ms = 6000.0f;
  return (uint32_t)ms;
}

// ---- 位姿 → 段计划（原地转 + 直行，最多三段）----
// 目标：车头（=相机）走到 (ytx, yty)，朝向 +y（ψ=0）
//   ① 转向 Δθ = 目标朝向 − 当前朝向 = −ψ      （纯旋转，位置完全不变）
//   ② 直行 d  = yty − y0                       （朝向已经是 +y，纯平移）
//   ③ 横向偏差 Δx = ytx − x0：
//        首轮**不修** —— 先按 ①② 走过去，让 S_VERIFY 用一张新照片判。
//        修正轮才用直角侧移：转 ±90° → 直行 |Δx| → 转回 ∓90°，**朝向一点不变**。
//        （这就是"能原地转"带来的最大好处：横向真的能修。）
//   保护：修正轮单段转向 ≤95°、侧移 ≤400 mm 且侧移后仍在场地内、
//         累计转角 ≤ ±180°（CUM_TURN_MAX_DEG），修正次数 ≤ TS_MAX_FIXES。
// =====================================================================
// 8.2.5 单拍规划（mode 3）：拍1 → 转+走30% → 拍2 → 在线重标 → 剩余 → 拍3 → 判定
// =====================================================================
// 为什么验证拍不在终点而在"行程 30%"（2026-12 仿真结论）
//   终点（车头 y≈1050）时相机已经压在蓝垫上：近边 H750 掉进 206 mm 盲区、
//   V750 竖线出画，三阶段只剩 H1500 一条线 → **可用率只有 46%**，等于白拍。
//   行程 30%（车头 y≈510）时 H750 / H1500 / V750 三条线全在画面里，可测率 100%，
//   而且这一拍顺带把"实际走了多远"量出来，可以**在线重标 mmps**。
//   仿真（正确运动模型：原地转 + 直行）：未标定时单拍开环 64.8%，加这一拍 + 一次
//   修正 → 92.2%；其中"在线重标 mmps"这一步单独值 +13 个点。
//
//   所以流程是：
//     S_SNAP  拍1（起点）→ S_SOLVE 解 (x0,y0,φ,ψ)
//     S_PLAN  总行程 d_total、转向 Δθ = −ψ
//     S_EXEC  段1 原地转 Δθ → 段2 直行 0.3·d_total
//     S_SNAP2 拍2（验证点，车静止）→ S_SOLVE2 解 (x1,y1)
//     S_REPLAN ① 用"实测/指令"重标 mmps ② 用新 mmps 算剩余 → 段3 直行剩余
//     S_EXEC2 段3 执行
//     S_VERIFY 拍3 → 判 btm/area 或解算 → 达标：发 S 停 2 s → S_DONE
//                                          不达标：按基元修（见下）→ 再验
//
//   修正基元（仿真实测成功率，按优先级）
//     P3 补纵深（F 前进 / B 倒车 ≤150 mm）  92.5%  ← 首选
//     P1 重瞄（原地转一次）                 64.5%
//     P2 横移（转 90° → 走 Δx → 转回）      66.0%
//     P4 转 180° 倒回来                     51.7%（比不动还差、还费 11 s）→ **不实现**
//   注意：到位后 x 的可测率只有 3.8%，所以横向（P2）要在验证点附近做，
//         而且永远排在 P3 后面 —— 先把纵深补对，再谈横向。
//
// 静止铁律（和 mode 2 同一条）：S_SOLVE / S_SOLVE2 / S_PLAN / S_REPLAN 里
// g_motionArmed 一定是 0，10 Hz 任务只看它，所以推理那 1.9 s 里发出去的一定全是 S。

// 初始规划：原地转到位 + 直行 vfrac·d_total
static void planPlanOnce() {
  const int argT = g_pp.turnarg;                 // 原地转的角速度百分比
  const int argF = g_pp.fwdarg;                  // 直行的线速度百分比
  const bool correcting = (g_pl.m3Fixes > 0);
  // ★ x 只有阶段 B 才可观（hasX）。不可观时**不参与规划**（也不能拿旧值/0 去算）。
  const float dx = g_pl.hasX ? (g_pp.ytx - g_pl.x0) : 0.0f;

  float dtotal = g_pp.yty - g_pl.y0;             // 总行程（沿 +y）
  if (dtotal < 0.0f) dtotal = 0.0f;
  if (dtotal > TS_MAX_DRIVE_MM) dtotal = TS_MAX_DRIVE_MM;
  g_pl.dtotal = dtotal;
  g_pl.y_start = g_pl.y0;

  // ---- ① 原地转到位（朝向 +y）----
  float th = -g_pl.psi;
  const float limDeg = correcting ? 95.0f : 60.0f;
  if (th >  limDeg) th =  limDeg;
  if (th < -limDeg) th = -limDeg;
  if (fabsf(th) < TS_MIN_TURN_DEG) th = 0.0f;

  // ---- ② 直行：首次只走 vfrac（默认 30%），修正轮按剩余走 ----
  float d1;
  if (correcting) {
    d1 = dtotal;                                 // 修正轮：把剩下的纵深一次走完
    if (g_pl.m3Fixes > 0) { if (d1 > 600.0f) d1 = 600.0f; }
  } else {
    d1 = dtotal * g_pp.vfrac;                    // 首轮：只走 30%，留出验证点
    if (d1 < TS_MIN_DRIVE_MM) d1 = dtotal;       // 总行程本来就短 → 一次走完
  }

  int      c3[3] = {CMD_S, CMD_S, CMD_S};
  int      a3[3] = {0, 0, 0};
  uint32_t m3[3] = {0, 0, 0};
  float    ang3[3] = {0.0f, 0.0f, 0.0f};
  int n = 0;
  if (th != 0.0f) {
    const uint32_t t1 = m3TurnMs(th);
    if (t1 >= 60) { c3[n] = (th > 0.0f) ? 2 : 1; a3[n] = argT; m3[n] = t1; ang3[n] = th; ++n; }
  }
  if (d1 >= TS_MIN_DRIVE_MM) {
    const uint32_t t2 = m3DriveMs(d1);
    if (t2 >= 60) { c3[n] = 0; a3[n] = argF; m3[n] = t2; ++n; }
  }

  // 累计转角保护
  float cumAdd = 0.0f;
  for (int i = 0; i < n; ++i) cumAdd += ang3[i];
  if (fabsf(g_pl.cumDeg + cumAdd) > CUM_TURN_MAX_DEG) { planFail("cum_limit"); return; }

  // 落盘
  uint32_t total = 0;
  for (int i = 0; i < 3; ++i) {
    g_pl.segCmd[i] = c3[i]; g_pl.segArg[i] = a3[i];
    g_pl.segMs[i]  = (i < n) ? m3[i] : 0;
    segSet(i, c3[i], a3[i], g_pl.segMs[i]);
    total += g_pl.segMs[i];
  }
  g_pl.nseg    = n;
  g_pl.cumDeg += cumAdd;
  g_pl.dtheta  = th;
  g_pl.dist    = d1;
  g_pl.d0cmd   = d1;                              // 这一段指令走了多远（给重标用）
  g_pl.durMs   = (float)total;
  g_pl.turnMs3  = (n > 0 && (c3[0] == 1 || c3[0] == 2)) ? (float)m3[0] : 0.0f;
  g_pl.driveMs3 = (n > 1 && c3[1] == 0) ? (float)m3[1]
                : ((n > 0 && c3[0] == 0) ? (float)m3[0] : 0.0f);
  g_pl.lastCmd = (n > 0) ? c3[0] : CMD_S;
  g_pl.lastArg = (n > 0) ? a3[0] : 0;

  Serial.printf("[plan] m3 规划(初) Δθ=%+.1f°（ψ=%+.2f°）转 %lums；直行 %.0fmm（总行程 %.0f × "
                "%.0f%%）%lums；段数=%d 合计 %lums；目标 (%.0f,%.0f)%s\n",
                (double)th, (double)g_pl.psi, (unsigned long)(uint32_t)g_pl.turnMs3,
                (double)d1, (double)dtotal, (double)(g_pp.vfrac * 100.0f),
                (unsigned long)(uint32_t)g_pl.driveMs3, n, (unsigned long)total,
                (double)g_pp.ytx, (double)g_pp.yty,
                (!g_pl.hasX) ? "（x 不可观，不修横向）" : "");
}

// 重标 + 剩余行程（S_REPLAN）
//   ① 用"上一段实测走了多少 / 指令走多少"把 mmps 的比例标出来（仿真值 +13pt）
//   ② 用重标后的速度算剩余距离的时长
//   修正轮（m3Fixes>0）走的是"基元"：P3 补纵深 > P1 重瞄 > P2 横移
static void planReplan() {
  const int argT = g_pp.turnarg, argF = g_pp.fwdarg;
  const bool correcting = (g_pl.m3Fixes > 0);

  // ---- ① 在线重标 mmps ----
  if (!correcting && g_pl.hasY && (g_pl.d0cmd >= TS_MIN_DRIVE_MM)) {
    const float meas = g_pl.y0 - g_pl.y_start;          // 实测沿 +y 走了多少
    float ratio = (g_pl.d0cmd > 1.0f) ? (meas / g_pl.d0cmd) : 1.0f;
    if (ratio < 0.5f) ratio = 0.5f;
    if (ratio > 2.0f) ratio = 2.0f;
    const float mmpsOld = g_pp.mmps * g_pl.mmpsScale;
    const float mmpsNew = g_pp.mmps * ratio;
    g_pl.mmpsScale = ratio;
    Serial.printf("[plan] m3 recal 指令 %.0fmm 实测 %.0fmm → 比例 %.3f；"
                  "mmps %.1f → %.1f mm/s（这一步在仿真里值 +13 个点）\n",
                  (double)g_pl.d0cmd, (double)meas, (double)ratio,
                  (double)mmpsOld, (double)mmpsNew);
  }
  const float mmpsEff = g_pp.mmps * g_pl.mmpsScale;
  const float vF = mmpsEff * (float)argF / 100.0f;      // 重标后的直行速度

  const float dx = g_pl.hasX ? (g_pp.ytx - g_pl.x0) : 0.0f;
  const float dy = g_pp.yty - g_pl.y0;

  int      c3[3] = {CMD_S, CMD_S, CMD_S};
  int      a3[3] = {0, 0, 0};
  uint32_t m3[3] = {0, 0, 0};
  float    ang3[3] = {0.0f, 0.0f, 0.0f};
  int      n = 0;
  float    dtheta = 0.0f, dist = 0.0f;
  const char *kind = "none";

  const bool needDep = (fabsf(dy) > TS_VERIFY_TOL_MM);
  const bool needPsi = g_pl.hasPsi && (fabsf(g_pl.psi) > TS_VERIFY_TOL_PHI);
  const bool needLat = g_pl.hasX && (fabsf(dx) > TS_VERIFY_TOL_MM);

  if (needDep) {
    // ---- P3 补纵深（92.5%，首选）：还不够就 F，走过头就 B（≤ revmax）----
    if (dy > 0.0f) {
      // 前进：顺带把朝向修一下（转向→直行）
      float th = -g_pl.psi;
      if (th > 95.0f) th = 95.0f;
      if (th < -95.0f) th = -95.0f;
      if (fabsf(th) < TS_MIN_TURN_DEG) th = 0.0f;
      if (th != 0.0f) {
        const uint32_t t1 = m3TurnMs(th);
        if (t1 >= 60) { c3[n] = (th > 0) ? 2 : 1; a3[n] = argT; m3[n] = t1; ang3[n] = th; ++n; }
      }
      float d = dy;
      if (d > TS_MAX_DRIVE_MM) d = TS_MAX_DRIVE_MM;
      uint32_t t2 = (vF > 1.0f) ? (uint32_t)(d / vF * 1000.0f - (float)g_pp.lag) : 0u;
      if (t2 < 60u) t2 = 0u;
      if (t2 > 12000u) t2 = 12000u;
      if (t2) { c3[n] = 0; a3[n] = argF; m3[n] = t2; ++n; }
      dtheta = th; dist = d; kind = "P3_depth_fwd";
    } else {
      // 走过头 → 短距离倒车（B）。仿真明确：大范围回退（P4）比不动还差，不要做。
      float back = -dy;
      if (back > g_pp.revmax) { planFail("reverse_too_far"); return; }
      const float rearY = g_pl.y0 - 400.0f - back;
      if (rearY < TS_REAR_MIN_Y) { planFail("reverse_no_space"); return; }
      float th = -g_pl.psi;
      if (th > 95.0f) th = 95.0f;
      if (th < -95.0f) th = -95.0f;
      if (fabsf(th) < TS_MIN_TURN_DEG) th = 0.0f;
      if (th != 0.0f) {
        const uint32_t t1 = m3TurnMs(th);
        if (t1 >= 60) { c3[n] = (th > 0) ? 2 : 1; a3[n] = argT; m3[n] = t1; ang3[n] = th; ++n; }
      }
      const uint32_t t2 = m3ReverseMs(back);
      if (t2 >= 60) { c3[n] = CMD_B; a3[n] = g_pp.rarg; m3[n] = t2; ++n; }
      dtheta = th; dist = -back; kind = "P3_depth_rev";
      Serial.printf("[plan] reverse dx=%+.0f dist=%.0f dur=%lums reason=overshoot"
                    "（车头 y=%.0f > 目标 %.0f+%.0f；身后余量 %.0f mm；rarg=%d）\n",
                    (double)dx, (double)back, (unsigned long)t2, (double)g_pl.y0,
                    (double)g_pp.yty, (double)TS_VERIFY_TOL_MM,
                    (double)(rearY - TS_REAR_MIN_Y), g_pp.rarg);
    }
  } else if (needPsi) {
    // ---- P1 重瞄（64.5%）：纵深已经对了，只差朝向 ----
    float th = -g_pl.psi;
    if (th > 95.0f) th = 95.0f;
    if (th < -95.0f) th = -95.0f;
    if (fabsf(th) < TS_MIN_TURN_DEG) th = 0.0f;
    if (th != 0.0f) {
      const uint32_t t1 = m3TurnMs(th);
      if (t1 >= 60) { c3[n] = (th > 0) ? 2 : 1; a3[n] = argT; m3[n] = t1; ang3[n] = th; ++n; }
    }
    dtheta = th; kind = "P1_reaim";
  } else if (needLat) {
    // ---- P2 横移（66.0%）：转 ±90° → 走 |Δx| → 转回 ----
    if (fabsf(dx) > TS_SHIFT_MAX_MM) { planFail("shift_too_far"); return; }
    const float xt = g_pl.x0 + dx;
    if (xt < TS_FIELD_X_MIN || xt > TS_FIELD_X_MAX) { planFail("shift_no_space"); return; }
    const float th = (dx > 0.0f) ? 90.0f : -90.0f;
    const uint32_t t1 = m3TurnMs(th);
    const uint32_t t2 = m3DriveMs(fabsf(dx));
    if (t1 < 60 || t2 < 60) { planFail("shift_too_short"); return; }
    c3[0] = (th > 0.0f) ? 2 : 1; a3[0] = argT; m3[0] = t1; ang3[0] = th;
    c3[1] = 0;                   a3[1] = argF; m3[1] = t2;
    c3[2] = (th > 0.0f) ? 1 : 2; a3[2] = argT; m3[2] = t1; ang3[2] = -th;
    n = 3; dtheta = th; dist = fabsf(dx); kind = "P2_lateral";
  } else {
    // 三项都在容差内 —— 不该走到这里（调用方先判过），保底直接去验证
    kind = "none";
  }

  // 累计转角保护
  float cumAdd = 0.0f;
  for (int i = 0; i < n; ++i) cumAdd += ang3[i];
  if (fabsf(g_pl.cumDeg + cumAdd) > CUM_TURN_MAX_DEG) {
    Serial.printf("[plan] NG 累计转角会超 ±%.0f°（现在 %+.1f°，这次 %+.1f°）→ 不动作，停车\n",
                  (double)CUM_TURN_MAX_DEG, (double)g_pl.cumDeg, (double)cumAdd);
    planFail("cum_limit");
    return;
  }

  uint32_t total = 0;
  for (int i = 0; i < 3; ++i) {
    g_pl.segCmd[i] = c3[i]; g_pl.segArg[i] = a3[i];
    g_pl.segMs[i]  = (i < n) ? m3[i] : 0;
    segSet(i, c3[i], a3[i], g_pl.segMs[i]);
    total += g_pl.segMs[i];
  }
  g_pl.nseg    = n;
  g_pl.cumDeg += cumAdd;
  g_pl.dtheta  = dtheta;
  g_pl.dist    = dist;
  g_pl.durMs   = (float)total;
  g_pl.turnMs3  = (n > 0 && (c3[0] == 1 || c3[0] == 2)) ? (float)m3[0] : 0.0f;
  g_pl.driveMs3 = (n > 1 && (c3[1] == 0 || c3[1] == CMD_B)) ? (float)m3[1]
                : ((n > 0 && (c3[0] == 0 || c3[0] == CMD_B)) ? (float)m3[0] : 0.0f);
  g_pl.lastCmd = (n > 0) ? c3[0] : CMD_S;
  g_pl.lastArg = (n > 0) ? a3[0] : 0;

  Serial.printf("[plan] m3 规划(重) kind=%s Δθ=%+.1f° 转 %lums；纵向 %+.0fmm 走 %lums；"
                "横向 Δx=%+.0fmm；段数=%d 合计 %lums；mmpsEff=%.0f 目标 (%.0f,%.0f)%s\n",
                kind, (double)dtheta, (unsigned long)(uint32_t)g_pl.turnMs3,
                (double)((kind[1] == '2') ? 0.0f : dist),
                (unsigned long)(uint32_t)g_pl.driveMs3, (double)dx, n,
                (unsigned long)total, (double)mmpsEff,
                (double)g_pp.ytx, (double)g_pp.yty,
                (!g_pl.hasX) ? "（x 不可观，不修横向）" : "");
}

// 验证判据：三阶段优先（位置 + 朝向），只有解不出 y 时才退回 YOLO 的 btm/area
static bool planVerifyOk() {
  g_pl.verify_x = g_pl.x0;
  g_pl.verify_y = g_pl.y0;
  if (g_pl.poseOk && g_pl.hasY) {
    g_pl.verifyXOk   = !g_pl.hasX   || (fabsf(g_pl.x0 - g_pp.ytx) <= TS_VERIFY_TOL_MM);
    g_pl.verifyYOk   = (fabsf(g_pl.y0 - g_pp.yty) <= TS_VERIFY_TOL_MM);
    g_pl.verifyPsiOk = !g_pl.hasPsi || (fabsf(g_pl.psi) <= TS_VERIFY_TOL_PHI);
    // ★ 三阶段是**可信**的：它说超差就是超差，不许被 YOLO 的 btm/area 翻案。
    return (g_pl.verifyXOk && g_pl.verifyYOk && g_pl.verifyPsiOk);
  }
  return planEnterOk();
}

// 一行日志把验收要的字段全带上（原地转口径）
static void planLog3(const char *ph) {
  char bx[16], by[16], bph[16], bps[16], bvx[16], bvy[16];
  tsNum(bx, sizeof(bx), g_pl.poseOk && g_pl.hasX, g_pl.x0, 1);
  tsNum(by, sizeof(by), g_pl.poseOk && g_pl.hasY, g_pl.y0, 1);
  tsNum(bph, sizeof(bph), g_pl.poseOk, g_pl.phi, 3);
  tsNum(bps, sizeof(bps), g_pl.poseOk && g_pl.hasPsi, g_pl.psi, 2);
  tsNum(bvx, sizeof(bvx), g_pl.verifyShotDone && g_pl.hasX, g_pl.verify_x, 1);
  tsNum(bvy, sizeof(bvy), g_pl.verifyShotDone && g_pl.hasY, g_pl.verify_y, 1);
  Serial.printf("[plan] m3 phase=%s stage=%s x0=%s y0=%s phi=%s psi=%s "
                "dtheta=%+.1f turn_ms=%lu dist=%+.0f drive_ms=%lu "
                "verify_x=%s verify_y=%s verify_ok=%d fix=%d seg=%d shots=%d/%d "
                "det=%.1fms solve=%.2fms armed=%d\n",
                ph, g_pl.poseOk ? g_pl.stage : "-", bx, by, bph, bps,
                (double)g_pl.dtheta, (unsigned long)(uint32_t)g_pl.turnMs3,
                (double)g_pl.dist, (unsigned long)(uint32_t)g_pl.driveMs3,
                bvx, bvy, g_pl.verifyOk ? 1 : 0, g_pl.m3Fixes, g_pl.nseg,
                g_pl.shots, PLAN_MAX_SHOTS,
                (double)g_pl.tsDetUs / 1000.0, (double)g_pl.tsSolveUs / 1000.0,
                g_motionArmed ? 1 : 0);
  if (g_evidenceOpen && g_logFh) {
    char json[448];
    int32_t el = (int32_t)(millis() - g_runStartMs);
    if (el < 0) el = 0;
    snprintf(json, sizeof(json),
             "{\"t\":%ld,\"k\":\"m3\",\"phase\":\"%s\",\"stage\":\"%s\","
             "\"x0\":%.1f,\"y0\":%.1f,\"phi\":%.3f,\"psi\":%.2f,"
             "\"dtheta\":%.1f,\"dist\":%.0f,\"turn_ms\":%lu,\"drive_ms\":%lu,"
             "\"verify_x\":%.1f,\"verify_y\":%.1f,"
             "\"verify_ok\":%d,\"fix\":%d,\"shots\":%d,\"det_us\":%lu,"
             "\"solve_us\":%lu,\"pose_ok\":%d,\"has_x\":%d,\"has_y\":%d,\"has_psi\":%d,"
             "\"mmps_scale\":%.3f}",
             (long)el, ph, g_pl.poseOk ? g_pl.stage : "-",
             (double)g_pl.x0, (double)g_pl.y0, (double)g_pl.phi, (double)g_pl.psi,
             (double)g_pl.dtheta, (double)g_pl.dist,
             (unsigned long)(uint32_t)g_pl.turnMs3, (unsigned long)(uint32_t)g_pl.driveMs3,
             (double)g_pl.verify_x, (double)g_pl.verify_y,
             g_pl.verifyOk ? 1 : 0, g_pl.m3Fixes, g_pl.shots,
             (unsigned long)g_pl.tsDetUs, (unsigned long)g_pl.tsSolveUs,
             g_pl.poseOk ? 1 : 0, g_pl.hasX ? 1 : 0, g_pl.hasY ? 1 : 0,
             g_pl.hasPsi ? 1 : 0, (double)g_pl.mmpsScale);
    g_logFh.println(json);
    g_logFh.flush();
  }
}

// 解算一张（三阶段 + 可选 YOLO）。**调用方已 planStopMotion()**：推理期间必须静止。
static void planSolveOnce() {
  g_pl.poseOk = false;
  g_pl.verifyOk = false;
  g_pl.hasX = g_pl.hasY = g_pl.hasPsi = false;
  g_pl.tsDetUs = g_pl.tsSolveUs = 0;
  TsPose pose;
  if (tsRunOnRgb(g_pl.shotW, g_pl.shotH, &pose, "m3")) {
    g_pl.poseOk = true;
    g_pl.hasX   = pose.has_x;
    g_pl.hasY   = pose.has_y;
    g_pl.hasPsi = pose.has_psi;
    if (pose.has_x)   g_pl.x0 = pose.x;
    if (pose.has_y)   g_pl.y0 = pose.y;
    g_pl.phi = pose.has_phi ? pose.phi : g_pp.tspitch;
    g_pl.psi = pose.has_psi ? pose.psi : 0.0f;
    snprintf(g_pl.stage, sizeof(g_pl.stage), "%s", pose.stage);
    g_pl.tsDetUs = g_tsDetUs;
    g_pl.tsSolveUs = g_tsSolveUs;
  }
  if (g_pp.useyolo && g_infer) {
    g_lastN = g_infer->run(g_rgb, g_pl.shotW, g_pl.shotH, g_lastDets, MAX_DET);
    g_lastInferMs = g_infer->lastMs();
    g_inferCount++;
    if (g_sim.on) g_lastN = simDets(g_pl.shotW, g_pl.shotH, g_lastDets, MAX_DET);
    planMeasure(g_lastDets, g_lastN);
    Serial.printf("[plan3] YOLO n=%d infer=%lums | blue=%d cf=%.2f red=%d cf=%.2f | "
                  "e=%+.2f area=%.3f top=%.3f btm=%.3f yest=%+.0f\n",
                  g_lastN, (unsigned long)g_lastInferMs, g_pl.hasBlue ? 1 : 0,
                  (double)g_pl.conf, g_pl.hasRed ? 1 : 0, (double)g_pl.redConf,
                  (double)g_pl.e, (double)g_pl.area, (double)g_pl.top,
                  (double)g_pl.btm, (double)g_pl.yest);
  } else {
    g_lastN = 0;
    planMeasure(g_lastDets, 0);
  }
  planLogJson("m3_shot");
}

// 执行当前段计划（S_EXEC / S_EXEC2 共用）
static void planExecStep(uint32_t now, int nextPhase, const char *nextReason) {
  if (!g_pl.motionLive) {
    planStopMotion();                              // 动作前先显式发一会儿 S
    if (now - g_pl.tPhase < (uint32_t)PRE_MOVE_STOP_MS) return;
    g_segT0 = now;
    // ★★ 必须**重新写一遍**段计划：上面那句 planStopMotion() 已经把 g_seg[] 全写成 S 了，
    //    漏了这一句，S_EXEC/S_EXEC2 窗口里 10 Hz 发的全是 S,0 —— 车根本不动，STM32 也
    //    永远没有"动作完成"可回执，$ACK 这条链路等于白接（2026-12 板端实测：整轮 120 帧
    //    一条 F 都没有，日志却写着 armed=1）。mode 2 的 PH_TURN/PH_DRIVE 分支里本来就有
    //    这两句 segSet，mode 3 是搬代码时漏的。
    for (int i = 0; i < 3; ++i) segSet(i, g_pl.segCmd[i], g_pl.segArg[i], g_pl.segMs[i]);
    g_pl.tMotionEnd = now + (uint32_t)g_pl.durMs;
    if (g_sim.on) {                                // 仿真台按同一顺序回放
      for (int i = 0; i < g_pl.nseg; ++i) {
        if (g_pl.segMs[i] < 20) continue;
        if (g_pl.segCmd[i] == 0)          simApplyDrive(g_pl.segArg[i], g_pl.segMs[i], +1);
        else if (g_pl.segCmd[i] == CMD_B) simApplyDrive(g_pl.segArg[i], g_pl.segMs[i], -1);
        else                              simApplyTurn(g_pl.segCmd[i], g_pl.segArg[i],
                                                        g_pl.segMs[i]);
      }
      simPrint();
    }
    g_pl.motionLive = true;
    g_motionArmed   = true;                        // ★ 只有这里放开闸门
    // ★ 开"等回执"闸门：只有**最后一段**的回执才算"整段动作做完了"
    //   （中间段的 ACK 不能提前放行 —— 车还在走，去拍下一张就是假证据）
    {
      int last = -1;
      for (int i = 0; i < g_pl.nseg; ++i)
        if (g_pl.segMs[i] >= 20) last = i;
      g_ack.armSeq   = g_txSeqLast;
      g_ack.armMs    = now;
      g_ack.expectMs = (uint32_t)g_pl.durMs;
      g_ack.expCmd   = (last >= 0) ? (int8_t)g_pl.segCmd[last] : (int8_t)-1;
      g_ack.expArg   = (last >= 0) ? (int8_t)g_pl.segArg[last] : (int8_t)0;
      g_ack.hit      = false;
      g_ack.armed    = true;
    }
    char ecb[8];
    if (g_ack.expCmd < 0) snprintf(ecb, sizeof(ecb), "-");
    else snprintf(ecb, sizeof(ecb), "%s%d", cmdName((int)g_ack.expCmd), (int)g_ack.expArg);
    Serial.printf("[ack] 本次动作 armed：最后一段 %s、预期 %lums、seq>%u；模式=%s"
                  "（等回执 / 兜底 = 预期+%dms）\n",
                  ecb, (unsigned long)g_ack.expectMs, (unsigned)g_ack.armSeq,
                  ackModeName(now), (int)g_pp.ackmargin);
    Serial.printf("[plan] m3 ACT %d 段：", g_pl.nseg);
    for (int i = 0; i < g_pl.nseg; ++i)
      Serial.printf(" [%d]%s%d %lums", i, cmdName(g_pl.segCmd[i]), g_pl.segArg[i],
                    (unsigned long)g_pl.segMs[i]);
    Serial.printf("（合计 %lums）armed=1\n", (unsigned long)(uint32_t)g_pl.durMs);
    return;
  }
  // ---- 动作已发出：先看"这次动作"的回执 ----
  // ★ 自适应模式在**这里**算一次：set ackauto 0（强制定时）时整段回执逻辑不生效，
  //   行为和改动前完全一致 —— "有回执也当没有"。
  const bool ackMode = ackModeOn(now);
  if (ackMode && g_ack.hit) {
    const bool     done1 = (g_ack.hitDone == 1);
    const int8_t   kind  = g_ack.hitKind;          // 0=any 1=done=1 2=done=0
    const uint32_t used  = (uint32_t)(g_ack.hitMs - g_ack.armMs);
    const int32_t  early = (int32_t)g_ack.expectMs - (int32_t)used;
    const uint16_t hseq  = g_ack.hitSeq;
    const int32_t  hdist = g_ack.hitDist;
    g_ack.armed = false;
    g_ack.hit   = false;
    planStopMotion();                              // 动作后强制 S
    if (kind == 0) {
      // acktrig=any：收到**任意一条合法 $ACK** 就认为对面已空闲、在往外吐数据
      Serial.printf("[ack] ✓ 收到上行帧（seq=%u done=%d，触发=any）：动作用时 %lums，"
                    "定时预期 %lums → 提前 %ldms 进 %s（dist=%ldmm）\n",
                    (unsigned)hseq, (int)g_ack.hitDone, (unsigned long)used,
                    (unsigned long)g_ack.expectMs, (long)early, phaseName(nextPhase),
                    (long)hdist);
      planGo(nextPhase, "ack_any", 0.0f);
    } else if (done1) {
      Serial.printf("[ack] ✓ 收到 done=1（seq=%u）：动作用时 %lums，定时预期 %lums → "
                    "提前 %ldms 进 %s（dist=%ldmm）\n",
                    (unsigned)hseq, (unsigned long)used, (unsigned long)g_ack.expectMs,
                    (long)early, phaseName(nextPhase), (long)hdist);
      planGo(nextPhase, "ack_done", 0.0f);
    } else {
      g_ack.nack++;
      Serial.printf("[ack] ✗ 收到 done=0（seq=%u，用时 %lums，dist=%ldmm）→ 按动作失败处理："
                    "照常进 %s，由那张照片判（S_VERIFY 会重规划或判 S_FAIL）nack=%lu\n",
                    (unsigned)hseq, (unsigned long)used, (long)hdist,
                    phaseName(nextPhase), (unsigned long)g_ack.nack);
      planGo(nextPhase, "ack_done0", 0.0f);
    }
    return;
  }
  // ---- 没有回执：定时 / 兜底 ----
  //   定时模式（最近没有合法 ACK）= 改动前的行为：到 tMotionEnd 就走。
  //   等回执模式 = 再多等 ackmargin，等不到就**照定时方式继续**（硬要求：不能卡死）。
  const uint32_t margin   = ackMode ? (uint32_t)(g_pp.ackmargin > 0 ? g_pp.ackmargin : 0) : 0;
  const uint32_t deadline = g_pl.tMotionEnd + margin;
  if ((int32_t)(now - deadline) < 0) return;       // 还没到点
  {
    const uint32_t used = (uint32_t)(now - g_ack.armMs);
    const int8_t   ec   = g_ack.expCmd;
    const int8_t   ea   = g_ack.expArg;
    g_ack.armed = false;
    g_ack.hit   = false;
    g_ack.timeout++;
    // 超时兜底也记一条证据（mode:"timeout"）——这样能看出哪几次没等到回执
    int32_t dt = (int32_t)(millis() - g_runStartMs);
    if (dt < 0) dt = 0;
    ackEvWrite((uint32_t)dt, g_ack.armSeq, -1, (uint8_t)(ec < 0 ? 0xFF : ec), ea,
               (uint32_t)g_pl.durMs, -1, true);
    planStopMotion();                              // 走完立刻停（动作后强制 S）
    Serial.printf("[ack] ⏱ 没等到回执（%s）：预期 %lums%s，等到 %lums 兜底 → "
                  "照定时方式继续 %s（timeout=%lu）\n",
                  ackMode ? "等回执模式" : "定时模式", (unsigned long)g_pl.durMs,
                  ackMode ? "（+余量）" : "", (unsigned long)used, phaseName(nextPhase),
                  (unsigned long)g_ack.timeout);
    planGo(nextPhase, ackMode ? "ack_timeout" : nextReason, 0.0f);
  }
}

static void planStepSingle() {
  const uint32_t now = millis();
  g_smPhase = g_pl.phase;
  if (g_finished && g_pl.phase != PH_FAIL && g_pl.phase != PH_DONE)
    planGo(PH_FAIL, "timeout_or_stop", 0);

  switch (g_pl.phase) {
    case PH_IDLE:
      g_pl.verifyShotDone = false;
      g_pl.m3Fixes = 0;
      g_pl.mmpsScale = 1.0f;
      g_pl.d0cmd = 0.0f;
      g_pl.y_start = 0.0f;
      planStopMotion();
      planGo(PH_SNAP, "start", 0);
      return;

    case PH_SNAP:
      planStopMotion();
      if (now - g_pl.tPhase < (uint32_t)SNAP_SETTLE_MS) return;
      if (g_pl.shots >= PLAN_MAX_SHOTS) { planFail("shot_limit"); return; }
      if (!planSnap()) {
        if (++g_pl.snapFail >= 3) { planFail("snap_fail"); return; }
        g_pl.tPhase = now;
        return;
      }
      g_pl.verifyShotDone = false;
      planGo(PH_SOLVE, "snap_ok", 0);
      return;

    case PH_SOLVE:
      planStopMotion();
      planSolveOnce();
      planLog3("S_SOLVE");
      if (!g_pl.poseOk) Serial.println("[plan] m3 NG 三阶段没解出位姿（色垫不可见/只剩一条线）");
      planGo(PH_PLAN, "solve_done", 0);
      return;

    case PH_PLAN:
      planStopMotion();
      if (!g_pl.poseOk || !g_pl.hasY) { planFail("no_pose_y"); return; }
      planPlanOnce();
      planLog3("S_PLAN");
      if (g_pl.durMs < 60.0f) {
        Serial.println("[plan] m3 已经很近（段时长≈0）→ 直接去验证拍");
        planGo(PH_SNAP2, "too_close", 0);
        return;
      }
      planGo(PH_EXEC, "planned", 0);
      return;

    case PH_EXEC:
      planExecStep(now, PH_SNAP2, "run30_done");
      return;

    // ---- 验证点：拍第 2 张（三条线都还看得见、可测率 100%）----
    case PH_SNAP2:
      planStopMotion();
      if (now - g_pl.tPhase < (uint32_t)SNAP_SETTLE_MS) return;
      if (g_pl.shots >= PLAN_MAX_SHOTS) { planFail("shot_limit"); return; }
      if (!planSnap()) {
        if (++g_pl.snapFail >= 3) { planFail("snap_fail"); return; }
        g_pl.tPhase = now;
        return;
      }
      g_pl.verifyShotDone = false;
      planGo(PH_SOLVE2, "snap2_ok", 0);
      return;

    case PH_SOLVE2:
      planStopMotion();
      planSolveOnce();
      planLog3("S_SOLVE2");
      planGo(PH_REPLAN, "solve2_done", 0);
      return;

    case PH_REPLAN:
      planStopMotion();
      if (!g_pl.poseOk || !g_pl.hasY) { planFail("no_pose_y2"); return; }
      planReplan();
      planLog3("S_REPLAN");
      if (g_pl.durMs < 60.0f) {
        Serial.println("[plan] m3 重规划后段时长≈0 → 直接验证");
        planGo(PH_VERIFY, "no_more_motion", 0);
        return;
      }
      planGo(PH_EXEC2, "replanned", 0);
      return;

    case PH_EXEC2:
      planExecStep(now, PH_VERIFY, "exec2_done");
      return;

    case PH_VERIFY: {
      planStopMotion();
      if (!g_pl.verifyShotDone) {
        if (g_pl.shots >= PLAN_MAX_SHOTS) { planFail("shot_limit"); return; }
        if (!planSnap()) {
          if (++g_pl.snapFail >= 3) { planFail("snap_fail"); return; }
          g_pl.tPhase = now;
          return;
        }
        planStopMotion();
        planSolveOnce();
        g_pl.verifyOk = planVerifyOk();
        g_pl.verifyShotDone = true;
        g_pl.tVerify = millis();
        planLog3("S_VERIFY");
        return;
      }
      if (g_pl.verifyOk) {
        if (g_pl.verifyT0 == 0) {
          g_pl.verifyT0 = now ? now : 1;
          char sx[40], sy[24];
          if (g_pl.hasX)
            snprintf(sx, sizeof(sx), "x=%.1f/%.1f Δ=%+.0fmm", (double)g_pl.x0,
                     (double)g_pp.ytx, (double)(g_pl.x0 - g_pp.ytx));
          else
            snprintf(sx, sizeof(sx), "x=nan（阶段 B 不可观，不判）");
          if (g_pl.hasY)
            snprintf(sy, sizeof(sy), "y=%.1f/%.1f Δ=%+.0fmm", (double)g_pl.y0,
                     (double)g_pp.yty, (double)(g_pl.y0 - g_pp.yty));
          else
            snprintf(sy, sizeof(sy), "y=nan");
          Serial.printf("[plan] m3 ✓ 验证通过（%s，%s，ψ=%+.2f°；容差 %.0fmm / %.0f°）"
                        "→ 发 S 停 %d ms → S_DONE\n",
                        sx, sy, (double)g_pl.psi, (double)TS_VERIFY_TOL_MM,
                        (double)TS_VERIFY_TOL_PHI, STOP_CONFIRM_MS);
          return;
        }
        if ((int32_t)(now - g_pl.verifyT0) >= (int32_t)STOP_CONFIRM_MS)
          planGo(PH_DONE, "verified", 0);
        return;
      }
      // 不达标 → 按基元修（P3 纵深 > P1 重瞄 > P2 横移），最多 TS_MAX_FIXES 次
      if (g_pl.m3Fixes < TS_MAX_FIXES) {
        g_pl.m3Fixes++;
        g_pl.verifyShotDone = false;
        g_pl.verifyT0 = 0;
        const float de = g_pl.hasX ? (g_pp.ytx - g_pl.x0) : 0.0f;
        const float dn = g_pp.yty - g_pl.y0;
        const char *plan = (fabsf(dn) > TS_VERIFY_TOL_MM)
                           ? ((dn > 0.0f) ? "P3 补纵深（F 前进）"
                                          : "P3 补纵深（B 倒车，短距离）")
                           : (!g_pl.verifyPsiOk ? "P1 重瞄（原地转一次）"
                                                : "P2 横移（转90°→走Δx→转回）");
        Serial.printf("[plan] m3 ✗ 验证不达标（Δx=%+.0f %s；Δy=%+.0f %s；ψ=%+.2f° %s）"
                      "→ 第 %d/%d 次修正，基元 = %s\n",
                      (double)de, g_pl.verifyXOk ? "OK" : "NG",
                      (double)dn, g_pl.verifyYOk ? "OK" : "NG",
                      (double)g_pl.psi, g_pl.verifyPsiOk ? "OK" : "NG",
                      g_pl.m3Fixes, TS_MAX_FIXES, plan);
        planGo(PH_REPLAN, "correct", 0);
        return;
      }
      Serial.printf("[plan] m3 NG 修正 %d 次仍不达标 → S_FAIL 停车\n", g_pl.m3Fixes);
      planFail("verify_fail_after_fix");
      return;
    }

    case PH_DONE:
    case PH_FAIL:
    default:
      planStopMotion();
      // ★ 终态必须置 g_finished，否则 E 帧收尾不会触发（实测踩到）
      g_finished = true;
      if (!g_pl.terminalLogged) {
        g_pl.terminalLogged = true;
        Serial.printf("[plan3] %s 本轮结束：shots=%d 修正=%d x0=%.1f y0=%.1f ψ=%+.2f° "
                      "verify_ok=%d mmpsScale=%.3f\n",
                      (g_pl.phase == PH_DONE) ? "S_DONE（已验证到位并停稳 2 s）"
                                              : "S_FAIL（已停车）",
                      g_pl.shots, g_pl.m3Fixes, (double)g_pl.x0, (double)g_pl.y0,
                      (double)g_pl.psi, g_pl.verifyOk ? 1 : 0, (double)g_pl.mmpsScale);
        planLog3((g_pl.phase == PH_DONE) ? "S_DONE" : "S_FAIL");
        evidenceClose();
      }
      return;
  }
}

// =====================================================================
// 8.3 启动闸门：BOOT 键 / 串口 r
// =====================================================================
// 为什么要单独一层：规则 4.6 明确禁止比赛时依赖电脑或无线，所以"发令"必须是**物理动作**。
// 串口 `r` 保留，只作调试入口，但日志里会写清楚是 serial 还是 button（证据要能分辨）。

const char *startStateName(int s) {
  switch (s) {
    case SS_IDLE:      return "IDLE";
    case SS_COUNTDOWN: return "COUNTDOWN";
    case SS_RUNNING:   return "RUNNING";
    default:           return "DONE";
  }
}

// 出发信号写进 /logs/run_NNN.jsonl 的**第一行**（规则要求"保存出发信号时间戳"）。
// 字段：event / t(板子 uptime_ms) / trigger / modelCrc / pitch / ytarget / align
static void startEventLog(const char *trigger) {
  if (!g_evidenceOpen || !g_logFh) return;
  char json[384];
  snprintf(json, sizeof(json),
           "{\"event\":\"start\",\"t\":%lu,\"trigger\":\"%s\",\"modelCrc\":\"0x%08X\","
           "\"pitch\":%.2f,\"ytarget\":%.1f,\"align\":%.2f,\"mode\":%d,\"btnPin\":%d}\n",
           (unsigned long)millis(), trigger,
           (unsigned)(g_infer ? g_infer->modelCrc() : 0u),
           (double)g_pp.pitch, (double)g_pp.ytarget, (double)g_pp.align,
           (int)g_planMode, BTN_PIN);
  g_logFh.print(json);
  g_logFh.flush();
}

// 真正开跑：一次启动 = 一轮（run_NNN 从新编号，出发事件作为第一行）
void startRunNow(const char *trigger) {
  evidenceClose();
  g_runStartMs   = millis();
  g_running      = true;
  g_finished     = false;
  g_startState   = SS_RUNNING;
  g_startTrigger = trigger;
  planReset("run start");
  g_txEndPhase = 0;             // 新一轮：恢复 10 Hz 下行（上一轮的 E 收尾清掉）
  evidenceOpen();
  Serial.printf("[start] trigger=%s t=%lu\n", trigger, (unsigned long)millis());
  startEventLog(trigger);
  g_cdDigit = 0;
}

// 消抖后确认的一次"按下"（真按键和测试注入都走这里，保证路径完全一样）
static void btnPressed(const char *src) {
  const uint32_t now = millis();
  if (g_startState == SS_COUNTDOWN) {
    g_startState = SS_IDLE;
    g_runStartMs = now + 3600000UL;
    planStopMotion();
    Serial.println("[btn] 再按一次 → 倒计时中止，回到 IDLE");
    return;
  }
  if (g_startState == SS_RUNNING && !g_finished) {
    Serial.println("[btn] 已在跑；要重来请 reboot 或串口 r");
    return;
  }
  g_startState  = SS_COUNTDOWN;
  g_countdownT0 = now;
  g_cdDigit     = 0;
  g_startTrigger = src;
  g_runStartMs  = now + BTN_COUNTDOWN_MS;
  planStopMotion();                       // 倒计时期间只发 S
  if (!strcmp(src, "button")) {
    Serial.println("[btn] 按下，3 秒后开始");
  } else {
    Serial.printf("[btn] 按下，3 秒后开始（来源=%s）\n", src);
  }
}

// 每圈轮询一次；电平保持不变满 BTN_DEBOUNCE_MS 才认，避免抖动误触
static void btnPoll() {
  static bool     ready    = false;
  static int      stable   = HIGH;
  static int      raw      = HIGH;
  static uint32_t rawSince = 0;
  static bool     settled  = false;
  const uint32_t now = millis();

  if (!ready) {                            // 第一次进：初始化引脚，但先不检测
    ready = true;
    pinMode(BTN_PIN, INPUT_PULLUP);
    raw = digitalRead(BTN_PIN);
    rawSince = now;
    stable = raw;
  }
  if (!settled) {
    if (now < g_bootMs + BTN_SETTLE_MS) return;      // strapping 窗口，不管它
    settled = true;
    Serial.printf("[btn] boot 键就绪（GPIO%d 低有效，消抖 %d ms；按下后 %d ms 开跑）\n",
                  BTN_PIN, BTN_DEBOUNCE_MS, BTN_COUNTDOWN_MS);
    Serial.println("[btn] ★ 提醒：上电/复位时不要按着这个键，会被当成下载模式");
    raw = digitalRead(BTN_PIN);
    stable = raw;
    rawSince = now;
    return;
  }

  const int r = digitalRead(BTN_PIN);
  if (r != raw) { raw = r; rawSince = now; return; }        // 还在抖
  if (r == stable) return;                                  // 没变化
  if ((uint32_t)(now - rawSince) < (uint32_t)BTN_DEBOUNCE_MS) return;   // 没稳够
  stable = r;
  if (stable == LOW) btnPressed("button");
}

// =====================================================================
// 8. 串口命令（把证据拷回电脑 / 喂图验证）
// =====================================================================
void dumpFile(const String &path) {
  File f = evOpen(path.c_str(), false);
  if (!f) {
    // 兜底：同一个文件换到另一个根再试一次 —— 电脑侧可能还在用老路径
    // /frames/shot.jpg，而证据现在已经写到 /sdcard 上了
    String alt = path;
    if (path.startsWith("/sdcard/")) alt = path.substring(7);
    else                             alt = String("/sdcard") + path;
    f = evOpen(alt.c_str(), false);
    if (f) Serial.printf("[cmd] %s 不在，改用 %s\n", path.c_str(), alt.c_str());
  }
  if (!f) { Serial.printf("[cmd] 打不开 %s\n", path.c_str()); return; }
  Serial.printf("=== BEGIN %s (%u bytes) ===\n", path.c_str(), (unsigned)f.size());
  // ★★ 2026-11-25 实测事故：原来每个字节单独 Serial.printf("%02x")，一行 96 字节 = 96 次写，
  //    而 10 Hz 指令流回显（[tx]，跑在 core 0）此刻还在打 → 插进 HEX 行中间 →
  //    电脑侧 bytes.fromhex() 失败 → **静默丢掉整整 96 字节**（取回来的 run_*.jsonl
  //    中间少了一块，JSON 里能看到 "cmd," 后面直接跳字段）。
  //    修法：一行只写一次（本地先拼好），并且 dump 期间临时关掉 [tx] 回显。
  const bool txWasOn = g_txLog;
  g_txLog = false;
  uint8_t buf[96];
  char hex[sizeof(buf) * 2 + 8];
  while (f.available()) {
    size_t n = f.read(buf, sizeof(buf));
    if (!n) break;
    for (size_t i = 0; i < n; ++i) snprintf(hex + i * 2, 3, "%02x", buf[i]);
    hex[n * 2] = 0;
    Serial.printf("HEX %s\n", hex);
  }
  Serial.printf("=== END %s ===\n", path.c_str());
  f.close();
  g_txLog = txWasOn;
}

// 在 JPEG 里找 SOF 段读宽高，防止喂进来的图不是 320×240 把 g_rgb 写爆
bool jpegDims(const uint8_t *b, int n, int *w, int *h) {
  if (n < 4 || b[0] != 0xFF || b[1] != 0xD8) return false;
  int i = 2;
  while (i + 9 < n) {
    if (b[i] != 0xFF) { ++i; continue; }
    uint8_t m = b[i + 1];
    if (m == 0xD8 || m == 0x01 || (m >= 0xD0 && m <= 0xD7)) { i += 2; continue; }
    int len = (b[i + 2] << 8) | b[i + 3];
    if (len < 2) return false;
    if (m >= 0xC0 && m <= 0xCF && m != 0xC4 && m != 0xC8 && m != 0xCC) {
      *h = (b[i + 5] << 8) | b[i + 6];
      *w = (b[i + 7] << 8) | b[i + 8];
      return true;
    }
    i += 2 + len;
  }
  return false;
}

// u <nbytes>：紧跟着收 nbytes 个原始字节（JPEG），解一次、推理一次、打印框
void handleUpload(int n) {
  if (!g_upBuf || !g_rgb || !g_infer) { Serial.println("[u] 缓冲没准备好"); return; }
  if (n <= 0 || n > UPLOAD_MAX_BYTES) { Serial.printf("[u] 尺寸非法 %d\n", n); return; }
  Serial.printf("[u] READY %d\n", n);
  int got = 0;
  uint32_t t0 = millis();
  while (got < n && (millis() - t0) < 20000) {
    int avail = Serial.available();
    if (avail > 0) {
      int want = n - got;
      if (want > avail) want = avail;
      int r = Serial.read(g_upBuf + got, want);
      if (r > 0) { got += r; t0 = millis(); }
    } else {
      delay(2);
    }
  }
  if (got != n) { Serial.printf("[u] 只收到 %d/%d 字节，放弃\n", got, n); return; }

  int w = 0, h = 0;
  if (!jpegDims(g_upBuf, n, &w, &h)) { Serial.println("[u] 不是合法 JPEG"); return; }
  if (w != 320 || h != 240) { Serial.printf("[u] 尺寸 %dx%d，只接受 320x240\n", w, h); return; }

  uint32_t td = millis();
  if (!fmt2rgb888(g_upBuf, n, PIXFORMAT_JPEG, g_rgb)) {
    Serial.println("[u] JPEG 解码失败");
    return;
  }
  uint32_t decMs = millis() - td;

  Det dets[MAX_DET];
  int nd = g_infer->run(g_rgb, w, h, dets, MAX_DET);
  Serial.printf("[u] result n=%d dec=%lums infer=%lums\n", nd,
                (unsigned long)decMs, (unsigned long)g_infer->lastMs());
  for (int i = 0; i < nd; ++i) {
    Serial.printf("[u] det %d %.3f %.1f %.1f %.1f %.1f\n",
                  dets[i].cls, dets[i].conf,
                  dets[i].x0, dets[i].y0, dets[i].x1, dets[i].y1);
  }
  // 顺便把**决策结果**也打出来 —— 喂图验证就是靠这一行判断"不同距离/左右互换时
  // 决策是否符合阈值标定的预期"。注意它会顺带推进转向滞环的 latch 状态（测试路径，
  // 车在场地上跑时不要用 u 命令）。
  Decision du = decide(dets, nd, w, h, g_cycleMs);
  int enterProbe = (du.hasBlue && du.yEst >= ENTER_Y_MM &&
                    du.bottomY >= ENTER_BOTTOM_MIN && du.areaRatio >= ENTER_AREA_MIN &&
                    fabsf(du.e) <= ENTER_E_MAX);
  Serial.printf("[u] dec c=%s e=%+.2f area=%.3f top=%.3f btm=%.3f yest=%+.0f cf=%.2f "
                "trn=%d/%lums fwd=%d/%lums enter=%d near=%d\n",
                cmdName(du.turnMs ? du.turnCmd : du.cmd), du.e, du.areaRatio,
                du.topY, du.bottomY, du.yEst, (double)du.conf,
                du.turnCmd, (unsigned long)du.turnMs, du.arg,
                (unsigned long)du.runMs,
                enterProbe, (du.yEst >= NEAR_Y_MM) ? 1 : 0);
  Serial.println("[u] END");
}


// =====================================================================
// 8.0  s（快门）—— 桌面小工具 tools\shutter.py 的板端半边
// =====================================================================
// 一条命令做完整条链路，电脑侧只要"发 s → 收结果 → p /frames/shot.jpg 拉图"：
//   s →
//     1) 立刻取一帧（esp_camera_fb_get，空帧重试 SHOT_FB_TRIES 次）
//     2) 走**和主循环/上传完全同一条**路径：fmt2rgb888 解码 + g_infer->run() 推理
//     3) 原帧覆盖写 /frames/shot.jpg（固定文件名 → 永远只有一份，不占额度）
//     4) 结果写 /logs/shot.json（一行 JSON，字段与 run_*.jsonl 一致）
//     5) 串口：[s] OK n=<n> infer=<ms> / [s] det …（格式同 [u] det）/ [s] dec … / [s] END
//     6) 任何一步失败 → [s] FAIL <原因> 后 return，**回到命令循环**
//
// ⚠ 为什么快门必须自己 esp_camera_fb_get()，不能"取最新帧"：
//   evidenceFrame() 有 MAX_SAVED_FRAMES(60) 上限，超过就不再写新文件，
//   /frames/f00305.jpg 会一直是旧图 —— 靠"翻最新一张"拿到的是历史画面。
//   这里每次都覆盖同一个 shot.jpg，与那 60 张额度完全无关。
//
// ⚠ 和 `u` 命令同一注意点：下面会调用 decide()，它会推进转向滞环的 static latch。
//   这是测试路径，车在场地上跑的时候不要按快门。
// 注意：真实路径是**运行时**拼的（证据根可能是 /sdcard），见 handleShutter() 里的
// shotJpg/shotJson。这里只留文件名和重试次数。
#define SHOT_JPG_NAME   "/frames/shot.jpg"
#define SHOT_JSON_NAME  "/logs/shot.json"
#define SHOT_FB_TRIES   3          // 空帧重试次数（QVGA 正常 10 fps，3 次足够）

void handleShutter() {
  const uint32_t tCmd = millis();
  if (!g_camOk)  { Serial.println("[s] FAIL 摄像头没初始化成功"); return; }
  if (!g_rgb)    { Serial.println("[s] FAIL RGB 缓冲没准备好"); return; }
  if (!g_infer)  { Serial.println("[s] FAIL 推理栈没准备好"); return; }

  // 证据根（SD 优先）：快门图和主循环的证据走同一个根，p/d 都认这两个前缀
  evEnsureRoot();
  char shotJpg[48], shotJson[48];
  snprintf(shotJpg, sizeof(shotJpg), "%s" SHOT_JPG_NAME, evRoot());
  snprintf(shotJson, sizeof(shotJson), "%s" SHOT_JSON_NAME, evRoot());

  // ---- 1) 立刻取一帧 ----
  camera_fb_t *fb = nullptr;
  for (int i = 0; i < SHOT_FB_TRIES && !fb; ++i) {
    fb = esp_camera_fb_get();
    if (!fb) delay(50);            // 驱动里没帧/正在排队，隔 50 ms 再要一次
  }
  if (!fb) { Serial.println("[s] FAIL 取帧失败（esp_camera_fb_get 返回 NULL）"); return; }

  const int w = (int)fb->width, h = (int)fb->height;
  const uint32_t jpgLen = (uint32_t)fb->len;   // fb 还回驱动后就取不到了，先存下来

  // ---- 2) 解码 + 推理（与主循环、u 命令同一条路径）----
  uint32_t td = millis();
  const bool decOk = fmt2rgb888(fb->buf, fb->len, fb->format, g_rgb);
  const uint32_t decMs = millis() - td;

  Det dets[MAX_DET];
  int      nd = 0;
  uint32_t inferMs = 0;
  if (decOk) {
    nd = g_infer->run(g_rgb, w, h, dets, MAX_DET);
    inferMs = g_infer->lastMs();
  }

  // ---- 3) 原帧覆盖写 /frames/shot.jpg（FILE_WRITE = "w"，fopen 自带截断，不会越写越大）----
  // ★★ 落盘复核（2026-11-25 实测踩到，必须留着）：LittleFS 空间不足时 f.write() 可能
  //    **返回满额**，但 lfs 在 close()/flush 里失败 → 卡上文件被截断成整块 4096 B
  //    （实测：shot.jpg 正好 4096 B、尾巴 0x4352 不是 FFD9、日志里 lfs.c:702
  //    "No more free space"）。第一版只看 write() 返回值，于是 [s] 报 OK，电脑侧却拿到
  //    一张坏图（表现为 "取图不完整（4096/4096 B，收到 END）"）。所以写完必须**重新打开量真
  //    实大小**，对不上就 FAIL —— 宁可报错，也不能把坏图交给电脑侧存成"证据"。
  bool   jpgOk = false;
  size_t wrote = 0;
  size_t onDisk = 0;
  if (decOk) {
    File jf = evOpen(shotJpg, true);
    if (jf) {
      wrote = jf.write(fb->buf, fb->len);
      jf.flush();
      jf.close();
      File chk = evOpen(shotJpg, false);
      onDisk = chk ? (size_t)chk.size() : 0;
      if (chk) chk.close();
      jpgOk = (wrote == (size_t)fb->len) && (onDisk == (size_t)fb->len);
    }
  }
  // 图已经（或已经尝试）落盘 → 立刻把帧缓冲还回去，别拖住驱动出下一帧
  esp_camera_fb_return(fb);
  fb = nullptr;

  if (!decOk) { Serial.println("[s] FAIL JPEG 解码失败（fmt2rgb888）"); return; }
  if (!jpgOk) {
    Serial.printf("[s] FAIL 存 %s 不完整（write=%u 落盘=%u 应为 %u B；%s 空间不足，"
                  "敲 c 清证据）\n",
                  shotJpg, (unsigned)wrote, (unsigned)onDisk, (unsigned)jpgLen,
                  g_evOnSd ? "SD" : "LittleFS");
    return;
  }

  // ---- 4) 决策 + 一行 JSON（字段与 run_*.jsonl 完全一致；t 用开机毫秒）----
  const Decision dd = decide(dets, nd, w, h, g_cycleMs);
  char json[320];
  snprintf(json, sizeof(json),
           "{\"t\":%lu,\"f\":%d,\"n\":%d,\"cls\":%d,\"conf\":%.2f,"
           "\"box\":[%.0f,%.0f,%.0f,%.0f],\"e\":%.2f,\"area\":%.3f,"
           "\"top\":%.3f,\"btm\":%.3f,\"yest\":%.0f,\"ims\":%lu}",
           (unsigned long)tCmd, g_frameSeq, nd,
           nd > 0 ? dets[0].cls : -1, nd > 0 ? dets[0].conf : 0.0f,
           nd > 0 ? dets[0].x0 : 0.0f, nd > 0 ? dets[0].y0 : 0.0f,
           nd > 0 ? dets[0].x1 : 0.0f, nd > 0 ? dets[0].y1 : 0.0f,
           dd.e, dd.areaRatio, dd.topY, dd.bottomY, dd.yEst, (unsigned long)inferMs);
  {
    File jj = evOpen(shotJson, true);
    if (!jj) { Serial.printf("[s] FAIL 打不开 %s\n", shotJson); return; }
    const int wj = jj.println(json);      // 一行 JSON + '\n'
    jj.flush();
    jj.close();
    File jchk = evOpen(shotJson, false);
    const size_t jSize = jchk ? (size_t)jchk.size() : 0;
    if (jchk) jchk.close();
    if (wj <= 0 || jSize != (size_t)wj) {
      Serial.printf("[s] FAIL 写 %s 不完整（write=%d 落盘=%u B；%s 空间不足）\n",
                    shotJson, wj, (unsigned)jSize, g_evOnSd ? "SD" : "LittleFS");
      return;
    }
  }

  // ---- 5) 串口打印（[s] det 的格式与 [u] det 完全一致）----
  Serial.printf("[s] OK n=%d infer=%lums\n", nd, (unsigned long)inferMs);
  for (int i = 0; i < nd; ++i) {
    Serial.printf("[s] det %d %.3f %.1f %.1f %.1f %.1f\n",
                  dets[i].cls, dets[i].conf,
                  dets[i].x0, dets[i].y0, dets[i].x1, dets[i].y1);
  }
  Serial.printf("[s] dec c=%s e=%+.2f area=%.3f top=%.3f btm=%.3f yest=%+.0f cf=%.2f\n",
                cmdName(dd.turnMs ? dd.turnCmd : dd.cmd), dd.e, dd.areaRatio,
                dd.topY, dd.bottomY, dd.yEst, (double)dd.conf);
  Serial.printf("[s] jpg %s %uB dec=%lums infer=%lums json=%s\n",
                shotJpg, (unsigned)jpgLen, (unsigned long)decMs,
                (unsigned long)inferMs, shotJson);
  Serial.println("[s] END");
}


// =====================================================================
// 8.1 把模型写进 SD（现场换 A/B/site 模型的**唯一**通道 —— 用户没有读卡器）
// =====================================================================
// ★ 2026-11-24 实测的事故与修法（协议 v2）：
//   旧实现是"主机一把梭全发、固件裸轮询 Serial.available()"，结果卡在 [w] 256/2897904，
//   而且**只能重新上电**才能恢复。根因有三条（都在本机实测对照过）：
//     ① S3 原生 USB CDC 的接收端是 **FreeRTOS 队列，默认只有 256 个字（=256 字节）**
//        （HWCDC.cpp:652 `setRxBufferSize(256)`），队列满时 ISR 直接把这个字节丢掉
//        （HWCDC.cpp:381 `xQueueSendFromISR` 失败即丢）→ 主机发快了就永久丢数据；
//     ② 固件没有任何超时，丢了字节就永远等"不会再来"的那一段 → 卡死；
//     ③ FAT 的目录项在 close() 前不更新 → 卡上留下 0 字节文件（下次启动虽然能退回
//        内置，但会误导人）。
//   修法：
//     ① setup() 里 `Serial.setRxBufferSize(8192)`（必须在 Serial.begin 之前调，
//        begin() 只在队列为 NULL 时才建默认 256 的队列）；
//     ② **逐块 ACK**：主机每次只发一块（4 KB），收到 `[w] A <累计>` 才发下一块。
//        固件在等这一块期间是**主动阻塞读**的，所以不可能溢出 —— 慢一点，但绝不丢字节；
//     ③ 3 s 空闲超时 + 总时长上限；任何失败都 `[w] FAIL <原因> got=x/n` 后
//        **删掉半截文件**并返回命令循环（不会再卡死）；
//     ④ 收完 `f.flush()`，重新打开复核大小，再打 `[w] OK size=<n> crc32=0x…`
//        让主机对账（crc32 公式 = PC 侧 zlib.crc32）。
//
// 协议（全部纯 ASCII，PowerShell 5.1 也能稳定匹配）：
//   host : "w <n>\n"
//   board: "[w] READY <n> block=4096"
//   host : <block> 个原始字节 → 等 board 的 "[w] A <累计字节>"
//          ……重复到发满 n 字节……
//   board: "[w] OK size=<n> crc32=0x########"      （失败："[w] FAIL <原因> got=<x>/<n>"）
//   host : "reboot\n" 生效
#define SD_UP_BLOCK      4096     // 每块字节数（主机必须按 READY 里报的 block 来发）
#define SD_UP_IDLE_MS    3000     // 块内 3 s 收不到新字节 → 判失败
#define SD_UP_TOTAL_MS   600000u  // 整份 10 min 上限（2.9 MB 实测 30~60 s，留足余量）

// 阻塞读满 want 个字节；idleMs 内没有任何新字节就提前返回（返回实际读到的字节数）。
// 返回 <want 表示断流/超时，调用方按失败处理。
static int readSerialBlock(uint8_t *buf, int want, uint32_t idleMs) {
  int got = 0;
  uint32_t last = millis();
  while (got < want) {
    int avail = Serial.available();
    if (avail > 0) {
      int n = want - got;
      if (n > avail) n = avail;
      int r = Serial.read(buf + got, n);
      if (r > 0) { got += r; last = millis(); }
    } else {
      if (millis() - last > idleMs) break;
      delay(1);
    }
  }
  return got;
}

// 丢掉串口里已经到达的残留字节（避免被后面的 readStringUntil 当成命令）。
// quietMs=0 → 只丢"此刻已经在缓冲区里"的；quietMs>0 → 再等这么久没有新字节才走。
// ⚠ 传 0 是**成功路径专用**：push 成功后主机会立刻发 `reboot`，
//   这里如果多等 300 ms 会把那条 reboot 一起吃掉（自己 review 时抓到的坑）。
static void drainSerial(uint32_t quietMs = 0) {
  uint32_t t0 = millis();
  while (true) {
    if (Serial.available()) { Serial.read(); t0 = millis(); continue; }
    if (quietMs == 0) break;
    if (millis() - t0 >= quietMs) break;
    delay(1);
  }
}

void handleSdUpload(int n) {
  drainSerial(60);                     // 丢掉上一轮的残留，避免被误当成模型字节
  if (n <= 0 || n > (int)SD_MODEL_MAX_BYTES) {
    Serial.printf("[w] FAIL 尺寸非法 %d（上限 %u）\n", n, (unsigned)SD_MODEL_MAX_BYTES);
    return;
  }
  // 这里也必须走 sdMount()：直接 SD_MMC.begin() 在没有 setPins 时**必然 false**
  //（通用 esp32s3 变体没有 BOARD_SDMMC 默认引脚），这也是当初 "w 命令永远写不进卡" 的根因。
  if (!sdMount(true)) {
    Serial.printf("[w] FAIL SD 不可用（阶段 %d：%s）\n", g_sdFailAt, sdFailName(g_sdFailAt));
    return;
  }
  SD_MMC.mkdir("/zone2");
  File f = SD_MMC.open(SD_MODEL_PATH, FILE_WRITE);
  if (!f) { Serial.println("[w] FAIL 打不开目标文件"); return; }

  Serial.printf("[w] READY %d block=%d\n", n, SD_UP_BLOCK);
  static uint8_t blk[SD_UP_BLOCK];
  int got = 0;
  uint32_t crc = 0;                    // esp_rom_crc32_le 的滚动状态（0 = 从头算）
  uint32_t t0 = millis();
  bool failed = false;
  const char *why = "";

  while (got < n) {
    int want = n - got;
    if (want > SD_UP_BLOCK) want = SD_UP_BLOCK;
    int r = readSerialBlock(blk, want, SD_UP_IDLE_MS);
    if (r != want) { failed = true; why = "块超时（3s 无新字节）"; break; }
    if (f.write(blk, r) != (size_t)r) { failed = true; why = "写卡失败"; break; }
    crc = esp_rom_crc32_le(crc, blk, (uint32_t)r);
    got += r;
    Serial.printf("[w] A %d\n", got);   // 逐块 ACK：主机见到它才发下一块（流控）
    if (millis() - t0 > SD_UP_TOTAL_MS) { failed = true; why = "总时长超限"; break; }
  }

  if (!failed) f.flush();               // 显式落盘，别让 close 之前的失败留下 0 字节文件
  f.close();

  if (!failed) {                        // 落盘复核：重新打开看大小（FAT 目录项可能没更新）
    File chk = SD_MMC.open(SD_MODEL_PATH, FILE_READ);
    size_t sz = chk ? (size_t)chk.size() : 0;
    if (chk) chk.close();
    if (sz != (size_t)n) {
      failed = true;
      why = "落盘后大小不符";
      Serial.printf("[w] 复核：卡上是 %u B，应为 %d B\n", (unsigned)sz, n);
    }
  }

  if (failed) {
    // 回滚：删掉半截文件，保证下次启动干净地退回内置模型（而不是读一个坏文件）
    SD_MMC.remove(SD_MODEL_PATH);
    Serial.printf("[w] FAIL %s got=%d/%d 已删除半截文件\n", why, got, n);
    drainSerial();
    return;
  }

  // [w] OK 里的 crc32 也**不要**再异或：`esp_rom_crc32_le` 自带首尾取反，
  // 分块累加后直接就是 zlib.crc32(整份)（见 modelCrc32() 上面那段实测修正）。
  Serial.printf("[w] OK size=%d crc32=0x%08X\n", got, (unsigned)crc);
  Serial.printf("[w] 写好 %d B -> %s（%.1f s）敲 reboot 生效\n", got, SD_MODEL_PATH,
                (double)(millis() - t0) / 1000.0);
  drainSerial();
}

// =====================================================================
// 8.9  wf <SD 路径> <字节数>：把任意文件写进 SD
// =====================================================================
// 为什么需要它：mode 3 / 三阶段验收要拿 sim\pose_lib 的渲染图当"相机帧"，
// 但卡在板子上、电脑这边没有读卡器。`w` 只会写模型（/zone2/model.tflite），
// 所以这里补一条通用的文件写入，沿用 `w` 的**逐块 ACK v2** 流控（见 §8.1）：
//     主机: wf /zone2/sim/a.jpg 23145
//     板子: [wf] READY 23145 block=4096
//     主机: 4096 字节 → 板子 [wf] A 4096 → ……
//     板子: [wf] OK size=23145 crc32=0x…（并回读复核大小）
// 失败一律 [wf] FAIL <原因>，绝不留下半截文件（半截 jpg 会让三阶段解出垃圾）。
void handleSdFileWrite(const char *path, int n) {
  drainSerial(60);
  if (!path || path[0] != '/') { Serial.println("[wf] FAIL 路径要以 / 开头"); return; }
  if (n <= 0 || n > (int)SD_FILE_MAX_BYTES) {
    Serial.printf("[wf] FAIL 尺寸非法 %d（上限 %u）\n", n, (unsigned)SD_FILE_MAX_BYTES);
    return;
  }
  if (!sdMount(true)) {
    Serial.printf("[wf] FAIL SD 不可用（阶段 %d：%s）\n", g_sdFailAt, sdFailName(g_sdFailAt));
    return;
  }
  // 建父目录（只支持一层：/zone2/xxx.jpg 这种）
  const char *slash = strrchr(path, '/');
  if (slash && slash != path) {
    char dir[64];
    const int len = (int)(slash - path);
    if (len < (int)sizeof(dir)) {
      memcpy(dir, path, (size_t)len);
      dir[len] = 0;
      SD_MMC.mkdir(dir);
    }
  }
  File f = SD_MMC.open(path, FILE_WRITE);
  if (!f) { Serial.printf("[wf] FAIL 打不开 %s\n", path); return; }

  Serial.printf("[wf] READY %d block=%d\n", n, SD_UP_BLOCK);
  static uint8_t blk[SD_UP_BLOCK];
  int got = 0;
  uint32_t crc = 0;
  uint32_t t0 = millis();
  bool failed = false;
  const char *why = "";
  while (got < n) {
    int want = n - got;
    if (want > SD_UP_BLOCK) want = SD_UP_BLOCK;
    const int r = readSerialBlock(blk, want, SD_UP_IDLE_MS);
    if (r != want) { failed = true; why = "块超时（3s 无新字节）"; break; }
    if (f.write(blk, r) != (size_t)r) { failed = true; why = "写卡失败"; break; }
    crc = esp_rom_crc32_le(crc, blk, (uint32_t)r);
    got += r;
    Serial.printf("[wf] A %d\n", got);
    if (millis() - t0 > SD_UP_TOTAL_MS) { failed = true; why = "总时长超限"; break; }
  }
  if (!failed) f.flush();
  f.close();
  if (!failed) {                      // 落盘复核：重新打开量真实大小（FAT 目录项可能没更新）
    File chk = SD_MMC.open(path, FILE_READ);
    const size_t sz = chk ? (size_t)chk.size() : 0;
    if (chk) chk.close();
    if (sz != (size_t)n) {
      failed = true;
      why = "落盘后大小不符";
      Serial.printf("[wf] 复核：卡上是 %u B，应为 %d B\n", (unsigned)sz, n);
    }
  }
  if (failed) {
    SD_MMC.remove(path);              // 回滚：绝不留半截文件
    Serial.printf("[wf] FAIL %s got=%d/%d 已删除半截文件\n", why, got, n);
    drainSerial();
    return;
  }
  Serial.printf("[wf] OK size=%d crc32=0x%08X path=%s（%.1f s）\n",
                got, (unsigned)crc, path, (double)(millis() - t0) / 1000.0);
  drainSerial();
}

void handleSerialCommand() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.isEmpty()) return;
  if (line == "d" || line == "dump" || line == "l" || line == "ls") {
    // 内部 LittleFS：保持老格式（裸文件名，pc\export_evidence.py 按 /logs|/frames 还原）
    listDirEv(false, "/logs", "LOG");
    listDirEv(false, "/frames", "JPG");
    // SD：打印 /sdcard/... 全路径（导出工具见到 "/" 开头会直接把该路径交给 p）
    if (sdMount(false)) {
      listDirEv(true, "/logs", "LOG");
      listDirEv(true, "/frames", "JPG");
    }
    Serial.println("ENDLIST");
  } else if (line.startsWith("p ")) {
    dumpFile(line.substring(2));
  } else if (line == "r" || line == "run") {
    // 调试入口（比赛用 BOOT 键；这条路径的出发事件会写 trigger=serial）
    startRunNow("serial");
  } else if (line == "v") {
    g_verboseDet = !g_verboseDet;
    Serial.printf("[ctl] verboseDet=%d\n", g_verboseDet ? 1 : 0);
  } else if (line == "b" || line == "bench") {
    Serial.printf("[bench] cpu=%uMHz\n", (unsigned)ESP.getCpuFreqMHz());
    if (g_rgb) {                              // PSRAM 拷贝带宽（读+写各一半）
      uint32_t t0 = micros();
      for (int i = 0; i < 20; ++i) memcpy(g_rgb, g_rgb + g_rgbBytes / 2, g_rgbBytes / 2);
      uint32_t us = micros() - t0;
      float mb = (float)g_rgbBytes / 2 * 20 / 1048576.0f;
      Serial.printf("[bench] psram memcpy %.2f MB in %lu us -> %.1f MB/s\n",
                    mb, (unsigned long)us, us ? (mb * 1e6f / us) : 0.0f);
    }
    g_tflm.bench();
  } else if (line == "c" || line == "clear") {
    const int delLs = clearDirEv(false, "/logs") + clearDirEv(false, "/frames");
    int delSd = 0;
    if (sdMount(false)) delSd = clearDirEv(true, "/logs") + clearDirEv(true, "/frames");
    Serial.printf("[ctl] 删掉 %d 个证据文件（LittleFS %d / SD %d），"
                  "LittleFS 现用 %u/%u B，SD 已用 %llu/%llu MB\n",
                  delLs + delSd, delLs, delSd,
                  (unsigned)LittleFS.usedBytes(), (unsigned)LittleFS.totalBytes(),
                  (unsigned long long)(g_sdMounted ? SD_MMC.usedBytes() / (1024ULL * 1024ULL) : 0ULL),
                  (unsigned long long)(g_sdMounted ? SD_MMC.totalBytes() / (1024ULL * 1024ULL) : 0ULL));
  } else if (line.startsWith("u ")) {
    handleUpload(line.substring(2).toInt());
  } else if (line.startsWith("wf ")) {
    // wf <SD 路径> <字节数>：把任意文件写到 SD（塞 pose_lib 图 / 参数 / 脚本用）
    String a = line.substring(3);
    a.trim();
    const int sep = a.lastIndexOf(' ');
    if (sep <= 0) {
      Serial.println("[wf] 用法：wf <SD 路径> <字节数>，例：wf /zone2/sim/a.jpg 23145");
    } else {
      handleSdFileWrite(a.substring(0, sep).c_str(), a.substring(sep + 1).toInt());
    }
  } else if (line.startsWith("w ")) {
#if SD_MODEL_SWAP
    // 现场把一整套模型写进 SD："w <字节数>" 回车 → 板子回 "[w] READY" → 发原始字节
    handleSdUpload(line.substring(2).toInt());
#else
    Serial.println("[w] 已停用：模型只认固件内置那份（换模型请重编译重烧）");
#endif
  } else if (line == "reboot" || line == "reset") {
    Serial.println("[ctl] 重启（换模型后用它生效）");
    Serial.flush();
    delay(120);
    ESP.restart();
  } else if (line == "m" || line == "model" || line == "sd") {
    // 换完模型先敲这条：来源 / 文件名 / 大小 / 指纹 / SD 状态 一次看全。
    // A 套和 B 套大小都是 2,897,904 B，**只有 crc32 能证明真的换上了**。
    Serial.printf("[model] 来源=%s 文件名=%s 大小=%u B crc32=0x%08X\n",
                  g_infer ? g_infer->modelSource() : "-",
                  g_infer ? g_infer->modelName() : "-",
                  g_infer ? (unsigned)g_infer->modelBytes() : 0u,
                  g_infer ? (unsigned)g_infer->modelCrc() : 0u);
    if (!g_sdMounted && SD_MMC.cardType() == CARD_NONE) {
      // 之前没挂上：这里主动再试一次（会打印失败阶段），方便现场排查
      sdMount(true);
    }
    Serial.printf("[model] SD挂载=%s cardType=%s 容量=%u MB 挂载耗时=%u ms 失败阶段=%d(%s)\n",
                  (g_sdMounted && SD_MMC.cardType() != CARD_NONE) ? "yes" : "no",
                  sdTypeName(SD_MMC.cardType()), (unsigned)g_sdCardMb,
                  (unsigned)g_sdMountMs, g_sdFailAt, sdFailName(g_sdFailAt));
    if (g_sdMounted && SD_MMC.cardType() != CARD_NONE) {
      File mf = SD_MMC.open(SD_MODEL_PATH, FILE_READ);
      if (!mf) {
        Serial.printf("[model] SD 上没有 %s（现场换模型就把文件放到这里）\n", SD_MODEL_PATH);
      } else {
        const size_t mn = (size_t)mf.size();
        uint8_t head[8] = {0};
        mf.read(head, sizeof(head));
        mf.close();
        // 头 8 字节：偏移 4..8 是 "TFL3" 魔数，可当场判断这个文件是不是 tflite
        Serial.printf("[model] SD 文件 %s = %u B  头8字节=%02X %02X %02X %02X %02X %02X %02X %02X"
                      " (%s)\n",
                      SD_MODEL_PATH, (unsigned)mn,
                      head[0], head[1], head[2], head[3], head[4], head[5], head[6], head[7],
                      (memcmp(head + 4, "TFL3", 4) == 0) ? "TFL3 ✓" : "不是 tflite ✗");
      }
    }
  } else if (line == "s" || line == "shot" || line == "shutter") {
    // 快门：桌面工具 tools\shutter.py 点一下按钮就发这一条
    //（以前 `s` 是 stat 的别名，现在 `s` 专给快门；看状态敲 stat）
    handleShutter();
  } else if (line == "stat") {
    Serial.printf("[stat] run=%s frame=%d saved=%d infer=%s heap=%u psram_free=%u "
                  "inferCnt=%lu lastInfer=%lums cmdSent=%lu\n",
                  g_running ? "RUN" : (g_finished ? "DONE" : "WAIT"),
                  g_frameSeq, g_savedFrames, g_infer ? g_infer->name() : "none",
                  (unsigned)esp_get_free_heap_size(),
                  (unsigned)ESP.getFreePsram(),
                  (unsigned long)g_inferCount, (unsigned long)g_lastInferMs,
                  (unsigned long)g_cmdSent);
    if (g_infer) {
      Serial.printf("[stat] model=%u B src=%s crc=0x%08X file=%s\n",
                    (unsigned)g_infer->modelBytes(), g_infer->modelSource(),
                    (unsigned)g_infer->modelCrc(), g_infer->modelName());
      Serial.printf("[stat] model=%u B alloc=%lums arena=%u/%u B(%s) input=%d ops=%d inferEvery=%d\n",
                    (unsigned)g_infer->modelBytes(), (unsigned long)g_infer->allocMs(),
                    (unsigned)g_infer->arenaUsed(), (unsigned)g_infer->arenaSize(),
                    g_infer->arenaLoc(), MODEL_INPUT, g_infer->ops(), INFER_EVERY_FRAMES);
      // 分区占用一眼可见（"快满了"要能提前看到，而不是等写失败）
      Serial.printf("[stat] fs littlefs=%u/%u B (%u%%)  sd=%llu/%llu MB  evroot=%s\n",
                    (unsigned)LittleFS.usedBytes(), (unsigned)LittleFS.totalBytes(),
                    (unsigned)(LittleFS.totalBytes()
                                   ? (LittleFS.usedBytes() * 100ULL / LittleFS.totalBytes()) : 0ULL),
                    (unsigned long long)(g_sdMounted ? SD_MMC.usedBytes() / (1024ULL * 1024ULL) : 0ULL),
                    (unsigned long long)(g_sdMounted ? SD_MMC.totalBytes() / (1024ULL * 1024ULL) : 0ULL),
                    g_evOnSd ? "/sdcard" : "LittleFS");
      Serial.printf("[stat] heap internal free=%u largest=%u  psram free=%u\n",
                    (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) / 1024),
                    (unsigned)(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) / 1024),
                    (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024));
    }
    // 启动闸门：IDLE / COUNTDOWN / RUNNING / DONE + GPIO0 原始电平（真按键按下时应为 0）
    Serial.printf("[stat] start state=%s trigger=%s t=%lums btnPin=GPIO%d raw=%d "
                  "settle=%dms debounce=%dms countdown=%dms\n",
                  startStateName(g_startState), g_startTrigger, (unsigned long)millis(),
                  BTN_PIN, digitalRead(BTN_PIN), BTN_SETTLE_MS, BTN_DEBOUNCE_MS,
                  BTN_COUNTDOWN_MS);
    // yest 反推方式 / 目标 / 进区守卫 / 拍照上限（验收要求 stat 里能看到这四项）
    Serial.printf("[stat] plan yestVia=%s（btm<%.2f 用近边 y=%.0f，否则回落远边 y=%.0f）"
                  " ytarget=%.0f enter_y>=%.0f shots<=%d\n",
                  (g_pl.yestSrc == YEST_SRC_NEAR) ? "near(btm)" : "far(top)",
                  (double)BTM_VALID_MAX, (double)PAD_NEAR_Y_MM, (double)PAD_FAR_Y_MM,
                  (double)g_pp.ytarget, (double)PLAN_ENTER_Y_MIN, PLAN_MAX_SHOTS);
    // 离散模式（mode 2）：模式/阶段/累计角/拍照/重试 + 全部可调参数与折算速率
    Serial.printf("[stat] plan mode=%d phase=%s tx=%d cum=%+.1f° shots=%d/%d aligned=%d "
                  "blind=%d/%d red=%d/%d sim=%d\n",
                  (int)g_planMode, phaseName(g_smPhase), g_txLog ? 1 : 0,
                  (double)g_pl.cumDeg, g_pl.shots, PLAN_MAX_SHOTS, g_pl.aligned ? 1 : 0,
                  g_pl.blindFixes, BLIND_FIX_MAX, g_pl.redFixes, RED_ONLY_FIX_MAX,
                  g_sim.on ? 1 : 0);
    // 协议 v1.1 上行回执：ok/bad/drop + online/fault 一行看全（fault 非 0 会另起告警行）
    Serial.printf("[stat] sts ok=%lu bad=%lu drop=%lu online=%lu fault=%lu rx=%lu xerr=%lu%s\n",
                  (unsigned long)g_sts.ok, (unsigned long)g_sts.bad,
                  (unsigned long)g_sts.drop, (unsigned long)g_sts.online,
                  (unsigned long)g_sts.fault, (unsigned long)g_sts.frames,
                  (unsigned long)g_sts.xerr, g_sts.have ? "" : "（还没收到过 $STS）");
    // 动作完成回执（$ACK）：ok/bad/timeout/last_dist/mode 一行看全（验收要求这五项）
    Serial.printf("[stat] ack ok=%lu bad=%lu timeout=%lu last_dist=%ld mode=%s\n",
                  (unsigned long)g_ack.ok, (unsigned long)g_ack.bad,
                  (unsigned long)g_ack.timeout, (long)g_ack.lastDist,
                  ackModeName(millis()));
    {
      char ecb[8];
      if (g_ack.expCmd < 0) snprintf(ecb, sizeof(ecb), "-");
      else snprintf(ecb, sizeof(ecb), "%s%d", cmdName((int)g_ack.expCmd), (int)g_ack.expArg);
      Serial.printf("[stat] ackx rx=%lu bad=%lu unknown=%lu trunc=%lu drop=%lu "
                    "bytes=%lu nack=%lu armed=%d seq=%u expect=%s ackmargin=%d ackauto=%d "
                    "acktrig=%s rxbuf=%dKB ring=%d\n",
                    (unsigned long)g_ack.frames, (unsigned long)g_ack.bad,
                    (unsigned long)g_ack.unknown, (unsigned long)g_ack.trunc,
                    (unsigned long)g_ack.drops, (unsigned long)g_ack.bytes,
                    (unsigned long)g_ack.nack, g_ack.armed ? 1 : 0,
                    (unsigned)g_ack.armSeq, ecb, g_pp.ackmargin, g_pp.ackauto,
                    ackTrigName(), g_pp.rxbuf, g_ackRingN);
    }
    // E8 执行日志（§5.1.4）：验收要求的 7 个字段一行看全
    Serial.printf("[stat] rec got=%lu total=%lu miss=%lu dup=%lu bad=%lu retry=%lu ack=%s\n",
                  (unsigned long)g_rec.got, (unsigned long)g_rec.total,
                  (unsigned long)g_rec.miss, (unsigned long)g_rec.dup,
                  (unsigned long)g_rec.badrec, (unsigned long)g_rec.retry,
                  recAckName());
    Serial.printf("[stat] recx rx=%lu unparsable=%lu batches=%lu batchgap=%lu written=%lu "
                  "bytes=%lu drops=%lu done=%lu file=%d confirmed=%d gaveup=%d "
                  "recfile=%d recwait=%dms ring=%d\n",
                  (unsigned long)g_rec.frames, (unsigned long)g_rec.unparsable,
                  (unsigned long)g_rec.batches, (unsigned long)g_rec.batchGap,
                  (unsigned long)g_rec.written, (unsigned)g_rec.bytes,
                  (unsigned long)g_rec.drops, (unsigned long)g_rec.doneCount,
                  g_recFileOpen ? 1 : 0, g_rec.confirmed ? 1 : 0,
                  g_rec.gaveUp ? 1 : 0, g_pp.recfile, g_pp.recwait, g_recRingN);
    // 三阶段定位：最近一次解算结果 + 耗时（mode 3 的 S_SOLVE 每次都更新）
    {
      char b1[16], b2[16], b3[16], b4[16];
      Serial.printf("[stat] ts stage=%s phi=%s x=%s y=%s psi=%s det=%.1fms solve=%.2fms "
                    "padnear=%.2f padfar=%.2f tspitch=%.3f simframes=%d/%d\n",
                    g_tsPose.stage,
                    tsNum(b1, sizeof(b1), g_tsPose.has_phi, g_tsPose.phi, 2),
                    tsNum(b2, sizeof(b2), g_tsPose.has_x, g_tsPose.x, 1),
                    tsNum(b3, sizeof(b3), g_tsPose.has_y, g_tsPose.y, 1),
                    tsNum(b4, sizeof(b4), g_tsPose.has_psi, g_tsPose.psi, 2),
                    (double)g_tsDetUs / 1000.0, (double)g_tsSolveUs / 1000.0,
                    (double)g_pp.padnear, (double)g_pp.padfar, (double)g_pp.tspitch,
                    g_simFrameIdx, g_simFrameN);
    }
    planPrintParams("[stat]");
    // 决策/标定常数（俯角：运行期 g_pp.pitch，串口 set pitch 改；编译默认 CAM_PITCH_DEG）
    // ⚠ 格式串与参数表必须一一对应（varargs 不做类型检查，少一个参数就会把 int 当
    //   double 读，打印出 0 —— 2026-11-25 实测踩过："yest>=0 hold=0ms NEAR y=24"）。
    Serial.printf("[stat] cam h=%.0fmm pitch=%.2f°(编译默认 %.0f°) fov=%.0f° padFar=%.0f | "
                  "ENTER y=%.0f btm>=%.2f area>=%.2f |e|<=%.2f yest>=%.0f hold=%dms NEAR y=%.0f\n",
                  (double)CAM_HEIGHT_MM, (double)g_pp.pitch, (double)CAM_PITCH_DEG,
                  (double)CAM_FOV_H_DEG,
                  (double)PAD_FAR_Y_MM, (double)ENTER_Y_MM, (double)ENTER_BOTTOM_MIN,
                  (double)ENTER_AREA_MIN, (double)ENTER_E_MAX, (double)PLAN_ENTER_Y_MIN,
                  STOP_CONFIRM_MS, (double)NEAR_Y_MM);
    Serial.printf("[stat] dead on/off=%.2f/%.2f turnArg=%d gain=%.0f°/e burst<=%.0f°/%.0f° | "
                  "step far/near=%.0f/%.0fmm speed=%.0fmm/s@arg100 cyc=%.0fms\n",
                  (double)DEAD_ON, (double)DEAD_OFF, TURN_ARG,
                  (double)TURN_GAIN_DEG_PER_E, (double)TURN_MAX_DEG_FAR,
                  (double)TURN_MAX_DEG_NEAR, (double)STEP_MM_FAR, (double)STEP_MM_NEAR,
                  (double)SPEED_MM_S_AT_ARG100, (double)g_cycleMs);
    Serial.printf("[stat] dec e=%+.2f area=%.2f top=%.2f btm=%.2f yest=%+.0f "
                  "enterT0=%lu stopping=%d lastSeen=%lu\n",
                  (double)g_dec.e, (double)g_dec.areaRatio, (double)g_dec.topY,
                  (double)g_dec.bottomY, (double)g_dec.yEst,
                  (unsigned long)g_enterT0, g_stopping ? 1 : 0,
                  (unsigned long)g_lastSeenMs);
  } else if (line == "mode" || line.startsWith("mode ")) {
    // mode 1 = 老的连续模式（边走边算，保留做对照）
    // mode 2 = 离散模式（拍一张→静止推理→精确动作→停→再拍），上电默认
    String a = line.substring(4);
    a.trim();
    if (a.isEmpty()) {
      Serial.printf("[mode] 当前 mode=%d（1=连续「边走边算」 2=离散「拍-静止想-动」）；"
                    "用法：mode 1 / mode 2\n", (int)g_planMode);
    } else {
      const int m = a.toInt();
      if (m != 1 && m != 2 && m != 3) {
        Serial.printf("[mode] NG 只认 1/2/3，收到 '%s'\n", a.c_str());
      } else {
        g_planMode = m;
        planStopMotion();
        g_segT0 = millis();
        if (m == 2 || m == 3) planReset("mode 切到新档");
        Serial.printf("[mode] → %d（%s）\n", m,
                      (m == 3) ? "单拍规划：拍一张 → 解算 → 一次规划 → 一气呵成 → 一次验证"
                               : (m == 2)
                      ? "离散：拍一张 → 静止推理 → 精确动作 → 停 → 再拍"
                      : "连续：老的边走边算（对照用）");
      }
    }
  } else if (line == "set" || line.startsWith("set ")) {
    // set <参数> <值> 改参数（自动存 /sdcard/zone2/params.txt，不必重编译）
    // set save / set load / set reset / set show
    String a = line.substring(3);
    a.trim();
    if (a.isEmpty() || a == "show") {
      planPrintParams("[set]");
    } else if (a == "save") {
      planParamsSave("set save");
    } else if (a == "load") {
      const int n = planParamsLoad();
      Serial.printf("[set] 从文件读回 %d 项\n", n < 0 ? 0 : n);
      planPrintParams("[set]");
    } else if (a == "reset") {
      planParamsDefault();
      planParamsSave("set reset");
      planPrintParams("[set]");
    } else {
      const int sep = a.indexOf(' ');
      const String k = (sep < 0) ? a : a.substring(0, sep);
      String v = (sep < 0) ? String("") : a.substring(sep + 1);
      v.trim();
      if (v.isEmpty()) {
        Serial.printf("[set] 用法：set <degps|mmps|lag|align|turnarg|fwdarg|gain|ytarget|"
                      "pitch|padnear|padfar|ytarget_x|ytarget_y|tspitch|ubias|useyolo|"
                      "rarg|revmax|ackmargin|ackauto> <值>\n"
"rarg|revmax|ackmargin|ackauto|rxbuf|acktrig|recfile|recwait> <值>\n"
"       acktrig=any（默认，收到任何合法 $ACK 就放行）/ ack（只认 done=1）  "
"       rxbuf=UART1 RX 环缓冲 KB（重启生效）\n"
                      "       degps=原地转角速度°/s@arg100  mmps=直行线速度mm/s@arg100\n");
        planPrintParams("[set]");
      } else {
        // set 的值可能是字符串（acktrig any/ack）→ 先翻译成数值再走同一套校验
        const int rc = planParamApply(k.c_str(), planParamValue(k, v));
        if (rc == 1) Serial.printf("[set] NG 未知参数 '%s'（可用：degps mmps lag align turnarg "
                                   "fwdarg gain ytarget pitch padnear padfar ytarget_x "
                                   "ytarget_y tspitch ubias useyolo rarg revmax ackmargin ackauto rxbuf acktrig recfile recwait）\n", k.c_str());
        else if (rc == 2) Serial.printf("[set] NG %s=%s 超范围\n", k.c_str(), v.c_str());
        else { planParamsSave("set"); planPrintParams("[set]"); }
      }
    }
  } else if (line == "plan" || line == "state") {
    planPrintState();
  } else if (line == "tx" || line.startsWith("tx ")) {
    String a = line.substring(2);
    a.trim();
    if (a == "0" || a == "off")      g_txLog = false;
    else if (a == "1" || a == "on")  g_txLog = true;
    else                             g_txLog = !g_txLog;
    Serial.printf("[tx] 10 Hz 指令流回显=%d（格式 [tx] <ms> <phase> <CMD>,<arg>）\n",
                  g_txLog ? 1 : 0);
  } else if (line == "btn" || line == "btn level") {
    // ★ 测试钩子：BOOT 是物理按键，自动化验收按不到。这里把"消抖之后的那次跳变"
    //   直接注入，走的是和真按键**完全同一条**代码路径（倒计时 → [start] trigger=button
    //   → 出发事件），并在日志里先打一行醒目标记，保证"这条不是真按"在证据里看得出来。
    //   `btn level` 只读 GPIO0 原始电平（真按键按下时应为 0），留给人工复验。
    if (line == "btn level") {
      Serial.printf("[btn] GPIO%d 原始电平=%d（%s），状态=%s\n", BTN_PIN, digitalRead(BTN_PIN),
                    digitalRead(BTN_PIN) == LOW ? "LOW=按下" : "HIGH=松开",
                    startStateName(g_startState));
    } else {
      Serial.println("[btn] ⚠ 电平注入（测试，不是真按）→ 走和真按键同一条路径");
      btnPressed("button");
    }
  } else if (line == "hold") {
    // 挂起：把"发令时刻"推到 1 小时后 → 不再自动开始，等敲 r
    // （摆场地/做验收时用：要先 `sim on` 再让它动，不能一上电就跑）
    g_runStartMs = millis() + 3600000UL;
    g_startState = SS_IDLE;
    planStopMotion();
    Serial.println("[ctl] 已挂起（不会自动开始）→ 按 BOOT 键或敲 r 开始");
  } else if (line == "ts" || line.startsWith("ts ")) {
    // ts <sd 上的 jpg>：只做"读图 → 三阶段解算 → 打印"，不动车、不跑 YOLO。
    // 验收就是靠这条命令逐张和 Python 对表（同一张图，两边解出来的 φ/x/y 要一样）。
    String a = line.substring(2);
    a.trim();
    if (a.isEmpty()) {
      Serial.println("[ts] 用法：ts <SD 上的 jpg 路径>，例：ts /zone2/sim/x0620_y0100_yaw+00.jpg");
      Serial.printf("[ts] 上次：stage=%s phi=%.3f x=%.1f y=%.1f psi=%.2f det=%.1fms solve=%.2fms\n",
                    g_tsPose.stage, (double)g_tsPose.phi, (double)g_tsPose.x,
                    (double)g_tsPose.y, (double)g_tsPose.psi,
                    (double)g_tsDetUs / 1000.0, (double)g_tsSolveUs / 1000.0);
    } else if (!g_rgb) {
      Serial.println("[ts] NG RGB 缓冲没准备好");
    } else if (!sdMount(false)) {
      Serial.println("[ts] NG SD 没挂上");
    } else if (!g_upBuf) {
      Serial.println("[ts] NG 上传缓冲没准备好");
    } else {
      File f = SD_MMC.open(a.c_str(), FILE_READ);
      if (!f) {
        Serial.printf("[ts] NG 打不开 %s\n", a.c_str());
      } else {
        const size_t n = (size_t)f.size();
        if (n == 0 || n > UPLOAD_MAX_BYTES) {
          Serial.printf("[ts] NG 大小 %u 不合法\n", (unsigned)n);
        } else if (f.read(g_upBuf, n) != n) {
          Serial.println("[ts] NG 读取不完整");
        } else {
          int w = 0, h = 0;
          if (!jpegDims(g_upBuf, (int)n, &w, &h) || w != 320 || h != 240) {
            Serial.printf("[ts] NG 不是 320x240 JPEG（%dx%d）\n", w, h);
          } else if (!fmt2rgb888(g_upBuf, n, PIXFORMAT_JPEG, g_rgb)) {
            Serial.println("[ts] NG JPEG 解码失败");
          } else {
            Serial.printf("[ts] file=%s %dx%d %u B\n", a.c_str(), w, h, (unsigned)n);
            tsRunOnRgb(w, h, &g_tsPose, a.c_str());
            Serial.println("[ts] END");
          }
        }
        f.close();
      }
    }
  } else if (line == "simframe" || line.startsWith("simframe ") ||
             line == "simseq" || line.startsWith("simseq ")) {
    // 从 SD 读 jpg 当"相机帧"（离线复验三阶段 / mode 3 全流程不用摆场地）
    String a = line.startsWith("simseq") ? line.substring(6) : line.substring(8);
    a.trim();
    if (a.isEmpty() || a == "show") {
      simFramePrint();
    } else if (a == "clear" || a == "off") {
      simFrameClear();
      Serial.println("[simf] 已清空（回到用摄像头取帧）");
      simFramePrint();
    } else if (a == "loop on") {
      g_simFrameLoop = true; simFramePrint();
    } else if (a == "loop off") {
      g_simFrameLoop = false; simFramePrint();
    } else if (a == "reset") {
      g_simFrameIdx = 0; simFramePrint();
    } else if (line.startsWith("simseq")) {
      simFrameScanDir(a.c_str());
    } else {
      simFrameClear();
      if (simFrameAdd(a.c_str())) { Serial.printf("[simf] 加入 %s\n", a.c_str()); }
      simFramePrint();
    }
  } else if (line == "ack" || line.startsWith("ack ")) {
    // ack                → 打印 $ACK 统计（ok/bad/timeout/last_dist/mode）
    // ack inject <帧>    → 把一行 $ACK **走同一个解析器**（没有 STM32 硬件时验流程用）
    String a = line.substring(3);
    a.trim();
    if (a.startsWith("inject ")) {
      String s = a.substring(7);
      s.trim();
      Serial.printf("[ack] 注入（测试，不是真 STM32 发来的）：%s\n", s.c_str());
      const int rc = ackParseLine(s.c_str(), true);
      Serial.printf("[ack] 解析结果 rc=%d（1=合法 2=异或错 3=格式错）\n", rc);
    } else if (a.startsWith("blast ")) {
      ackBlastBegin(a.substring(6).toInt());          // 台架：UART1 环回灌 n 条
    } else if (a.startsWith("fillsync ")) {
      ackFillSync(a.substring(9).toInt());            // 台架：撑满证据环，验证 drop
    } else {
      Serial.printf("[ack] have=%d ok=%lu bad=%lu rx=%lu unknown=%lu trunc=%lu "
                    "drop=%lu bytes=%lu timeout=%lu nack=%lu last_dist=%ld 距今=%ldms "
                    "mode=%s trig=%s ackauto=%d ackmargin=%d rxbuf=%dKB ring=%d\n",
                    g_ack.have ? 1 : 0, (unsigned long)g_ack.ok,
                    (unsigned long)g_ack.bad, (unsigned long)g_ack.frames,
                    (unsigned long)g_ack.unknown, (unsigned long)g_ack.trunc,
                    (unsigned long)g_ack.drops, (unsigned long)g_ack.bytes,
                    (unsigned long)g_ack.timeout, (unsigned long)g_ack.nack,
                    (long)g_ack.lastDist,
                    g_ack.have ? (long)(int32_t)(millis() - g_ack.lastOkMs) : -1L,
                    ackModeName(millis()), ackTrigName(), g_pp.ackauto,
                    g_pp.ackmargin, g_pp.rxbuf, g_ackRingN);
      if (g_ack.have) Serial.printf("[ack] last=%s\n", g_ackLast);
      Serial.printf("[ack] 用法：ack | ack inject $ACK,225,1,F,40,2530,-1*XX | "
                    "ack blast <n>（台架：UART1 环回灌 n 条）| "
                    "ack fillsync <n>（台架：撑满证据环）\n");
    }
  } else if (line == "rec" || line.startsWith("rec ")) {
    // E8 执行日志（§5.1.4）：统计 + 台架注入。★ 注入一律走 stsDispatchLine()，
    // 和真 UART 收到时**同一条**解析路径，绝不另写一套。
    String a = line.substring(3);
    a.trim();
    if (a.isEmpty()) {
      recPrintStat();
      Serial.printf("[rec] 用法：rec | rec reset | rec inject <帧> | rec blast [n] | "
                    "rec blast gap <n> <i> | rec blast bad <n> <k> | "
                    "rec blast dup <n> | rec stall [n] | rec file | rec head <n>\n");
    } else if (a == "reset") {
      recResetState("串口 rec reset");
      Serial.println("[rec] 统计/位图/环已清零（rec_*.jsonl 继续追加，已落盘的证据不删）");
    } else if (a.startsWith("inject ")) {
      String s = a.substring(7);
      s.trim();
      Serial.printf("[rec] 注入（测试，不是真 STM32 发来的）：%s\n", s.c_str());
      stsDispatchLine(s.c_str(), true);
    } else if (a == "blast" || a.startsWith("blast ")) {
      String b = a.substring(5);
      b.trim();
      int n = 800, skip = -1, badK = 0, dupN = 1;
      if (b.startsWith("gap ")) {
        n = b.substring(4).toInt();
        const int p1 = b.indexOf(' ', 4);
        skip = (p1 > 0) ? b.substring(p1 + 1).toInt() : -1;
      } else if (b.startsWith("bad ")) {
        n = b.substring(4).toInt();
        const int p1 = b.indexOf(' ', 4);
        badK = (p1 > 0) ? b.substring(p1 + 1).toInt() : 10;
      } else if (b.startsWith("dup ")) {
        n = b.substring(4).toInt();
        dupN = 2;
      } else if (!b.isEmpty()) {
        n = b.toInt();
      }
      recBlastBegin(n, skip, badK, dupN, 0);
    } else if (a == "stall" || a.startsWith("stall ")) {
      String b = a.substring(5);
      b.trim();
      int n = b.isEmpty() ? REC_MAX : b.toInt();
      if (n <= 0 || n > REC_MAX) n = REC_MAX;
      recBlastBegin(n, -1, 0, 1, 2500);      // 挂起 stsTask 直到整批发完
    } else if (a == "file") {
      recVerifyFile();
    } else if (a.startsWith("head ")) {
      recPrintHead(a.substring(5).toInt());
    } else {
      Serial.printf("[rec] NG 未知子命令 '%s'\n", a.c_str());
      recPrintStat();
    }
  } else if (line == "sts" || line.startsWith("sts ")) {
    // sts               → 打印当前 $STS 统计
    // sts inject <帧>   → 把一行 $STS **走同一个解析器**（没有 STM32 硬件时验解析用）
    String a = line.substring(3);
    a.trim();
    if (a.startsWith("inject ")) {
      String s = a.substring(7);
      s.trim();
      Serial.printf("[sts] 注入（测试，不是真 STM32 发来的）：%s\n", s.c_str());
      const int rc = stsParseLine(s.c_str(), true);
      Serial.printf("[sts] 解析结果 rc=%d（1=合法 2=异或错 3=格式错）\n", rc);
    } else {
      Serial.printf("[sts] have=%d rx=%lu xerr=%lu seq=%lu online=%lu fault=%lu "
                    "ok=%lu bad=%lu drop=%lu 距今=%lums\n",
                    g_sts.have ? 1 : 0, (unsigned long)g_sts.frames,
                    (unsigned long)g_sts.xerr, (unsigned long)g_sts.seq,
                    (unsigned long)g_sts.online, (unsigned long)g_sts.fault,
                    (unsigned long)g_sts.ok, (unsigned long)g_sts.bad,
                    (unsigned long)g_sts.drop,
                    g_sts.have ? (unsigned long)(millis() - g_sts.lastMs) : 0UL);
      if (g_sts.have) Serial.printf("[sts] last=%s\n", g_sts.last);
      Serial.printf("[sts] 用法：sts | sts inject $STS,1,1,0,10,0,0*XX\n");
    }
  } else if (line == "sim" || line.startsWith("sim ")) {
    // 仿真台（只给验收/回归用，比赛绝不打开）：真采集/真推理/真 10 Hz 都照跑，
    // 只有"检测框"按位姿算出来。详见 §8.2.1
    String a = line.substring(3);
    a.trim();
    if (a.isEmpty() || a == "show") {
      simPrint();
    } else if (a == "on") {
#if !EVIDENCE_ALLOW_INJECT
      // 比赛固件：仿真台会按位姿伪造检测框 → 直接写进证据，必须禁
      g_sim.on = false;
      Serial.println("[sim] 仿真台已禁用（EVIDENCE_ALLOW_INJECT=0）—— 不产生假检测框");
#else
      g_sim.on = true;
      simPrint();
#endif
    } else if (a == "off") {
      g_sim.on = false;
      simPrint();
    } else if (a == "reset") {
      g_sim.yawDeg = 0.0f; g_sim.yMm = 0.0f; g_sim.xMm = 0.0f;
      g_sim.turnErrDeg = 0.0f; g_sim.turnErrPct = 0.0f; g_sim.drvErrPct = 0.0f;
      g_sim.hide = 0;
      simPrint();
    } else if (a.startsWith("pose ")) {
      float yaw = 0.0f, y = 0.0f, x = 0.0f;
      if (sscanf(a.c_str() + 5, "%f %f %f", &yaw, &y, &x) >= 2) {
        g_sim.yawDeg = yaw; g_sim.yMm = y; g_sim.xMm = x;
        simPrint();
      } else {
        Serial.println("[sim] 用法：sim pose <yaw°> <y_mm> [x_mm]（yaw 右正，y/2 是车位置）");
      }
    } else if (a.startsWith("hide ")) {
      String v = a.substring(5);
      v.trim();
      if (v == "none")      { g_sim.hide = 0; simPrint(); }
      else if (v == "blue") { g_sim.hide = 1; simPrint(); }
      else if (v == "red")  { g_sim.hide = 2; simPrint(); }
      else if (v == "both") { g_sim.hide = 3; simPrint(); }
      else Serial.println("[sim] 用法：sim hide none|blue|red|both");
    } else if (a.startsWith("err ")) {
      g_sim.turnErrDeg = a.substring(4).toFloat();
      simPrint();
    } else if (a.startsWith("turnerr ")) {
      // 转向角的比例误差（%）：-60 = 实际只转指令角的 40%（模拟 degps 标定偏低）
      g_sim.turnErrPct = a.substring(8).toFloat();
      simPrint();
    } else if (a.startsWith("drverr ")) {
      // 直行距离的比例误差（%）：-40 = 实际只走指令距离的 60%（模拟 mmps 标定偏低）
      g_sim.drvErrPct = a.substring(7).toFloat();
      simPrint();
    } else {
      Serial.println("[sim] 用法：sim on|off|reset|show|pose <yaw> <y> [x]|"
                     "hide <none|blue|red|both>|err <deg>|turnerr <pct>|drverr <pct>");
    }
  }
}

// =====================================================================
// 9. setup / loop
// =====================================================================
void setup() {
  delay(1200);                 // 等 CDC 主机连上，别丢启动日志
  // ★ 必须在 Serial.begin() **之前**：S3 原生 USB CDC 的接收端是 FreeRTOS 队列，
  //   默认只有 256 个字（HWCDC.cpp:652），满了 ISR 直接丢字节（HWCDC.cpp:381），
  //   这是 "w 命令推 2.9 MB 卡在 256 字节" 的第一根因。调到 8 KB 后配合逐块 ACK，
  //   主机按块发就不可能丢。begin() 只在队列为 NULL 时才建默认队列，所以先设有效。
  Serial.setRxBufferSize(8192);
  Serial.begin(115200);
  delay(200);

  Serial.println("\n=== zone2_nav 启动（规则 V1.3 · 板端 YOLO 版）===");
  ackStateInit();               // $ACK 状态复位（lastDist/expCmd 的 -1 哨兵）
  recStateInit();               // §5.1.4：$REC 记录环（PSRAM 1024 条）+ 位图
  // 刚开机、什么都还没申请时的内部堆 —— 判断"arena 能不能进内部 SRAM"的天花板
  Serial.printf("[mem] 开机内部堆 free=%u KB largest=%u KB\n",
                (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) / 1024),
                (unsigned)(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) / 1024));
  Serial.printf("[sys] chip=%s rev=%d  flash=%uMB  psram=%uMB  heap=%u psram_free=%u\n",
                ESP.getChipModel(), (int)ESP.getChipRevision(),
                (unsigned)(ESP.getFlashChipSize() / (1024 * 1024)),
                (unsigned)(ESP.getPsramSize() / (1024 * 1024)),
                (unsigned)esp_get_free_heap_size(), (unsigned)ESP.getFreePsram());

  // ---- ★ 第 0 步：SD 卡（现场换 A/B 模型的唯一通道）----
  // 放在摄像头/模型/arena/RGB 全部之前。
  // ⚠ 注意：**这一条不是修法**。真修法是 sdMount() 里那句 SD_MMC.setPins(39,38,40)
  //   —— 通用 esp32s3 变体没有默认引脚，不 setPins 时 begin() 连硬件都不碰就返回 false
  //   （证据见 §1 宏块那段注释）。把 SD 提前只是把"内存碎片/时序"这个变量彻底排除，
  //   顺带让后面 [model] 那几条日志的归因更干净；实测挪到最前、但不 setPins 仍然失败。
  sdMount(true);

  if (!LittleFS.begin(true)) Serial.println("[fs] LittleFS 挂载失败（证据无法落盘）");
  else {
    File mf = LittleFS.open("/logs", "r");
    if (!mf || !mf.isDirectory()) LittleFS.mkdir("/logs");
    LittleFS.mkdir("/frames");
    Serial.printf("[fs] LittleFS ok  已用 %u/%u 字节\n",
                  (unsigned)LittleFS.usedBytes(), (unsigned)LittleFS.totalBytes());
  }

  // 这块板子摄像头的 PWDN/RESET 都没接，失败时只能 deinit 后重试
  for (int attempt = 1; attempt <= 3 && !g_camOk; ++attempt) {
    g_camOk = cameraBegin();
    if (!g_camOk) {
      Serial.printf("[cam] 第 %d 次初始化失败，deinit 后重试\n", attempt);
      esp_camera_deinit();
      delay(500);
    }
  }
  if (!g_camOk) Serial.println("[cam] 三次都失败：请拔插 USB 给摄像头断电后重来");

  // 上电自检：init 成功后立刻取一帧。摄像头没帧时这里会立刻报 NULL，
  // 不用等 8 秒倒计时之后才发现（FB-OVF 那种情况以前就是在这里才能看出来）。
  if (g_camOk) {
    camera_fb_t *warm = esp_camera_fb_get();
    Serial.printf("[cam] 首帧自检 -> %s len=%u\n", warm ? "OK" : "NULL",
                  warm ? (unsigned)warm->len : 0u);
    if (warm) esp_camera_fb_return(warm);
  }

  // ---- ① UART1 RX 环缓冲：**必须在 Serial1.begin() 之前**设 ----
  //   电控会一次性回传最多 800 条执行证据（每条 ~30 B = 24 KB）。驱动默认环缓冲只有
  //   几百字节，24 KB 砸进来会被 ISR **无声丢掉** —— 丢了就再也拿不回来。
  //   数值来自 params.txt 的 `rxbuf <KB>`（默认 16 KB）；改它要重启（这里就是重启后第一次）。
  {
    const int kb  = planParamEarlyRxbufKB();
    const int use = (kb >= 1 && kb <= 64) ? kb : 32;   // ★ 默认 32 KB（原来 16）
    const size_t asked  = (size_t)use * 1024u;       // 800 条 × ~30 B ≈ 24 KB 整批突发
    const size_t actual = Serial1.setRxBufferSize(asked);   // **必须在 begin() 之前**
    Serial.printf("[uart] RX 环缓冲 = %u 字节（请求 %d KB，%s）；800 条 × ~30 B ≈ 24 KB 的"
                  "整批突发靠它 + [rec] 记录环两层接住\n",
                  (unsigned)actual, use,
                  (kb >= 1) ? "来自 params.txt 的 rxbuf" : "默认 32 KB（params.txt 没写）");
    if (actual != asked)
      Serial.printf("[uart] ⚠ setRxBufferSize 没吃下（实际 %u ≠ 请求 %u）—— 大概率是 "
                    "Serial1.begin() 已经跑过了\n", (unsigned)actual, (unsigned)asked);
  }
  Serial1.begin(STM32_BAUD, SERIAL_8N1, STM32_RX_PIN, STM32_TX_PIN);
  Serial.printf("[uart] → STM32  TX=%d RX=%d  %d 8N1\n",
                STM32_TX_PIN, STM32_RX_PIN, STM32_BAUD);

  // 缓冲尺寸必须和 FRAME_SIZE 一致：QVGA = 320*240*3 = 230400
  g_rgbBytes = (size_t)320 * 240 * 3;
  g_rgb = (uint8_t *)heap_caps_malloc(g_rgbBytes, MALLOC_CAP_SPIRAM);
  if (!g_rgb) {
    Serial.println("[mem] PSRAM 申请失败，改从内部 RAM 申请");
    g_rgb = (uint8_t *)malloc(g_rgbBytes);
  }
  if (!g_rgb) Serial.println("[mem] 致命：RGB 缓冲申请失败");

  g_upBuf = (uint8_t *)heap_caps_malloc(UPLOAD_MAX_BYTES, MALLOC_CAP_SPIRAM);
  if (!g_upBuf) Serial.println("[mem] 串口喂图缓冲申请失败（u 命令不可用）");

  // 推理：优先 YOLO，不行就颜色兜底（并在日志里标出来）
  static ColorInfer colorInfer;
  g_infer = &g_tflm;
  if (!g_tflm.begin()) {
    Serial.println("[infer] ⚠ YOLO 不可用 → 退回颜色兜底（只能联调，不能比赛）");
    g_infer = &colorInfer;
  }
  Serial.printf("[mem] rgb buf %u 字节  推理栈=%s\n", (unsigned)g_rgbBytes,
                g_infer ? g_infer->name() : "none");

  // 三阶段定位的掩码暂存（320x240=76.8 KB）。放 PSRAM：内部 SRAM 已经被
  // arena/rgb 挤得很紧，而这块缓冲每帧只读写两遍，PSRAM 的带宽足够（实测总耗时见 [ts]）。
  // ★ 内部 SRAM **优先**：这块掩码每帧要被横扫 4~5 遍（行投影/列投影/列边沿/band_uc），
  //   放 PSRAM 时实测 det=112~166 ms（PSRAM 只有 ~19 MB/s，带宽全耗在这上面）；
  //   内部 SRAM 的读写是 ~1 GB/s 量级，同样代码能掉到几十毫秒以内。
  g_tsWork = (uint8_t *)heap_caps_malloc(TS_DET_WORK_BYTES,
                                         MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (!g_tsWork) {
    Serial.println("[ts] 内部 RAM 装不下掩码缓冲，退回 PSRAM（三阶段会变慢）");
    g_tsWork = (uint8_t *)heap_caps_malloc(TS_DET_WORK_BYTES, MALLOC_CAP_SPIRAM);
  }
  if (!g_tsWork) g_tsWork = (uint8_t *)malloc(TS_DET_WORK_BYTES);
  if (!g_tsWork) Serial.println("[ts] 致命：三阶段掩码缓冲申请失败（mode 3 不可用）");
  {
    TsParams tp;
    tsFillParams(&tp);
    Serial.printf("[ts] 三阶段定位就绪：fx=fy=%.2f cx=%.0f cy=%.0f h=%.1f "
                  "edge_near=%.2f edge_far=%.2f ubias=%.3f tspitch=%.3f "
                  "色度阈值 red>%.2f blue>%.2f L>%.1f\n",
                  (double)tp.fx, (double)tp.cx, (double)tp.cy, (double)tp.h,
                  (double)tp.edge_near, (double)tp.edge_far, (double)tp.u_bias,
                  (double)g_pp.tspitch, (double)tp.c_red, (double)tp.c_blue, (double)tp.lmin);
  }

  // 10 Hz 指令任务放到 core 0，主循环（core 1）卡在推理里也不影响发指令
  xTaskCreatePinnedToCore(cmdTask, "cmd10hz", 4096, nullptr, 2, nullptr, 0);
  // $STS 上行解析任务（协议 v1.1 §5）：2 Hz 的帧不能指望主循环去收（它会卡在推理里）
  xTaskCreatePinnedToCore(stsTask, "sts2hz", 3072, nullptr, 1, &g_stsTaskH, 0);
  Serial.printf("[sts] 上行 $STS 解析任务已起（core 0，20 ms 轮询）；"
                "online=0 或 fault≠0 会打告警行\n");

  // ---- 离散模式参数（mode 2 用）：/sdcard/zone2/params.txt → LittleFS → 默认值 ----
  planStateDefaults();
  {
    const int np = planParamsLoad();
    Serial.printf("[plan] 参数%s（%d 项）mode=%d（上电默认 %d；mode 1=连续 2=离散）\n",
                  (np < 0) ? "没有 params.txt，用默认值" : "从文件读回",
                  (np < 0) ? 0 : np, (int)g_planMode, PLAN_MODE_DEFAULT);
    planPrintParams("[plan]");
    Serial.printf("[plan] 上限：单次 |Δθ|≤%.0f° 累计≤±%.0f° BLIND_FIX≤%d RED_ONLY_FIX≤%d "
                  "拍照≤%d 张 对准容差 %.1f°\n",
                  (double)SINGLE_TURN_MAX_DEG, (double)CUM_TURN_MAX_DEG, BLIND_FIX_MAX,
                  RED_ONLY_FIX_MAX, PLAN_MAX_SHOTS, (double)g_pp.align);
    Serial.println("[plan] 串口：mode 1/2 切模式 | set <参数> <值> 改参数 | plan 看状态 | "
                   "stat 看全部 | tx 0 关指令流回显");
  // ---- 动作完成回执：启动时打一行当前模式（运行时自适应，不用编译宏切）----
  ackModeLog(millis(), "启动：还没收到过 $ACK");
ackModeLog(millis(), "启动：还没收到过 $ACK");
  Serial.printf("[ack] 触发模式=%s（set acktrig any|ack）；上行帧**按原文**落盘到 "
                "%s/logs/ack_NNN.jsonl，每 32 行 flush 一次\n",
                ackTrigName(), evRoot());
  Serial.printf("[ack] ackmargin=%dms ackauto=%d（%s） 证据：%s/logs/ack_NNN.jsonl"
                "（超时兜底记 mode:timeout）\n",
                g_pp.ackmargin, g_pp.ackauto,
                g_pp.ackauto ? "自适应：最近 3 s 内有合法 $ACK 就等回执"
                             : "强制定时模式",
                evRoot());
  }

  // ---- 启动键（BOOT=GPIO0）：从现在起不再"上电自动开跑" ----
  // 规则 4.6 要求断开电脑/无线仍能跑，而"没人按就自己跑"在赛场上是要命的（裁判还没发令）。
  // 所以默认停在 IDLE，等 BOOT 键或串口 r。
  g_bootMs = millis();
  pinMode(BTN_PIN, INPUT_PULLUP);
  g_runStartMs = millis() + 3600000UL;      // 挂起：等发令
  g_startState = SS_IDLE;
  Serial.printf("[btn] 启动键 = BOOT(GPIO%d) 低有效；上电后 %d ms 才开始检测，"
                "消抖 %d ms，按下后 %d ms 开跑\n",
                BTN_PIN, BTN_SETTLE_MS, BTN_DEBOUNCE_MS, BTN_COUNTDOWN_MS);
  Serial.println("[ctl] 不再上电自动开跑：按 BOOT 键或串口 r 启动（hold 可挂起）");
  Serial.println("[ctl] 推理节奏：每 3 帧解码+推理一次");
}

void loop() {
  handleSerialCommand();
  btnPoll();                       // BOOT 键：消抖 + 倒计时触发（每圈都轮询）
  drainCmdEvidence();
  drainAckEvidence();              // $ACK 证据落盘 + 模式切换打印（§5.1.1）
  drainRec();                      // §5.1.4：$REC 落盘 + $RECDONE 后对账/回执
  // ---- 一轮结束 → 协议 v1.1 的收尾（S,0 连发 ≥3 帧 → E,0 → 停发）----
  // 挂在这里而不是各个终态分支里：mode 1/2/3 的终态（超时 / S_DONE / S_FAIL）最后
  // 都会把 g_finished 置 1，一处收尾就不会漏。
  {
    static bool finPrev = false;
    if (g_finished && !finPrev) planTxEndBegin();
    finPrev = g_finished;
  }
  if (!g_camOk || !g_rgb) { delay(500); return; }

  uint32_t now = millis();
  if (now < g_runStartMs) {                       // 发令前 / 倒计时：只发停车
    // 摄像头从 init 起就在出图，这段时间不取会一直 FB-OVF
    static uint32_t idleOk = 0, idleNull = 0, lastIdleLog = 0;
    camera_fb_t *idle = esp_camera_fb_get();
    if (idle) { idleOk++; esp_camera_fb_return(idle); } else { idleNull++; }
    if (g_startState == SS_COUNTDOWN) {
      // 按下后的 3 秒：每秒打一个数字（和真按键完全同一个路径）
      const int32_t left = (int32_t)(g_runStartMs - now);
      const int digit = (left > 0) ? (int)((left + 999) / 1000) : 0;
      if (digit >= 1 && digit <= 3 && digit != g_cdDigit) {
        g_cdDigit = digit;
        Serial.printf("[btn] %d\n", digit);
      }
    } else if (now - lastIdleLog >= 3000) {        // IDLE：3 秒一条，别刷屏
      lastIdleLog = now;
      Serial.printf("[idle] 状态=%s 取到 %u 帧 / 失败 %u 次（等 BOOT 键或串口 r）\n",
                    startStateName(g_startState), (unsigned)idleOk, (unsigned)idleNull);
    }
    delay(10);
    return;
  }
  if (!g_running) {
    // 到点了但还没开跑 → 统一由启动闸门开跑（日志里能看出是 button 还是 serial）
    startRunNow(g_startTrigger);
  }
  if (g_finished && g_startState == SS_RUNNING) g_startState = SS_DONE;
  uint32_t elapsed = now - g_runStartMs;
  if (elapsed > RUN_TIMEOUT_MS && !g_finished) {
    g_finished = true;
    Serial.println("[ctl] 60 秒到，停车");
  }

  // ---- 离散（mode 2）/ 单拍规划（mode 3）：采集、解算、动作、落盘全交给状态机 ----
  // 老模式（mode 1）继续走下面的连续链路，一个字都没改。
  if (g_planMode == 2 || g_planMode == 3) {
    planStep();
    delay(1);
    return;
  }

  // ---- 采集（每帧都取，保证驱动里不积压旧帧）----
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    static uint32_t nulls = 0;
    nulls++;
    static uint32_t lastNullLog = 0;
    if (now - lastNullLog > 2000) {
      lastNullLog = now;
      Serial.printf("[diag] fb_get 失败累计 %u 次，已处理帧 %d，heap=%u\n",
                    (unsigned)nulls, g_frameSeq, (unsigned)esp_get_free_heap_size());
    }
    delay(30);
    return;
  }
  g_frameSeq++;

  // ---- 每 INFER_EVERY_FRAMES 帧才解码 + 推理；其余帧只取帧丢弃 ----
  bool doInfer = (g_frameSeq % INFER_EVERY_FRAMES) == 0;
  uint32_t decodeMs = 0;
  if (doInfer) {
    uint32_t tDec0 = millis();
    bool ok = fmt2rgb888(fb->buf, fb->len, fb->format, g_rgb);
    decodeMs = millis() - tDec0;
    if (!ok) { esp_camera_fb_return(fb); delay(20); return; }

    g_lastN = g_infer ? g_infer->run(g_rgb, fb->width, fb->height,
                                     g_lastDets, MAX_DET) : 0;
    g_lastInferMs = g_infer ? g_infer->lastMs() : 0;
    g_inferCount++;

    if (g_verboseDet) {
      Serial.printf("[det] f=%d n=%d infer=%lums\n", g_frameSeq, g_lastN,
                    (unsigned long)g_lastInferMs);
      for (int i = 0; i < g_lastN; ++i)
        Serial.printf("[det] %d %.3f %.1f %.1f %.1f %.1f\n",
                      g_lastDets[i].cls, g_lastDets[i].conf,
                      g_lastDets[i].x0, g_lastDets[i].y0,
                      g_lastDets[i].x1, g_lastDets[i].y1);
    }
  }
  const Det *dets = g_lastDets;
  int n = g_lastN;

  // ---- 决策 + 进入判定 ----
  // 只在**刚做完一次真推理**时更新决策与计时：跳帧期间没有新测量，
  // 用旧图重复累加时间等于造假（"连续满足 2 秒"必须建立在真实采样上）。
  if (doInfer) {
    // 决策周期实测（EMA）：帧间隔直接决定"每帧位移"，所以要实时测而不是写死
    if (g_lastDecMs) {
      float dt = (float)(now - g_lastDecMs);
      if (dt > 200.0f && dt < 20000.0f) g_cycleMs = g_cycleMs * 0.7f + dt * 0.3f;
    }
    g_lastDecMs = now;

    g_dec = decide(dets, n, fb->width, fb->height, g_cycleMs);

    if (g_dec.hasBlue) g_lastSeenMs = now;

    // 进入判定：物理位置 + 底边比例 + 面积下限 + 横向对准（全部是比例量，分辨率无关）
    bool cond;
    if (g_dec.hasBlue) {
      cond = (g_dec.yEst >= ENTER_Y_MM) &&
             (g_dec.bottomY >= ENTER_BOTTOM_MIN) &&
             (g_dec.areaRatio >= ENTER_AREA_MIN) &&
             (fabsf(g_dec.e) <= ENTER_E_MAX);
    } else {
      // 蓝框整个消失：只有在**真的成立过一次进入判定**之后才算"仍然满足" ——
      // 实测 pitch=20° 时车开到 y>1255 蓝垫会整个滑出相机近场（表 A5），
      // 那时看不见不是"走错了"，而是"一定在蓝垫正上方"。
      // ★ 用 g_enterT0 判断，不能用 g_stopping：后者还可能因为"超时停车"置位，
      //   那条路径不该被当成"已进入"（第一版就踩了这个坑，日志里出现
      //   yest=-1000000 却报"进入判定成立"）。
      cond = (g_enterT0 != 0);
    }

    if (cond) {
      if (!g_enterT0) {
        g_enterT0 = now ? now : 1;      // 用时间戳累加，不用帧数
        g_stopping = true;              // ★ 立刻停车：先停下再确认，避免确认期间冲进盲区
        Serial.printf("[ctl] 进入判定成立 yest=%.0f area=%.2f btm=%.2f top=%.2f → 停车确认 2 s\n",
                      g_dec.yEst, g_dec.areaRatio, g_dec.bottomY, g_dec.topY);
      }
    } else if (g_enterT0 && (now - g_enterT0) < STOP_CONFIRM_MS) {
      Serial.println("[ctl] 进入判定中断 → 2 秒重新计时（车保持停车）");
      g_enterT0 = 0;
    }
  }
  Decision &d = g_dec;
  bool stoppedOk = g_enterT0 && (now - g_enterT0 >= STOP_CONFIRM_MS);

  // ---- 动作：停车 / 两段计划 ----
  if (g_finished || g_stopping) {
    segSet(0, 3, 0, 0xFFFFFFFFu);       // 一整段 S，10 Hz 任务照发，不触发 300ms 失联
    segSet(1, 3, 0, 0);
    g_lastCmd = 3; g_lastArg = 0;
    g_txCmd = 3; g_txArg = 0;
  } else if (doInfer) {
    applyDecision(d);
    g_lastCmd = (d.turnMs > 0) ? d.turnCmd : d.cmd;
    g_lastArg = (d.turnMs > 0) ? d.turnArg : d.arg;
  }
  // 看不见蓝区太久 → 停车，别盲开出界（R6：越界 = 本轮失败）
  // 从来没见过蓝区时用发令时刻起算，避免原地一直爬。
  {
    const uint32_t seenRef = g_lastSeenMs ? g_lastSeenMs : g_runStartMs;
    if (!g_stopping && (now - seenRef) > LOST_STOP_MS) {
      Serial.printf("[ctl] 连续 %lums 看不见蓝区 → 停车\n",
                    (unsigned long)(now - seenRef));
      g_stopping = true;
      g_finished = true;
      segSet(0, 3, 0, 0xFFFFFFFFu); segSet(1, 3, 0, 0);
      g_lastCmd = 3; g_txCmd = 3;
    }
  }

  // ---- 留证 ----
  char json[320];
  snprintf(json, sizeof(json),
           "{\"t\":%lu,\"f\":%d,\"n\":%d,\"cls\":%d,\"conf\":%.2f,"
           "\"box\":[%.0f,%.0f,%.0f,%.0f],\"e\":%.2f,\"area\":%.3f,"
           "\"top\":%.3f,\"btm\":%.3f,\"yest\":%.0f,"
           "\"cmd\":\"%s\",\"arg\":%d,\"enter\":%d,\"stop\":%d,\"inf\":%d,\"ims\":%lu}",
           (unsigned long)elapsed, g_frameSeq, n,
           n > 0 ? dets[0].cls : -1, n > 0 ? dets[0].conf : 0.0f,
           n > 0 ? dets[0].x0 : 0.0f, n > 0 ? dets[0].y0 : 0.0f,
           n > 0 ? dets[0].x1 : 0.0f, n > 0 ? dets[0].y1 : 0.0f,
           d.e, d.areaRatio, d.topY, d.bottomY, d.yEst, cmdName(g_lastCmd), g_lastArg,
           (g_enterT0 ? 1 : 0), stoppedOk ? 1 : 0, doInfer ? 1 : 0,
           (unsigned long)(doInfer ? g_lastInferMs : 0));
  if (g_evidenceOpen && g_logFh) { g_logFh.println(json); g_logFh.flush(); }

  if (g_frameSeq % SAVE_EVERY_FRAMES == 0) evidenceFrame(fb);

  if (doInfer || g_frameSeq % 30 == 0) {
    char ybuf[12];
    if (d.hasBlue) snprintf(ybuf, sizeof(ybuf), "%+.0f", d.yEst);
    else           snprintf(ybuf, sizeof(ybuf), "----");
    Serial.printf("[run] t=%5lu f=%3d n=%d c=%s e=%+.2f area=%.2f top=%.2f btm=%.2f "
                  "yest=%s cf=%.2f trn=%d/%lums run=%lums cyc=%.0fms stop=%d "
                  "dec=%lums infer=%lums cmd=%lu heap=%u psram=%u\n",
                  (unsigned long)elapsed, g_frameSeq, n, cmdName(g_lastCmd),
                  d.e, d.areaRatio, d.topY, d.bottomY, ybuf, (double)d.conf,
                  d.turnMs > 0 ? d.turnCmd : 3, (unsigned long)d.turnMs,
                  (unsigned long)d.runMs, (double)g_cycleMs, stoppedOk ? 1 : 0,
                  (unsigned long)decodeMs,
                  (unsigned long)(doInfer ? g_lastInferMs : 0),
                  (unsigned long)g_cmdSent,
                  (unsigned)esp_get_free_heap_size(), (unsigned)ESP.getFreePsram());
  }

  esp_camera_fb_return(fb);

  if (stoppedOk && !g_finished) {
    Serial.println("[ctl] 已进入蓝区并停稳 2 秒 → 本轮完成");
    g_finished = true;
    evidenceClose();
  }
  delay(2);
}
