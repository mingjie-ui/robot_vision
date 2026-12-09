# robot_vision —— ESP32-S3-CAM + PC 视觉链路

比赛目标：摄像头拍蓝色场地上的 5×5×5 cm 木块 → 传回电脑推理 → 结果回传 ESP 决策层。

```
ESP32-S3-CAM (OV3660)                 PC (Python + YOLO)               决策层
  采集 JPEG  ──── Wi-Fi 帧 ────────▶  解码 → 推理 → 像素转毫米  ──── 结果 ────▶  ESP / 下位机
```

## 目录

```
robot_vision/
├─ docs/
│  ├─ protocol.md          通讯协议（帧格式、回包、坐标定义、FEC 规则）
│  └─ demo.png             可视化效果截图
├─ pc/
│  ├─ vision_server.py     主服务：收帧 → 检测 → 坐标变换 → 回包（可顺手采帧）
│  ├─ transport.py         TCP / UDP 两种传输（含 FEC 重组）
│  ├─ simulate_esp.py      ESP 模拟器：没硬件也能联调，可注入丢包
│  ├─ calibrate.py         四点/棋盘格标定，生成 calib.json
│  ├─ autolabel.py         颜色基线自动预标注（实拍帧 → YOLO 标签）
│  ├─ prepare_dataset.py   合成+实拍 → 训练集（划分 + data.yaml）
│  └─ calib_demo.json      合成场景的标定示例
├─ esp32/
│  ├─ robot_cam/
│  │  └─ robot_cam.ino     Arduino 固件（开热点 + 采集 + 发送 + 收结果）
│  └─ build/               编译产物（robot_cam.ino.bin 等）
├─ tools/
│  ├─ blender_synth.py     Blender 批量渲染合成数据集
│  ├─ fetch_esp32_core.py  走镜像预下载 ESP32 工具链
│  ├─ build_firmware.ps1   编译 / 烧录 / 串口日志 一键脚本
│  └─ probe_latency.py     单帧延迟探针
└─ dataset/                数据（raw 实拍帧 / labels_raw 预标注 / synth 合成 / yolo 训练集）
```

## 一、先在本机跑通（不需要硬件）

```powershell
cd robot_vision\pc
$py = "..\..\yolo_debt\.venv\Scripts\python.exe"   # 复用已装好的 torch/ultralytics

# 终端 1：视觉服务（UDP 模式，颜色基线检测器）
& $py vision_server.py --transport udp --port 9998 --backend color --print-every 10

# 终端 2：模拟 ESP 发帧（12 fps，跑 10 秒）
& $py simulate_esp.py --transport udp --target 127.0.0.1:9998 --fps 12 --duration 10
```

预期：模拟器打印 `$RV,<帧号>,3,<x>,<y>,<c>...`，回包率 100%，往返 8~10 ms。

![可视化效果：三个木块 + 毫米坐标](docs/demo.png)

本机实测（合成场景，640×480 JPEG 约 25 KB，19 个分片）：

| 场景 | 回包率 | 往返延迟 |
| --- | --- | --- |
| UDP 无丢包 | 100% | 中位 9.9 ms |
| UDP 丢 3% 分片（无 FEC） | 64% | 中位 9.5 ms |
| UDP 丢 3% 分片（**有 FEC**） | **84%** | 中位 10.0 ms |
| UDP 丢 8% 分片（有 FEC） | 58% | 中位 10.0 ms |
| TCP | 100% | 中位 9.9 ms |
| **YOLO 后端**（yolo11n，640） | 89.4%（3% 丢包） | 中位 **35.9 ms** |

> 颜色基线单帧 6~8 ms，换 YOLO 后单帧 33~35 ms——RTX 2060 上 yolo11n@640 就是这个量级，
> 端到端仍是 10 次/秒左右，够抓取决策用。

> 丢包时不重传，整帧丢——视觉只要最新一帧，排队反而让延迟爆炸。
> 每帧末尾多带 1 片**异或校验**，丢任意 1 片都能补回来，3% 丢包下回包率 64% → 84%。

## 二、上真机

### 1. 固件

**命令行（本机已配好，推荐）**：

```powershell
# 只编译
.\tools\build_firmware.ps1

# 编译 + 烧录（端口先确认，见下）
.\tools\build_firmware.ps1 -Port COM5

# 看串口日志
.\tools\build_firmware.ps1 -Monitor COM5
```

> 本机已用 **arduino-esp32 3.3.13** 编译通过：`993,617 字节（3MB 分区的 31%），
> 全局变量 59,400 字节（18%）`。板型参数：`FlashSize=16M, PSRAM=opi, PartitionScheme=huge_app`。
> 如果你的板子是 8MB Flash，把 FQBN 里的 `FlashSize=16M` 改成 `8M`、分区改 `default_8MB`。

**图形界面（Arduino IDE）**：

1. 开发板管理器装 **esp32 by Espressif**（3.3.x）
2. 库管理器装 **esp32-camera**（Espressif）
3. 打开 `esp32/robot_cam/robot_cam.ino`
4. 开发板选 **ESP32S3 Dev Module**，PSRAM 选 **OPI PSRAM**，Flash 16MB，分区 **Huge APP**
5. 先确认引脚：默认是 Freenove ESP32-S3-WROOM CAM 的接法，**你的板子如果不同，只改文件开头 `CAM_PIN_*` 那一段**
6. 上传 → 串口 115200 看日志：

```
=== robot_cam 启动 ===
[cam] 传感器 PID=0x36，framesize=8（8=VGA 640x480）
[net] 热点 ROBOT-VISION 已开启  IP=192.168.4.1
```

> PID 0x36 = OV3660，0x26 = OV2640，能对上说明摄像头认到了。

**串口没输出**：如果板子是原生 USB（没有 CH343/CP2102 桥），要在 FQBN 里加 `CDCOnBoot=cdc`；
反之（大多数 ESP32-S3-CAM 开发板）保持默认，Serial 走 UART0 由桥片转成 COM 口。

### 1.1 区域二导航固件 `zone2_nav`：离散模式（上电默认）

> **比赛一句话**：上电 → 等串口出现 `[btn] boot 键就绪` → 按 **BOOT 键** → 3 秒倒计时后自动开跑
> （日志 `[btn] 3/2/1` → `[start] trigger=button t=<uptime_ms>`；**上电/复位时不要按着这个键**，
> 它是 GPIO0 strapping 脚，按住上电会进串口下载模式、固件根本不跑）。

> **调参一句话**：串口敲 `plan` 看状态机/累计转角/已拍张数，`mode 1` 切回老的"边走边算"做对照，
> `set degps|mmps|lag|align|turnarg|fwdarg|gain|ytarget|pitch <值>` 现场标定
> （自动存 `/sdcard/zone2/params.txt`，**不用重编译**）。

```powershell
# 编译（FQBN 与烧录必须一致；产物到 esp32\build_sd_own）
$fqbn = "esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi,PartitionScheme=custom,CDCOnBoot=cdc"
arduino-cli compile --fqbn $fqbn --output-dir esp32\build_sd_own esp32\zone2_nav
# 烧录（先确认 COM4 空闲）
arduino-cli upload  --fqbn $fqbn -p COM4 --input-dir esp32\build_sd_own esp32\zone2_nav
```

| 命令 | 作用 |
|---|---|
| （按 **BOOT 键**） | **比赛启动**：3 秒倒计时 → `[start] trigger=button`；倒计时中再按一次 = 中止 |
| `plan` | 状态机阶段 / 累计转角 / 已拍张数 / 剩余重试次数 / 当前参数 |
| `stat` | 上面全部 + 启动状态（IDLE/COUNTDOWN/RUNNING/DONE）+ 推理栈 / SD / 模型 crc32 |
| `mode 1` / `mode 2` | 连续模式（老，对照）↔ 离散模式（新，默认） |
| `set <参数> <值>` | 改可调参数并立刻存 SD（`set save/load/reset/show`）；`pitch` 是相机俯角 |
| `r` / `hold` | 调试用：立刻开一轮（`[start] trigger=serial`）/ 挂起 |
| `tx 0` / `tx 1` | 关/开 10 Hz 指令流回显（`[tx] <ms> <phase> <CMD>,<arg>`，验收证据用） |
| `sim on/off` | **测试用**仿真台：真采集/真推理/真 10 Hz 都照跑，只把检测框按位姿算出来 |
| `btn` / `btn level` | 测试用：注入一次按键（日志带 `⚠ 电平注入`）/ 只读 GPIO0 原始电平 |

保护：单次转角 ≤45°、累计转角 ≤±180°、`BLIND_FIX` ≤2 次、`RED_ONLY_FIX` ≤3 次、单轮拍照 ≤12 张，
超限即 `S_FAIL` 并发 `S`；`S_INFER` 期间只可能发 `S`（10 Hz 任务的唯一闸门是 `g_motionArmed`）。
进区判据额外有两条守卫：`yest ≥ 1000`（车体 400 mm 长、相机在车头最前缘，车头 1050 才有 75% 在蓝区里），
以及"到目标位置 `|e| > 0.30` 就再转一次"（堵住 `align/gain > e_max` 的死锁带）。
`yest` 默认用**近边（`btm`→y=750）**反推、精度差 5 倍，近边被画面裁掉才回落远边（日志里 `yest=…(near|far)`）。

> ⚠️ **上场地必做标定**（`sim\VIRTUAL_REPORT.md` 的 E 矩阵实测，这几条软件救不回来）：
> 1. **`mmps`**：偏 **+40%** → 车冲到场外 **y≈1535**（E8：10 次扫描只有 20% 成功、4/10 出界）。
> 2. **`degps`**：偏 **±40%** → 每次只消掉 40~60% 的残差，拍照预算先烧光。
> 3. **`pitch`**：允差只有 **±1.5°**（每错 1° 纵向错 110 mm）。
>
> 标定办法：`set mmps` 后走 1000 mm 用卷尺量、`set degps` 后转 90° 量、`pitch` 用"车停起点读蓝区
> 远边所在行反解"，最后 `set save`。
>
> ⚠️ **改了默认值后记得敲一次 `set reset`**：卡上的 `/sdcard/zone2/params.txt` 会覆盖编译默认值。

详见 [docs/区域二_离散模式_v1.md](docs/区域二_离散模式_v1.md)。


### 2. 电脑连热点

- Wi-Fi 里连 `ROBOT-VISION`（密码 `robot1234`）
- 电脑会拿到 `192.168.4.2`（`ipconfig` 确认）
- 此时电脑**没有外网**，属正常现象
- UDP 模式首次运行会弹防火墙提示 → 允许

### 3. 启动服务

```powershell
# TCP（默认，ESP 是服务端）
& $py vision_server.py --transport tcp --host 192.168.4.1 --weights ..\weights\blocks.pt --display

# UDP（低延迟）
& $py vision_server.py --transport udp --port 9998 --weights ..\weights\blocks.pt --display
```

`--display` 会弹出窗口，框上标 `(x, y) mm`，按 `q` 退出。

### 4. 板端快门（点一下 → 拍一张 → 板端 YOLO → 存 `runs\shots`）

```powershell
# 双击它，或在任意目录下执行（启动器自己会用 .venv 的 python + 绝对路径）
D:\robot_vision\tools\shutter.cmd

# 等价的手写方式 —— 注意 .py 要给**绝对路径**：
# `python tools\shutter.py` 只有当前目录正好是 D:\robot_vision 时才找得到，
# 换个目录就报 "can't open file 'C:\tools\shutter.py': [Errno 2] No such file or directory"
D:\robot_vision\.venv\Scripts\python.exe D:\robot_vision\tools\shutter.py
```

点窗口里的「拍照 + 识别」：发 `s` → ESP32 立刻取一帧、板端 YOLO 跑一次、把原帧**覆盖**写成
`/sdcard/frames/shot.jpg`（固定文件名，不占固件那 60 张证据额度）→ 电脑用 `p <板子报的路径>`
把图拉回来 → 按 `[s] det` 的框画上去（蓝=橙框、红=红框，标签 `blue 0.85`）→ 存
`runs\shots\shot_YYYYMMDD_HHMMSS.jpg` + 同名 `.json`（检测数据 + 模型来源/crc + 时间戳）。

按钮只在看到 `[infer] yolo ready` 之后才可点 —— **启动窗口往串口写字节会把 RX 永久卡死**。
无窗口验证/排障用 `D:\robot_vision\tools\shutter.cmd --cli --count 2`（同一套串口代码）。

**存哪个文件夹可以自己选**：窗口底部「存图文件夹：…」那一行，点「选择文件夹…」弹原生目录选择框，
选完**立刻生效并记住**（写在 `runs\.shutter_ui.json`，下次打开还是它）；点「打开」直接开资源管理器。
记错了也不要紧：删掉那个 json 就回默认 `runs\shots`。命令行里 `--out D:\某处` 优先级最高（临时存别处）。
选完会先在该目录真写一个探针文件，只读/无权限会当场红字报错，不会等到按快门才失败。

**别用键盘触发**：按钮已设 `takefocus=0`。Tk 的 Button 默认绑定 `<Key-space>`，而窗口弹出时按钮
是第一个可取焦控件 —— 实测在别的窗口打字（中文输入法候选词提交也发空格）会让快门自己按一下。

**证据落盘在 SD 卡上**（2026-11-25 改的）：内部 LittleFS 只有 1 MB，`/logs/*.jsonl` 是一直追加的
（实测 253 KB + 212 KB，约 250 B/s），写满后 **连存图都会失败**（`shot.jpg` 被截断成整块 4096 B，
电脑侧永远取不到好图，表现为"取图不完整/100% 失败"）。现在固件把 `/logs`、`/frames`、`shot.jpg`
都写到 `/sdcard`（15 GB），SD 不可用时才退回 LittleFS，并且 LittleFS 兜底时带 128 KB 空间护栏。
`[stat]` 里新增一行 `fs littlefs=used/total B (%) sd=used/total MB evroot=...`，窗口左下角也常显。

**常见现象（不是失败）**：表里没有框 = `n=0`。模型是 blue/red 两类**分区检测器**（门限
blue≥0.35、red≥0.45），对着天花板 / 手 / 桌面 / 逆光本来就不该有框；此时板端推理照样
跑完（`[s] OK n=0 infer=1888ms`）、图照样存下来。只有 `[s] FAIL ...` 和"取图失败"才是真失败。

## 三、标定（决定毫米坐标准不准）

1. 把场地摆好、相机固定死，拍一张**包含整个蓝色场地**的照片
2. 跑：

```powershell
& $py calibrate.py --image field.jpg --points "0,0 500,0 500,300 0,300"
```

3. 在弹出的窗口里按 **左下 → 右下 → 右上 → 左上** 顺序点 4 个角（`r` 重来，`q` 退出）
4. 生成 `calib.json`，`vision_server.py` 会自动读

误差 >10 mm 会提示——先检查点选顺序、相机有没有动。

> 木块 5 cm 高，`vision_server.py` 用的是**底面中心**（`y2`）做映射，正好对应抓取点。
> 如果相机是斜视，顶面和底面在图像里会错开几像素，这是正常的，抓取点仍按底面算。

## 四、数据闭环：采 → 预标注 → 合成 → 打包 → 训练

### 1. 采实拍帧

服务跑起来时顺手就把帧存下来（`--save-every 5` 表示每 5 帧存一张）：

```powershell
& $py vision_server.py --transport tcp --save-dir ..\dataset\raw --save-every 5
```

要覆盖：木块 1~6 块各种摆放、上午/下午/开灯三种光照、相机装好后固定不动、
空场地（负样本）。**至少 150 张**，其中空场景占 10% 左右。

### 2. 自动预标注

颜色基线先出一版框，再用 labelImg 只改错的：

```powershell
& $py autolabel.py --images ..\dataset\raw --labels ..\dataset\labels_raw --preview ..\dataset\preview
```

输出 `labels_raw/*.txt`（YOLO 格式）+ `preview/*.jpg`（带框预览，扫一眼就知道哪里错了）。

> 空标签要抽检：画面里明明有木块却写成空，会让模型学成“没有”。
> 发现这种情况先调 `ColorDetector` 的 HSV 范围，再重新跑。

### 3. Blender 合成数据

```powershell
D:\blender\blender.exe -b -P tools\blender_synth.py -- ^
    --out dataset\synth --count 500 --seed 11 --res 640 480 --fov 65
```

- 每帧随机：相机位姿、太阳方向/色温、补光、曝光、木块数量与摆放
- 标签由 3D 包围盒投影自动算出，不需要人工画
- 速度：本机 EEVEE 约 **0.1 秒/张**，500 张不到 1 分钟
- `--fov` 填你镜头的实际水平视场角，量一下比猜准

> 合成数据解决的是“数量”，实拍解决的是“真实感”。**两者混着训**，
> 全用合成在真机上会掉点。

### 4. 打包成训练集

```powershell
& $py prepare_dataset.py --out ..\dataset\yolo ^
    --synth ..\dataset\synth --real-images ..\dataset\raw --real-labels ..\dataset\labels_raw
```

会做三件事：校验标签（越界/负宽高/类别号）、控制空标签比例、按 8:2 划分并写 `data.yaml`。

### 5. 训练

```powershell
& $py -c "from ultralytics import YOLO; YOLO('yolo11n.pt').train(data='../dataset/yolo/data.yaml', epochs=120, imgsz=640, batch=16, device=0, project='../runs')"
```

训练完把 `runs/detect/train/weights/best.pt` 拷成 `robot_vision/weights/blocks.pt`，
`vision_server.py --backend auto` 就会自动切到 YOLO。

> 本机已用 342 张（300 合成 + 42 模拟帧）跑过 3 epoch 冒烟训练，val mAP50 = 0.942，
> 权重存成 `weights/smoke_yolo11n.pt`。**这只是流程验证，不是可用模型**：
> 它在 Blender 合成图上置信度 0.98+，但换到"纯色平涂"的模拟器场景就检不出来——
> 这正是域差，说明真实相机数据必须补，而且合成参数（光照/材质/噪声）要贴近实拍。

## 五、常见故障

| 现象 | 原因 / 处理 |
| --- | --- |
| 串口一直 `[net] 还没连上电脑` | 电脑没连热点，或防火墙拦了入站（TCP 是 ESP 当服务端，通常不受影响） |
| 摄像头初始化失败 `0x105` | 引脚不对或排线没插好；先核对 `CAM_PIN_*` |
| 画面全绿/花屏 | PSRAM 没开，或 XCLK 太快（降到 10 MHz 试） |
| ESP 反复重启 | 供电不足，Wi-Fi 发射瞬间掉压；换 5V/1A 电源，电源脚并 470 µF |
| 回包率低 | 换 Wi-Fi 信道（1/6/11）、远离路由器、改用 TCP |
| 坐标乱跳 | 没标定、或相机被动过；重新跑 `calibrate.py` |
| 木块识别不到 | 颜色基线对深色木块不敏感 → 训练 YOLO；或调 `--conf` 到 0.3 |

## 六、后续优化（按需）

1. ~~FEC~~ ✅ 已实现：每帧多传 1 片异或校验，3% 丢包下回包率 64% → 84%
2. **ROI 裁剪**：先用蓝色场地裁出 ROI 再送 YOLO，推理从 640 降到 416，还能排除场外干扰
3. **多帧投票**：连续 3 帧同一位置都检出才下发，抗单帧误检
4. **距离/角度**：如果后面要抓取姿态，加一个 `--obb` 分支用 YOLO-OBB 出角度
5. **标定自动化**：用棋盘格 + `solvePnP` 同时拿内参，斜视时能补偿木块高度

## 七、已知限制

- **固件已编译通过，但没上板跑过**：本机用 arduino-esp32 3.3.13 编出 970 KB 的 bin，
  硬件相关的东西（引脚映射、OV3660 实际帧率、Wi-Fi 丢包率）只能等板子到手验证。
- **数据集目前只有 85 张"实拍"**（其实是模拟器喂的合成帧，且大部分是同一张图的重复），
  合成 300 张。这条链路已经跑通，但没有真实相机的数据，模型精度不能代表比赛表现。
- 颜色基线检测器只是**联调用的临时方案**，正式比赛必须用训练好的 YOLO。
- 相机位置还没定，标定矩阵和 `calib.json` 需要等机械组装完再生成。
