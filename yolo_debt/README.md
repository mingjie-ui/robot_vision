# yolo_debt —— YOLO 视觉识别项目（环境 + 初始化/推理/输出脚本）

本目录是一套可以直接跑的 YOLO 检测工程：
**Python 3.12 虚拟环境 + CUDA 版 PyTorch + Ultralytics YOLO11 + `yolo_debt.py`**。

`yolo_debt.py` 按你要的三段结构实现：

| 段落 | 代码位置 | 做什么 |
| --- | --- | --- |
| ① 模型初始化 | `class YoloDetector.__init__` | 选设备（GPU/CPU）→ 加载 `.pt` 权重 → 读类别表 → 空图预热 |
| ② 模型推理 | `YoloDetector.infer` / `predict_frames` | 图片 / 文件夹 / 视频 / 摄像头，支持 conf、iou、imgsz、类别过滤 |
| ③ 结果输出 | `to_dict` / `save_annotated` / `save_yolo_txt` / `save_crops` | 终端表格 + 标注图 + JSON + CSV + YOLO txt + 目标裁剪图 |

---

## 1. 目录结构

```
yolo_debt/
├─ .venv/                  Python 3.12 虚拟环境（torch cu118 + ultralytics）
├─ yolo_debt.py            主脚本
├─ run_demo.bat            双击即跑：自检 + 示例图
├─ requirements.txt        依赖说明（重建环境用）
├─ requirements-lock.txt   当前环境精确版本（pip freeze）
├─ weights/yolo11n.pt      预训练权重（已下好，本地加载，不再联网）
├─ samples/bus.jpg         测试图
├─ samples/demo.mp4        30 帧测试视频（测视频推理用）
├─ outputs/                运行结果（标注图 / JSON / CSV）
└─ README.md               本文件
```

## 2. 环境（已搭好，这里说明怎么用 / 怎么重建）

本机环境：

| 项目 | 版本 |
| --- | --- |
| 系统 | Windows 10 22H2 (19045) |
| GPU | NVIDIA GeForce（6 GB 显存），驱动 526.98 |
| Python | 3.12.10（`%LOCALAPPDATA%\Programs\Python\Python312`） |
| PyTorch | 2.7.1 + cu118（GPU 版） |
| Ultralytics | 8.3.x |
| 虚拟环境 | `C:\Users\Administrator\Documents\deepseek-harness\default-workspace\yolo_debt\.venv` |

**本机实测**（RTX 2060 Max-Q 6 GB，yolo11n，imgsz=640）：

| 场景 | 结果 |
| --- | --- |
| 首次启动（CUDA 初始化 + 预热） | 15~20 s，只发生一次 |
| 单张 810×1080 图片 | 约 5~10 ms 推理 |
| 810×1080 视频 | 约 60~80 fps 吞吐（单帧推理 6 ms 左右） |
| CPU 模式 | 能跑，单帧约 60~120 ms |

**日常使用**（任选其一）：

```powershell
# A. 激活虚拟环境后再运行
cd C:\Users\Administrator\Documents\deepseek-harness\default-workspace\yolo_debt
.\.venv\Scripts\Activate.ps1
python yolo_debt.py --check

# B. 不激活，直接用 venv 里的解释器（推荐写进 bat/快捷方式）
.\.venv\Scripts\python.exe yolo_debt.py --check
```

> PowerShell 若报“禁止运行脚本”，执行一次：
> `Set-ExecutionPolicy -Scope CurrentUser RemoteSigned`

**从零重建**（换机器/环境坏了时）：

```powershell
# 1) 装 Python 3.12（有 py 启动器可跳过）
winget install --id Python.Python.3.12 --exact --scope user

# 2) 建虚拟环境
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install --upgrade pip

# 3) 装 CUDA 版 torch（cu118 兼容驱动 526.98；SJTU 镜像实测 ~8 MB/s）
.\.venv\Scripts\python.exe -m pip install torch==2.7.1+cu118 torchvision==0.22.1+cu118 `
    -f https://mirror.sjtu.edu.cn/pytorch-wheels/cu118/ `
    -i https://pypi.tuna.tsinghua.edu.cn/simple

# 4) 装 ultralytics
.\.venv\Scripts\python.exe -m pip install ultralytics -i https://pypi.tuna.tsinghua.edu.cn/simple

# 5) 验证
.\.venv\Scripts\python.exe yolo_debt.py --check
```

## 3. 运行

最简单：**双击 `run_demo.bat`**（自动做环境自检 + 跑示例图，跑完停住看结果）。

手动命令行：

```powershell
cd C:\Users\Administrator\Documents\deepseek-harness\default-workspace\yolo_debt
$py = ".\.venv\Scripts\python.exe"

& $py yolo_debt.py --check                       # 环境自检：Python/torch/CUDA/GPU
& $py yolo_debt.py --source samples\bus.jpg      # 单张图
& $py yolo_debt.py --source samples --conf 0.4 --save-crops   # 整个文件夹 + 裁剪目标
& $py yolo_debt.py --source demo.mp4 --save-video             # 视频
& $py yolo_debt.py --source 0 --show                          # 摄像头实时（按 q 退出）
& $py yolo_debt.py --source samples\bus.jpg --classes 0       # 只检测人
& $py yolo_debt.py --source samples\bus.jpg --imgsz 1280 --device cpu   # 强制 CPU
```

### 常用参数

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `--weights / -w` | `yolo11n.pt` | 权重；会优先找 `weights/` 同名文件，找不到才联网下载 |
| `--source / -s` | 必填 | 图片 / 文件夹 / 视频 / 摄像头编号 `0` |
| `--conf` | 0.25 | 置信度阈值，越大越严格 |
| `--iou` | 0.45 | NMS 的 IoU 阈值，重叠框多就调大 |
| `--imgsz` | 640 | 推理分辨率；小目标可上 1280（更慢） |
| `--device` | auto | `auto` / `cpu` / `0` / `0,1` |
| `--classes` | 全部 | 类别 id，逗号分隔，如 `0,2` |
| `--out / -o` | `outputs` | 输出目录 |
| `--save-txt` | 关 | 另存 YOLO 训练格式标签 |
| `--save-crops` | 关 | 每个目标裁剪成小图 |
| `--save-video` | 关 | 视频结果写成 mp4 |
| `--show` | 关 | 弹窗实时显示（视频/摄像头） |
| `--quiet` | 关 | 少打印 |

### 输出物

运行后 `outputs/` 里会有：

```
bus_pred.jpg        画好框的图
bus_result.json     结构化结果（类别/置信度/bbox/中心点/尺寸）
bus_labels.txt      YOLO 格式标签（--save-txt）
detections.csv      所有图片的检测汇总（--save-crops 时另有 crops/ 目录）
```

JSON 单条结构：

```json
{
  "source": "bus.jpg", "width": 810, "height": 1080, "inference_ms": 12.3,
  "num_detections": 5,
  "detections": [
    {"class_id": 0, "class_name": "person", "confidence": 0.912,
     "bbox": [48.0, 398.0, 245.0, 905.0], "center": [146.5, 651.5], "size": [197.0, 507.0]}
  ]
}
```

## 4. 换成自己的模型 / 训练自己的数据

1. **换权重**：把 `best.pt` 放进 `weights/`，然后 `--weights best.pt`。
2. **训练**（检测任务，YOLO 数据集格式 `images/ labels/ data.yaml`）：

```powershell
& $py -c "from ultralytics import YOLO; YOLO('yolo11n.pt').train(data='data.yaml', epochs=100, imgsz=640, batch=8, device=0, project='runs')"
```

   数据集结构：

   ```
   dataset/
   ├─ images/train/*.jpg      ├─ images/val/*.jpg
   ├─ labels/train/*.txt      ├─ labels/val/*.txt   # cls cx cy w h（归一化）
   └─ data.yaml               # path / train / val / names
   ```

   `yolo_debt.py --save-txt` 导出的标签可以直接拿来用（先人工筛一遍）。
3. **导出部署格式**：`YOLO('weights/best.pt').export(format='onnx')`，
   TensorRT 用 `format='engine'`（需要装 tensorrt）。
4. **改类别名**：推理时以权重内嵌的 `names` 为准；自定义模型的 `names` 在 `data.yaml` 里定义。

## 5. 常见问题

| 现象 | 原因 / 解决 |
| --- | --- |
| `torch.cuda.is_available()` 为 False | 装成了 CPU 版 torch；按第 2 节重装 cu118 版，或先用 `--device cpu` |
| 显存不足 OOM | 降 `--imgsz`（640→480）、换更小模型（yolo11n/s）、视频分批处理 |
| 权重下载卡住 | 已内置 `weights/yolo11n.pt`；其它权重可从 `https://hf-mirror.com/Ultralytics/YOLO11` 手动下到 `weights/` |
| 中文路径报错 | 脚本已用 `cv2.imencode(...).tofile()` 规避；自己写保存逻辑时别用 `cv2.imwrite` |
| 终端中文乱码 | 脚本已 `reconfigure(encoding='utf-8')`；旧终端执行 `chcp 65001` |
| 视频很慢 | 视频按帧推理，GPU 单帧约 10~30 ms；实时预览请用 `--show` 并降低分辨率 |
