#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
yolo_debt.py —— YOLO 视觉识别脚本（模型初始化 → 推理 → 结果输出）

包含三个部分：
    1. 模型初始化：加载权重、选择设备（GPU/CPU）、预热、参数校验
    2. 模型推理：图片 / 图片文件夹 / 视频 / 摄像头
    3. 结果输出：终端表格 + 标注图片 + JSON + CSV + YOLO txt + 目标裁剪图

用法示例：
    python yolo_debt.py --check                       # 只检查环境
    python yolo_debt.py --source test.jpg             # 单张图片
    python yolo_debt.py --source images/ --conf 0.4   # 整个文件夹
    python yolo_debt.py --source demo.mp4 --save-video
    python yolo_debt.py --source 0 --show             # 摄像头实时
    python yolo_debt.py --source test.jpg --classes 0,2   # 只要人/车

输出的文件默认在 outputs/ 目录：
    <名字>_pred.jpg     标注后的图片
    <名字>_result.json  结构化检测结果
    <名字>_labels.txt   YOLO 格式标签（可拿去训练/评估）
    detections.csv      所有图片的检测汇总表
    crops/              每个目标的裁剪小图
"""

from __future__ import annotations

import argparse
import csv
import json
import sys
import time
from collections import Counter
from pathlib import Path

# ---------------------------------------------------------------- 基本设置
# Windows 终端中文/emoji 兼容：尽量把标准输出切成 UTF-8
for _stream in (sys.stdout, sys.stderr):
    try:
        _stream.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except Exception:
        pass

IMG_EXTS = {".jpg", ".jpeg", ".png", ".bmp", ".webp", ".tif", ".tiff"}
VIDEO_EXTS = {".mp4", ".avi", ".mov", ".mkv", ".flv", ".wmv", ".m4v"}


# ================================================================ 1. 模型初始化
class YoloDetector:
    """封装 YOLO 模型的加载、推理与结果导出。"""

    def __init__(
        self,
        weights: str = "yolo11n.pt",
        device: str = "auto",
        conf: float = 0.25,
        iou: float = 0.45,
        imgsz: int = 640,
        classes: list[int] | None = None,
        verbose: bool = True,
    ) -> None:
        # 这里才真正 import，保证 --check 模式在没装依赖时也能给出友好提示
        from ultralytics import YOLO

        self.weights = weights
        self.conf = conf
        self.iou = iou
        self.imgsz = imgsz
        self.classes = classes
        self.verbose = verbose

        # --- 选设备：auto 时优先 GPU，没有就用 CPU
        self.device = self._resolve_device(device)
        log(f"[init] 设备: {self.device}")

        # --- 本地权重优先：weights/yolo11n.pt 存在就直接用，避免每次联网下载
        wpath = Path(weights)
        if not wpath.is_absolute() and wpath.parent == Path("."):
            local = Path(__file__).resolve().parent / "weights" / wpath.name
            if local.exists():
                wpath = local

        # --- 加载权重（本地没有时会自动从官方源下载 .pt）
        t0 = time.perf_counter()
        self.model = YOLO(str(wpath))
        log(f"[init] 权重: {wpath}  加载耗时 {time.perf_counter() - t0:.2f}s")

        # --- 类别名表：{0: 'person', 1: 'bicycle', ...}
        self.names: dict[int, str] = dict(self.model.names or {})

        # --- 类别过滤合法性检查
        if classes:
            bad = [c for c in classes if c not in self.names]
            if bad:
                raise ValueError(f"无效的类别 id: {bad}；可用范围 0~{max(self.names, default=0)}")

        # --- 预热：第一帧通常包含 CUDA kernel 编译/显存分配，先跑一次空推理
        self._warmup()

    # ---------------------------------------------------------- 工具方法
    @staticmethod
    def _resolve_device(device: str) -> str:
        if device != "auto":
            return device
        try:
            import torch

            if torch.cuda.is_available():
                return "0"
        except Exception:
            pass
        return "cpu"

    def _warmup(self) -> None:
        import numpy as np

        dummy = np.zeros((self.imgsz, self.imgsz, 3), dtype=np.uint8)
        t0 = time.perf_counter()
        self.model.predict(
            dummy,
            imgsz=self.imgsz,
            conf=self.conf,
            iou=self.iou,
            device=self.device,
            verbose=False,
        )
        log(f"[init] 预热完成 {time.perf_counter() - t0:.2f}s")

    # ============================================================ 2. 推理
    def infer(self, source, stream: bool = False):
        """对任意来源做推理，返回 ultralytics 的 Results 列表 / 生成器。"""
        results = self.model.predict(
            source=source,
            imgsz=self.imgsz,
            conf=self.conf,
            iou=self.iou,
            classes=self.classes,
            device=self.device,
            stream=stream,     # 视频/摄像头用流式，省内存
            verbose=False,
        )
        return results

    def predict_frames(self, cap):
        """逐帧推理（摄像头/视频），返回 (frame, result) 迭代器。"""
        import cv2

        while True:
            ok, frame = cap.read()
            if not ok:
                break
            # cv2 是 BGR，ultralytics 内部会自己转换；这里直接送 numpy 数组
            result = self.model.predict(
                frame,
                imgsz=self.imgsz,
                conf=self.conf,
                iou=self.iou,
                classes=self.classes,
                device=self.device,
                verbose=False,
            )[0]
            yield frame, result

    # ============================================================ 3. 结果整理
    def to_dict(self, result, source_name: str, width: int, height: int, ms: float) -> dict:
        """把 ultralytics Result 转成纯 Python 的字典（方便存 JSON）。"""
        boxes = result.boxes
        dets: list[dict] = []
        if boxes is not None and len(boxes):
            xyxy = boxes.xyxy.cpu().numpy()          # N x 4
            confs = boxes.conf.cpu().numpy()         # N
            clses = boxes.cls.cpu().numpy().astype(int)  # N
            for i in range(len(xyxy)):
                x1, y1, x2, y2 = (float(v) for v in xyxy[i])
                cid = int(clses[i])
                dets.append(
                    {
                        "class_id": cid,
                        "class_name": self.names.get(cid, str(cid)),
                        "confidence": round(float(confs[i]), 4),
                        "bbox": [round(x1, 1), round(y1, 1), round(x2, 1), round(y2, 1)],
                        "center": [round((x1 + x2) / 2, 1), round((y1 + y2) / 2, 1)],
                        "size": [round(x2 - x1, 1), round(y2 - y1, 1)],
                    }
                )
        return {
            "source": str(source_name),
            "width": int(width),
            "height": int(height),
            "inference_ms": round(ms, 2),
            "num_detections": len(dets),
            "detections": dets,
        }

    # ---------------------------------------------------------- 结果落盘
    @staticmethod
    def save_annotated(result, path: Path) -> None:
        """保存画好框的图片（用 imencode 兼容中文路径）。"""
        import cv2

        img = result.plot()  # BGR ndarray，自带框 + 类别 + 置信度
        path.parent.mkdir(parents=True, exist_ok=True)
        ext = path.suffix.lower() or ".jpg"
        ok, buf = cv2.imencode(ext, img)
        if not ok:
            raise IOError(f"图片编码失败: {path}")
        buf.tofile(str(path))

    def save_crops(self, result, crops_dir: Path, stem: str, pad: int = 6) -> int:
        """把每个检测目标裁剪出来单独存图，返回张数。"""
        import cv2

        if result.boxes is None or len(result.boxes) == 0:
            return 0
        img = result.orig_img
        h, w = img.shape[:2]
        crops_dir.mkdir(parents=True, exist_ok=True)
        n = 0
        for i, (box, cid, cf) in enumerate(
            zip(
                result.boxes.xyxy.cpu().numpy(),
                result.boxes.cls.cpu().numpy().astype(int),
                result.boxes.conf.cpu().numpy(),
            )
        ):
            x1, y1, x2, y2 = (int(v) for v in box)
            x1, y1 = max(0, x1 - pad), max(0, y1 - pad)
            x2, y2 = min(w, x2 + pad), min(h, y2 + pad)
            if x2 <= x1 or y2 <= y1:
                continue
            crop = img[y1:y2, x1:x2]
            name = f"{stem}_{i:02d}_{self.names.get(int(cid), cid)}_{cf:.2f}.jpg"
            ok, buf = cv2.imencode(".jpg", crop)
            if ok:
                buf.tofile(str(crops_dir / name))
                n += 1
        return n

    def save_yolo_txt(self, result, path: Path) -> None:
        """保存 YOLO 训练格式标签：cls cx cy w h（均归一化）。"""
        path.parent.mkdir(parents=True, exist_ok=True)
        h, w = result.orig_shape[:2]
        lines = []
        if result.boxes is not None:
            for box, cid in zip(result.boxes.xyxy.cpu().numpy(), result.boxes.cls.cpu().numpy()):
                x1, y1, x2, y2 = (float(v) for v in box)
                lines.append(
                    f"{int(cid)} {(x1 + x2) / 2 / w:.6f} {(y1 + y2) / 2 / h:.6f} "
                    f"{(x2 - x1) / w:.6f} {(y2 - y1) / h:.6f}"
                )
        path.write_text("\n".join(lines) + ("\n" if lines else ""), encoding="utf-8")


# ================================================================ 辅助函数
def log(msg: str) -> None:
    print(msg, flush=True)


def print_table(det: dict, idx: int, total: int) -> None:
    """终端里打印单张图片的检测明细。"""
    print(f"\n[{idx}/{total}] {det['source']}  {det['width']}x{det['height']}  "
          f"耗时 {det['inference_ms']:.1f} ms  检出 {det['num_detections']} 个目标")
    if not det["detections"]:
        print("   （无目标）")
        return
    print(f"  {'#':<3}{'类别':<16}{'置信度':<9}bbox(x1, y1, x2, y2)")
    for i, d in enumerate(det["detections"], 1):
        x1, y1, x2, y2 = d["bbox"]
        print(f"  {i:<3}{d['class_name']:<16}{d['confidence']:<9.3f}"
              f"{x1:.0f}, {y1:.0f}, {x2:.0f}, {y2:.0f}")


def collect_sources(source: str) -> list[Path]:
    """把输入展开成图片路径列表；视频/摄像头不在此处理。"""
    p = Path(source)
    if p.is_dir():
        files = [f for f in sorted(p.iterdir()) if f.suffix.lower() in IMG_EXTS]
        if not files:
            raise FileNotFoundError(f"文件夹里没有图片: {source}")
        return files
    if p.is_file():
        return [p]
    raise FileNotFoundError(f"找不到输入: {source}")


def print_env_check() -> int:
    """--check：打印依赖与设备信息。"""
    print("=" * 60)
    print("环境自检")
    print("=" * 60)
    print(f"Python : {sys.version.split()[0]}  ({sys.executable})")
    try:
        import torch

        print(f"PyTorch: {torch.__version__}")
        print(f"CUDA 可用: {torch.cuda.is_available()}")
        if torch.cuda.is_available():
            print(f"GPU    : {torch.cuda.get_device_name(0)}")
            print(f"CUDA   : {torch.version.cuda}")
    except Exception as e:  # pragma: no cover
        print(f"PyTorch: 未安装或不可用 -> {e}")
    try:
        import ultralytics

        print(f"Ultralytics: {ultralytics.__version__}")
    except Exception as e:  # pragma: no cover
        print(f"Ultralytics: 未安装 -> {e}")
    return 0


# ================================================================ 主流程
def run(args) -> int:
    detector = YoloDetector(
        weights=args.weights,
        device=args.device,
        conf=args.conf,
        iou=args.iou,
        imgsz=args.imgsz,
        classes=args.classes,
        verbose=not args.quiet,
    )

    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "crops").mkdir(parents=True, exist_ok=True)

    src = str(args.source)
    is_cam = src.isdigit()
    is_video = (not is_cam) and Path(src).suffix.lower() in VIDEO_EXTS

    all_rows: list[dict] = []
    class_counter: Counter[str] = Counter()

    # ------------------------------------------------ 摄像头 / 视频
    if is_cam or is_video:
        import cv2

        cap = cv2.VideoCapture(int(src)) if is_cam else cv2.VideoCapture(src)
        if not cap.isOpened():
            raise RuntimeError(f"无法打开视频源: {src}")

        fps = cap.get(cv2.CAP_PROP_FPS) or 25.0
        w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        total_frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT)) or 0
        log(f"[源] {'摄像头' if is_cam else '视频'} {w}x{h} @ {fps:.1f}fps"
            + (f"  共 {total_frames} 帧" if total_frames else ""))

        writer = None
        if args.save_video and not is_cam:
            vpath = out_dir / (Path(src).stem + "_pred.mp4")
            writer = cv2.VideoWriter(
                str(vpath), cv2.VideoWriter_fourcc(*"mp4v"), fps, (w, h)
            )
            log(f"[输出] 视频 -> {vpath}")

        frame_idx, t_start, t_infer = 0, time.perf_counter(), 0.0
        stream_rows = []
        try:
            for frame, result in detector.predict_frames(cap):
                frame_idx += 1
                ms = result.speed.get("inference", 0.0)
                t_infer += ms
                class_counter.update(result.names[int(c)] for c in result.boxes.cls.cpu().numpy())

                # 汇总每帧结果
                det = detector.to_dict(result, f"{src}#frame{frame_idx}", w, h, ms)
                all_rows.extend(det["detections"])

                drawn = result.plot()
                if args.show:
                    cv2.imshow("yolo_debt", drawn)
                    if cv2.waitKey(1) & 0xFF == ord("q"):
                        log("[交互] 用户按 q 退出")
                        break
                if writer is not None:
                    writer.write(drawn)

                if args.save_frames_every and frame_idx % args.save_frames_every == 0:
                    detector.save_annotated(result, out_dir / f"{Path(src).stem}_f{frame_idx:05d}.jpg")

                if not args.quiet and frame_idx % max(1, int(fps)) == 0:
                    log(f"  已处理 {frame_idx} 帧  "
                        f"{frame_idx / (time.perf_counter() - t_start):.1f} fps")
        finally:
            cap.release()
            if writer is not None:
                writer.release()
            if args.show:
                cv2.destroyAllWindows()

        elapsed = time.perf_counter() - t_start
        avg_ms = t_infer / max(frame_idx, 1)
        log(f"\n[完成] {frame_idx} 帧，总耗时 {elapsed:.1f}s，"
            f"吞吐 {frame_idx / max(elapsed, 1e-6):.1f} fps（单帧推理 {avg_ms:.1f} ms）")
        if class_counter:
            log("[统计] " + ", ".join(f"{k} x{v}" for k, v in class_counter.most_common()))
        if all_rows:
            write_csv(out_dir / "detections.csv", all_rows)
        return 0

    # ------------------------------------------------ 图片（单张或文件夹）
    files = collect_sources(src)
    log(f"[源] 共 {len(files)} 张图片 -> 输出到 {out_dir}")

    for idx, f in enumerate(files, 1):
        t0 = time.perf_counter()
        results = detector.infer(str(f))
        ms = (time.perf_counter() - t0) * 1000
        result = results[0]
        hh, ww = result.orig_shape[:2]

        det = detector.to_dict(result, f.name, ww, hh, ms)
        print_table(det, idx, len(files))
        class_counter.update(d["class_name"] for d in det["detections"])

        stem = f.stem
        # 1) 标注图
        detector.save_annotated(result, out_dir / f"{stem}_pred.jpg")
        # 2) JSON
        if args.save_json:
            (out_dir / f"{stem}_result.json").write_text(
                json.dumps(det, ensure_ascii=False, indent=2), encoding="utf-8"
            )
        # 3) YOLO 标签
        if args.save_txt:
            detector.save_yolo_txt(result, out_dir / f"{stem}_labels.txt")
        # 4) 裁剪图
        if args.save_crops:
            detector.save_crops(result, out_dir / "crops", stem)

        all_rows.extend(
            {"image": f.name, **d} for d in det["detections"]
        )

    # ------------------------------------------------ 汇总输出
    log("\n" + "=" * 60)
    log(f"[汇总] 图片 {len(files)} 张，目标 {sum(class_counter.values())} 个")
    for name, cnt in class_counter.most_common():
        log(f"   {name:<18}{cnt}")
    if all_rows:
        write_csv(out_dir / "detections.csv", all_rows)
        log(f"[输出] 汇总表 -> {out_dir / 'detections.csv'}")
    log(f"[输出] 标注图 -> {out_dir}")
    log(f"[输出] 明细 JSON -> {out_dir}/<名字>_result.json")
    return 0


def write_csv(path: Path, rows: list[dict]) -> None:
    """把检测行写进 CSV。"""
    if not rows:
        return
    fields = ["image", "class_id", "class_name", "confidence", "bbox", "center", "size"]
    with path.open("w", newline="", encoding="utf-8-sig") as fh:
        w = csv.DictWriter(fh, fieldnames=fields, extrasaction="ignore", restval="")
        w.writeheader()
        for r in rows:
            r = dict(r)
            for k in ("bbox", "center", "size"):
                if k in r:
                    r[k] = " ".join(f"{v:.1f}" for v in r[k])
            w.writerow(r)


# ================================================================ 命令行入口
def parse_args(argv=None) -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="YOLO 视觉识别：初始化 → 推理 → 输出",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    p.add_argument("--weights", "-w", default="yolo11n.pt",
                   help="权重文件（.pt），也可填 yolov8n.pt / 自己训练的 best.pt")
    p.add_argument("--source", "-s", default="",
                   help="输入：图片 / 文件夹 / 视频 / 摄像头编号(0)")
    p.add_argument("--conf", type=float, default=0.25, help="置信度阈值")
    p.add_argument("--iou", type=float, default=0.45, help="NMS 的 IoU 阈值")
    p.add_argument("--imgsz", type=int, default=640, help="推理分辨率")
    p.add_argument("--device", default="auto", help="auto / cpu / 0 / 0,1")
    p.add_argument("--classes", type=str, default="",
                   help="只保留这些类别 id，逗号分隔，如 0,2")
    p.add_argument("--out", "-o", default="outputs", help="输出目录")
    p.add_argument("--save-json", action="store_true", default=True, help="保存 JSON")
    p.add_argument("--no-json", dest="save_json", action="store_false", help="不保存 JSON")
    p.add_argument("--save-txt", action="store_true", help="保存 YOLO 格式标签")
    p.add_argument("--save-crops", action="store_true", help="裁剪每个目标单独存图")
    p.add_argument("--save-video", action="store_true", help="视频输出 mp4")
    p.add_argument("--save-frames-every", type=int, default=0, help="视频每 N 帧存一张图")
    p.add_argument("--show", action="store_true", help="实时窗口显示（摄像头/视频）")
    p.add_argument("--quiet", action="store_true", help="少打印")
    p.add_argument("--check", action="store_true", help="只做环境检查")
    args = p.parse_args(argv)

    if args.classes:
        args.classes = [int(x) for x in args.classes.split(",") if x.strip() != ""]
    else:
        args.classes = None

    return args


def main(argv=None) -> int:
    args = parse_args(argv)
    if args.check:
        return print_env_check()
    if not args.source:
        print("请用 --source 指定输入，例如: python yolo_debt.py --source test.jpg")
        print("或先运行: python yolo_debt.py --check 检查环境")
        return 2
    return run(args)


if __name__ == "__main__":
    raise SystemExit(main())
