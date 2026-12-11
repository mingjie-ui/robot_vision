# 已删除：`weights/smoke_yolo11n_saved_model/`

- 删除时间：2026-12-11 14:22:36
- 内容：10 个文件 / 33.51 MB
- 是什么：**冒烟测试**导出的 YOLO11n 各精度版本（float32 / float16 / int8 / integer_quant / full_integer_quant + saved_model.pb + variables）
- 为什么删：不是本项目训练出来的模型，只是验证「导出链路通不通」的一次性产物；
  正式模型已归档到 `视觉模型V1.0/`、`视觉模型V2.0（增强蓝色识别）/`

## 文件列表

| 文件 | 字节 |
|---|---:|
| smoke_yolo11n_saved_model\fingerprint.pb | 97 |
| smoke_yolo11n_saved_model\metadata.yaml | 468 |
| smoke_yolo11n_saved_model\saved_model.pb | 10632516 |
| smoke_yolo11n_saved_model\smoke_yolo11n_float16.tflite | 5321959 |
| smoke_yolo11n_saved_model\smoke_yolo11n_float32.tflite | 10494907 |
| smoke_yolo11n_saved_model\smoke_yolo11n_full_integer_quant.tflite | 2919451 |
| smoke_yolo11n_saved_model\smoke_yolo11n_int8.tflite | 2832507 |
| smoke_yolo11n_saved_model\smoke_yolo11n_integer_quant.tflite | 2919731 |
| smoke_yolo11n_saved_model\variables\variables.data-00000-of-00001 | 13353 |
| smoke_yolo11n_saved_model\variables\variables.index | 223 |