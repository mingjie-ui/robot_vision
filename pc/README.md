# pc/ —— PC 端工具集

板子上的代码在 `esp32/`；**跑在电脑上的工具全在这里**，按用途分 5 类。

| 目录 | 放什么 | 文件数 |
|---|---|---:|
| `训练与导出/` | 训练模型、导出 int8 tflite、打包成 C 数组、模型手术 | 10 |
| `数据合成与标注/` | 合成渲染数据集、后处理、负样本、自动标注 | 8 |
| `分析与诊断/` | 失败挖掘、置信度扫描、域随机化对照、量化/重采样探针 | 9 |
| `板端验证与证据/` | 板端验收、证据导出与回放、检测框绘制 | 5 |
| `协议与联调/` | ESP32↔STM32 指令帧编解码与自检工具 | 1 |

## 已删除（2026-12-11）

| 文件 | 删因 |
|---|---|
| `transport.py` | TCP/UDP 传输层 —— 规则 4.6 禁止无线/远程，整条链路废弃 |
| `vision_server.py` | PC 端视觉服务（收图→检测→回传）—— 同上 |
| `simulate_esp.py` | ESP32 模拟器（跑 TCP/UDP 链路）—— 同上 |
| `calibrate.py` + `calib_demo.json` | 像素→场地毫米标定，已被三阶段定位取代 |
| `autolabel.py` | 依赖 `vision_server` 的 `ColorDetector`；且伪标注已由 `tools/导出工具代码/lit_pseudo_labels.py` 接管 |

> 保留依据：这些文件属于「PC 参与推理」的旧方案（WiFi 传图），
> 与当前「板载全离线」方案（规则 4.6）不兼容，留着只会误导。

## 旧路径 → 新路径 对照

历史报告（如 `视觉模型V1.0/板端推理接入记录.md`）里写的是 `pc/xxx.py` 旧路径，
对照下表即可：

| 旧路径 | 新路径 |
|---|---|
| `pc/train_lit.py` | `pc/训练与导出/train_lit.py` |
| `pc/train_zone2.py` | `pc/训练与导出/train_zone2.py` |
| `pc/train_zone2_offline.py` | `pc/训练与导出/train_zone2_offline.py` |
| `pc/pack_model.py` | `pc/训练与导出/pack_model.py` |
| `pc/fix_depthwise.py` | `pc/训练与导出/fix_depthwise.py` |
| `pc/patch_esp_tf.py` | `pc/训练与导出/patch_esp_tf.py` |
| `pc/export_int8_tflm.py` | `pc/训练与导出/export_int8_tflm.py` |
| `pc/export_full_int8.py` | `pc/训练与导出/export_full_int8.py` |
| `pc/export_int8_from_pt.py` | `pc/训练与导出/export_int8_from_pt.py` |
| `pc/val_report.py` | `pc/训练与导出/val_report.py` |
| `pc/synth_zone2.py` | `pc/数据合成与标注/synth_zone2.py` |
| `pc/blender_post.py` | `pc/数据合成与标注/blender_post.py` |
| `pc/lit_post.py` | `pc/数据合成与标注/lit_post.py` |
| `pc/site_post.py` | `pc/数据合成与标注/site_post.py` |
| `pc/neg_aug.py` | `pc/数据合成与标注/neg_aug.py` |
| `pc/build_neg_dataset.py` | `pc/数据合成与标注/build_neg_dataset.py` |
| `pc/prepare_dataset.py` | `pc/数据合成与标注/prepare_dataset.py` |
| `pc/make_pool_variant.py` | `pc/数据合成与标注/make_pool_variant.py` |
| `pc/mine_failures.py` | `pc/分析与诊断/mine_failures.py` |
| `pc/analyze_approach.py` | `pc/分析与诊断/analyze_approach.py` |
| `pc/scan_conf_blue.py` | `pc/分析与诊断/scan_conf_blue.py` |
| `pc/check_channel_order.py` | `pc/分析与诊断/check_channel_order.py` |
| `pc/compare_models.py` | `pc/分析与诊断/compare_models.py` |
| `pc/dr_compare.py` | `pc/分析与诊断/dr_compare.py` |
| `pc/probe_float_vs_int8.py` | `pc/分析与诊断/probe_float_vs_int8.py` |
| `pc/probe_resample.py` | `pc/分析与诊断/probe_resample.py` |
| `pc/probe_robust.py` | `pc/分析与诊断/probe_robust.py` |
| `pc/export_evidence.py` | `pc/板端验证与证据/export_evidence.py` |
| `pc/replay_evidence.py` | `pc/板端验证与证据/replay_evidence.py` |
| `pc/verify_on_board.py` | `pc/板端验证与证据/verify_on_board.py` |
| `pc/board_table.py` | `pc/板端验证与证据/board_table.py` |
| `pc/box_img.py` | `pc/板端验证与证据/box_img.py` |
| `pc/rv_cmd.py` | `pc/协议与联调/rv_cmd.py` |

## 关于 ROOT

所有脚本的项目根都用「向上找含 `esp32` 的那一层」求，不靠层数：

```python
ROOT = next((p for p in [Path(__file__).resolve()] + list(Path(__file__).resolve().parents)
             if (p / "esp32").is_dir()), Path(__file__).resolve().parents[2])
```

所以以后再挪子目录也不会失效。