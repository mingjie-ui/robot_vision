# 视觉模型 V1.0

第一版能上板的模型：**多视角渲染重训 + A/B 两套对照**。

## 本目录内容

| 文件 | 说明 |
|---|---|
| `zone2_A_vivid.tflite` | A 套（20:22 重训版，crc32 `0x1779C282`） |
| `zone2_B_gray.tflite` | B 套（20:58 重 pack 版，crc32 `0x236FA081`） |
| `多视角重训报告.md` | 这一版怎么训出来的 |
| `阈值标定记录.md` | 置信度门限怎么定的 |
| `板端推理接入记录.md` | tflite 怎么接进固件 |
| `SD换模型链路报告.md` | 历史：SD 换模型链路（已停用，见文末说明） |
| `区域二_方案_v1.md` | 最初的方案设计 |

> **上一版 A/B（`zone2_A_vivid_prev.tflite` / `zone2_B_gray_prev.tflite`，各 2.76 MB）已移出仓库**
> （2026-12-12）：对照结论都写在 `多视角重训报告.md` 里，权重本身不再随仓库分发。
> 要取回旧权重，从历史提交里取：`git show <旧提交>:视觉模型V1.0/zone2_A_vivid_prev.tflite > zone2_A_vivid_prev.tflite`。

> **模型入口（2026-12-12 更新）**：比赛版用**固件内置**那份（`SD_MODEL_SWAP=0`），
> SD 上的 `/zone2/model.tflite` 已不生效；换模型要 `pack_model.py` 重打包 → 重编译 → 烧录。
> 上面那份「SD换模型链路报告.md」是历史记录，仅在 `SD_MODEL_SWAP=1` 时才会走。
