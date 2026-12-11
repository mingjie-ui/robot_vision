# 视觉模型 V1.0

第一版能上板的模型：**多视角渲染重训 + A/B 两套对照**。

## 本目录内容

| 文件 | 说明 |
|---|---|
| `zone2_A_vivid.tflite` | A 套（20:22 重训版，crc32 `0x1779C282`） |
| `zone2_A_vivid_prev.tflite` | A 套上一版（`0xA09154E5`），留作对照 |
| `zone2_B_gray.tflite` | B 套（20:58 重 pack 版，crc32 `0x236FA081`） |
| `zone2_B_gray_prev.tflite` | B 套上一版 |
| `多视角重训报告.md` | 这一版怎么训出来的 |
| `阈值标定记录.md` | 置信度门限怎么定的 |
| `板端推理接入记录.md` | tflite 怎么接进固件 |
| `SD换模型链路报告.md` | 现场换模型的完整链路（A/B/site 都用它） |
| `区域二_方案_v1.md` | 最初的方案设计 |

> 模型入口：固件从 SD `/zone2/model.tflite` 读，找不到就用内置那份。
