# 视觉模型 V2.0（增强蓝色识别）

针对**真实光照下蓝色偏淡**的问题重训：用真实拍摄照片量出色度分布，再按
色度比例合成训练数据，加硬负样本压误报。

## 本目录内容

| 文件 | 说明 |
|---|---|
| `zone2_site.tflite` | 按用户给的真实蓝垫色值 `RGB(169,203,229)` 重训（crc32 `0x05D3C7A6`） |
| **`zone2_lit.tflite`** | **当前在用**（真实光照重训，crc32 `0x2DEBA65F`） |
| `区域二_真实光照重训报告.md` | 量色 → 合成 → 训练 → 上板的全过程 |
| `硬负样本重训报告.md` | 粉色墙/木纹等硬负样本怎么压误报 |
| `失败案例记录.md` / `失败案例摘要.md` | 实拍失败样本分析 |

## 训练数据在哪

`dataset\`（**本目录下**）

```
dataset\zone2_lit_real\        20 张真实照片（唯一不可重建）+ 独立备份 _真实照片备份\
        ↓ 光度扩样
dataset\zone2_lit_real_aug\    205 张
dataset\zone2_lit_synth\       1358 张（Blender 渲染合成）
        ↓ 合并 205 + 1358
dataset\zone2_lit\             1563 张 → 训练 → 本目录的 zone2_lit.tflite
```

> `dataset\` 已于 2026-12-11 从项目根移进本目录。各 `data.yaml` 的 `path:`
> 与训练脚本（`pc\训练与导出\train_lit.py`、`pc\数据合成与标注\lit_post.py`、`lit_real_aug.py`、
> `lit_pseudo_labels.py`）的默认路径都已同步改到新位置。

重训一条命令：`tools\导出工具代码\lit_pipeline.py`
