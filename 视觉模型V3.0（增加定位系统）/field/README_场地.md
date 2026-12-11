# 区域二场地 —— Blender 资产（geometry-exact, Unity-ready）

由 `D:\robot_vision\tools\blender_zone2_field.py` 无头生成，Blender 5.2.3 LTS，EEVEE。**未改动 `tools\blender_zone2.py` 的现有行为**（新文件；场地常量、布面材质节点配方、针孔相机模型都从它复用）。

坐标约定（Blender 内，Z 向上）：**入口边在 y=0，车头朝 +y，判别区在 +y 侧**。单位 1 Blender 单位 = 1 m，所以 1500 mm = 1.5。

---

## 1. 尺寸表（mm）

| 项目 | 规则值 | 建模值 | 来源 |
| --- | --- | --- | --- |
| 总场地 | 1500 × 1500 | 1500 × 1500 | 规则给死 |
| 入口区（白） | 1500 × 750, y∈[0,750] | 1500 × 750, y∈[0,750] | 规则给死 |
| 红区（左, x 0~750） | 750 × 750 | 750 × 750, x∈[0,750], y∈[750,1500] | 规则给死 |
| 蓝区（右, x 750~1500） | 750 × 750 | 750 × 750, x∈[750,1500], y∈[750,1500] | 规则给死 |
| 判别区分界 | y = 750 | 色垫边 y=750.0；分界胶带 y∈[740,760] 中心 750.0 | 规则给死 |
| 起始框外沿 | 350 × 350, x 575~925, y 75~425 | 350.0 × 350.0, x∈[575.0,925.0], y∈[75.0,425.0] | 规则给死（外沿解释，见 §6） |
| 起始框近边到入口边 | 75 | 75.0 | 规则给死 |
| 起始框线宽 | 未给 | 20 | **估** |
| 边框线宽 | 未给（本题指定先按 20） | 20 | **估**（题目给的暂定值） |
| 地面砖尺寸 / 砖缝 | 未给 | 600 / 3.0 | **估** |
| 场外地坪边长 | 未给 | 6000 | **估** |

Z（高度）分层只有 0.4 mm 级别，纯粹为了避免共面 z-fighting，不是实测厚度：地砖 0.0 / 布垫 0.4 mm / 胶带框线 0.8 mm。

## 2. 颜色（sRGB 0~255）

| 对象 | 目标值 | 贴图/基色实测均值 | 来源 |
| --- | --- | --- | --- |
| 蓝区色垫 | (169, 203, 229) | (169.01, 203.01, 229.00) | 实测 |
| 红区色垫 | (244, 180, 180) | (244.00, 180.01, 180.01) | 实测 |
| 入口区白布 | (232, 230, 224) | (232.00, 230.00, 224.00) | blender_zone2.py 现值（未重测） |
| 地面瓷砖 | B-R = -9.7（实测约束） | (198.0, 194.0, 188.3) → B-R = -9.7 | B-R 实测；R/G 估 |
| 边框胶带 | 深色（未给值） | (92, 90, 86) | blender_zone2.py 现值（估） |

色垫/白布的贴图是 **Cycles 烘焙** 出来的：先用 `blender_zone2.py` 的「Noise 褶皱 + Voronoi 织纹 + Bump」节点配方生成，再 bake 成 albedo + normal 两张 PNG，并把 albedo 的 **sRGB 均值校正到上表的实测值**（上表第 3 列就是校正后的实测均值）。所以 Unity 里看到的基础色 = 实测色，视觉上的褶皱/织纹来自贴图本身。

## 3. 导出参数

### field.glb（glTF 2.0 binary）
```
export_format      = GLB (embedded textures)
export_yup         = True      # Y up
export_apply       = True      # 应用修改器
export_tangents    = True      # 法线贴图需要切线
export_cameras/lights = False  # 只导网格
单位为米：场景 unit scale = 1.0，1 BU = 1 m，场地 1.5 × 1.5 BU
```
glTF 是右手 Y-up：Blender 的 (x, y, z) → glTF 的 (x, z, -y)。因此**车头方向 +y(Blender) → -Z(Unity 的前方)**，场地高度 → +Y。

### field.fbx（FBX 7.x binary）
```
axis_forward       = "-Z"        # 前 = -Z
axis_up            = "Y"         # 上 = +Y
apply_unit_scale   = True
apply_scale_options= "FBX_SCALE_UNITS"
bake_space_transform = True       # 轴向转换烘进顶点，Unity 里没有 -90° 根旋转
use_tspace         = True        # 切线
path_mode          = "STRIP"     # 贴图只写文件名，与 .fbx 放同一目录
embed_textures     = False
```
FBX 的 `GlobalSettings` 里写的是 `UnitScaleFactor = 100`，也就是 **1 文件单位 = 1 m**（FBX 的约定：UnitScaleFactor 是相对 cm 的倍数，100 cm = 1 m），顶点坐标直接是米。

**贴图放在 .fbx 同目录**（`field_tex_*.png`，7 张）。⚠️ Blender 5.2 的 FBX 导出器无论 `path_mode` 选什么都把贴图写成**绝对路径**，所以整个 `field/` 目录换机器后路径会失效；Unity 找不到绝对路径时会**按文件名回退**，而 `field_tex_*.png` 就在 .fbx 旁边，所以能自动挂上。万一没挂上，把 `field_tex_*.png` 拖到对应材质槽即可。

### 渲染
```
engine = EEVEE   samples = 48   view_transform = Standard（不做 filmic，颜色可直接比对）
resolution_percentage = 100, PNG 8bit
render_top.png    1600x1600  正交，ortho_scale=1.75 m（覆盖 1.75 m）
render_persp.png  1920x1440  针孔 45mm，相机离地 2.25 m、光轴俯角 45°、方位角 -63°，场地四角全在画面内
camera_view_*.png 1600x1200  针孔，水平 FOV 65°，离地 250 mm，俯角 20°
```

## 4. 相机表（车视角）

| 文件 | 车心位置 (x, y) mm | 说明 |
| --- | --- | --- |
| camera_view_start.png | (750, 250) | 车在起始框中心 (750, 250) |
| camera_view_mid.png | (750, 400) | 车在入口区中间 (750, 400) |
| camera_view_entry.png | (750, 585) | 车头刚越过 y=750 交界线 10 mm（车心 585） |
| camera_view_inside.png | (1125, 900) | 车完全在蓝区内 (1125, 900) |

相机固定在**车心**、离地 250 mm、俯角 20°、水平 FOV 65°、朝 +y。车体按 350×350（= 起始框尺寸）算，所以车头 = 车心 y + 175 mm。

## 5. Unity 导入注意事项

1. **单位/缩放**：两种格式都按米写。GLB 导入后 1 单位 = 1 m，场地 1.5 × 1.5；FBX 用 Unity 的 Model 导入设置保持 **Scale Factor = 1 / Convert Units 勾选**，拖进场景后同样应是 1.5 × 1.5（用 `BoxCollider` 的 Size 检一下最快）。
2. **轴向**：已是 Y-up、-Z 前。不要再加 90° 旋转。车头 +y(Blender) 对应 Unity 的 -Z，所以「车朝 +y 开」= Unity 里朝 forward(-Z) 开，与 Unity 的约定一致。
3. **材质**：只有 Principled BSDF 的 `Base Color` 贴图 + `Normal` 贴图 + 常数 Roughness/Metallic，没有程序化节点。GLB 里贴图内嵌（8.7 MB 单文件）；FBX 的贴图是同目录的 `field_tex_*.png` 7 张，**别只拷 .fbx**。
4. **单面**：所有面都是单层平面，法线朝 +Z(Blender) → +Y(Unity)，从上方看正常；千万别开 Backface Culling 的反向，也别给材质勾 Double Sided（会 z-fighting）。
5. **共面**：布垫在 z=0.4 mm、框线 0.8 mm，差值只有 0.4 mm。Unity 相机 near clip 建议 ≥ 0.01，否则深度精度（尤其 Reversed-Z 关闭时）可能让框线闪烁。
6. **渲染管线**：贴图是 sRGB（albedo）+ Non-Color（normal）。URP/HDRP 直接用 Lit/Standard；Built-in 用 Standard，Metallic=0、Smoothness≈0.12（Roughness 0.88）。
7. **物件命名**：`pad_red` / `pad_blue` / `mat_entry` / `line_*` / `frame_start_*` / `ground_tiles`，可以直接按名字取 Transform 或做布局校验。

## 6. 哪些是规则给死的 / 哪些是我估的

**规则给死（硬约束，已逐条断言校验，见 `_geom.json` 的 `checks`）**

- 场地 1500 × 1500；入口区 1500 × 750（y∈[0,750]）；红区 750×750（x 0~750）；蓝区 750×750（x 750~1500）；判别区分界 y=750
- 起始框 350 × 350、横向居中（x 575~925）、近边距入口边 75 mm
- 边框线宽 20 mm（题目给定「先按 20」）
- 色垫颜色 (169,203,229) / (244,180,180)（实测）；地面 B−R = −9.7（实测）
- 车视角：离地 250 mm、俯角 20°、FOV 65°、朝 +y

**我估的，需要你实测/确认**

1. **边框线宽 20 mm** —— 题目说「先按 20」，真实胶带可能是 20/25/30 mm，也可能不是胶带而是印刷线。改 `--tape` 一个参数即可，几何断言会自动跟着变。
2. **起始框线宽 20 mm** —— 规则只说「画出框线」，没给线宽，我按边框同样 20 mm。`--frame-line-w` 可改。
3. **350×350 的解释方式 = `outer`** —— 我按「框线**外沿**」= 350×350，这样「近边距入口边 75」落在画出来的框线最外沿上，可以直接量。若真实是框线中心或内沿，用 `--frame-mode center|inner` 重跑。
4. **红蓝之间那道竖缝**（`line_mid_x750`，已画）—— 规则 V1.3 图里只写了「四周 + y=750」，这道缝来自 `blender_zone2.py` 的现有场景（两块布垫拼在一起的物理接缝）。**如果规则图里没有这道线，用 `--mid-divider 0` 重跑。**
5. **地砖 600 mm / 砖缝 3.0 mm** —— 现场量一块砖即可。
6. **入口区白布颜色 (232, 230, 224)** —— 沿用 `blender_zone2.py` 的旧值，没有重新取样。
7. **地面 R/G 分量** —— 只有 B−R=−9.7 是实测的，绝对值 (198,194) 是我按「浅灰偏暖」配的。
8. **胶带颜色 (92, 90, 86)** —— 沿用旧脚本值，未重测。
9. **车视角的「车心 vs 车头」** —— 相机放在车心；`entry` 视图取「车头 = y 585 + 175 = 760」，即车头越过交界线 10 mm。若你的相机装在车头，就把四个视图的 y 都加 175 mm。
10. **Z 分层 0.4 / 0.8 mm** —— 纯为避开共面，不是实测的布垫厚度。

## 7. 几何自检（怎么确认的）

下面每条都是**独立量出来的**，不是复制建模脚本里的常量。

**59 项通过 / 0 项失败**

| 检验 | 结果 | 实测 |
| --- | --- | --- |
| `entry_1500x750_y0` | ✅ PASS | [0.0, 1500.0, 0.0, 750.0] |
| `pad_red_750x750_x0_y750` | ✅ PASS | [0.0, 750.0, 750.0, 1500.0] |
| `pad_blue_750x750_x750_y750` | ✅ PASS | [750.0, 1500.0, 750.0, 1500.0] |
| `frame_outer_350.0x350.0` | ✅ PASS | w=350.0000 h=350.0000 |
| `frame_near_edge_y_75.0` | ✅ PASS | y_min=75.0000 |
| `frame_center_x_750.0` | ✅ PASS | cx=750.0000 |
| `split_tape_center_y_750.0` | ✅ PASS | y=[740.000,760.000] center=750.000 |
| `split_tape_width_20.0` | ✅ PASS | w=20.000 |
| `border_tape_width_20.0` | ✅ PASS | line_perimeter_s h=20.000 |
| `border_on_all_four_edges` | ✅ PASS | S/N/W/E 四个对象都在 |
| `all_normals_up` | ✅ PASS | 所有面法线 +Z（Unity 里 +Y，从上方可见） |
| `all_identity_transforms` | ✅ PASS | 物体变换都是单位矩阵（Unity 里不会有多余旋转/缩放） |
| `unit_scale_1BU_is_1m` | ✅ PASS | scale_length=1.0 length_unit=METERS |
| `all_images_packed_in_blend` | ✅ PASS | 7/7 packed |
| `glb_version_2.0` | ✅ PASS | {'generator': 'Khronos glTF Blender I/O v5.2.41', 'version': '2.0'} |
| `glb_y_is_height` | ✅ PASS | 布垫 Y=0.4mm（面高度），地面 Y=0 → 证明确实 Y-up |
| `glb_forward_is_minus_z` | ✅ PASS | 入口区 glTF z∈[-0.7500, 0.0000]（Blender +y → glTF -z） |
| `glb_size_1.5m_ground6m` | ✅ PASS | 场地+地坪 x=6.0000 z=6.0000 m（地坪 6 m，场地 1.5 m 内含） |
| `glb_frame_near_edge_0.075m` | ✅ PASS | frame z∈[-0.4250,-0.0750] → 近边 0.0750 m |
| `glb_materials_count_5` | ✅ PASS | 5 个材质 |
| `glb_4_materials_textured` | ✅ PASS | ['MAT_floor_tiles', 'MAT_entry_white', 'MAT_pad_blue', 'MAT_pad_red'] |
| `glb_tape_is_flat_basecolor` | ✅ PASS | 胶带用纯 baseColorFactor=[0.10702310502529144, 0.10224173218011856, 0.09305896610021591, 1]（线性，对 92/90/86 sRGB） |
| `glb_textured_basecolor_is_white` | ✅ PASS | 有贴图的材质 baseColorFactor=1（不让贴图被染色） |
| `glb_metallic_zero` | ✅ PASS | metallicFactor 全为 0（布料/胶带/瓷砖都不是金属） |
| `glb_normals_point_up` | ✅ PASS | 14 个网格的法线均值都≈(0, +1, 0)（Unity 里朝上、单面可见） |
| `glb_images_embedded` | ✅ PASS | images=7 全部走 bufferView（内嵌） |
| `fbx_upaxis_Y` | ✅ PASS | UpAxis=1 sign=1（1=Y） |
| `fbx_forward_is_minus_z` | ✅ PASS | 入口区 x span 1.500 m, z∈[-0.7500,0.0000] m → Blender +y(车头) 映射到 FBX 的 -Z |
| `fbx_scale_6m_ground` | ✅ PASS | UnitScaleFactor=100.0 → 1 unit = 1.0 m；包围盒 6.000 × 0.80mm × 6.000 m |
| `fbx_y_is_height` | ✅ PASS | Y 跨度 0.800 mm（高度轴） |
| `fbx_no_model_rotation` | ✅ PASS | 0 个 Model 变换，旋转全 0 |
| `top_split_band_y750` | ✅ PASS | 分界暗带 y∈[740.70,759.30] 中心 750.00 mm（期望 750±1.1） |
| `top_frame_near_edge_75` | ✅ PASS | 起始框近边（暗带外沿）y=75.70 mm（期望 75.0±1.1） |
| `top_frame_350_measured` | ✅ PASS | 像素量得框高 347.81 mm（期望 350） |
| `top_frame_350_wide` | ✅ PASS | 框线外沿 x: 左 575.55 / 右 924.45 → 宽 348.91 mm |
| `top_red_blue_boundary_x750` | ✅ PASS | 红→蓝翻转中点 x=750.00 mm（红止于 739.61，蓝起于 760.39，中间是 20 mm 灰胶带） |
| `top_red_pad_is_red` | ✅ PASS | R-B=60.6 |
| `top_blue_pad_is_blue` | ✅ PASS | B-R=54.4 |
| `cam_entry_far_border_y1490_matches` | ✅ PASS | 实测行 498.0 vs 解析 499.9（差 -1.9 px） |
| `cam_inside_far_border_y1490_matches` | ✅ PASS | 实测行 663.0 vs 解析 665.0（差 -2.0 px） |
| `cam_mid_far_border_y1490_matches` | ✅ PASS | 实测行 443.0 vs 解析 444.0（差 -1.0 px） |
| `cam_mid_split_y750_matches` | ✅ PASS | 实测行 946.5 vs 解析 949.1（差 -2.6 px） |
| `cam_start_far_border_y1490_matches` | ✅ PASS | 实测行 408.5 vs 解析 410.1（差 -1.6 px） |
| `cam_start_split_y750_matches` | ✅ PASS | 实测行 742.5 vs 解析 744.5（差 -2.0 px） |

### 7.1 几何自检怎么做的（四条独立证据链）

**(1) 从保存后的 `field.blend` 重新读顶点**：`verify_field.py` 用 `bpy.ops.wm.open_mainfile` 打开成品文件，逐个网格取 `vertex.co` 算包围盒（不是复用构建脚本里的变量），再断言：
- 起始框四个条状网格的并集包围盒 = x∈[575.000, 925.000], y∈[75.000, 425.000] mm → 宽 350.000、高 350.000、**近边 y = 75.000 mm**
- y=750 分界胶带 = y∈[740.000, 760.000] mm，中心 **750.000 mm**，宽 20.000 mm
- 红区/蓝区的 y 最小值都是 750.000，两块色垫在 y=750 处严格对接（`pad_red_750x750_x0_y750` / `pad_blue_750x750_x750_y750`）

**(2) 从渲染出来的像素反算**：正俯视是正交相机，`ortho_scale=1.75 m`、1600 px → **1.0938 mm/px**，中心对准场地中心 (750,750) mm。于是每个像素的 mm 位置可以直接算出来，再在渲染图上按行/列找暗带（胶带）：

| 量到的暗带（y 中心, mm） | 带宽 (mm) | 应是什么 |
| --- | --- | --- |
| 1489.92 | 19.69 | 场地远端框线（y 1480~1500） |
| 750.00 | 18.60 | 判别区分界胶带（y 740~760） |
| 414.77 | 17.50 | 起始框远边（y 405~425） |
| 85.00 | 18.60 | 起始框近边（y 75~95） |
| 9.53 | 18.60 | 入口边框线（y 0~20） |

- **起始框近边**：起始框近边（暗带外沿）y=75.70 mm（期望 75.0±1.1）（偏差 +0.70 mm ≈ 0.6 px）
- **判别区分界**：分界暗带 y∈[740.70,759.30] 中心 750.00 mm（期望 750±1.1）（偏差 +0.00 mm）
- 这两条都是把渲染图的像素坐标按 `mm/px = 1.75 m / 1600 px = 1.0938` 反算回 mm 得到的，与 (1) 的网格顶点自检完全独立，结论一致。

**(3) 导出文件也有证据**：
- `field.glb` 的 POSITION accessor min/max 直接读出总包围盒 x[-2.2500, 3.7500] Y[0.0000, 0.0008] z[-3.7500, 2.2500] m —— **Y 方向只有 0.80 mm**，说明 Y 是高度轴（Y-up）；场地在 X/Z 上是 1.5 m，地坪 6 m
  布垫的 Y = pad_red: 0.400~0.400 mm / pad_blue: 0.400~0.400 mm / mat_entry: 0.400~0.400 mm，地面 Y=0，> 0 即「朝上」
- `field.fbx` 的二进制里 `GlobalSettings`: UpAxis=1(1=Y), UpAxisSign=1, FrontAxis=2(2=Z), FrontAxisSign=1, UnitScaleFactor=100.0 → **1 文件单位 = 1.0 m**
- `field.fbx` 的 `Vertices` 数组共 56 个顶点，原始包围盒 x[-2.25, 3.75] Y[0.000, 0.001] z[-3.75, 2.25]（就是米）→ 6.000 × 6.000 m，高度方向 0.80 mm
- 入口区在 FBX 顶点里落在 **z∈[-0.7500, 0.0000] m** —— 说明 Blender 的 +y（车头方向）映射到了 FBX 的 **-Z**，和 Unity 的 forward(-Z) 一致

**(4) 车视角**：每个 `camera_view_*.png` 都按针孔公式（h=250 mm、俯角 20°、FOV 65°）解析算出 y=750 分界线和 y=1490（远边框线中心）应该落在哪一行，再在渲染图上找暗带，两者对得上（下表）说明相机参数、场地坐标、渲染三者一致。

| 视图 | 分界(y=750) 解析行 | 实测行 | 差 | 远边框线中心(y=1490) 解析行 | 实测行 | 差 |
| --- | --- | --- | --- | --- | --- | --- |
| `camera_view_start.png` | 744.5 | 742.5 | -2.0 px | 410.1 | 408.5 | -1.6 px |
| `camera_view_mid.png` | 949.1 | 946.5 | -2.6 px | 444.0 | 443.0 | -1.0 px |
| `camera_view_entry.png` | 1531.8 | 画面外 | — | 499.9 | 498.0 | -1.9 px |
| `camera_view_inside.png` | -5882.2 | 画面外 | — | 665.0 | 663.0 | -2.0 px |

> `camera_view_entry.png` 的分界线按解析投影落在第 1533 行（画面只有 1200 行）：车心在 585 mm、车头已越过 750，而离地 250 mm + 俯角 20° 的相机最近只能看到车前约 243 mm 的地面，所以**交界线本身在视野下沿之外**——这是几何上必然的，不是渲染错误，也正好说明这张图确实是「刚越过线」的位置。

> 像素是 1.09 mm（俯视）/ 中心约 0.5 mm（车视角）一个，所以读到 ±1~2 px 的偏差属于亚像素/抗锯齿误差，不是几何误差。

## 8. 文件清单

| 文件 | 大小 |
| --- | --- |
| `README_场地.md` | 18 KB |
| `_files.json` | 676 B |
| `_geom.json` | 6 KB |
| `_selfcheck.json` | 24 KB |
| `_verify.log` | 16 KB |
| `camera_view_entry.png` | 1209 KB |
| `camera_view_inside.png` | 1209 KB |
| `camera_view_mid.png` | 1196 KB |
| `camera_view_start.png` | 1190 KB |
| `field.blend` | 8852 KB |
| `field.fbx` | 72 KB |
| `field.glb` | 8765 KB |
| `field_tex_blue_albedo.png` | 826 KB |
| `field_tex_blue_normal.png` | 2201 KB |
| `field_tex_entry_albedo.png` | 425 KB |
| `field_tex_entry_normal.png` | 1127 KB |
| `field_tex_floor_tiles.png` | 1208 KB |
| `field_tex_red_albedo.png` | 761 KB |
| `field_tex_red_normal.png` | 2201 KB |
| `render_persp.png` | 1944 KB |
| `render_top.png` | 1860 KB |

`_geom.json` 是建模脚本写出的几何/相机/贴图均值快照，`_selfcheck.json` 是`verify_field.py` 的自检结果，`_files.json` 是文件清单。

