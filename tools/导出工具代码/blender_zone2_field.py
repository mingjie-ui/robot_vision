# -*- coding: utf-8 -*-
"""
blender_zone2_field.py —— 区域二场地「几何精确、可直接给 Unity 用」的资产构建
==============================================================================

**新增文件，不修改 tools\\blender_zone2.py 的任何行为。**
场地/色垫尺寸常量、布面材质节点配方（Noise 褶皱 + Voronoi 织纹 + Bump）、
相机针孔模型（水平 FOV 65°）、look-at 构造，全部沿用 blender_zone2.py 的做法。

与 blender_zone2.py 的区别（这是"资产"而不是"数据集"）：
  * 不随机化：位姿、光照、颜色全部固定（可复现）
  * **多出**：起始框线、入口区/判别区分界线单独成对象、地面瓷砖缝、双相机
  * **布面材质烤成贴图**（Cycles bake DIFFUSE/NORMAL → PNG），因此导出的
    GLB/FBX 里没有 Blender 程序化节点，Unity 能直接用
  * 导出 GLB(Y up) + FBX(Y up)，单位米
  * 渲染 6 张：正俯视、45° 透视、4 个"车视角"

用法
----
    blender -b -P tools\\blender_zone2_field.py -- --out D:\\robot_vision\\视觉模型V3.0（增加定位系统）\\field

可选参数
--------
    --out DIR            输出目录（默认 D:\\robot_vision\\视觉模型V3.0（增加定位系统）\\field）
    --samples N          EEVEE 采样（默认 48）
    --tape MM            边框线宽 mm（默认 20，规则未给死，估）
    --frame-line-w MM    起始框线宽 mm（默认 20，估）
    --frame-mode MODE    outer|center|inner —— 350×350 按框线外沿/中心线/内沿解释（默认 outer）
    --mid-divider 0|1    红/蓝之间的竖向接缝（默认 1，非规则明文，来自 blender_zone2.py）
    --bake-res N         布面贴图边长（默认 1024；入口区为 N x N/2）
    --no-render          只建模 + 导出，不渲染
    --no-export          只建模 + 渲染，不导出

位姿库模式（2026-11-25 新增，**默认关闭，不带参数时上面的行为逐字不变**）
--------------------------------------------------------------------------
给 `sim\\virtual_loop.py` 的虚拟闭环提供"车在某个位姿 + 某种光照下，车头相机看到什么"
的真实渲染图。用法二选一：

    # A) 从已建好的 field.blend 直接渲（快，推荐；贴图已内嵌）
    blender -b -P tools\\blender_zone2_field.py -- \\
        --pose-lib D:\\robot_vision\\sim\\pose_lib \\
        --pose-from-blend D:\\robot_vision\\视觉模型V3.0（增加定位系统）\\field\\field.blend

    # B) 从零建模再渲（慢，会重新烘焙贴图；不用 --no-render）
    blender -b -P tools\\blender_zone2_field.py -- \\
        --pose-lib D:\\robot_vision\\sim\\pose_lib --no-export

新增参数
--------
    --pose-lib DIR        位姿库输出目录（空 = 关闭这个模式）
    --pose-from-blend P   先加载这个 .blend 再渲（省掉建模+烘焙）
    --pose-res WxH        渲染分辨率（默认 320x240，= 相机 QVGA 原生）
    --pose-samples N      EEVEE 采样（默认 16；场地位姿库不需要 48）
    --pose-limit N        只渲前 N 张（测速/调试；0 = 全部）
    --pose-grid full|half 网格密度：full = 13×6×5×2 = 780 张；half = 见下
    --pose-overwrite 0|1  已存在的图是否重渲（默认 0 = 跳过，可断点续跑）
    --pose-edge 0|1       是否附带 10 张「越界/回望」补充位姿（默认 1，给 E3 用）
    --pose-extra "x,y,yaw;…"  追加场景精确位姿（可与 --pose-extra-only 1 连用）

**位姿语义（2026-11-25 修正后）**：位姿的 (x, y) 就是**相机位置 = 车头最前缘**；
车体 380(宽)×400(长)×400(高)，车身向车头**后方**延伸 400 mm，即
`脚印 = [x±190] × [y−400, y]`。所以相机在 (x, y, 250)，不加任何偏移。

half 网格（y 砍中间、光照只留 normal，保住端点）：y 取
{100, 300, 500, 750, 1050, 1150}、x 取 {620, 880, 1150}、yaw 全保留、光照 1 套
→ 6×3×5×1 = 90 张 + 10 张越界。实测单张约 1.2 s，800 张全量约 16 分钟，
最终交付用的是 full 网格（y 多给了 1250/1350 两排，专门覆盖"冲过头"的情形，
否则闭环跑到库外会一直用最后一张图 → yest 卡住不涨，那是**仿真假象**不是真实现象）。
"""

import json
import math
import os
import sys
import time

import bpy
import numpy as np
from mathutils import Matrix, Vector

# ------------------------------------------------------------------ 参数
argv = sys.argv
argv = argv[argv.index("--") + 1:] if "--" in argv else []


def arg(name, default, cast=str):
    if name in argv:
        return cast(argv[argv.index(name) + 1])
    return default


def flag(name):
    """无值开关：出现即 True。"""
    return name in argv


OUT = os.path.abspath(arg("--out", r"D:\robot_vision\视觉模型V3.0（增加定位系统）\field"))
SAMPLES = arg("--samples", 48, int)
BAKE_RES = arg("--bake-res", 1024, int)
TEX_DIR = OUT             # 贴图与 .fbx 同目录 → Unity 直接按文件名找到
TEX_PREFIX = "field_tex_"
DO_RENDER = not flag("--no-render")
DO_EXPORT = not flag("--no-export")

# ---- 位姿库模式（新增，默认全关；见文件头）----
POSE_LIB = os.path.abspath(arg("--pose-lib", "", str)) if arg("--pose-lib", "", str) else ""
POSE_FROM_BLEND = (os.path.abspath(arg("--pose-from-blend", "", str))
                   if arg("--pose-from-blend", "", str) else "")
POSE_RES_STR = arg("--pose-res", "320x240", str)
POSE_RES = tuple(int(v) for v in POSE_RES_STR.lower().split("x"))
POSE_SAMPLES = arg("--pose-samples", 16, int)
POSE_LIMIT = arg("--pose-limit", 0, int)
POSE_GRID = arg("--pose-grid", "full", str)
POSE_OVERWRITE = bool(arg("--pose-overwrite", 0, int))
POSE_EDGE_ON = bool(arg("--pose-edge", 1, int))
POSE_PITCH = arg("--pose-pitch", 25.0, float)     # 位姿库用 25°（report.md 推荐值；CAM_PITCH 仍是 20°）
POSE_CAM_H = arg("--pose-cam-h", 250.0, float)    # 相机离地 250 mm
# 追加"场景精确位姿"：--pose-extra "x,y,yaw;x,y,yaw"；--pose-extra-only 1 = 只渲这些
POSE_EXTRA_STR = arg("--pose-extra", "", str)
POSE_EXTRA_ONLY = bool(arg("--pose-extra-only", 0, int))
POSE_RING_ON = bool(arg("--pose-ring", 1, int))

# ---------------------------------------------------------------- 场地（规则 V1.3 图，单位 mm）
FIELD = 1500.0            # 总场地边长            —— 规则给死
SPLIT_Y = 750.0           # 入口区/判别区分界 y    —— 规则给死
PAD_W = 750.0             # 每块色垫边长          —— 规则给死
ENTRY_H = SPLIT_Y         # 入口区深度 = 750      —— 规则给死
FRAME = 350.0             # 起始框边长            —— 规则给死
FRAME_GAP = 75.0          # 起始框近边到入口边    —— 规则给死

# ---- 以下不是规则给死的，见 README 的「估算参数」
TAPE = arg("--tape", 20.0, float)              # 边框线宽 mm（估）
FRAME_LINE_W = arg("--frame-line-w", 20.0, float)  # 起始框线宽 mm（估）
FRAME_MODE = arg("--frame-mode", "outer")     # 350×350 的解释方式（估）
MID_DIVIDER = arg("--mid-divider", 1, int)     # 红蓝之间那道竖缝（blender_zone2.py 有）

GROUND_MM = 6000.0        # 场外水泥/瓷砖地，边长（估）
TILE_MM = 600.0           # 地砖尺寸（估）
GROUT_MM = 3.0            # 砖缝宽（估）

Z_GROUND = 0.0            # 地砖面
Z_MAT = 0.4               # 布垫面（比地砖高 0.4 mm，避免共面）
Z_LINE = 0.8              # 胶带/框线面

# ---------------------------------------------------------------- 实测颜色（sRGB 0~255）
BLUE_RGB = (169, 203, 229)      # 实测
RED_RGB = (244, 180, 180)       # 实测
WHITE_RGB = (232, 230, 224)     # 来自 blender_zone2.py（未重新实测，估）
FLOOR_RGB = (198.0, 194.0, 188.3)   # 实测约束只有 B-R = -9.7；R/G 为估
TAPE_RGB = (92, 90, 86)         # 深灰胶带，来自 blender_zone2.py（估）

# ---------------------------------------------------------------- 相机 / 渲染
FOV_H = 65.0              # 水平 FOV（OV3660），规则要求
CAM_H = 250.0             # 离地高度 mm
CAM_PITCH = 20.0          # 俯角 °
BODY = FRAME              # 车体尺寸 350×350（= 起始框，估）
BODY_HALF = BODY / 2.0

RES_TOP = (1600, 1600)
RES_PERSP = (1920, 1440)
RES_CAM = (1600, 1200)
ORTHO_SCALE = 1.75        # 正俯视覆盖 1.75 m（场 1.5 m + 边距）

MM = 0.001
T0 = time.time()


def log(msg):
    print(f"[field] {msg}  (+{time.time() - T0:5.1f}s)", flush=True)


# ================================================================== 位姿库（模式）
# 这段只在 --pose-lib 非空时被调用；不带该参数时本文件的行为与之前**逐字相同**。
#
# ★ 位姿语义（2026-11-25 修正）：位姿的 (x, y) **就是相机在世界里的位置**，
#   也就是车头最前缘。车体 380(宽)×400(长)×400(高)，车身向车头后方延伸 400 mm：
#       车身脚印 = [x±190] × [y−400, y]   （yaw=0 时）
#   所以渲染时相机放在 (x, y, 250)，**不再加"车心→车头"的偏移**。
POSE_Y_MM = [100.0, 200.0, 300.0, 400.0, 500.0, 600.0, 750.0, 900.0,
             1050.0, 1100.0, 1150.0, 1250.0, 1350.0]
POSE_X_MM = [620.0, 750.0, 880.0, 1010.0, 1150.0, 1300.0]
POSE_YAW_DEG = [-20.0, -10.0, 0.0, 10.0, 20.0]
POSE_LIGHTS = ("normal", "warm")
# 「越界 / 回望」补充位姿：给 E3（蓝红都看不到）等突发用例，**不在**主网格里
POSE_EDGE = [
    (750.0, 400.0, 180.0), (300.0, 400.0, 180.0), (1200.0, 400.0, 180.0),
    (750.0, 200.0, 180.0), (750.0, 1100.0, 180.0), (400.0, 1100.0, 180.0),
    (1000.0, 1100.0, 180.0), (750.0, -300.0, 180.0), (1800.0, 750.0, 0.0),
    (750.0, 1800.0, 0.0),
]
# 「大转角环」：主网格的 yaw 只有 ±20°，但状态机做 REDFIX(+45°)/BLINDFIX(−45°)
# 时会转到 ±30°…±135°。没有这一圈，闭环跑到 ±25° 以外就只能拿到"最接近的 +20° 图"
# → 检测冻结在同一个 e 上 → 一路转到底 / 一路开出场外（实测过：E3 开到 x=2392）。
# 所以补一圈粗网格的大转角位姿（只渲 normal，warm 用最近邻回退）。
RING_YAW = [-135.0, -90.0, -60.0, -45.0, -30.0, 30.0, 45.0, 60.0, 90.0, 135.0]
RING_X = [620.0, 880.0, 1150.0]
RING_Y = [100.0, 300.0, 500.0, 750.0, 1100.0, 1350.0]
# 3000 K 暖光（黑体色的 sRGB 近似）+ 曝光 −1.5 档
WARM_LIGHT_RGB = (1.0, 0.72, 0.45)
WARM_WORLD_RGB = (0.62, 0.52, 0.40)
WARM_EXPOSURE = -1.5
POSE_SRC = ""
CAM_OFFSET_BODY = 20.0     # 相机在车头前沿：车长 40 / 2（与 sim\geometry.py 的 CAM_OFFSET 一致）


def pose_key(x, y, yaw, light):
    return f"x{int(round(x)):04d}_y{int(round(y)):04d}_yaw{int(round(yaw)):+03d}_{light}"


def _pose_list():
    ys = list(POSE_Y_MM)
    xs = list(POSE_X_MM)
    yaws = list(POSE_YAW_DEG)
    lights = list(POSE_LIGHTS)
    if POSE_GRID == "half":            # 降采样：y 砍中间、x 砍一半、光照只留 normal
        ys = [100.0, 300.0, 500.0, 750.0, 1050.0, 1150.0]
        xs = [620.0, 880.0, 1150.0]
        lights = ["normal"]
    out = [(x, y, yaw, lt) for lt in lights for y in ys for x in xs for yaw in yaws]
    if POSE_EDGE_ON:
        for (x, y, yaw) in POSE_EDGE:
            for lt in lights:
                out.append((x, y, yaw, lt))
    if POSE_RING_ON:
        for (x, y, yaw) in ((x, y, yaw) for y in RING_Y for x in RING_X for yaw in RING_YAW):
            out.append((x, y, yaw, "normal"))
    extra = []
    if POSE_EXTRA_STR:
        for chunk in POSE_EXTRA_STR.split(";"):
            chunk = chunk.strip()
            if not chunk:
                continue
            x, y, yaw = (float(v) for v in chunk.split(","))
            extra.append((x, y, yaw))
    if extra:
        if POSE_EXTRA_ONLY:
            out = [(x, y, yaw, lt) for lt in POSE_LIGHTS for (x, y, yaw) in extra]
        else:
            out += [(x, y, yaw, lt) for lt in POSE_LIGHTS for (x, y, yaw) in extra]
    return out


def _pose_look_euler(loc, target):
    """与文件里 look_at() 同一套构造：-Z 指向前方，+Y 向上。"""
    loc = Vector(loc)
    fwd = (Vector(target) - loc).normalized()
    right = fwd.cross(Vector((0.0, 0.0, 1.0))).normalized()
    up = right.cross(fwd).normalized()
    m = Matrix.Identity(3)
    for i in range(3):
        m[i][0] = right[i]
        m[i][1] = up[i]
        m[i][2] = (-fwd)[i]
    return m.to_euler()


def _pose_camera(scene):
    cd = bpy.data.cameras.new("cam_pose")
    cd.sensor_fit = "HORIZONTAL"
    cd.sensor_width = 36.0
    cd.clip_start = 0.01
    cd.clip_end = 60.0
    cd.lens = (cd.sensor_width / 2.0) / math.tan(math.radians(FOV_H) / 2.0)
    ob = bpy.data.objects.new("cam_pose", cd)
    scene.collection.objects.link(ob)
    return ob


def _place_pose_cam(cam, x_mm, y_mm, yaw_deg, pitch_deg, h_mm):
    """相机 **就放在 (x, y)**（= 车头最前缘），离地 h、俯角 pitch、车头偏航 yaw。"""
    a = math.radians(yaw_deg)
    p = math.radians(pitch_deg)
    loc = Vector((x_mm * MM, y_mm * MM, h_mm * MM))
    fwd = Vector((math.sin(a) * math.cos(p), math.cos(a) * math.cos(p), -math.sin(p)))
    cam.location = loc
    cam.rotation_euler = _pose_look_euler(loc, loc + fwd)
    bpy.context.view_layer.update()


def _light_baseline():
    base = {}
    for o in bpy.data.objects:
        if o.type == "LIGHT":
            base[o.name] = dict(color=tuple(o.data.color), energy=float(o.data.energy))
    return base


def _apply_light(scene, mode, baseline):
    for o in bpy.data.objects:
        if o.type != "LIGHT":
            continue
        b = baseline.get(o.name)
        if mode == "normal":
            if b:
                o.data.color = b["color"]
                o.data.energy = b["energy"]
        else:                                  # warm：3000 K + 曝光 −1.5
            o.data.color = WARM_LIGHT_RGB
    if scene.world and scene.world.use_nodes:
        bg = scene.world.node_tree.nodes.get("Background")
        if bg:
            if mode == "normal":
                bg.inputs["Color"].default_value = (0.55, 0.56, 0.60, 1.0)
            else:
                bg.inputs["Color"].default_value = WARM_WORLD_RGB + (1.0,)
            bg.inputs["Strength"].default_value = 0.15
    scene.view_settings.exposure = 0.0 if mode == "normal" else WARM_EXPOSURE


def render_pose_library(out_dir, blend_path=""):
    """渲一整库位姿图 + 写 index.json。返回 index 字典。"""
    global POSE_SRC
    t_all = time.time()
    if blend_path:
        log(f"pose-lib: 加载 {blend_path}")
        bpy.ops.wm.open_mainfile(filepath=blend_path)
        POSE_SRC = blend_path
    else:
        POSE_SRC = "built-in-scene (本脚本自己建的场景)"
    scene = bpy.context.scene
    scene.render.engine = "BLENDER_EEVEE"
    scene.render.resolution_x, scene.render.resolution_y = POSE_RES
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGB"
    scene.render.image_settings.color_depth = "8"
    scene.render.image_settings.compression = 90
    scene.render.film_transparent = False
    scene.render.use_persistent_data = True
    scene.view_settings.view_transform = "Standard"
    scene.view_settings.look = "None"
    scene.view_settings.gamma = 1.0
    for attr, val in (("taa_render_samples", POSE_SAMPLES), ("use_shadows", True),
                      ("use_raytracing", False)):
        try:
            setattr(scene.eevee, attr, val)
        except Exception:
            pass

    os.makedirs(out_dir, exist_ok=True)
    cam = _pose_camera(scene)
    scene.camera = cam
    baseline = _light_baseline()
    poses = _pose_list()
    if POSE_LIMIT > 0:
        poses = poses[:POSE_LIMIT]
    log(f"pose-lib: {len(poses)} 张  {POSE_RES[0]}x{POSE_RES[1]}  samples={POSE_SAMPLES}  "
        f"pitch={POSE_PITCH}° h={POSE_CAM_H}mm → {out_dir}")

    idx = {"meta": {"created": time.strftime("%Y-%m-%d %H:%M:%S"),
                    "blend": POSE_SRC,
                    "pitch_deg": POSE_PITCH, "cam_h_mm": POSE_CAM_H, "fov_h_deg": FOV_H,
                    "pose_semantic": "camera at (x,y,z=cam_h); car 380x400x400 extends "
                                     "400mm BEHIND (y-400..y) along heading",
                    "car_w_mm": 380.0, "car_l_mm": 400.0, "car_h_mm": 400.0,
                    "img_w": POSE_RES[0], "img_h": POSE_RES[1],
                    "samples": POSE_SAMPLES, "grid": POSE_GRID,
                    "grid_x": POSE_X_MM, "grid_y": POSE_Y_MM, "grid_yaw": POSE_YAW_DEG,
                    "lights": {lt: ({'exposure': 0.0, 'light_rgb': 'asset default'}
                                    if lt == "normal" else
                                    {'exposure': WARM_EXPOSURE,
                                     'light_rgb': list(WARM_LIGHT_RGB)})
                               for lt in POSE_LIGHTS},
                    "n_poses": len(poses)},
           "poses": {}}

    n_done = n_skip = 0
    t_mode = time.time()
    cur_mode = None
    for (x, y, yaw, light) in poses:
        if light != cur_mode:
            _apply_light(scene, light, baseline)
            cur_mode = light
            log(f"pose-lib: 光照切到 {light}")
        key = pose_key(x, y, yaw, light)
        fn = os.path.join(out_dir, key + ".png")
        _place_pose_cam(cam, x, y, yaw, POSE_PITCH, POSE_CAM_H)
        if os.path.exists(fn) and not POSE_OVERWRITE:
            n_skip += 1
        else:
            scene.render.filepath = fn
            t0 = time.time()
            bpy.ops.render.render(write_still=True)
            n_done += 1
            if n_done <= 3 or n_done % 25 == 0:
                el = time.time() - t_mode
                per = el / max(1, n_done)
                log(f"pose-lib: {n_done}/{len(poses)}  {os.path.basename(fn)}  "
                    f"{time.time() - t0:.2f}s  均 {per:.2f}s  剩 {per * (len(poses) - n_done - n_skip) / 60:.1f} min")
        idx["poses"][key] = {"x": x, "y": y, "yaw": yaw, "light": light,
                             "file": os.path.basename(fn)}
    idx["meta"]["n_rendered"] = n_done
    idx["meta"]["n_skipped"] = n_skip
    idx["meta"]["render_seconds"] = round(time.time() - t_mode, 1)
    idx["meta"]["total_seconds"] = round(time.time() - t_all, 1)
    # 多次追加渲染时保留旧条目（index.json 只增不减）
    idx_path = os.path.join(out_dir, "index.json")
    if os.path.exists(idx_path):
        try:
            with open(idx_path, "r", encoding="utf-8") as fh:
                old = json.load(fh)
            for k, v in old.get("poses", {}).items():
                idx["poses"].setdefault(k, v)
            om = old.get("meta", {})
            if om.get("created"):
                idx["meta"]["created"] = om["created"]
            idx["meta"]["n_poses"] = len(idx["poses"])
            idx["meta"]["appended"] = True
        except Exception as e:
            log(f"pose-lib: 旧 index.json 读不了（{e}），按新的写")
    with open(idx_path, "w", encoding="utf-8") as fh:
        json.dump(idx, fh, ensure_ascii=False, indent=1)
    log(f"pose-lib: 完成 {n_done} 张新渲 / {n_skip} 张已存在  "
        f"{time.time() - t_mode:.0f}s  → index.json")
    return idx


if POSE_LIB and POSE_FROM_BLEND:
    # A) 从已建好的 .blend 直接渲位姿库：不建模、不烘焙、不导出、不覆盖 field.blend
    render_pose_library(POSE_LIB, POSE_FROM_BLEND)
    # ⚠ bpy.ops.wm.quit_blender() 在 -b 下不会真的退出（实测会把后面整段建场+导出跑完，
    #   把 field.blend/README 覆盖掉）。这里必须硬退：先 flush，再 os._exit(0)。
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(0)



# ---------------------------------------------------------------- 颜色工具
def srgb_to_linear(c255):
    out = []
    for v in c255:
        v = float(v) / 255.0
        out.append(v / 12.92 if v <= 0.04045 else ((v + 0.055) / 1.055) ** 2.4)
    return out


def np_srgb_to_linear(x):
    x = np.asarray(x, dtype=np.float64)
    return np.where(x <= 0.04045, x / 12.92, ((x + 0.055) / 1.055) ** 2.4)


def np_linear_to_srgb(x):
    x = np.clip(np.asarray(x, dtype=np.float64), 0.0, 1.0)
    return np.where(x <= 0.0031308, x * 12.92, 1.055 * np.power(x, 1.0 / 2.4) - 0.055)


# ---------------------------------------------------------------- 场景初始化
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.context.preferences.filepaths.save_version = 0      # 不生成 field.blend1 备份
scene = bpy.context.scene
scene.unit_settings.system = "METRIC"
scene.unit_settings.length_unit = "METERS"
scene.unit_settings.scale_length = 1.0        # 1 BU = 1 m  →  1500 mm = 1.5 BU

scene.render.engine = "BLENDER_EEVEE"
scene.render.resolution_percentage = 100
scene.render.image_settings.file_format = "PNG"
scene.render.image_settings.color_mode = "RGB"
scene.render.image_settings.color_depth = "8"
scene.render.image_settings.compression = 100
scene.render.film_transparent = False
scene.render.use_persistent_data = True
scene.view_settings.view_transform = "Standard"   # 不做 filmic，颜色可比对
scene.view_settings.look = "None"
scene.view_settings.exposure = 0.0
scene.view_settings.gamma = 1.0

for attr, val in (("taa_render_samples", SAMPLES), ("use_shadows", True),
                  ("use_raytracing", False), ("shadow_ray_count", 2),
                  ("shadow_step_count", 6)):
    try:
        setattr(scene.eevee, attr, val)
    except Exception:
        pass
try:
    scene.eevee.use_fast_gi = True
    scene.eevee.fast_gi_distance = 0.35
    scene.eevee.fast_gi_quality = 0.5
except Exception:
    pass

os.makedirs(OUT, exist_ok=True)
os.makedirs(TEX_DIR, exist_ok=True)
log(f"engine={scene.render.engine} samples={SAMPLES} out={OUT}")


# ------------------------------------------------------------------ 图像工具
def make_image(name, w, h, colorspace="sRGB"):
    img = bpy.data.images.new(name, int(w), int(h), alpha=False, float_buffer=False)
    img.colorspace_settings.name = colorspace
    img.generated_color = (0, 0, 0, 1)
    return img


def img_to_np(img):
    w, h = img.size
    buf = np.empty(w * h * 4, dtype=np.float32)
    img.pixels.foreach_get(buf)
    return buf.reshape(h * w, 4).astype(np.float64)


def np_to_img(img, px):
    px = np.clip(px, 0.0, 1.0).astype(np.float32)
    img.pixels.foreach_set(px.ravel())


def save_image(img, filename):
    if filename.startswith("tex_"):
        filename = filename[4:]
    path = os.path.join(TEX_DIR, TEX_PREFIX + filename)
    img.filepath_raw = path
    img.file_format = "PNG"
    img.save()
    img.pack()
    log(f"tex {os.path.basename(path)}  {img.size[0]}x{img.size[1]}  "
        f"{os.path.getsize(path) / 1024:.0f} KB")
    return path


# ------------------------------------------------------------------ 材质：布面（复用 zone2 节点配方）
def new_mat(name):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    return mat, mat.node_tree


def set_in(bsdf, names, value):
    for nm in names:
        if nm in bsdf.inputs:
            try:
                bsdf.inputs[nm].default_value = value
                return True
            except Exception:
                pass
    return False


def cloth_procedural(mat, rgb255, weave_mm=3.0, wrinkle_mm=22.0):
    """blender_zone2.py 的 ClothMat 配方（去掉随机：k0/k1 固定，均值≈1.0）。

    TexCoord(Object) → Noise(褶皱) → ColorRamp → Base Color
    TexCoord(Object) → Voronoi(织纹) → Bump → Bump(褶皱) → Normal
    """
    nt = mat.node_tree
    for n in list(nt.nodes):
        nt.nodes.remove(n)
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])

    tex = nt.nodes.new("ShaderNodeTexCoord")
    nz = nt.nodes.new("ShaderNodeTexNoise")
    nz.inputs["Scale"].default_value = 1.0 / (wrinkle_mm * MM)
    nz.inputs["Detail"].default_value = 6.0
    nz.inputs["Roughness"].default_value = 0.65
    if "Distortion" in nz.inputs:
        nz.inputs["Distortion"].default_value = 0.6
    nt.links.new(tex.outputs["Object"], nz.inputs["Vector"])

    ramp = nt.nodes.new("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].position = 0.30
    ramp.color_ramp.elements[1].position = 0.72
    lin = srgb_to_linear(rgb255)
    k0, k1 = 0.93, 1.07                       # 线性域的明暗摆动，均值≈1.0，不会溢出 1.0
    ramp.color_ramp.elements[0].color = (lin[0] * k0, lin[1] * k0, lin[2] * k0, 1.0)
    ramp.color_ramp.elements[1].color = (min(1.0, lin[0] * k1), min(1.0, lin[1] * k1),
                                         min(1.0, lin[2] * k1), 1.0)
    nt.links.new(nz.outputs["Fac"], ramp.inputs["Fac"])
    nt.links.new(ramp.outputs["Color"], bsdf.inputs["Base Color"])

    vo = nt.nodes.new("ShaderNodeTexVoronoi")
    vo.feature = "F1"
    vo.inputs["Scale"].default_value = 1.0 / (weave_mm * MM)
    if "Randomness" in vo.inputs:
        vo.inputs["Randomness"].default_value = 0.9
    nt.links.new(tex.outputs["Object"], vo.inputs["Vector"])

    b1 = nt.nodes.new("ShaderNodeBump")
    b1.inputs["Distance"].default_value = 0.0012
    b1.inputs["Strength"].default_value = 0.45
    nt.links.new(vo.outputs["Distance"], b1.inputs["Height"])
    b2 = nt.nodes.new("ShaderNodeBump")
    b2.inputs["Distance"].default_value = 0.004
    b2.inputs["Strength"].default_value = 0.30
    nt.links.new(nz.outputs["Fac"], b2.inputs["Height"])
    nt.links.new(b1.outputs["Normal"], b2.inputs["Normal"])
    nt.links.new(b2.outputs["Normal"], bsdf.inputs["Normal"])

    set_in(bsdf, ["Metallic"], 0.0)
    set_in(bsdf, ["Roughness"], 0.88)
    set_in(bsdf, ["Specular IOR Level", "Specular"], 0.25)
    return bsdf


def cloth_baked(mat, albedo_img, normal_img, rough=0.88):
    """导出用：烤好的贴图 → Principled。没有任何程序化节点。"""
    nt = mat.node_tree
    for n in list(nt.nodes):
        nt.nodes.remove(n)
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])

    t = nt.nodes.new("ShaderNodeTexImage")
    t.image = albedo_img
    t.interpolation = "Linear"
    t.location = (-500, 250)
    nt.links.new(t.outputs["Color"], bsdf.inputs["Base Color"])

    tn = nt.nodes.new("ShaderNodeTexImage")
    tn.image = normal_img
    tn.interpolation = "Linear"
    tn.location = (-500, -200)
    nm = nt.nodes.new("ShaderNodeNormalMap")
    nm.location = (-250, -200)
    nm.inputs["Strength"].default_value = 1.0
    nt.links.new(tn.outputs["Color"], nm.inputs["Color"])
    nt.links.new(nm.outputs["Normal"], bsdf.inputs["Normal"])

    set_in(bsdf, ["Metallic"], 0.0)
    set_in(bsdf, ["Roughness"], rough)
    set_in(bsdf, ["Specular IOR Level", "Specular"], 0.25)
    return (t, tn)


# ------------------------------------------------------------------ 几何
MESH_LAYER = scene.collection


def add_quad(name, x0, x1, y0, y1, z, mat, uv_span=None):
    """轴对齐矩形，法线 +Z，UV 0~1（或 uv_span=mm 时按 x/span,y/span 平铺）。"""
    verts = [(x0 * MM, y0 * MM, z * MM), (x1 * MM, y0 * MM, z * MM),
             (x1 * MM, y1 * MM, z * MM), (x0 * MM, y1 * MM, z * MM)]
    me = bpy.data.meshes.new(name)
    me.from_pydata(verts, [], [(0, 1, 2, 3)])
    me.update()
    uvl = me.uv_layers.new(name="UVMap")
    for li, loop in enumerate(me.loops):
        vx, vy = verts[loop.vertex_index][0], verts[loop.vertex_index][1]
        if uv_span:
            uvl.data[li].uv = (vx / (uv_span * MM), vy / (uv_span * MM))
        else:
            uvl.data[li].uv = ((vx - x0 * MM) / ((x1 - x0) * MM),
                               (vy - y0 * MM) / ((y1 - y0) * MM))
    ob = bpy.data.objects.new(name, me)
    MESH_LAYER.objects.link(ob)
    ob.data.materials.append(mat)
    for p in me.polygons:
        p.use_smooth = False
    return ob


# ---- 布面材质（先程序化，烤完再换成贴图）
mat_entry, _ = new_mat("MAT_entry_white")
mat_red, _ = new_mat("MAT_pad_red")
mat_blue, _ = new_mat("MAT_pad_blue")
cloth_procedural(mat_entry, WHITE_RGB, weave_mm=3.0, wrinkle_mm=26.0)
cloth_procedural(mat_red, RED_RGB, weave_mm=3.0, wrinkle_mm=22.0)
cloth_procedural(mat_blue, BLUE_RGB, weave_mm=3.0, wrinkle_mm=22.0)

# ---- 地面地砖贴图：numpy 直接生成，2×2 块砖平铺（1200 mm 一个 tile，无缝）
def build_floor_texture(res=1024, span_mm=2 * TILE_MM):
    """返回 (img, sRGB 均值 0~255)。砖缝位置按世界 mm 对齐，UV 用 x/span 平铺。"""
    yy, xx = np.mgrid[0:res, 0:res].astype(np.float64)
    mmx = (xx + 0.5) / res * span_mm
    mmy = (yy + 0.5) / res * span_mm
    px_mm = span_mm / res

    base = np_srgb_to_linear(np.array(FLOOR_RGB) / 255.0)
    tex = np.ones((res, res, 3), dtype=np.float64) * base[None, None, :]

    # 每块砖 ±1.5% 亮度起伏（确定性，2×2 砖，可平铺）
    shade = np.array([[1.00, 0.985], [0.975, 1.01]])
    ix = np.clip((mmx // TILE_MM).astype(int) % 2, 0, 1)
    iy = np.clip((mmy // TILE_MM).astype(int) % 2, 0, 1)
    mul = shade[iy, ix]
    tex *= mul[..., None]

    # 细颗粒（瓷砖釉面的轻微斑驳），幅度很小
    rng = np.random.default_rng(20240513)
    grain = rng.normal(0.0, 0.012, (res, res, 1))
    g = np.clip(1.0 + grain, 0.9, 1.1)
    tex *= g

    # 砖缝：到最近砖缝中心线的距离，按 px 宽度做抗锯齿
    def grout_mask(coord):
        d = np.abs(((coord + GROUT_MM * 0.5) % TILE_MM) - GROUT_MM * 0.5)
        w = max(GROUT_MM, px_mm)            # 至少 1 px 宽，否则会碎成点
        return np.clip((w * 0.5 + px_mm * 0.5 - d) / px_mm, 0.0, 1.0)

    gm = np.maximum(grout_mask(mmx), grout_mask(mmy))
    grout_lin = np_srgb_to_linear(np.array([150.0, 146.0, 140.0]) / 255.0)
    tex = tex * (1.0 - gm[..., None] * 0.85) + grout_lin[None, None, :] * gm[..., None] * 0.85

    img = make_image("TEX_floor_tiles", res, res, "sRGB")
    px = np.empty((res * res, 4), dtype=np.float64)
    px[:, :3] = tex.reshape(-1, 3)
    px[:, 3] = 1.0
    np_to_img(img, px)
    return img


# ---- 地面
floor_img = build_floor_texture(1024)
mat_floor, nt_floor = new_mat("MAT_floor_tiles")
nt_floor.nodes.clear()
o = nt_floor.nodes.new("ShaderNodeOutputMaterial")
b = nt_floor.nodes.new("ShaderNodeBsdfPrincipled")
ti = nt_floor.nodes.new("ShaderNodeTexImage")
ti.image = floor_img
ti.extension = "REPEAT"
nt_floor.links.new(ti.outputs["Color"], b.inputs["Base Color"])
nt_floor.links.new(b.outputs["BSDF"], o.inputs["Surface"])
set_in(b, ["Metallic"], 0.0)
set_in(b, ["Roughness"], 0.42)
set_in(b, ["Specular IOR Level", "Specular"], 0.35)

# 地面：中心在场地中心，边长 GROUND_MM；UV 按 2*TILE_MM 平铺
gc = FIELD / 2.0
ob_floor = add_quad("ground_tiles", gc - GROUND_MM / 2, gc + GROUND_MM / 2,
                    gc - GROUND_MM / 2, gc + GROUND_MM / 2, Z_GROUND,
                    mat_floor, uv_span=2 * TILE_MM)

# ---- 入口区 / 两块色垫
ob_entry = add_quad("mat_entry", 0.0, FIELD, 0.0, ENTRY_H, Z_MAT, mat_entry)
ob_red = add_quad("pad_red", 0.0, PAD_W, SPLIT_Y, FIELD, Z_MAT, mat_red)
ob_blue = add_quad("pad_blue", PAD_W, FIELD, SPLIT_Y, FIELD, Z_MAT, mat_blue)

# ---- 胶带 / 边框线（矩形互不重叠，避免共面 z-fighting）
mat_tape, _ = new_mat("MAT_tape")
nt = mat_tape.node_tree
for n in list(nt.nodes):
    nt.nodes.remove(n)
o = nt.nodes.new("ShaderNodeOutputMaterial")
b = nt.nodes.new("ShaderNodeBsdfPrincipled")
nt.links.new(b.outputs["BSDF"], o.inputs["Surface"])
set_in(b, ["Base Color"], tuple(srgb_to_linear(TAPE_RGB)) + (1.0,))
set_in(b, ["Metallic"], 0.0)
set_in(b, ["Roughness"], 0.72)
set_in(b, ["Specular IOR Level", "Specular"], 0.3)

LINES = [
    # name,               x0,            x1,            y0,            y1
    ("line_perimeter_s",  0.0,           FIELD,         0.0,           TAPE),
    ("line_perimeter_n",  0.0,           FIELD,         FIELD - TAPE,  FIELD),
    ("line_perimeter_w",  0.0,           TAPE,          TAPE,          FIELD - TAPE),
    ("line_perimeter_e",  FIELD - TAPE,  FIELD,         TAPE,          FIELD - TAPE),
    ("line_split_y750",   TAPE,          FIELD - TAPE,  SPLIT_Y - TAPE / 2, SPLIT_Y + TAPE / 2),
]
if MID_DIVIDER:
    LINES.append(("line_mid_x750", PAD_W - TAPE / 2, PAD_W + TAPE / 2,
                  SPLIT_Y + TAPE / 2, FIELD - TAPE))

# ---- 起始框（350×350，横向居中 x 575~925，近边距入口边 75）
fx0 = -FRAME / 2.0
fx1 = FRAME / 2.0
fy0 = FRAME_GAP
fy1 = FRAME_GAP + FRAME
if FRAME_MODE == "outer":          # 350×350 = 框线外沿
    sx0, sx1, sy0, sy1 = fx0, fx1, fy0, fy1
elif FRAME_MODE == "inner":        # 350×350 = 框线内沿
    sx0, sx1 = fx0 - FRAME_LINE_W, fx1 + FRAME_LINE_W
    sy0, sy1 = fy0 - FRAME_LINE_W, fy1 + FRAME_LINE_W
else:                              # center：350×350 = 框线中心线
    sx0, sx1 = fx0 - FRAME_LINE_W / 2, fx1 + FRAME_LINE_W / 2
    sy0, sy1 = fy0 - FRAME_LINE_W / 2, fy1 + FRAME_LINE_W / 2
cx = FIELD / 2.0
FRAME_RECTS = [
    ("frame_start_s", cx + sx0, cx + sx1, sy0, sy0 + FRAME_LINE_W),
    ("frame_start_n", cx + sx0, cx + sx1, sy1 - FRAME_LINE_W, sy1),
    ("frame_start_w", cx + sx0, cx + sx0 + FRAME_LINE_W, sy0 + FRAME_LINE_W, sy1 - FRAME_LINE_W),
    ("frame_start_e", cx + sx1 - FRAME_LINE_W, cx + sx1, sy0 + FRAME_LINE_W, sy1 - FRAME_LINE_W),
]

ob_lines = [add_quad(n, x0, x1, y0, y1, Z_LINE, mat_tape) for (n, x0, x1, y0, y1) in LINES]
ob_frames = [add_quad(n, x0, x1, y0, y1, Z_LINE, mat_tape) for (n, x0, x1, y0, y1) in FRAME_RECTS]
log(f"geometry: 3 surfaces + {len(ob_lines)} border lines + {len(ob_frames)} start-frame bars")


# ------------------------------------------------------------------ 烤贴图
def bake_pair(ob, mat, albedo_rgb255, res_x, res_y, tag):
    """把布面材质烤成 albedo(sRGB) + normal(tangent) 两张图，并把均值校正到实测色。"""
    img_a = make_image(f"TEX_{tag}_albedo", res_x, res_y, "sRGB")
    img_n = make_image(f"TEX_{tag}_normal", res_x, res_y, "Non-Color")

    nt = mat.node_tree
    node_a = nt.nodes.new("ShaderNodeTexImage")
    node_a.image = img_a
    node_n = nt.nodes.new("ShaderNodeTexImage")
    node_n.image = img_n

    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.samples = 1
    scene.cycles.use_denoising = False
    scene.cycles.use_adaptive_sampling = False

    bpy.ops.object.select_all(action="DESELECT")
    ob.select_set(True)
    bpy.context.view_layer.objects.active = ob

    nt.nodes.active = node_a
    img_a.generated_color = (0, 0, 0, 1)
    t0 = time.time()
    bpy.ops.object.bake(type="DIFFUSE", pass_filter={"COLOR"}, use_clear=True, margin=6)
    ta = time.time() - t0

    nt.nodes.active = node_n
    img_n.generated_color = (0.5, 0.5, 1.0, 1.0)
    t0 = time.time()
    bpy.ops.object.bake(type="NORMAL", normal_space="TANGENT", use_clear=True, margin=6)
    tn_ = time.time() - t0
    log(f"bake {tag}: albedo {ta:.1f}s normal {tn_:.1f}s")

    nt.nodes.remove(node_a)
    nt.nodes.remove(node_n)

    # 均值校正：让 sRGB 均值 == 实测值（迭代，因为 sRGB 是非线性的）
    px = img_to_np(img_a)[:, :3]
    tgt = np.array(albedo_rgb255, dtype=np.float64) / 255.0
    for _ in range(14):
        mean_s = np_linear_to_srgb(px).mean(axis=0)
        px = np.clip(px * (tgt / np.maximum(mean_s, 1e-6)), 0.0, 1.0)
    srgb = np_linear_to_srgb(px)
    mean255 = srgb.mean(axis=0) * 255.0
    pmin = srgb.min(axis=0) * 255.0
    pmax = srgb.max(axis=0) * 255.0
    out = np.empty((res_x * res_y, 4))
    out[:, :3] = px
    out[:, 3] = 1.0
    np_to_img(img_a, out)
    log(f"bake {tag} albedo mean(sRGB) = "
        f"({mean255[0]:.2f}, {mean255[1]:.2f}, {mean255[2]:.2f})  "
        f"target=({albedo_rgb255[0]}, {albedo_rgb255[1]}, {albedo_rgb255[2]})  "
        f"range=[{pmin.min():.0f},{pmax.max():.0f}]")
    return img_a, img_n, [round(float(v), 2) for v in mean255]


BAKE = {}
BAKE["entry"] = bake_pair(ob_entry, mat_entry, WHITE_RGB, BAKE_RES, BAKE_RES // 2, "entry")
BAKE["red"] = bake_pair(ob_red, mat_red, RED_RGB, BAKE_RES, BAKE_RES, "pad_red")
BAKE["blue"] = bake_pair(ob_blue, mat_blue, BLUE_RGB, BAKE_RES, BAKE_RES, "pad_blue")

cloth_baked(mat_entry, BAKE["entry"][0], BAKE["entry"][1], 0.90)
cloth_baked(mat_red, BAKE["red"][0], BAKE["red"][1], 0.88)
cloth_baked(mat_blue, BAKE["blue"][0], BAKE["blue"][1], 0.88)

TEX_FILES = {}
TEX_FILES["floor_tiles"] = save_image(floor_img, "tex_floor_tiles.png")
for tag in ("entry", "red", "blue"):
    TEX_FILES[tag + "_albedo"] = save_image(BAKE[tag][0], f"tex_{tag}_albedo.png")
    TEX_FILES[tag + "_normal"] = save_image(BAKE[tag][1], f"tex_{tag}_normal.png")

scene.render.engine = "BLENDER_EEVEE"
log("materials are now image-texture based (no procedural nodes)")


# ------------------------------------------------------------------ 光照
world = bpy.data.worlds.new("W_room")
scene.world = world
world.use_nodes = True
bg = world.node_tree.nodes["Background"]
bg.inputs["Color"].default_value = (0.55, 0.56, 0.60, 1.0)
bg.inputs["Strength"].default_value = 0.15


def add_area(name, loc, size, size_y, energy, rot=(0.0, 0.0, 0.0), color=(1.0, 0.98, 0.95)):
    ld = bpy.data.lights.new(name, "AREA")
    ld.shape = "RECTANGLE"
    ld.size = size
    ld.size_y = size_y
    ld.energy = energy
    ld.color = color
    lo = bpy.data.objects.new(name, ld)
    MESH_LAYER.objects.link(lo)
    lo.location = loc
    lo.rotation_euler = rot
    return lo


# 顶灯：面积大、位置高，1.5 m 场地照明基本均匀（实测中心 vs 角落差 <1.5%）
add_area("light_ceiling", (gc * MM, gc * MM, 3.4), 3.0, 3.0, 95.0)
# 侧补光：压一下阴影死黑，并让布面褶皱有一点方向性
add_area("light_fill", ((gc + 2000.0) * MM, (gc - 400.0) * MM, 1.6), 1.6, 1.6, 17.0,
         rot=(0.0, math.radians(-52.0), math.radians(40.0)), color=(0.96, 0.98, 1.0))
log("lights: ceiling 3.0x3.0 @3.4m 95W  +  fill 1.6x1.6 17W  +  world 0.15")


# ------------------------------------------------------------------ 相机
def look_at(cam_ob, loc, target):
    loc = Vector(loc)
    fwd = (Vector(target) - loc).normalized()
    if abs(fwd.dot(Vector((0.0, 0.0, 1.0)))) > 0.9999:
        cam_ob.rotation_euler = (0.0, 0.0, 0.0) if fwd.z < 0 else (math.pi, 0.0, 0.0)
    else:
        right = fwd.cross(Vector((0.0, 0.0, 1.0))).normalized()
        up = right.cross(fwd).normalized()
        m = Matrix.Identity(3)
        for i in range(3):
            m[i][0] = right[i]
            m[i][1] = up[i]
            m[i][2] = (-fwd)[i]
        cam_ob.rotation_euler = m.to_euler()
    cam_ob.location = loc
    bpy.context.view_layer.update()


def new_cam(name, lens=None, ortho=None):
    cd = bpy.data.cameras.new(name)
    cd.sensor_fit = "HORIZONTAL"
    cd.sensor_width = 36.0
    cd.clip_start = 0.01
    cd.clip_end = 60.0
    if ortho:
        cd.type = "ORTHO"
        cd.ortho_scale = ortho
    else:
        cd.lens = (cd.sensor_width / 2.0) / math.tan(math.radians(FOV_H) / 2.0) \
            if lens is None else lens
    ob = bpy.data.objects.new(name, cd)
    MESH_LAYER.objects.link(ob)
    return ob


CAM_INFO = {}

# 1) 正俯视：正交，覆盖 1.75 m，+Y 朝上（入口边在画面下方）
cam_top = new_cam("cam_top", ortho=ORTHO_SCALE)
cam_top.location = (gc * MM, gc * MM, 3.0)
cam_top.rotation_euler = (0.0, 0.0, 0.0)
CAM_INFO["cam_top"] = dict(type="ortho", ortho_scale=ORTHO_SCALE,
                           center_mm=[gc, gc], rot=[0, 0, 0])

# 2) 45° 斜透视：光轴俯角正好 45°，场地四角全部在画面内、占画面 76%
persp_lens = 45.0
cam_persp = new_cam("cam_persp", lens=persp_lens)
R_persp = 2250.0                  # 水平距离 = 高度 → 光轴俯角 45°
az_deg = -63.0                    # 方位角：从入口(-y)一侧偏 +x
_tgt = (gc + math.cos(math.radians(az_deg)) * 200.0,
        gc + math.sin(math.radians(az_deg)) * 200.0, 0.0)
tgt = (_tgt[0] * MM, _tgt[1] * MM, 0.0)
loc = (tgt[0] + math.cos(math.radians(az_deg)) * R_persp * MM,
       tgt[1] + math.sin(math.radians(az_deg)) * R_persp * MM,
       R_persp * MM)
look_at(cam_persp, loc, tgt)
CAM_INFO["cam_persp"] = dict(type="persp", lens=persp_lens,
                             loc_mm=[round(v / MM, 1) for v in loc],
                             target_mm=[round(v / MM, 1) for v in tgt],
                             elevation_deg=45.0, azimuth_deg=az_deg,
                             note="光轴俯角 45°，场地四角都在画面内")

# 3) 车视角：离地 250 mm、俯角 20°、FOV 65°、朝 +y
CAM_VIEWS = [
    # tag,                  x_mm,  y_mm,  说明
    ("start",   FIELD / 2, FRAME_GAP + FRAME / 2, "车在起始框中心 (750, 250)"),
    ("mid",     FIELD / 2, 400.0, "车在入口区中间 (750, 400)"),
    ("entry",   FIELD / 2, SPLIT_Y - BODY_HALF + 10.0, "车头刚越过 y=750 交界线 10 mm（车心 585）"),
    ("inside",  1125.0, 900.0, "车完全在蓝区内 (1125, 900)"),
]
cam_views = {}
for tag, vx, vy, note in CAM_VIEWS:
    c = new_cam(f"cam_{tag}", lens=None)
    yaw = 0.0
    pv = math.radians(CAM_PITCH)
    fwd = Vector((math.sin(math.radians(yaw)) * math.cos(pv),
                  math.cos(math.radians(yaw)) * math.cos(pv), -math.sin(pv)))
    loc = (vx * MM, vy * MM, CAM_H * MM)
    look_at(c, loc, (loc[0] + fwd.x, loc[1] + fwd.y, loc[2] + fwd.z))
    cam_views[tag] = c
    CAM_INFO[f"cam_{tag}"] = dict(type="pinhole", x_mm=vx, y_mm=vy, z_mm=CAM_H,
                                  pitch_deg=CAM_PITCH, yaw_deg=yaw, fov_h=FOV_H,
                                  note=note)


# ------------------------------------------------------------------ 渲染
def render(cam, res, path):
    scene.camera = cam
    scene.render.resolution_x, scene.render.resolution_y = res
    scene.render.filepath = path
    t0 = time.time()
    bpy.ops.render.render(write_still=True)
    log(f"render {os.path.basename(path)} {res[0]}x{res[1]} "
        f"{time.time() - t0:.1f}s {os.path.getsize(path) / 1024:.0f} KB")


RENDER_FILES = {}
if POSE_LIB:
    # B) 用本脚本自己建的场景渲位姿库；渲完直接退出，**不覆盖** field.blend / 不重导 GLB/FBX
    render_pose_library(POSE_LIB)
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(0)          # 同上：-b 下 quit_blender() 不生效
elif DO_RENDER:
    RENDER_FILES["render_top.png"] = os.path.join(OUT, "render_top.png")
    render(cam_top, RES_TOP, RENDER_FILES["render_top.png"])
    RENDER_FILES["render_persp.png"] = os.path.join(OUT, "render_persp.png")
    render(cam_persp, RES_PERSP, RENDER_FILES["render_persp.png"])
    for tag, c in cam_views.items():
        fn = f"camera_view_{tag}.png"
        RENDER_FILES[fn] = os.path.join(OUT, fn)
        render(c, RES_CAM, RENDER_FILES[fn])


# ------------------------------------------------------------------ 几何自检（写进 json 给 verify/README 用）
def bbox_mm(ob):
    xs = [v.co.x / MM for v in ob.data.vertices]
    ys = [v.co.y / MM for v in ob.data.vertices]
    zs = [v.co.z / MM for v in ob.data.vertices]
    return [round(min(xs), 4), round(max(xs), 4), round(min(ys), 4), round(max(ys), 4),
            round(min(zs), 4), round(max(zs), 4)]


def chk():
    out = {}
    out["field_bbox"] = [0.0, FIELD, 0.0, FIELD]
    out["entry"] = bbox_mm(ob_entry)
    out["pad_red"] = bbox_mm(ob_red)
    out["pad_blue"] = bbox_mm(ob_blue)
    fb = [bbox_mm(o) for o in ob_frames]
    out["frame_union"] = [min(b[0] for b in fb), max(b[1] for b in fb),
                          min(b[2] for b in fb), max(b[3] for b in fb)]
    out["lines"] = {o.name: bbox_mm(o) for o in ob_lines}
    out["frames"] = {o.name: bbox_mm(o) for o in ob_frames}
    out["meshes"] = {o.name: bbox_mm(o) for o in
                     (ob_floor, ob_entry, ob_red, ob_blue) + tuple(ob_lines) + tuple(ob_frames)}
    out["object_count_mesh"] = sum(1 for o in bpy.data.objects if o.type == "MESH")
    out["tris"] = int(sum(len(o.data.polygons) for o in bpy.data.objects if o.type == "MESH"))
    return out


GEOM = chk()
fr = GEOM["frame_union"]
checks = {
    "field_1.5m_x_1.5m": (GEOM["field_bbox"][1] - GEOM["field_bbox"][0] == FIELD
                          and GEOM["field_bbox"][3] - GEOM["field_bbox"][2] == FIELD),
    "entry_is_1500x750_at_y0": (GEOM["entry"][:4] == [0.0, 1500.0, 0.0, 750.0]),
    "pad_red_750x750_at_y750": (GEOM["pad_red"][:4] == [0.0, 750.0, 750.0, 1500.0]),
    "pad_blue_750x750_at_y750": (GEOM["pad_blue"][:4] == [750.0, 1500.0, 750.0, 1500.0]),
    "frame_outer_350x350": (round(fr[1] - fr[0], 6) == 350.0 and round(fr[3] - fr[2], 6) == 350.0),
    "frame_near_edge_75mm": (round(fr[2], 6) == 75.0),
    "frame_centered_x750": (round((fr[0] + fr[1]) / 2.0, 6) == 750.0),
    "split_line_center_750": (round((GEOM["lines"]["line_split_y750"][2] +
                                     GEOM["lines"]["line_split_y750"][3]) / 2.0, 6) == 750.0),
    "split_line_width_20mm": (round(GEOM["lines"]["line_split_y750"][3] -
                                    GEOM["lines"]["line_split_y750"][2], 6) == TAPE),
    "border_width_20mm": (round(GEOM["lines"]["line_perimeter_s"][3] -
                                GEOM["lines"]["line_perimeter_s"][2], 6) == TAPE),
}
for k, v in checks.items():
    log(f"CHECK {k}: {'PASS' if v else 'FAIL'}")
assert all(checks.values()), "geometry self-check failed"

GEOM["checks"] = checks
GEOM["frame_union"] = [round(v, 4) for v in fr]
GEOM["tape_mm"] = TAPE
GEOM["frame_line_w_mm"] = FRAME_LINE_W
GEOM["frame_mode"] = FRAME_MODE
GEOM["mid_divider"] = bool(MID_DIVIDER)
GEOM["bake_mean_srgb"] = {k: BAKE[k][2] for k in BAKE}
GEOM["target_srgb"] = dict(blue=list(BLUE_RGB), red=list(RED_RGB), white=list(WHITE_RGB),
                           floor=[round(v, 1) for v in FLOOR_RGB], tape=list(TAPE_RGB))
GEOM["cameras"] = CAM_INFO
with open(os.path.join(OUT, "_geom.json"), "w", encoding="utf-8") as fh:
    json.dump(GEOM, fh, ensure_ascii=False, indent=2)
log("_geom.json written")


# ------------------------------------------------------------------ 保存 + 导出
BLEND = os.path.join(OUT, "field.blend")
scene.camera = cam_top            # 打开 .blend 默认就是正俯视
scene.render.resolution_x, scene.render.resolution_y = RES_TOP   # F12 复现 render_top.png
bpy.ops.wm.save_as_mainfile(filepath=BLEND, compress=True)
log(f"saved {BLEND}  {os.path.getsize(BLEND) / 1024:.0f} KB")

EXPORT_INFO = {}
if DO_EXPORT:
    for ob in bpy.data.objects:
        ob.select_set(ob.type == "MESH")
    bpy.context.view_layer.objects.active = ob_red

    glb = os.path.join(OUT, "field.glb")
    bpy.ops.export_scene.gltf(
        filepath=glb,
        export_format="GLB",
        export_yup=True,                 # glTF / Unity：Y 向上
        export_apply=True,
        export_cameras=False,
        export_lights=False,
        export_materials="EXPORT",
        export_image_format="AUTO",
        export_texcoords=True,
        export_normals=True,
        export_tangents=True,
        export_animations=False,
        export_skins=False,
        export_morph=False,
        export_extras=False,
        use_selection=False,
        use_visible=False,
        use_renderable=False,
        export_draco_mesh_compression_enable=False,
    )
    log(f"exported field.glb {os.path.getsize(glb) / 1024:.0f} KB")

    fbx = os.path.join(OUT, "field.fbx")
    bpy.ops.export_scene.fbx(
        filepath=fbx,
        object_types={"MESH"},
        use_selection=False,
        use_visible=False,
        use_mesh_modifiers=True,
        axis_forward="-Z",               # Unity：-Z 前
        axis_up="Y",                     # Unity：Y 上
        apply_unit_scale=True,
        apply_scale_options="FBX_SCALE_UNITS",
        global_scale=1.0,
        bake_space_transform=True,       # 轴向转换烘进顶点，Unity 里没有 -90° 根旋转
        use_space_transform=True,
        mesh_smooth_type="FACE",
        use_tspace=True,
        path_mode="STRIP",               # 贴图只写文件名 → 与 .fbx 同目录，Unity 直接找到
        embed_textures=False,
        use_custom_props=False,
        add_leaf_bones=False,
        bake_anim=False,
        batch_mode="OFF",
    )
    log(f"exported field.fbx {os.path.getsize(fbx) / 1024:.0f} KB")
    EXPORT_INFO["glb_bytes"] = os.path.getsize(glb)
    EXPORT_INFO["fbx_bytes"] = os.path.getsize(fbx)
    EXPORT_INFO["blend_bytes"] = os.path.getsize(BLEND)

# 导出后整理一下目录里多出来的贴图副本
listing = {}
for root, _dirs, files in os.walk(OUT):
    for fn in files:
        p = os.path.join(root, fn)
        rel = os.path.relpath(p, OUT).replace("\\", "/")
        listing[rel] = os.path.getsize(p)

with open(os.path.join(OUT, "_files.json"), "w", encoding="utf-8") as fh:
    json.dump(listing, fh, ensure_ascii=False, indent=2)

# ------------------------------------------------------------------ README
def fmt_row(cells):
    return "| " + " | ".join(str(c) for c in cells) + " |"


def build_readme():
    L = []
    A = L.append
    A("# 区域二场地 —— Blender 资产（geometry-exact, Unity-ready）")
    A("")
    A("由 `D:\\robot_vision\\tools\\blender_zone2_field.py` 无头生成，"
      "Blender 5.2.3 LTS，EEVEE。**未改动 `tools\\blender_zone2.py` 的现有行为**"
      "（新文件；场地常量、布面材质节点配方、针孔相机模型都从它复用）。")
    A("")
    A("坐标约定（Blender 内，Z 向上）：**入口边在 y=0，车头朝 +y，判别区在 +y 侧**。"
      "单位 1 Blender 单位 = 1 m，所以 1500 mm = 1.5。")
    A("")
    A("---")
    A("")
    A("## 1. 尺寸表（mm）")
    A("")
    A(fmt_row(["项目", "规则值", "建模值", "来源"]))
    A(fmt_row(["---"] * 4))
    rows = [
        ("总场地", "1500 × 1500", "1500 × 1500", "规则给死"),
        ("入口区（白）", "1500 × 750, y∈[0,750]", f"{GEOM['entry'][1]:.0f} × "
         f"{GEOM['entry'][3] - GEOM['entry'][2]:.0f}, y∈[{GEOM['entry'][2]:.0f},"
         f"{GEOM['entry'][3]:.0f}]", "规则给死"),
        ("红区（左, x 0~750）", "750 × 750", f"{GEOM['pad_red'][1] - GEOM['pad_red'][0]:.0f} × "
         f"{GEOM['pad_red'][3] - GEOM['pad_red'][2]:.0f}, x∈[{GEOM['pad_red'][0]:.0f},"
         f"{GEOM['pad_red'][1]:.0f}], y∈[{GEOM['pad_red'][2]:.0f},{GEOM['pad_red'][3]:.0f}]",
         "规则给死"),
        ("蓝区（右, x 750~1500）", "750 × 750", f"{GEOM['pad_blue'][1] - GEOM['pad_blue'][0]:.0f} × "
         f"{GEOM['pad_blue'][3] - GEOM['pad_blue'][2]:.0f}, x∈[{GEOM['pad_blue'][0]:.0f},"
         f"{GEOM['pad_blue'][1]:.0f}], y∈[{GEOM['pad_blue'][2]:.0f},{GEOM['pad_blue'][3]:.0f}]",
         "规则给死"),
        ("判别区分界", "y = 750", f"色垫边 y=750.0；分界胶带 y∈[740,760] 中心 750.0", "规则给死"),
        ("起始框外沿", "350 × 350, x 575~925, y 75~425",
         f"{fr[1] - fr[0]:.1f} × {fr[3] - fr[2]:.1f}, x∈[{fr[0]:.1f},{fr[1]:.1f}], "
         f"y∈[{fr[2]:.1f},{fr[3]:.1f}]", "规则给死（外沿解释，见 §6）"),
        ("起始框近边到入口边", "75", f"{fr[2] - 0.0:.1f}", "规则给死"),
        ("起始框线宽", "未给", f"{FRAME_LINE_W:.0f}", "**估**"),
        ("边框线宽", "未给（本题指定先按 20）", f"{TAPE:.0f}", "**估**（题目给的暂定值）"),
        ("地面砖尺寸 / 砖缝", "未给", f"{TILE_MM:.0f} / {GROUT_MM:.1f}", "**估**"),
        ("场外地坪边长", "未给", f"{GROUND_MM:.0f}", "**估**"),
    ]
    for r in rows:
        A(fmt_row(r))
    A("")
    A("Z（高度）分层只有 0.4 mm 级别，纯粹为了避免共面 z-fighting，不是实测厚度："
      f"地砖 {Z_GROUND} / 布垫 {Z_MAT} mm / 胶带框线 {Z_LINE} mm。")
    A("")
    A("## 2. 颜色（sRGB 0~255）")
    A("")
    A(fmt_row(["对象", "目标值", "贴图/基色实测均值", "来源"]))
    A(fmt_row(["---"] * 4))
    A(fmt_row(["蓝区色垫", "(%d, %d, %d)" % BLUE_RGB,
               "(%.2f, %.2f, %.2f)" % tuple(GEOM["bake_mean_srgb"]["blue"]), "实测"]))
    A(fmt_row(["红区色垫", "(%d, %d, %d)" % RED_RGB,
               "(%.2f, %.2f, %.2f)" % tuple(GEOM["bake_mean_srgb"]["red"]), "实测"]))
    A(fmt_row(["入口区白布", "(%d, %d, %d)" % WHITE_RGB,
               "(%.2f, %.2f, %.2f)" % tuple(GEOM["bake_mean_srgb"]["entry"]),
               "blender_zone2.py 现值（未重测）"]))
    A(fmt_row(["地面瓷砖", "B-R = -9.7（实测约束）",
               f"({FLOOR_RGB[0]:.1f}, {FLOOR_RGB[1]:.1f}, {FLOOR_RGB[2]:.1f}) → B-R = "
               f"{FLOOR_RGB[2] - FLOOR_RGB[0]:.1f}", "B-R 实测；R/G 估"]))
    A(fmt_row(["边框胶带", "深色（未给值）", "(%d, %d, %d)" % TAPE_RGB,
               "blender_zone2.py 现值（估）"]))
    A("")
    A("色垫/白布的贴图是 **Cycles 烘焙** 出来的：先用 `blender_zone2.py` 的"
      "「Noise 褶皱 + Voronoi 织纹 + Bump」节点配方生成，再 bake 成 albedo + normal 两张 PNG，"
      "并把 albedo 的 **sRGB 均值校正到上表的实测值**（上表第 3 列就是校正后的实测均值）。"
      "所以 Unity 里看到的基础色 = 实测色，视觉上的褶皱/织纹来自贴图本身。")
    A("")
    A("## 3. 导出参数")
    A("")
    A("### field.glb（glTF 2.0 binary）")
    A("```")
    A("export_format      = GLB (embedded textures)")
    A("export_yup         = True      # Y up")
    A("export_apply       = True      # 应用修改器")
    A("export_tangents    = True      # 法线贴图需要切线")
    A("export_cameras/lights = False  # 只导网格")
    A("单位为米：场景 unit scale = 1.0，1 BU = 1 m，场地 1.5 × 1.5 BU")
    A("```")
    A("glTF 是右手 Y-up：Blender 的 (x, y, z) → glTF 的 (x, z, -y)。"
      "因此**车头方向 +y(Blender) → -Z(Unity 的前方)**，场地高度 → +Y。")
    A("")
    A("### field.fbx（FBX 7.x binary）")
    A("```")
    A('axis_forward       = "-Z"        # 前 = -Z')
    A('axis_up            = "Y"         # 上 = +Y')
    A("apply_unit_scale   = True")
    A('apply_scale_options= "FBX_SCALE_UNITS"')
    A("bake_space_transform = True       # 轴向转换烘进顶点，Unity 里没有 -90° 根旋转")
    A("use_tspace         = True        # 切线")
    A('path_mode          = "STRIP"     # 贴图只写文件名，与 .fbx 放同一目录')
    A("embed_textures     = False")
    A("```")
    A("FBX 的 `GlobalSettings` 里写的是 `UnitScaleFactor = 100`，也就是 **1 文件单位 = 1 m**"
      "（FBX 的约定：UnitScaleFactor 是相对 cm 的倍数，100 cm = 1 m），顶点坐标直接是米。")
    A("")
    A("**贴图放在 .fbx 同目录**（`field_tex_*.png`，7 张）。⚠️ Blender 5.2 的 FBX 导出器"
      "无论 `path_mode` 选什么都把贴图写成**绝对路径**，所以整个 `field/` 目录换机器后路径会失效；"
      "Unity 找不到绝对路径时会**按文件名回退**，而 `field_tex_*.png` 就在 .fbx 旁边，"
      "所以能自动挂上。万一没挂上，把 `field_tex_*.png` 拖到对应材质槽即可。")
    A("")
    A("### 渲染")
    A("```")
    A(f"engine = EEVEE   samples = {SAMPLES}   view_transform = Standard（不做 filmic，颜色可直接比对）")
    A("resolution_percentage = 100, PNG 8bit")
    A(f"render_top.png    {RES_TOP[0]}x{RES_TOP[1]}  正交，ortho_scale={ORTHO_SCALE} m（覆盖 1.75 m）")
    A(f"render_persp.png  {RES_PERSP[0]}x{RES_PERSP[1]}  针孔 {persp_lens:.0f}mm，"
      f"相机离地 2.25 m、光轴俯角 45°、方位角 -63°，场地四角全在画面内")
    A(f"camera_view_*.png {RES_CAM[0]}x{RES_CAM[1]}  针孔，水平 FOV {FOV_H:.0f}°，"
      f"离地 {CAM_H:.0f} mm，俯角 {CAM_PITCH:.0f}°")
    A("```")
    A("")
    A("## 4. 相机表（车视角）")
    A("")
    A(fmt_row(["文件", "车心位置 (x, y) mm", "说明"]))
    A(fmt_row(["---"] * 3))
    for tag, vx, vy, note in CAM_VIEWS:
        A(fmt_row([f"camera_view_{tag}.png", f"({vx:.0f}, {vy:.0f})", note]))
    A("")
    A(f"相机固定在**车心**、离地 {CAM_H:.0f} mm、俯角 {CAM_PITCH:.0f}°、水平 FOV {FOV_H:.0f}°、"
      f"朝 +y。车体按 350×350（= 起始框尺寸）算，所以车头 = 车心 y + {BODY_HALF:.0f} mm。")
    A("")
    A("## 5. Unity 导入注意事项")
    A("")
    A("1. **单位/缩放**：两种格式都按米写。GLB 导入后 1 单位 = 1 m，场地 1.5 × 1.5；"
      "FBX 用 Unity 的 Model 导入设置保持 **Scale Factor = 1 / Convert Units 勾选**，"
      "拖进场景后同样应是 1.5 × 1.5（用 `BoxCollider` 的 Size 检一下最快）。")
    A("2. **轴向**：已是 Y-up、-Z 前。不要再加 90° 旋转。车头 +y(Blender) 对应 Unity 的 -Z，"
      "所以「车朝 +y 开」= Unity 里朝 forward(-Z) 开，与 Unity 的约定一致。")
    A("3. **材质**：只有 Principled BSDF 的 `Base Color` 贴图 + `Normal` 贴图 + 常数 "
      "Roughness/Metallic，没有程序化节点。GLB 里贴图内嵌（8.7 MB 单文件）；FBX 的贴图是"
      "同目录的 `field_tex_*.png` 7 张，**别只拷 .fbx**。")
    A("4. **单面**：所有面都是单层平面，法线朝 +Z(Blender) → +Y(Unity)，从上方看正常；"
      "千万别开 Backface Culling 的反向，也别给材质勾 Double Sided（会 z-fighting）。")
    A("5. **共面**：布垫在 z=0.4 mm、框线 0.8 mm，差值只有 0.4 mm。Unity 相机 near clip 建议 "
      "≥ 0.01，否则深度精度（尤其 Reversed-Z 关闭时）可能让框线闪烁。")
    A("6. **渲染管线**：贴图是 sRGB（albedo）+ Non-Color（normal）。URP/HDRP 直接用 "
      "Lit/Standard；Built-in 用 Standard，Metallic=0、Smoothness≈0.12（Roughness 0.88）。")
    A("7. **物件命名**：`pad_red` / `pad_blue` / `mat_entry` / `line_*` / `frame_start_*` / "
      "`ground_tiles`，可以直接按名字取 Transform 或做布局校验。")
    A("")
    A("## 6. 哪些是规则给死的 / 哪些是我估的")
    A("")
    A("**规则给死（硬约束，已逐条断言校验，见 `_geom.json` 的 `checks`）**")
    A("")
    A("- 场地 1500 × 1500；入口区 1500 × 750（y∈[0,750]）；红区 750×750（x 0~750）；"
      "蓝区 750×750（x 750~1500）；判别区分界 y=750")
    A("- 起始框 350 × 350、横向居中（x 575~925）、近边距入口边 75 mm")
    A(f"- 边框线宽 20 mm（题目给定「先按 20」）")
    A("- 色垫颜色 (169,203,229) / (244,180,180)（实测）；地面 B−R = −9.7（实测）")
    A("- 车视角：离地 250 mm、俯角 20°、FOV 65°、朝 +y")
    A("")
    A("**我估的，需要你实测/确认**")
    A("")
    A("1. **边框线宽 20 mm** —— 题目说「先按 20」，真实胶带可能是 20/25/30 mm，"
      "也可能不是胶带而是印刷线。改 `--tape` 一个参数即可，几何断言会自动跟着变。")
    A(f"2. **起始框线宽 {FRAME_LINE_W:.0f} mm** —— 规则只说「画出框线」，没给线宽，我按边框同样 20 mm。"
      "`--frame-line-w` 可改。")
    A(f"3. **350×350 的解释方式 = `{FRAME_MODE}`** —— 我按「框线**外沿**」= 350×350，"
      "这样「近边距入口边 75」落在画出来的框线最外沿上，可以直接量。"
      "若真实是框线中心或内沿，用 `--frame-mode center|inner` 重跑。")
    A(f"4. **红蓝之间那道竖缝**（`line_mid_x750`，{'已画' if MID_DIVIDER else '未画'}）—— "
      "规则 V1.3 图里只写了「四周 + y=750」，这道缝来自 `blender_zone2.py` 的现有场景"
      "（两块布垫拼在一起的物理接缝）。**如果规则图里没有这道线，用 `--mid-divider 0` 重跑。**")
    A(f"5. **地砖 {TILE_MM:.0f} mm / 砖缝 {GROUT_MM:.1f} mm** —— 现场量一块砖即可。")
    A(f"6. **入口区白布颜色 {WHITE_RGB}** —— 沿用 `blender_zone2.py` 的旧值，没有重新取样。")
    A(f"7. **地面 R/G 分量** —— 只有 B−R=−9.7 是实测的，绝对值 (198,194) 是我按「浅灰偏暖」配的。")
    A(f"8. **胶带颜色 {TAPE_RGB}** —— 沿用旧脚本值，未重测。")
    A(f"9. **车视角的「车心 vs 车头」** —— 相机放在车心；`entry` 视图取"
      f"「车头 = y {SPLIT_Y - BODY_HALF + 10:.0f} + {BODY_HALF:.0f} = "
      f"{SPLIT_Y + 10:.0f}」，即车头越过交界线 10 mm。若你的相机装在车头，"
      f"就把四个视图的 y 都加 {BODY_HALF:.0f} mm。")
    A(f"10. **Z 分层 0.4 / 0.8 mm** —— 纯为避开共面，不是实测的布垫厚度。")
    A("")
    A("## 7. 几何自检（怎么确认的）")
    A("")
    A("<!--SELFCHECK-->")
    A("")
    A("## 8. 文件清单")
    A("")
    A(fmt_row(["文件", "大小"]))
    A(fmt_row(["---", "---"]))
    for fn, sz in sorted(listing.items()):
        A(fmt_row([f"`{fn}`", f"{sz / 1024:.0f} KB" if sz >= 1024 else f"{sz} B"]))
    A("")
    A("`_geom.json` 是建模脚本写出的几何/相机/贴图均值快照，`_selfcheck.json` 是"
      "`verify_field.py` 的自检结果，`_files.json` 是文件清单。")
    A("")
    return "\n".join(L) + "\n"


README = os.path.join(OUT, "README_场地.md")
with open(README, "w", encoding="utf-8") as fh:
    fh.write(build_readme())
log(f"README written {README}")

log("DONE")
