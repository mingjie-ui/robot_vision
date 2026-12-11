"""
blender_neg.py —— 「无场地」干扰场景渲染（**硬负样本**，YOLO 空标签）

为什么需要它（上一轮报告的遗留缺陷）
------------------------------------
上一轮 216 张硬负样本全是「白场地」：相机在入口区看白地，色垫被染成近白。
真实干扰完全没覆盖 —— 板端实测对**手和墙**（`runs\\camera_proof.jpg`）报 red 0.795，
对**桌面+瓶子**（`runs\\infer_test.jpg`）报 red 0.93 且框覆盖整幅画面。
本次按 `tools\\blender_zone2.py` 的**参数化思路**（同样的相机模型 / 同样的灯光随机化 /
同样的渲染设置）另写一个「场景里根本没有场地、没有色垫」的渲染器，6 类干扰场景：

| 族 | 权重 | 内容 | 对应真实干扰 |
|---|---|---|---|
| `wall`     | 0.18 | 混凝土/瓷砖地面 + 米白/浅灰/米黄墙面 + 踢脚线 + 门框/电箱 + 垂落线缆 | 走廊、墙角 |
| `desk`     | 0.24 | 桌面（白色/木色/牛皮纸色）+ 瓶子/杯子/纸箱/线缆/塑料袋 | 工位、桌面 |
| `hand`     | 0.16 | 肤色"手/手臂"（掌 + 5 指，圆柱/球，曲面有明暗）+ 背景墙 | 手挡镜头 |
| `warmflat` | 0.18 | 暖色大平面占画面 70%+（米色/驼色/牛皮纸/木纹，**色相 28~55°、sat≤0.42**） | 暖光下的白纸板 / 木桌 |
| `paper`    | 0.12 | 纯色纸面/布面大平面（白/米白/浅灰/深灰，sat≤0.12），带褶皱与折痕 | 白纸、白布、白墙 |
| `clutter`  | 0.12 | 地面 + 随机灰/白/棕/蓝灰杂物堆（避开饱和红/饱和蓝） | 地上的一堆东西 |

颜色安全边界（可测量，和上一轮 `blender_post.py` 的"颜色家族闭环守护"同一个思路）
--------------------------------------------------------------------------
**绝不生成"看起来就是红垫/蓝垫"的区域**，否则空标签会把真目标教会成背景：
* 红家族（色相 ≥338° 或 ≤18°）与蓝家族（185°~245°）里的颜色，**饱和度强制压到 ≤0.10**
  （即"灰"），色相随便偏都不会被当成色垫；
* 暖色大平面只允许色相 **28~55°**（米/驼/牛皮纸/木），不碰 0° 附近的红；
* 肤色（`hand` 族）压到 `v 0.45~0.72`，实测 R−G 只有 26~45（真红垫是 +70），
  落在"暖"但不在"红垫"的判据里。
后处理脚本 `pc\\neg_aug.py` 会**实测每张成图**并按判据复查（红色垫样像素 >1% 就丢），
所以"负样本里没有真目标"是硬保证，不是"尽量"。

输出（和 blender_zone2.py 同构，方便复用后处理）
    <out>\\rgb\\neg_000000.png      640×480 PNG
    <out>\\labels\\neg_000000.txt   **空文件**（YOLO 空标签 = 负样本）
    <out>\\poses.jsonl             每张的场景族 / 相机位姿 / 灯光色温 / 各材质基色
    <out>\\gen_stat.json           各族张数 / 耗时

用法
----
    D:\\Blender\\blender-5.2.3-windows-x64\\blender.exe -b -P tools\\blender_neg.py -- \
        --out D:\\robot_vision\\runs\\zone2_neg_raw --count 240 --seed 7 --samples 12
"""

import json
import math
import os
import random
import sys
import time
from colorsys import hsv_to_rgb

import bpy
from mathutils import Euler, Matrix, Vector

# ------------------------------------------------------------------ 参数
argv = sys.argv
argv = argv[argv.index("--") + 1:] if "--" in argv else []


def arg(name, default, n=1, cast=str):
    if name in argv:
        i = argv.index(name)
        vals = argv[i:i + 1 + n]
        return cast(vals[1]) if n == 1 else [cast(v) for v in vals[1:]]
    return default


OUT = os.path.abspath(arg("--out", r"runs\zone2_neg_raw"))
COUNT = arg("--count", 60, cast=int)
RES = arg("--res", [640, 480], n=2, cast=int)
SAMPLES = arg("--samples", 12, cast=int)
SEED = arg("--seed", 7, cast=int)
FOV_H = arg("--fov", 65.0, cast=float)
RAYTRACE = arg("--raytrace", 0, cast=int)

MM = 0.001
RES_X, RES_Y = RES
random.seed(SEED)

RGB_DIR = os.path.join(OUT, "rgb")
LBL_DIR = os.path.join(OUT, "labels")
os.makedirs(RGB_DIR, exist_ok=True)
os.makedirs(LBL_DIR, exist_ok=True)

# ------------------------------------------------------------------ 场景初始化
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene


def pick_engine():
    for name in ("BLENDER_EEVEE_NEXT", "BLENDER_EEVEE", "CYCLES"):
        try:
            scene.render.engine = name
            return name
        except (TypeError, ValueError):
            continue
    return scene.render.engine


ENGINE = pick_engine()
scene.render.resolution_x = RES_X
scene.render.resolution_y = RES_Y
scene.render.resolution_percentage = 100
scene.render.image_settings.file_format = "PNG"
scene.render.image_settings.color_mode = "RGB"
scene.render.image_settings.color_depth = "8"
scene.render.film_transparent = False
scene.render.use_persistent_data = True

if ENGINE.startswith("BLENDER_EEVEE"):
    for attr, val in (("taa_render_samples", SAMPLES), ("use_shadows", True),
                      ("use_raytracing", bool(RAYTRACE)), ("use_gtao", False)):
        try:
            setattr(scene.eevee, attr, val)
        except Exception:
            pass
elif ENGINE == "CYCLES":
    scene.cycles.samples = SAMPLES
    scene.cycles.device = "CPU"
    scene.cycles.use_denoising = False

# ------------------------------------------------------------------ 颜色工具
def srgb_to_linear(c):
    out = []
    for v in c:
        v = float(v) / 255.0
        out.append(v / 12.92 if v <= 0.04045 else ((v + 0.055) / 1.055) ** 2.4)
    return out


def hsv255(h_deg, s, v):
    r, g, b = hsv_to_rgb((h_deg % 360.0) / 360.0, s, v)
    return [r * 255.0, g * 255.0, b * 255.0]


RED_FAMILY = (338.0, 18.0)      # 跨 0°
BLUE_FAMILY = (185.0, 245.0)


def in_red_family(h):
    return h >= RED_FAMILY[0] or h <= RED_FAMILY[1]


def in_blue_family(h):
    return BLUE_FAMILY[0] <= h <= BLUE_FAMILY[1]


def safe_hsv(h_rng, s_rng, v_rng):
    """在给定色相/饱和/亮度区间采样；落进红/蓝家族就把饱和压到 ≤0.10（变成灰）。

    **这是"负样本里不含真目标"的第一道保险**：色垫的家族判据是"色相 + 饱和"，
    把家族内的颜色全部去饱和，等于物理上不可能渲染出一块"看起来像红垫/蓝垫"的布。
    """
    h = random.uniform(*h_rng)
    s = random.uniform(*s_rng)
    v = random.uniform(*v_rng)
    if in_red_family(h) or in_blue_family(h):
        s = min(s, 0.10)
    return hsv255(h, s, v), h, s, v


# ------------------------------------------------------------------ 材质池
def new_mat(name):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    nt = mat.node_tree
    bsdf = next(n for n in nt.nodes if n.type == "BSDF_PRINCIPLED")
    return mat, nt, bsdf


def set_in(bsdf, names, value):
    for nm in names:
        if nm in bsdf.inputs:
            try:
                bsdf.inputs[nm].default_value = value
                return True
            except Exception:
                pass
    return False


class TexMat:
    """带纹理的材质：Noise(褶皱) → ColorRamp → BaseColor，Voronoi(织纹/纸纹) → Bump。

    为什么不用纯色平涂：上一轮已经证明纯色平涂会训练出"按色块报框"的模型。
    这里的噪声尺度随材质类型变（布 12~34 mm / 纸 8~60 mm / 木 60~200 mm）。
    """

    def __init__(self, name, kind="cloth"):
        self.kind = kind
        self.mat, self.nt, self.bsdf = new_mat(name)
        set_in(self.bsdf, ["Metallic"], 0.0)
        tex = self.nt.nodes.new("ShaderNodeTexCoord")
        nz = self.nt.nodes.new("ShaderNodeTexNoise")
        nz.inputs["Scale"].default_value = 40.0
        nz.inputs["Detail"].default_value = 6.0
        nz.inputs["Roughness"].default_value = 0.65
        if "Distortion" in nz.inputs:
            nz.inputs["Distortion"].default_value = 0.5
        self.nt.links.new(tex.outputs["Object"], nz.inputs["Vector"])

        ramp = self.nt.nodes.new("ShaderNodeValToRGB")
        ramp.color_ramp.elements[0].position = 0.32
        ramp.color_ramp.elements[1].position = 0.74
        self.nt.links.new(nz.outputs["Fac"], ramp.inputs["Fac"])
        self.nt.links.new(ramp.outputs["Color"], self.bsdf.inputs["Base Color"])

        vo = self.nt.nodes.new("ShaderNodeTexVoronoi")
        vo.feature = "F1"
        vo.inputs["Scale"].default_value = 400.0
        if "Randomness" in vo.inputs:
            vo.inputs["Randomness"].default_value = 0.9
        self.nt.links.new(tex.outputs["Object"], vo.inputs["Vector"])
        b1 = self.nt.nodes.new("ShaderNodeBump")
        b1.inputs["Distance"].default_value = 0.001
        self.nt.links.new(vo.outputs["Distance"], b1.inputs["Height"])
        b2 = self.nt.nodes.new("ShaderNodeBump")
        b2.inputs["Distance"].default_value = 0.004
        self.nt.links.new(nz.outputs["Fac"], b2.inputs["Height"])
        self.nt.links.new(b1.outputs["Normal"], b2.inputs["Normal"])
        self.nt.links.new(b2.outputs["Normal"], self.bsdf.inputs["Normal"])
        self.nz, self.ramp, self.b1, self.b2, self.vo = nz, ramp, b1, b2, vo

    def retint(self, rgb255):
        """按基色重设 ColorRamp 两端（模拟同一材质的明暗起伏）+ 粗糙度/凹凸强度。"""
        if self.kind == "cloth":
            wrinkle, weave = random.uniform(12, 34), random.uniform(1.4, 3.2)
        elif self.kind == "paper":
            wrinkle, weave = random.uniform(8, 60), random.uniform(0.8, 3.0)
        elif self.kind == "skin":
            wrinkle, weave = random.uniform(6, 18), random.uniform(0.6, 1.6)
        else:                                   # wood / plastic / cardboard
            wrinkle, weave = random.uniform(60, 200), random.uniform(1.0, 4.0)
        self.nz.inputs["Scale"].default_value = 1.0 / (wrinkle * MM)
        self.vo.inputs["Scale"].default_value = 1.0 / (weave * MM)
        lin = srgb_to_linear(rgb255)
        k0 = random.uniform(0.72, 0.90)
        k1 = random.uniform(1.05, 1.28)
        e = self.ramp.color_ramp.elements
        e[0].color = (min(1, lin[0] * k0), min(1, lin[1] * k0), min(1, lin[2] * k0), 1)
        e[1].color = (min(1, lin[0] * k1), min(1, lin[1] * k1), min(1, lin[2] * k1), 1)
        rough = {"cloth": (0.72, 0.95), "paper": (0.55, 0.90),
                 "skin": (0.45, 0.75), "wood": (0.38, 0.82),
                 "hard": (0.25, 0.75)}[self.kind]
        set_in(self.bsdf, ["Roughness"], random.uniform(*rough))
        set_in(self.bsdf, ["Specular IOR Level", "Specular"],
               random.uniform(0.12, 0.55 if self.kind == "hard" else 0.35))
        self.b1.inputs["Strength"].default_value = random.uniform(0.15, 0.55)
        self.b2.inputs["Strength"].default_value = random.uniform(0.10, 0.40)


MAT = {
    "floor": TexMat("m_floor", "paper"),
    "wall": TexMat("m_wall", "paper"),
    "table": TexMat("m_table", "wood"),
    "obj0": TexMat("m_obj0", "hard"),
    "obj1": TexMat("m_obj1", "hard"),
    "obj2": TexMat("m_obj2", "paper"),
    "skin": TexMat("m_skin", "skin"),
    "cloth": TexMat("m_cloth", "cloth"),
}

# ------------------------------------------------------------------ 几何工具
OBJS = []


def _track(ob):
    OBJS.append(ob)
    return ob


def add_plane(name, x0, x1, y0, y1, z, mat):
    me = bpy.data.meshes.new(name)
    verts = [(x0 * MM, y0 * MM, z * MM), (x1 * MM, y0 * MM, z * MM),
             (x1 * MM, y1 * MM, z * MM), (x0 * MM, y1 * MM, z * MM)]
    me.from_pydata(verts, [], [(0, 1, 2, 3)])
    me.update()
    ob = bpy.data.objects.new(name, me)
    scene.collection.objects.link(ob)
    ob.data.materials.append(mat)
    return _track(ob)


def add_box(name, center, size, mat, rot=(0, 0, 0)):
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=[c * MM for c in center],
                                    rotation=[math.radians(a) for a in rot])
    ob = bpy.context.active_object
    ob.name = name
    ob.scale = [s * MM for s in size]
    ob.data.materials.append(mat)
    return _track(ob)


def add_cyl(name, center, radius_mm, depth_mm, mat, rot=(0, 0, 0), verts=24):
    bpy.ops.mesh.primitive_cylinder_add(vertices=verts, radius=radius_mm * MM,
                                        depth=depth_mm * MM,
                                        location=[c * MM for c in center],
                                        rotation=[math.radians(a) for a in rot])
    ob = bpy.context.active_object
    ob.name = name
    ob.data.materials.append(mat)
    return _track(ob)


def add_sphere(name, center, radius_mm, mat, scale=(1, 1, 1)):
    bpy.ops.mesh.primitive_uv_sphere_add(segments=20, ring_count=12,
                                         radius=radius_mm * MM,
                                         location=[c * MM for c in center])
    ob = bpy.context.active_object
    ob.name = name
    ob.scale = scale
    ob.data.materials.append(mat)
    return _track(ob)


def clear_objs():
    for ob in OBJS:
        try:
            bpy.data.objects.remove(ob, do_unlink=True)
        except Exception:
            pass
    OBJS.clear()


# ------------------------------------------------------------------ 光照（照抄 blender_zone2.py）
world = bpy.data.worlds.new("W")
scene.world = world
world.use_nodes = True
bg = world.node_tree.nodes["Background"]

ceil = bpy.data.objects.new("ceil", bpy.data.lights.new("ceil", "AREA"))
scene.collection.objects.link(ceil)
fill = bpy.data.objects.new("fill", bpy.data.lights.new("fill", "AREA"))
scene.collection.objects.link(fill)


def kelvin_to_rgb(k):
    t = k / 100.0
    if t <= 66:
        r = 255.0
        g = 99.4708025861 * math.log(t) - 161.1195681661
        b = 0.0 if t <= 19 else 138.5177312231 * math.log(t - 10) - 305.0447927307
    else:
        r = 329.698727446 * ((t - 60) ** -0.1332047592)
        g = 288.1221695283 * ((t - 60) ** -0.0755148492)
        b = 255.0
    col = [max(0.0, min(255.0, v)) / 255.0 for v in (r, g, b)]
    m = sum(col) / 3.0
    return [min(1.0, c / m) for c in col], k


def randomize_lights(z_ref):
    """z_ref = 场景主平面高度（mm）：灯挂在它上方随机高度。"""
    col, k = kelvin_to_rgb(random.uniform(2900, 7200))
    ceil.data.shape = "RECTANGLE"
    ceil.data.size = random.uniform(0.3, 1.8)
    ceil.data.size_y = random.uniform(0.3, 1.8)
    ceil.data.color = col
    ceil.data.energy = random.uniform(20, 190)
    ceil.location = (random.uniform(-1.2, 1.2), random.uniform(-1.2, 1.2),
                     (z_ref + random.uniform(400, 1600)) * MM)
    ceil.rotation_euler = Euler((math.radians(random.uniform(-20, 20)),
                                 math.radians(random.uniform(-20, 20)), 0.0))
    fill.data.size = random.uniform(0.4, 1.2)
    fill.data.color = kelvin_to_rgb(random.uniform(3500, 7800))[0]
    fill.data.energy = random.uniform(2, 50)
    fill.location = (random.uniform(-1.6, 1.6), random.uniform(-1.6, 1.6),
                     (z_ref + random.uniform(100, 900)) * MM)
    bg.inputs["Strength"].default_value = random.uniform(0.02, 0.35)
    amb = random.uniform(0.72, 1.08)
    bg.inputs["Color"].default_value = (0.60 * amb, 0.65 * amb, 0.72 * amb, 1.0)
    scene.view_settings.exposure = random.uniform(-1.4, 0.8)
    try:
        scene.view_settings.view_transform = random.choice(["Standard", "AgX", "AgX"])
    except TypeError:
        pass
    return k


# ------------------------------------------------------------------ 相机
cam_data = bpy.data.cameras.new("cam")
cam_data.sensor_fit = "HORIZONTAL"
cam_data.sensor_width = 3.6
cam_data.lens = (cam_data.sensor_width / 2.0) / math.tan(math.radians(FOV_H) / 2.0)
cam_data.clip_start = 0.005
cam_data.clip_end = 40.0
cam = bpy.data.objects.new("cam", cam_data)
scene.collection.objects.link(cam)
scene.camera = cam


def place_camera(x, y, z, pitch, yaw, roll):
    """放置相机；**返回相机的 (前, 右, 上) 三个世界向量**（场景里要"贴着镜头"放东西时用）。"""
    yv, pv, rv = math.radians(yaw), math.radians(pitch), math.radians(roll)
    fwd = Vector((math.sin(yv) * math.cos(pv), math.cos(yv) * math.cos(pv), -math.sin(pv)))
    right = Vector((math.cos(yv), -math.sin(yv), 0.0))
    up = (fwd.cross(right) * -1.0).normalized()
    right, up = (right * math.cos(rv) + up * math.sin(rv),
                 up * math.cos(rv) - right * math.sin(rv))
    cam.location = Vector((x * MM, y * MM, z * MM))
    m = Matrix.Identity(3)
    for i in range(3):
        m[i][0] = right[i]
        m[i][1] = up[i]
        m[i][2] = (-fwd)[i]
    cam.rotation_euler = m.to_euler()
    bpy.context.view_layer.update()
    return fwd, right, up


def align_local_z(ob, axis):
    """把物体的局部 +Z 轴转到 axis 方向（圆柱/薄板定向用）。"""
    z = Vector(axis).normalized()
    x = Vector((0.0, 0.0, 1.0)).cross(z)
    if x.length < 1e-6:
        x = Vector((1.0, 0.0, 0.0))
    x.normalize()
    y = z.cross(x)
    m = Matrix.Identity(3)
    for i in range(3):
        m[i][0], m[i][1], m[i][2] = x[i], y[i], z[i]
    ob.rotation_euler = m.to_euler()


# ------------------------------------------------------------------ 场景族
FAMILIES = [
    ("wall", 0.18),
    ("desk", 0.24),
    ("hand", 0.16),
    ("warmflat", 0.18),
    ("paper", 0.12),
    ("clutter", 0.12),
]
FAM_NAMES = [f[0] for f in FAMILIES]
FAM_W = [f[1] for f in FAMILIES]


def retint_palette(fam):
    """每张图重配色。返回写进 poses.jsonl 的材质色记录。"""
    rec = {}
    if fam == "desk":
        floor_rgb = safe_hsv((20, 60), (0.02, 0.18), (0.25, 0.65))
        wall_rgb = safe_hsv((20, 200), (0.00, 0.10), (0.55, 0.95))
        table_rgb = random.choice([
            safe_hsv((28, 45), (0.05, 0.35), (0.60, 0.95)),     # 木色
            safe_hsv((0, 360), (0.00, 0.06), (0.70, 0.97)),     # 白桌
            safe_hsv((30, 50), (0.15, 0.38), (0.55, 0.85)),     # 牛皮纸
        ])
    elif fam == "hand":
        floor_rgb = safe_hsv((20, 60), (0.02, 0.16), (0.25, 0.60))
        wall_rgb = safe_hsv((20, 200), (0.00, 0.10), (0.50, 0.92))
        table_rgb = safe_hsv((20, 50), (0.05, 0.25), (0.45, 0.85))
    else:
        floor_rgb = safe_hsv((15, 70), (0.02, 0.25), (0.18, 0.70))
        wall_rgb = safe_hsv((15, 210), (0.00, 0.14), (0.45, 0.95))
        table_rgb = safe_hsv((25, 52), (0.05, 0.36), (0.50, 0.92))
    MAT["floor"].retint(floor_rgb[0])
    MAT["wall"].retint(wall_rgb[0])
    MAT["table"].retint(table_rgb[0])
    rec["floor"] = [round(v, 1) for v in floor_rgb[0]]
    rec["wall"] = [round(v, 1) for v in wall_rgb[0]]
    rec["table"] = [round(v, 1) for v in table_rgb[0]]

    for key in ("obj0", "obj1", "obj2"):
        c = safe_hsv((0, 360), (0.02, 0.45), (0.20, 0.96))
        MAT[key].retint(c[0])
        rec[key] = [round(v, 1) for v in c[0]]
    cc = safe_hsv((15, 60), (0.02, 0.30), (0.40, 0.95))
    MAT["cloth"].retint(cc[0])
    rec["cloth"] = [round(v, 1) for v in cc[0]]
    # 肤色：v 压到 0.45~0.72，实测 R-G 只有 26~45（真红垫 +70），不算"红垫样"区域
    sk = safe_hsv((18, 32), (0.26, 0.50), (0.45, 0.72))
    MAT["skin"].retint(sk[0])
    rec["skin"] = [round(v, 1) for v in sk[0]]
    rec["skin_hsv"] = [round(sk[1], 1), round(sk[2], 3), round(sk[3], 3)]
    return rec


def build_ground_wall(z0=0.0, wall_dist=None):
    """地面 + 一面竖直墙（薄板 box）+ 踢脚线。wall_dist = 墙到原点的距离（mm）。"""
    add_plane("floor", -3000, 3000, -3000, 3000, z0 - 3.0, MAT["floor"].mat)
    if wall_dist:
        add_box("wallbox", (0.0, wall_dist + 20.0, z0 + 1100.0), (6000.0, 40.0, 2200.0),
                MAT["wall"].mat)
        add_box("skirt", (0.0, wall_dist + 5.0, z0 + 40.0), (6000.0, 18.0, 80.0),
                MAT["cloth"].mat)


def scene_wall():
    """走廊/墙角：地面 + 墙 + 踢脚线 + 门框 + 电箱 + 垂落线缆。相机 0.1~0.5 m 高。"""
    zd = random.uniform(700, 2600)                    # 墙的距离
    build_ground_wall(0.0, zd)
    if random.random() < 0.7:                          # 门框
        xw = random.uniform(-700, 700)
        add_box("door_v", (xw - 460, zd - 10, 1050), (90, 90, 2100), MAT["obj1"].mat)
        add_box("door_h", (xw, zd - 10, 2080), (1000, 90, 90), MAT["obj1"].mat)
    if random.random() < 0.6:                          # 电箱
        add_box("panel", (random.uniform(-900, 900), zd - 30, random.uniform(700, 1600)),
                (random.uniform(200, 420), 60, random.uniform(250, 520)), MAT["obj0"].mat)
    if random.random() < 0.6:                          # 垂落线缆
        xw = random.uniform(-800, 800)
        add_cyl("cable", (xw, zd - 60, random.uniform(900, 1800)),
                random.uniform(4, 9), random.uniform(300, 1200), MAT["obj2"].mat,
                rot=(random.uniform(-6, 6), random.uniform(-6, 6), 0))
    h = random.uniform(100, 500)
    pitch = random.uniform(0, 32)
    yaw = random.uniform(-40, 40)
    place_camera(random.uniform(-900, 900), random.uniform(-1500, zd - 700), h,
                 pitch, yaw, random.uniform(-15, 15))
    return 0.0


def scene_desk():
    """桌面 + 瓶子/杯子/纸箱/线缆/塑料袋。相机在桌面上方 0.1~0.45 m。"""
    z0 = 720.0
    add_plane("floor", -3000, 3000, -3000, 3000, -3.0, MAT["floor"].mat)
    add_plane("table", -450, 450, -300, 300, z0, MAT["table"].mat)
    for k in range(4):                                  # 桌腿
        add_box(f"leg{k}", ((1 if k % 2 else -1) * 380, (1 if k // 2 else -1) * 240,
                            (z0 - 30) / 2), (60, 60, z0 - 30), MAT["table"].mat)
    add_box("wallbox", (0.0, 900.0, 1200.0), (3000.0, 40.0, 2400.0), MAT["wall"].mat)
    nobj = random.randint(2, 5)
    placed = []
    for i in range(nobj):
        for _try in range(24):
            cx, cy = random.uniform(-380, 380), random.uniform(-250, 250)
            if all((cx - px) ** 2 + (cy - py) ** 2 > 110 ** 2 for px, py in placed):
                break
        placed.append((cx, cy))
        kind = random.choices(["bottle", "cup", "box", "cable", "bag"], [0.30, 0.20, 0.22, 0.16, 0.12])[0]
        mat = MAT[random.choice(["obj0", "obj1", "obj2"])].mat
        if kind == "bottle":                            # 瓶子（半透明感靠高光+亮色）
            r = random.uniform(22, 45)
            hh = random.uniform(120, 260)
            add_cyl(f"bottle{i}", (cx, cy, z0 + hh / 2), r, hh, mat,
                    rot=(random.uniform(-8, 8), random.uniform(-8, 8), 0))
        elif kind == "cup":
            r = random.uniform(28, 55)
            hh = random.uniform(60, 130)
            add_cyl(f"cup{i}", (cx, cy, z0 + hh / 2), r, hh, mat)
        elif kind == "box":
            add_box(f"box{i}", (cx, cy, z0 + random.uniform(25, 70)),
                    (random.uniform(60, 220), random.uniform(60, 200),
                     random.uniform(50, 150)), mat, rot=(0, 0, random.uniform(0, 90)))
        elif kind == "cable":
            add_cyl(f"cable{i}", (cx, cy, z0 + random.uniform(5, 15)),
                    random.uniform(3, 8), random.uniform(150, 450), mat,
                    rot=(90, 0, random.uniform(0, 180)))
        else:
            add_sphere(f"bag{i}", (cx, cy, z0 + random.uniform(30, 80)),
                       random.uniform(50, 120), mat,
                       scale=(1.2, 1.0, random.uniform(0.5, 0.9)))
    h = random.uniform(100, 450)
    pitch = random.uniform(15, 68)
    yaw = random.uniform(-45, 45)
    place_camera(random.uniform(-260, 260), random.uniform(-600, -260), z0 + h,
                 pitch, yaw, random.uniform(-15, 15))
    return z0


def scene_hand():
    """手/手臂：掌 + 4 指 + 拇指（曲面有明暗），**贴着镜头**放在画面里，占 15~70%。

    关键：位置不是在世界系里随便撒，而是先定相机位姿，再沿相机的
    (前, 右, 上) 三个轴把"手"摆进画面 —— 否则会被偏航/横滚甩出视野
    （第一版就是纯世界坐标撒点，12 张 smoke 里手全在画面外，实测踩过）。
    """
    z0 = random.choice([720.0, 0.0])
    if z0 > 0:
        add_plane("table", -600, 600, -600, 600, z0, MAT["table"].mat)
    add_plane("floor", -3000, 3000, -3000, 3000, -3.0, MAT["floor"].mat)
    add_box("wallbox", (0.0, 1400.0, 1200.0), (4000.0, 40.0, 2400.0), MAT["wall"].mat)

    cx, cy = random.uniform(-200, 200), random.uniform(-420, -150)
    h = random.uniform(150, 420)
    pitch, yaw, roll = random.uniform(5, 55), random.uniform(-40, 40), random.uniform(-15, 15)
    fwd, right, up = place_camera(cx, cy, z0 + h, pitch, yaw, roll)

    origin = Vector((cx * MM, cy * MM, (z0 + h) * MM))
    dist = random.uniform(160, 480)                     # 手离镜头 160~480 mm
    lat = random.uniform(-150, 150)                     # 左右偏移（画面内）
    ver = random.uniform(-110, 70)                      # 上下偏移
    yaw_h = random.uniform(-30, 30)                     # 手自身的偏转
    sc = Matrix.Rotation(math.radians(yaw_h), 3, fwd)
    base = origin + fwd * (dist * MM) + sc @ (right * (lat * MM) + up * (ver * MM))
    sk = MAT["skin"].mat

    def P(du, dv, dw):
        """以 base 为原点，沿相机 (右,上,前) 走 (du,dv,dw) mm → 世界坐标(mm)。"""
        v = base + right * (du * MM) + up * (dv * MM) + fwd * (dw * MM)
        return (v.x / MM, v.y / MM, v.z / MM)

    # 掌：薄板，薄的方向朝向镜头
    palm = add_box("palm", P(0, 0, 0), (100, 118, 36), sk)
    align_local_z(palm, fwd)
    for i in range(4):                                   # 四指：沿"前"方向伸出
        du = (i - 1.5) * 27
        L = random.uniform(85, 135)
        fg = add_cyl(f"fing{i}", P(du, random.uniform(-6, 12), L / 2 + 45),
                     random.uniform(8, 11), L, sk)
        align_local_z(fg, fwd)
    thumb_L = random.uniform(70, 105)
    th = add_cyl("thumb", P(random.choice([-1, 1]) * random.uniform(62, 88),
                            random.uniform(-24, 12), thumb_L / 2 - 8),
                 random.uniform(9, 13), thumb_L, sk)
    align_local_z(th, (fwd + right * random.uniform(-0.9, 0.9)).normalized())
    if random.random() < 0.6:                            # 前臂：往侧后方伸出去
        side = random.choice([-1, 1])
        arm = add_cyl("arm", P(side * random.uniform(120, 200), random.uniform(-40, 20),
                               random.uniform(-40, 40)), random.uniform(30, 46),
                      random.uniform(220, 460), sk)
        align_local_z(arm, (right * side + up * random.uniform(-0.4, 0.4)).normalized())
    return z0


def scene_warmflat():
    """暖色大平面：米/驼/牛皮纸/木，占画面 70%+。色相限 28~55°，sat ≤0.42。"""
    if random.random() < 0.5:
        # 桌面式：一块大板躺在下面
        z0 = random.choice([0.0, 720.0])
        add_plane("big", -900, 900, -900, 900, z0, MAT["table"].mat)
        add_box("wallbox", (0.0, 1700.0, 1200.0), (5000.0, 40.0, 2400.0), MAT["wall"].mat)
        h = random.uniform(120, 420)
        place_camera(random.uniform(-200, 200), random.uniform(-500, -250), z0 + h,
                     random.uniform(25, 70), random.uniform(-40, 40), random.uniform(-15, 15))
    else:
        # 立式：一张大纸板/木板靠在墙前
        zd = random.uniform(500, 1400)
        add_plane("floor", -3000, 3000, -3000, 3000, -3.0, MAT["floor"].mat)
        add_box("board", (0.0, zd, 600.0), (1400.0, 30.0, 1200.0), MAT["table"].mat,
                rot=(random.uniform(2, 14), 0, random.uniform(-6, 6)))
        h = random.uniform(120, 450)
        place_camera(random.uniform(-300, 300), random.uniform(0, 300), h,
                     random.uniform(5, 45), random.uniform(-35, 35), random.uniform(-15, 15))
        z0 = 0.0
    # 暖色大平面的配色单独控：色相 28~55°，sat ≤0.42
    warm = hsv255(random.uniform(28, 55), random.uniform(0.10, 0.42), random.uniform(0.55, 0.95))
    MAT["table"].retint(warm)
    return (z0, warm)


def scene_paper():
    """纯色纸面/布面：白/米白/浅灰/深灰（sat ≤0.12），带褶皱。"""
    z0 = random.choice([0.0, 0.0, 720.0])
    if z0 > 0:
        add_plane("table", -600, 600, -600, 600, z0, MAT["paper0"].mat)
    add_plane("floor", -3000, 3000, -3000, 3000, -3.0, MAT["floor"].mat)
    if random.random() < 0.6:
        # 一张纸/布平铺，微微起伏
        add_plane("sheet", -420, 420, -420, 420, z0 + 1.5, MAT["paper1"].mat)
    add_box("wallbox", (0.0, 1600.0, 1200.0), (5000.0, 40.0, 2400.0), MAT["wall"].mat)
    h = random.uniform(110, 460)
    pitch = random.uniform(18, 70)
    place_camera(random.uniform(-320, 320), random.uniform(-520, -220), z0 + h,
                 pitch, random.uniform(-40, 40), random.uniform(-15, 15))
    return z0


def scene_clutter():
    """地上/桌上的一堆杂物（灰/白/棕/蓝灰，避开饱和红蓝），相机俯视。"""
    z0 = random.choice([0.0, 0.0, 720.0])
    add_plane("floor", -3000, 3000, -3000, 3000, -3.0, MAT["floor"].mat)
    if z0 > 0:
        add_plane("table", -520, 520, -520, 520, z0, MAT["table"].mat)
    add_box("wallbox", (0.0, 1500.0, 1200.0), (5000.0, 40.0, 2400.0), MAT["wall"].mat)
    n = random.randint(4, 9)
    for i in range(n):
        cx = random.uniform(-380, 380)
        cy = random.uniform(-260, 380)
        mat = MAT[random.choice(["obj0", "obj1", "obj2", "cloth"])].mat
        kind = random.choice(["box", "cyl", "sph"])
        if kind == "box":
            add_box(f"c{i}", (cx, cy, z0 + random.uniform(20, 90)),
                    (random.uniform(50, 220), random.uniform(50, 220), random.uniform(40, 180)),
                    mat, rot=(0, 0, random.uniform(0, 90)))
        elif kind == "cyl":
            add_cyl(f"c{i}", (cx, cy, z0 + random.uniform(20, 90)),
                    random.uniform(18, 70), random.uniform(50, 200), mat,
                    rot=(random.choice([0, 90]), 0, random.uniform(0, 180)))
        else:
            add_sphere(f"c{i}", (cx, cy, z0 + random.uniform(35, 90)),
                       random.uniform(35, 110), mat)
    h = random.uniform(120, 480)
    pitch = random.uniform(20, 70)
    place_camera(random.uniform(-250, 250), random.uniform(-560, -200), z0 + h,
                 pitch, random.uniform(-42, 42), random.uniform(-15, 15))
    return z0


# `paper` 族额外要两个纸材质（地面大纸 + 铺在上面的纸片）
MAT["paper0"] = TexMat("m_paper0", "paper")
MAT["paper1"] = TexMat("m_paper1", "paper")

SCENE_FN = {"wall": scene_wall, "desk": scene_desk, "hand": scene_hand,
            "warmflat": scene_warmflat, "paper": scene_paper, "clutter": scene_clutter}


def apply_paper_palette():
    """`paper`/`wall` 族把"纸/墙"压成低饱和：sat ≤0.12，亮度覆盖深灰到白。"""
    for key in ("paper0", "paper1"):
        c = safe_hsv((0, 360), (0.00, 0.12), (0.30, 0.98))
        MAT[key].retint(c[0])


# ------------------------------------------------------------------ 主循环
stat = {"fam": {k: 0 for k in FAM_NAMES}}
meta_fh = open(os.path.join(OUT, "poses.jsonl"), "w", encoding="utf-8")
print(f"[neg] engine={ENGINE} res={RES_X}x{RES_Y} samples={SAMPLES} count={COUNT} out={OUT}",
      flush=True)

t_sum = 0.0
T0 = time.time()
kept = 0
while kept < COUNT:
    fam = random.choices(FAMILIES, weights=FAM_W, k=1)[0][0]
    clear_objs()
    rec = retint_palette(fam)
    if fam in ("paper", "wall"):
        apply_paper_palette()
    extra = SCENE_FN[fam]()
    z_ref = extra if isinstance(extra, float) else extra[0]
    if fam == "warmflat":
        z_ref, warm = extra
        rec["warm_rgb"] = [round(v, 1) for v in warm]
    k_temp = randomize_lights(z_ref if z_ref else 0.0)
    bpy.context.view_layer.update()

    name = f"neg_{kept:06d}"
    scene.render.filepath = os.path.join(RGB_DIR, name + ".png")
    t0 = time.time()
    bpy.ops.render.render(write_still=True)
    t_sum += time.time() - t0

    # **空标签**：负样本的定义就是"没有蓝/红目标"
    with open(os.path.join(LBL_DIR, name + ".txt"), "w", encoding="utf-8") as fh:
        pass

    loc = cam.location
    rec.update(name=name, family=fam, lamp_k=round(k_temp, 0),
               cam=[round(loc.x / MM, 1), round(loc.y / MM, 1), round(loc.z / MM, 1)],
               exposure=round(float(scene.view_settings.exposure), 3),
               n_obj=len(OBJS))
    meta_fh.write(json.dumps(rec, ensure_ascii=False) + "\n")
    meta_fh.flush()
    stat["fam"][fam] += 1
    kept += 1
    if kept % 20 == 0 or kept == 1:
        el = time.time() - T0
        print(f"[neg] {kept}/{COUNT}  {t_sum / kept * 1000:.0f} ms/张  "
              f"已用 {el / 60:.1f} min  预计还要 {el / kept * (COUNT - kept) / 60:.1f} min",
              flush=True)

meta_fh.close()
avg = t_sum / max(1, kept)
print(f"[neg] 完成 {kept} 张 → {OUT}", flush=True)
print(f"[neg] 单张渲染 {avg * 1000:.0f} ms，总渲染 {t_sum / 60:.1f} min", flush=True)
with open(os.path.join(OUT, "gen_stat.json"), "w", encoding="utf-8") as fh:
    json.dump({"count": kept, "ms_per_img": round(avg * 1000, 1),
               "render_min": round(t_sum / 60, 2), "fam": stat["fam"],
               "samples": SAMPLES, "res": [RES_X, RES_Y], "engine": ENGINE,
               "seed": SEED, "fov_h_deg": FOV_H,
               "note": "所有图 labels/ 都是空文件（YOLO 负样本）；"
                       "色垫家族（红 338~18° / 蓝 185~245°）内的颜色饱和被压到 <=0.10"},
              fh, ensure_ascii=False, indent=2)
print("[neg] gen_stat.json 写好", flush=True)
