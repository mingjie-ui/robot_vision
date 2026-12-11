"""
blender_zone2_lit.py —— 「真实光照」版区域二合成器（③ 的主体）

和 tools\\blender_zone2.py 的差别（**只改这三件，其余逐行照抄**，方便对照）
--------------------------------------------------------------------
1. **色垫基色不再固定 206°**，改成从 `runs\\lit\\blue_stats.json`（① 实测的真实蓝分布）
   撒出来的三段混合：
       40%  "真实褪色"   H 170~195  S 0.10~0.22  V 0.72~0.95   ← 实测现场最多的样子
       35%  "实测中段"   H 178~205  S 0.22~0.45  V 0.60~0.92
       25%  "色卡鲜艳"   H 196~216  S 0.40~0.62  V 0.55~0.90   ← 数字色卡 #A9CBE5 H=206
   如果实测 JSON 在，三段区间的中心/宽度按实测的 H/S/V 分位数自动挪（加照片就自动跟随）；
   红区同理（实测真实红纸 R−B 是 +89~+116、H≈0±4°，所以红一直是高饱和）。
2. **光照范围加大**：色温 2800~7500 K、曝光 ±2 档、环境光/补光跨度都放宽，
   并且加"局部补光"（一盏小面光贴着某一角打）。
3. **场景多了一种 `paper`**（占 --paper-frac，默认 0.6）：**独立的彩纸平铺在地砖上**，
   没有 1500 mm 正式场地、没有白入口区、没有胶带 —— 这正是 `决策训练素材` 里 20 张实拍
   的样子（一块/两块纸，周围全是很亮的水泥地砖）。原来的 `field` 场景保留（40%），
   因为 `field_live.jpg` 那种正式场地工况不能掉。
   地砖地面按实测配色：真实地面是 BGR≈(109,120,119)、**B−R = −9.7**（负的！），
   而真实蓝纸 B−R ≥ +8 —— 这个符号差就是模型该学的判别式，合成器必须复刻。

位姿分层（照抄原脚本的 regime 表，只把 `far` 段再拉远、`graze` 权重加大）
--------------------------------------------------------------------
用户点名的失败工况是「小目标 + 大斜角 / 透视压缩」，所以：
  * `small` 新增 0.20：色垫占画面 3%~10%（原 `far` 是 8~32° 俯角，经常 >10%）
  * `graze` 权重 0.10 → 0.16，俯角 0~14°，纸被压成一条
  * 其余 near/mid/far/oblique 权重相应缩小

用法
----
    D:\\blender\\blender-5.2.3-windows-x64\\blender.exe -b -P tools\\blender_zone2_lit.py -- ^
        --out D:\\robot_vision\\runs\\zone2_lit_raw --count 700 --seed 31 --paper-frac 0.6

输出（给 pc\\lit_post.py 做后处理）
    <out>\\rgb\\zl_000000.png / <out>\\labels\\zl_000000.txt / <out>\\poses.jsonl
"""

import json
import math
import os
import random
import sys
import time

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


ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
OUT = os.path.abspath(arg("--out", os.path.join(ROOT, "runs", "zone2_lit_raw")))
COUNT = arg("--count", 300, cast=int)
RES = arg("--res", [640, 480], n=2, cast=int)
SAMPLES = arg("--samples", 12, cast=int)
SEED = arg("--seed", 31, cast=int)
FOV_H = arg("--fov", 65.0, cast=float)
RAYTRACE = arg("--raytrace", 0, cast=int)
EMPTY_FRAC = arg("--empty-frac", 0.10, cast=float)
PAPER_FRAC = arg("--paper-frac", 0.60, cast=float)
STATS_JSON = arg("--blue-stats", os.path.join(ROOT, "runs", "lit", "blue_stats.json"))

# ---------------------------------------------------------------- 场地（规则 V1.3 图 2，单位 mm）
FIELD = 1500.0
SPLIT_Y = 750.0
PAD_W = 750.0
TAPE = 20.0
START_FRAME = 350.0
START_EDGE_GAP = 75.0

MM = 0.001
RES_X, RES_Y = RES

random.seed(SEED)

RGB_DIR = os.path.join(OUT, "rgb")
LBL_DIR = os.path.join(OUT, "labels")
os.makedirs(RGB_DIR, exist_ok=True)
os.makedirs(LBL_DIR, exist_ok=True)

# ---------------------------------------------------------------- ① 实测色（读不到就用任务书的保守值）
MEAS = {}
try:
    with open(STATS_JSON, encoding="utf-8") as fh:
        MEAS = json.load(fh).get("summary", {})
except Exception as e:                                   # noqa: BLE001
    print(f"[zl] 读不到 {STATS_JSON}（{e}）→ 用任务书的保守区间", flush=True)

BLUE_H = [175.0, 215.0]
BLUE_S = [0.10, 0.60]
BLUE_V = [0.50, 0.98]
RED_H = [-8.0, 8.0]
RED_S = [0.45, 0.95]
RED_V = [0.50, 0.95]
if MEAS.get("blue"):
    b = MEAS["blue"]
    # 实测的 min/max 当外层边界，均值当中段中心。用 60% 的实测宽度套在基色上：
    # 渲染出来的观测值还会被后处理再拉一次，所以这里不直接贴到实测端点。
    lo, hi = float(b["H"][0]), float(b["H"][1])
    BLUE_H = [max(150.0, lo - 6.0), min(225.0, hi + 10.0)]
    BLUE_S = [max(0.06, float(b["S"][0]) * 0.85), min(0.85, float(b["S"][1]) * 1.05)]
    BLUE_V = [max(0.35, float(b["V"][0]) * 0.80), min(1.0, float(b["V"][1]) * 1.02)]
if MEAS.get("red"):
    r = MEAS["red"]
    RED_H = [-8.0, 8.0]                                  # 真实红纸恒在 0° 附近，不跟随
    RED_S = [0.45, min(0.98, float(r["S"][1]) * 1.05 or 0.95)]
print(f"[zl] 实测色 → 蓝 H{BLUE_H} S{BLUE_S} V{BLUE_V}；红 H{RED_H} S{RED_S}", flush=True)


# ---------------------------------------------------------------- 清场 + 渲染设置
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
    for attr, val in (("taa_render_samples", SAMPLES),
                      ("use_shadows", True),
                      ("use_raytracing", bool(RAYTRACE)),
                      ("use_gtao", False)):
        try:
            setattr(scene.eevee, attr, val)
        except Exception:
            pass
elif ENGINE == "CYCLES":
    scene.cycles.samples = SAMPLES
    scene.cycles.device = "CPU"
    scene.cycles.use_denoising = False


# ---------------------------------------------------------------- 颜色工具
def srgb_to_linear(c):
    out = []
    for v in c:
        v = float(v) / 255.0
        out.append(v / 12.92 if v <= 0.04045 else ((v + 0.055) / 1.055) ** 2.4)
    return out


def hsv_to_rgb255(h_deg, s, v):
    import colorsys
    r, g, b = colorsys.hsv_to_rgb((h_deg % 360.0) / 360.0, s, v)
    return [r * 255.0, g * 255.0, b * 255.0]


def sample_pad_color(family):
    """三段混合（见文件头）。返回 (rgb255, h, s, v)。"""
    if family == "blue":
        u = random.random()
        if u < 0.40:            # 真实褪色档
            h = random.uniform(max(160.0, BLUE_H[0] - 8), min(200.0, BLUE_H[0] + 20))
            s = random.uniform(0.10, 0.24)
            v = random.uniform(0.72, 0.96)
        elif u < 0.75:          # 实测中段
            h = random.uniform(BLUE_H[0], BLUE_H[1])
            s = random.uniform(0.22, 0.46)
            v = random.uniform(0.60, 0.93)
        else:                   # 色卡鲜艳档
            h = random.uniform(max(192.0, BLUE_H[1] - 20), BLUE_H[1])
            s = random.uniform(0.40, min(0.72, BLUE_S[1] + 0.10))
            v = random.uniform(0.55, 0.90)
    else:
        h = random.uniform(RED_H[0], RED_H[1])
        s = random.uniform(RED_S[0], RED_S[1])
        v = random.uniform(RED_V[0], RED_V[1])
    s = max(0.02, min(0.98, s))
    v = max(0.10, min(1.0, v))
    return hsv_to_rgb255(h, s, v), h, s, v


# ---------------------------------------------------------------- 材质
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


class ClothMat:
    """布面材质。整个运行期只建几个，每张图只 retint。"""

    def __init__(self, name, weave_mm, wrinkle_mm):
        self.mat, self.nt, self.bsdf = new_mat(name)
        set_in(self.bsdf, ["Metallic"], 0.0)
        tex = self.nt.nodes.new("ShaderNodeTexCoord")
        nz = self.nt.nodes.new("ShaderNodeTexNoise")
        nz.inputs["Scale"].default_value = 1.0 / (wrinkle_mm * MM)
        nz.inputs["Detail"].default_value = 6.0
        nz.inputs["Roughness"].default_value = 0.65
        if "Distortion" in nz.inputs:
            nz.inputs["Distortion"].default_value = 0.6
        self.nt.links.new(tex.outputs["Object"], nz.inputs["Vector"])

        ramp = self.nt.nodes.new("ShaderNodeValToRGB")
        ramp.color_ramp.elements[0].position = 0.30
        ramp.color_ramp.elements[1].position = 0.72
        self.nt.links.new(nz.outputs["Fac"], ramp.inputs["Fac"])
        self.nt.links.new(ramp.outputs["Color"], self.bsdf.inputs["Base Color"])

        vo = self.nt.nodes.new("ShaderNodeTexVoronoi")
        vo.feature = "F1"
        vo.inputs["Scale"].default_value = 1.0 / (weave_mm * MM)
        if "Randomness" in vo.inputs:
            vo.inputs["Randomness"].default_value = 0.9
        self.nt.links.new(tex.outputs["Object"], vo.inputs["Vector"])
        b1 = self.nt.nodes.new("ShaderNodeBump")
        b1.inputs["Distance"].default_value = 0.0012
        self.nt.links.new(vo.outputs["Distance"], b1.inputs["Height"])
        b2 = self.nt.nodes.new("ShaderNodeBump")
        b2.inputs["Distance"].default_value = 0.004
        self.nt.links.new(nz.outputs["Fac"], b2.inputs["Height"])
        self.nt.links.new(b1.outputs["Normal"], b2.inputs["Normal"])
        self.nt.links.new(b2.outputs["Normal"], self.bsdf.inputs["Normal"])
        self.nz, self.ramp, self.b1, self.b2 = nz, ramp, b1, b2

    def retint(self, rgb255, weave_mm=None, wrinkle_mm=None):
        if weave_mm:
            for n in self.nt.nodes:
                if n.type == "TEX_VORONOI":
                    n.inputs["Scale"].default_value = 1.0 / (weave_mm * MM)
        if wrinkle_mm:
            self.nz.inputs["Scale"].default_value = 1.0 / (wrinkle_mm * MM)
        lin = srgb_to_linear(rgb255)
        k0 = random.uniform(0.70, 0.88)
        k1 = random.uniform(1.08, 1.32)
        e = self.ramp.color_ramp.elements
        e[0].color = (min(1, lin[0] * k0), min(1, lin[1] * k0), min(1, lin[2] * k0), 1)
        e[1].color = (min(1, lin[0] * k1), min(1, lin[1] * k1), min(1, lin[2] * k1), 1)
        set_in(self.bsdf, ["Roughness"], random.uniform(0.72, 0.95))
        set_in(self.bsdf, ["Specular IOR Level", "Specular"], random.uniform(0.15, 0.40))
        self.b1.inputs["Strength"].default_value = random.uniform(0.20, 0.60)
        self.b2.inputs["Strength"].default_value = random.uniform(0.12, 0.42)


def flat_material(name, rgb255, rough=(0.75, 0.95)):
    mat, nt, bsdf = new_mat(name)
    lin = srgb_to_linear(rgb255)
    set_in(bsdf, ["Base Color"], (lin[0], lin[1], lin[2], 1.0))
    set_in(bsdf, ["Roughness"], random.uniform(*rough))
    set_in(bsdf, ["Metallic"], 0.0)
    return mat


def add_plane(name, x0, x1, y0, y1, z, mat):
    me = bpy.data.meshes.new(name)
    verts = [(x0 * MM, y0 * MM, z * MM), (x1 * MM, y0 * MM, z * MM),
             (x1 * MM, y1 * MM, z * MM), (x0 * MM, y1 * MM, z * MM)]
    me.from_pydata(verts, [], [(0, 1, 2, 3)])
    me.update()
    ob = bpy.data.objects.new(name, me)
    scene.collection.objects.link(ob)
    ob.data.materials.append(mat)
    return ob


def add_quad(name, quad_mm, z, mat):
    """任意四边形（纸片可以旋转，所以不能用 add_plane 的轴对齐矩形）。"""
    me = bpy.data.meshes.new(name)
    verts = [(x * MM, y * MM, z * MM) for x, y in quad_mm]
    me.from_pydata(verts, [], [(0, 1, 2, 3)])
    me.update()
    ob = bpy.data.objects.new(name, me)
    scene.collection.objects.link(ob)
    ob.data.materials.append(mat)
    return ob


# ---------------------------------------------------------------- 世界 / 光照
world = bpy.data.worlds.new("W")
scene.world = world
world.use_nodes = True
bg = world.node_tree.nodes["Background"]

ceil = bpy.data.objects.new("ceil", bpy.data.lights.new("ceil", "AREA"))
scene.collection.objects.link(ceil)
fill = bpy.data.objects.new("fill", bpy.data.lights.new("fill", "AREA"))
scene.collection.objects.link(fill)
spot = bpy.data.objects.new("spot", bpy.data.lights.new("spot", "AREA"))   # 局部补光
scene.collection.objects.link(spot)


def kelvin_to_rgb(k):
    """色温 → RGB（Tanner Helland 近似），再归一化到"只变色不改亮度"。"""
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


def omni_min():
    return 0.0


def randomize_lights():
    """色温 2800~7500 K、曝光 ±2 档、外加一盏贴角的局部补光。"""
    col, k = kelvin_to_rgb(random.uniform(2800, 7500))
    ceil.data.shape = "RECTANGLE"
    ceil.data.size = random.uniform(0.30, 2.0)
    ceil.data.size_y = random.uniform(0.30, 2.0)
    ceil.data.color = col
    ceil.data.energy = random.uniform(15, 150)
    ceil.location = (random.uniform(-0.8, 2.3), random.uniform(-0.8, 2.3),
                     random.uniform(1.0, 3.4))
    ceil.rotation_euler = Euler((math.radians(random.uniform(-25, 25)),
                                 math.radians(random.uniform(-25, 25)), 0.0))
    fill.data.size = random.uniform(0.35, 1.4)
    fill.data.color = kelvin_to_rgb(random.uniform(3000, 7800))[0]
    fill.data.energy = random.uniform(1.5, 55)
    fill.location = (random.uniform(-1.2, 2.8), random.uniform(-1.2, 2.8),
                     random.uniform(0.4, 2.6))
    # 局部补光：贴着场地某个角打一小片，制造"半边亮半边暗"（实测照片里就有这种）
    spot.data.shape = "RECTANGLE"
    spot.data.size = random.uniform(0.10, 0.55)
    spot.data.size_y = random.uniform(0.10, 0.55)
    spot.data.color = kelvin_to_rgb(random.uniform(2800, 7500))[0]
    spot.data.energy = random.uniform(0, 90)
    sx = random.choice([0.0, FIELD]) + random.uniform(-250, 250)
    sy = random.choice([0.0, FIELD]) + random.uniform(-250, 250)
    spot.location = (sx * MM, sy * MM, random.uniform(0.15, 1.1))
    spot.rotation_euler = Euler((math.radians(random.uniform(-40, 40)),
                                 math.radians(random.uniform(-40, 40)), 0.0))
    bg.inputs["Strength"].default_value = random.uniform(0.02, 0.42)
    amb = random.uniform(0.70, 1.12)
    tint = random.uniform(-0.06, 0.06)
    bg.inputs["Color"].default_value = (0.64 * amb * (1 - tint), 0.66 * amb,
                                        0.70 * amb * (1 + tint), 1.0)
    # 曝光 ±2 档（原版只有 -1.2~+0.7）
    # 覆盖 -2~+2 档，但用三角分布压下极值：均匀分布实测 1/3 的图整片过曝成纯白
    scene.view_settings.exposure = random.triangular(-2.0, 2.0, 0.0)
    try:
        scene.view_settings.view_transform = random.choice(["Standard", "AgX", "AgX"])
    except TypeError:
        pass
    return k


# ---------------------------------------------------------------- 相机
cam_data = bpy.data.cameras.new("cam")
cam_data.sensor_fit = "HORIZONTAL"
cam_data.sensor_width = 3.6
cam_data.lens = (cam_data.sensor_width / 2.0) / math.tan(math.radians(FOV_H) / 2.0)
cam_data.clip_start = 0.005
cam_data.clip_end = 40.0
cam = bpy.data.objects.new("cam", cam_data)
scene.collection.objects.link(cam)
scene.camera = cam

F_PX = (RES_X / 2.0) / math.tan(math.radians(FOV_H) / 2.0)

REGIMES = [
    # name,     weight, h_mm,          pitch_deg,  位置策略
    ("near",    0.20, (80, 300),  (35, 70), "onpad"),
    ("mid",     0.20, (150, 500), (18, 55), "entrance_mid"),
    ("far",     0.12, (200, 500), (8, 32),  "entrance_far"),
    ("oblique", 0.16, (120, 500), (12, 60), "anywhere"),
    ("graze",   0.16, (80, 250),  (0, 14),  "anywhere"),
    ("small",   0.16, (300, 520), (5, 26),  "entrance_far"),
]
REGIME_NAMES = [r[0] for r in REGIMES]
REGIME_W = [r[1] for r in REGIMES]


def sample_pose():
    name, _w, h_rng, p_rng, where = random.choices(REGIMES, weights=REGIME_W, k=1)[0]
    h = random.uniform(*h_rng)
    pitch = random.uniform(*p_rng)
    yaw = random.uniform(-45.0, 45.0)
    roll = random.uniform(-15.0, 15.0)
    if where == "onpad":
        cx = random.uniform(40.0, FIELD - 40.0)
        cy = random.uniform(SPLIT_Y - 60.0, FIELD - 40.0)
    elif where == "entrance_mid":
        cx = random.uniform(60.0, FIELD - 60.0)
        cy = random.uniform(300.0, SPLIT_Y)
    elif where == "entrance_far":
        cx = random.uniform(60.0, FIELD - 60.0)
        cy = random.uniform(40.0, 400.0)
    elif where == "anywhere":
        cx = random.uniform(40.0, FIELD - 40.0)
        cy = random.uniform(40.0, FIELD - 40.0)
    else:
        cx = FIELD / 2 + random.uniform(-START_FRAME / 2, START_FRAME / 2)
        cy = START_EDGE_GAP + START_FRAME / 2 + random.uniform(-40, 40)
    return dict(regime=name, x=cx, y=cy, h=h, pitch=pitch, yaw=yaw, roll=roll)


def place_camera(pose):
    yv = math.radians(pose["yaw"])
    pv = math.radians(pose["pitch"])
    rv = math.radians(pose["roll"])
    fwd = Vector((math.sin(yv) * math.cos(pv), math.cos(yv) * math.cos(pv), -math.sin(pv)))
    right = Vector((math.cos(yv), -math.sin(yv), 0.0))
    up = (fwd.cross(right) * -1.0).normalized()
    right, up = (right * math.cos(rv) + up * math.sin(rv),
                 up * math.cos(rv) - right * math.sin(rv))
    cam.location = Vector((pose["x"] * MM, pose["y"] * MM, pose["h"] * MM))
    m = Matrix.Identity(3)
    for i in range(3):                       # 列 = 相机三轴在世界系下的方向
        m[i][0] = right[i]
        m[i][1] = up[i]
        m[i][2] = (-fwd)[i]
    cam.rotation_euler = m.to_euler()
    bpy.context.view_layer.update()

    global CAM_C, CAM_R, CAM_U, CAM_F
    M = cam.matrix_world
    CAM_C = M.translation.copy()
    CAM_R = Vector((M[0][0], M[1][0], M[2][0])).normalized()
    CAM_U = Vector((M[0][1], M[1][1], M[2][1])).normalized()
    CAM_F = -Vector((M[0][2], M[1][2], M[2][2])).normalized()


# ---------------------------------------------------------------- 解析投影取框
CAM_C = Vector((0, 0, 0))
CAM_R = Vector((1, 0, 0))
CAM_U = Vector((0, 1, 0))
CAM_F = Vector((0, 0, -1))


def clip_polygon_near(quad_mm, eps=1e-6):
    """按"相机前方 depth > eps"半空间裁凸多边形（Sutherland–Hodgman）。"""
    pts = []
    for p in quad_mm:
        d = Vector((p[0] * MM, p[1] * MM, 0.0)) - CAM_C
        pts.append((d.dot(CAM_R), d.dot(CAM_U), d.dot(CAM_F)))
    out = []
    n = len(pts)
    for i in range(n):
        cur, nxt = pts[i], pts[(i + 1) % n]
        ci, ni = cur[2] > eps, nxt[2] > eps
        if ci:
            out.append(cur)
        if ci != ni:
            t = (eps - cur[2]) / (nxt[2] - cur[2])
            out.append(tuple(cur[k] + (nxt[k] - cur[k]) * t for k in range(3)))
    return out


def project_pts(pts):
    out = []
    for (x, y, z) in pts:
        if z <= 1e-9:
            continue
        out.append((F_PX * (x / z) + RES_X / 2.0,
                    RES_Y / 2.0 - F_PX * (y / z)))
    return out


def clip_poly_rect(poly, w, h):
    def seg(a, b, t):
        return (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)

    def clip(pts, axis, bound, ge):
        out = []
        n = len(pts)
        for i in range(n):
            cur, nxt = pts[i], pts[(i + 1) % n]
            ci = (cur[axis] >= bound) if ge else (cur[axis] <= bound)
            ni = (nxt[axis] >= bound) if ge else (nxt[axis] <= bound)
            if ci:
                out.append(cur)
            if ci != ni:
                out.append(seg(cur, nxt, (bound - cur[axis]) / (nxt[axis] - cur[axis])))
        return out

    pts = list(poly)
    for axis, bound, ge in ((0, 0.0, True), (0, float(w), False),
                            (1, 0.0, True), (1, float(h), False)):
        if not pts:
            break
        pts = clip(pts, axis, bound, ge)
    return pts


def quads_to_polys(quads):
    """[(cls, [(x,y),(x,y),(x,y),(x,y)])] → [(cls, visible_poly_px)]。"""
    out = []
    for cls, quad in quads:
        near = clip_polygon_near(quad)
        if len(near) < 3:
            continue
        px = project_pts(near)
        if len(px) < 3:
            continue
        vis = clip_poly_rect(px, RES_X - 1, RES_Y - 1)
        if len(vis) < 3:
            continue
        out.append((cls, vis))
    return out


def field_quads(red_left):
    rects = ([(1, 0, SPLIT_Y, PAD_W, FIELD), (0, PAD_W, SPLIT_Y, FIELD, FIELD)]
             if red_left else
             [(0, 0, SPLIT_Y, PAD_W, FIELD), (1, PAD_W, SPLIT_Y, FIELD, FIELD)])
    return [(cls, [(x0, y0), (x1, y0), (x1, y1), (x0, y1)])
            for cls, x0, y0, x1, y1 in rects]


MIN_SIDE_PX = 18.0
MIN_AREA_FRAC = 0.004


def poly_to_box(vis):
    xs = [p[0] for p in vis]
    ys = [p[1] for p in vis]
    bx0, bx1 = max(0.0, min(xs)), min(RES_X - 1.0, max(xs))
    by0, by1 = max(0.0, min(ys)), min(RES_Y - 1.0, max(ys))
    if bx1 - bx0 < MIN_SIDE_PX or by1 - by0 < MIN_SIDE_PX:
        return None
    a = 0.0
    for i in range(len(vis)):
        x1_, y1_ = vis[i]
        x2_, y2_ = vis[(i + 1) % len(vis)]
        a += x1_ * y2_ - x2_ * y1_
    a = abs(a) / 2.0 / (RES_X * RES_Y)
    if a < MIN_AREA_FRAC:
        return None
    return bx0, by0, bx1, by1, a


# ---------------------------------------------------------------- 两种场景
mat_floor = flat_material("mat_floor", (56, 56, 60), rough=(0.85, 0.98))
add_plane("floor", -4000, 6000, -4000, 6000, -3.0, mat_floor)

mat_entry = ClothMat("mat_entry", weave_mm=2.2, wrinkle_mm=26.0)
entry_ob = add_plane("entry", 0, FIELD, 0, SPLIT_Y, 0.0, mat_entry.mat)
entry_ob.hide_render = True                       # paper 场景要关掉

mat_blue = ClothMat("mat_blue", weave_mm=2.2, wrinkle_mm=22.0)
mat_red = ClothMat("mat_red", weave_mm=2.2, wrinkle_mm=22.0)
pad_left = add_plane("pad_left", 0, PAD_W, SPLIT_Y, FIELD, 0.2, mat_red.mat)
pad_right = add_plane("pad_right", PAD_W, FIELD, SPLIT_Y, FIELD, 0.2, mat_blue.mat)

mat_tape = flat_material("mat_tape", (92, 90, 86), rough=(0.55, 0.85))
tape_obs = []
for (x0, x1, y0, y1) in [
        (FIELD / 2 - TAPE / 2, FIELD / 2 + TAPE / 2, SPLIT_Y, FIELD),
        (0, FIELD, SPLIT_Y - TAPE / 2, SPLIT_Y + TAPE / 2),
        (0, TAPE, 0, FIELD), (FIELD - TAPE, FIELD, 0, FIELD),
        (0, FIELD, 0, TAPE), (0, FIELD, FIELD - TAPE, FIELD)]:
    tape_obs.append(add_plane("tape", x0, x1, y0, y1, 0.45, mat_tape))

# ---- paper 场景：地砖 + 可旋转纸片 ----
# 实测真实地面 BGR(109,120,119) → RGB(119,120,109)，V≈0.47，**B 最低**
mat_tile = ClothMat("mat_tile", weave_mm=1.1, wrinkle_mm=180.0)
mat_tile.retint([122, 124, 112])
tile_grid = add_plane("tile_grid", -2500, 3500, -2500, 3500, -1.0, mat_tile.mat)
tile_grid.hide_render = True
mat_grout = flat_material("mat_grout", (74, 76, 72), rough=(0.85, 0.98))
grout_obs = []
GRID = 600.0
gi = 0
x = -2400.0
while x <= 3400.0:
    grout_obs.append(add_plane(f"grout{gi}", x - 4, x + 4, -2400, 3400, -0.6, mat_grout))
    grout_obs.append(add_plane(f"grout{gi}b", -2400, 3400, x - 4, x + 4, -0.65, mat_grout))
    for ob in grout_obs[-2:]:
        ob.hide_render = True
    x += GRID
    gi += 1

paper_obs = []


def build_paper_sheets(quads_cls):
    """按 quads_cls（[(cls, quad_mm)]）建/更新纸片对象。"""
    global paper_obs
    while len(paper_obs) < len(quads_cls):
        ob = add_quad(f"paper{len(paper_obs)}", [(0, 0), (1, 0), (1, 1), (0, 1)], 0.2,
                      mat_blue.mat)
        paper_obs.append(ob)
    for i, ob in enumerate(paper_obs):
        if i < len(quads_cls):
            cls, quad = quads_cls[i]
            me = bpy.data.meshes.new(f"paper_me{i}")
            verts = [(px * MM, py * MM, 0.25 * MM) for px, py in quad]
            me.from_pydata(verts, [], [(0, 1, 2, 3)])
            me.update()
            ob.data = me
            ob.data.materials.clear()
            ob.data.materials.append((mat_blue if cls == 0 else mat_red).mat)
            ob.hide_render = False
        else:
            ob.hide_render = True


def set_scene_mode(mode):
    field = (mode == "field")
    entry_ob.hide_render = not field
    for ob in tape_obs:
        ob.hide_render = not field
    pad_left.hide_render = not field
    pad_right.hide_render = not field
    tile_grid.hide_render = field
    for ob in grout_obs:
        ob.hide_render = field


def sample_paper_quads():
    """在地面随机位置放 1~2 张可旋转的纸，返回 [(cls, quad_mm)]。"""
    n = 1 if random.random() < 0.55 else 2
    quads = []
    classes = [0, 1]
    random.shuffle(classes)
    for i in range(n):
        w = random.uniform(220.0, 760.0)
        h = random.uniform(220.0, 900.0)
        if random.random() < 0.22:            # 被折/被裁的窄条
            w *= random.uniform(0.25, 0.55)
        cx = random.uniform(120.0, FIELD - 120.0)
        cy = random.uniform(120.0, FIELD - 120.0)
        th = random.uniform(0.0, 360.0)
        c, s = math.cos(math.radians(th)), math.sin(math.radians(th))
        hw, hh = w / 2.0, h / 2.0
        corners = [(-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh)]
        quad = [(cx + px * c - py * s, cy + px * s + py * c) for px, py in corners]
        quads.append((classes[i], quad))
    return quads


def set_colors(red_left, blue_info, red_info):
    left = mat_red if red_left else mat_blue
    right = mat_blue if red_left else mat_red
    pad_left.data.materials.clear()
    pad_left.data.materials.append(left.mat)
    pad_right.data.materials.clear()
    pad_right.data.materials.append(right.mat)
    mat_blue.retint(blue_info[0], weave_mm=random.uniform(1.4, 3.2),
                    wrinkle_mm=random.uniform(12, 34))
    mat_red.retint(red_info[0], weave_mm=random.uniform(1.4, 3.2),
                   wrinkle_mm=random.uniform(12, 34))
    # 地砖也 retint 一下（真实地面亮度在 V 0.39~0.58 之间跳）
    g = random.uniform(0.86, 1.08)
    mat_tile.retint([120 * g, 124 * g, 112 * g])


# ---------------------------------------------------------------- 主循环
RED_LEFT = [True]
kept = 0
attempts = 0
t_sum = 0.0
T0 = time.time()
stat = {"regime": {k: 0 for k in REGIME_NAMES}, "n_cls": [0, 0],
        "n_pads": {}, "area_max": 0.0, "area_hist": [0] * 6,
        "h_min": 1e9, "h_max": -1e9, "pitch_min": 1e9, "pitch_max": -1e9,
        "yaw_min": 1e9, "yaw_max": -1e9, "roll_min": 1e9, "roll_max": -1e9,
        "blue_hsv": [], "small_cnt": 0, "mode": {}}
meta_fh = open(os.path.join(OUT, "poses.jsonl"), "w", encoding="utf-8")

print(f"[zl] engine={ENGINE} res={RES_X}x{RES_Y} samples={SAMPLES} count={COUNT} "
      f"out={OUT} paper_frac={PAPER_FRAC}", flush=True)

while kept < COUNT and attempts < COUNT * 60:
    attempts += 1
    mode = "paper" if random.random() < PAPER_FRAC else "field"
    set_scene_mode(mode)
    empty = random.random() < EMPTY_FRAC
    if empty:
        # 硬负样本：画面里**没有红/蓝**（专门压 "看到偏粉/偏青就报框" 的假阳）
        if mode == "paper":
            pose = dict(regime="empty", x=random.uniform(200.0, FIELD - 200.0),
                        y=random.uniform(200.0, FIELD - 200.0), h=random.uniform(90.0, 450.0),
                        pitch=random.uniform(20.0, 78.0), yaw=random.uniform(-45.0, 45.0),
                        roll=random.uniform(-15.0, 15.0))
        else:
            pose = dict(regime="empty", x=random.uniform(60.0, FIELD - 60.0),
                        y=random.uniform(80.0, 700.0), h=random.uniform(100.0, 450.0),
                        pitch=random.uniform(25.0, 70.0), yaw=random.uniform(-45.0, 45.0),
                        roll=random.uniform(-15.0, 15.0))
        place_camera(pose)
        boxes, vis_list = [], []
        if mode == "paper":
            build_paper_sheets([])
        grey = [random.uniform(150, 235)] * 3
        blue_info = (grey, 0.0, 0.02, 0.9)
        red_info = (grey, 0.0, 0.02, 0.9)
    else:
        pose = sample_pose()
        place_camera(pose)
        quads = field_quads(RED_LEFT[0]) if mode == "field" else sample_paper_quads()
        if mode == "paper":
            build_paper_sheets(quads)
        polys = quads_to_polys(quads)
        boxes, vis_list = [], []
        for cls, vis in polys:
            b = poly_to_box(vis)
            if b:
                boxes.append((cls,) + b[:4])
                vis_list.append((cls, [(round(p[0], 1), round(p[1], 1)) for p in vis],
                                 round(b[4], 4)))
        if not boxes:
            continue
        blue_info = sample_pad_color("blue")
        red_info = sample_pad_color("red")
    set_colors(RED_LEFT[0], blue_info, red_info)
    k_temp = randomize_lights()
    bpy.context.view_layer.update()

    if kept == 0:
        from bpy_extras.object_utils import world_to_camera_view as w2cv
        test_quads = field_quads(RED_LEFT[0])
        for cls, quad in test_quads:
            for (qx, qy) in (quad[0], quad[2]):
                co = w2cv(scene, cam, Vector((qx * MM, qy * MM, 0.0)))
                d = Vector((qx * MM, qy * MM, 0.0)) - CAM_C
                z = d.dot(CAM_F)
                u = F_PX * (d.dot(CAM_R) / z) + RES_X / 2.0
                v = RES_Y / 2.0 - F_PX * (d.dot(CAM_U) / z)
                print(f"[chk] cls={cls} corner=({qx:.0f},{qy:.0f}) "
                      f"blender=({co.x * RES_X:.1f},{(1 - co.y) * RES_Y:.1f},depth={co.z:.4f}) "
                      f"mine=({u:.1f},{v:.1f})", flush=True)

    name = f"zl_{kept:06d}"
    scene.render.filepath = os.path.join(RGB_DIR, name + ".png")
    t0 = time.time()
    bpy.ops.render.render(write_still=True)
    t_sum += time.time() - t0

    with open(os.path.join(LBL_DIR, name + ".txt"), "w", encoding="utf-8") as fh:
        for cls, x0, y0, x1, y1 in boxes:
            fh.write(f"{cls} {(x0 + x1) / 2 / RES_X:.6f} {(y0 + y1) / 2 / RES_Y:.6f} "
                     f"{(x1 - x0) / RES_X:.6f} {(y1 - y0) / RES_Y:.6f}\n")

    rec = dict(name=name, mode=mode, regime=pose["regime"],
               x=round(pose["x"], 1), y=round(pose["y"], 1), h=round(pose["h"], 1),
               pitch=round(pose["pitch"], 2), yaw=round(pose["yaw"], 2),
               roll=round(pose["roll"], 2), red_left=RED_LEFT[0],
               lamp_k=round(k_temp, 0),
               exposure=round(float(scene.view_settings.exposure), 3),
               blue_rgb=[round(v, 1) for v in blue_info[0]],
               red_rgb=[round(v, 1) for v in red_info[0]],
               blue_hsv=[round(blue_info[1], 1), round(blue_info[2], 3), round(blue_info[3], 3)],
               red_hsv=[round(red_info[1], 1), round(red_info[2], 3), round(red_info[3], 3)],
               cls=[b[0] for b in boxes],
               box=[[round(v, 1) for v in b[1:]] for b in boxes],
               vis=vis_list)
    meta_fh.write(json.dumps(rec, ensure_ascii=False) + "\n")
    meta_fh.flush()

    stat["regime"][pose["regime"]] = stat["regime"].get(pose["regime"], 0) + 1
    stat["mode"][mode] = stat["mode"].get(mode, 0) + 1
    stat["n_pads"][str(len(boxes))] = stat["n_pads"].get(str(len(boxes)), 0) + 1
    for cls in rec["cls"]:
        stat["n_cls"][cls] += 1
    for _cls, _poly, a in vis_list:
        if 0.03 <= a <= 0.10:
            stat["small_cnt"] += 1
            break
    amax = max([v[2] for v in vis_list], default=0.0)
    stat["area_max"] = max(stat["area_max"], amax)
    stat["area_hist"][min(5, int(amax / 0.2))] += 1
    if 0 in rec["cls"]:
        stat["blue_hsv"].append(rec["blue_hsv"])
    for key in ("h", "pitch", "yaw", "roll"):
        stat[f"{key}_min"] = min(stat[f"{key}_min"], pose[key])
        stat[f"{key}_max"] = max(stat[f"{key}_max"], pose[key])

    RED_LEFT[0] = not RED_LEFT[0]
    kept += 1
    if kept % 20 == 0 or kept == 1:
        el = time.time() - T0
        print(f"[zl] {kept}/{COUNT}  {t_sum / kept * 1000:.0f} ms/张  "
              f"已用 {el / 60:.1f} min  预计还要 {el / kept * (COUNT - kept) / 60:.1f} min",
              flush=True)

meta_fh.close()
avg = t_sum / max(1, kept)
print(f"[zl] 完成 {kept} 张（尝试 {attempts} 次）→ {OUT}", flush=True)
print(f"[zl] 单张渲染 {avg * 1000:.0f} ms，总渲染 {t_sum / 60:.1f} min", flush=True)
with open(os.path.join(OUT, "gen_stat.json"), "w", encoding="utf-8") as fh:
    json.dump({"count": kept, "attempts": attempts, "ms_per_img": round(avg * 1000, 1),
               "render_min": round(t_sum / 60, 2), "stat": stat,
               "samples": SAMPLES, "res": [RES_X, RES_Y], "engine": ENGINE,
               "seed": SEED, "fov_h_deg": FOV_H, "paper_frac": PAPER_FRAC,
               "palette": dict(blue_h=BLUE_H, blue_s=BLUE_S, blue_v=BLUE_V,
                               red_h=RED_H, red_s=RED_S, red_v=RED_V,
                               src=STATS_JSON)}, fh, ensure_ascii=False, indent=2)
print("[zl] gen_stat.json 写好", flush=True)
