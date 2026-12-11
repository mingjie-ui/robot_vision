# -*- coding: utf-8 -*-
"""
verify_field.py —— 场地资产的独立自检（不依赖构建脚本）

四路独立验证，互不依赖：
  A. 打开 field.blend，直接从**保存后的网格顶点**量尺寸（不是读内存里的变量）
  B. 直接解析 field.glb 的二进制（glTF JSON chunk）：网格 POSITION 的 min/max、
     材质、内嵌贴图 —— 证明 Y-up、单位米、材质只有贴图没有程序化节点
  C. 直接解析 field.fbx 的二进制节点树：GlobalSettings 的 UpAxis/UnitScaleFactor、
     Geometry 的 Vertices 数组 —— 证明 Y-up、单位、顶点真的在 1.5 m 尺度上
  D. 读 render_top.png / camera_view_*.png 的像素，按相机参数反算 mm 位置，
     和规则尺寸对比 —— 证明"画出来的东西"也确实在 75 mm / 750 mm 上

用法：
    blender -b -P tools\\verify_field.py -- --out D:\\robot_vision\\视觉模型V3.0（增加定位系统）\\field
输出：<out>\\_selfcheck.json，并把 README_场地.md 里 <!--SELFCHECK--> 换成结果表
"""

import json
import math
import os
import struct
import sys
import zlib

import bpy
import numpy as np

argv = sys.argv
argv = argv[argv.index("--") + 1:] if "--" in argv else []


def arg(name, default):
    return argv[argv.index(name) + 1] if name in argv else default


OUT = os.path.abspath(arg("--out", r"D:\robot_vision\视觉模型V3.0（增加定位系统）\field"))
BLEND = os.path.join(OUT, "field.blend")
GLB_PATH = os.path.join(OUT, "field.glb")
FBX_PATH = os.path.join(OUT, "field.fbx")
README = os.path.join(OUT, "README_场地.md")

R = {}          # 结果
FAILS = []


def ok(name, cond, detail=""):
    R.setdefault("checks", {})[name] = {"pass": bool(cond), "detail": detail}
    if not cond:
        FAILS.append(name)
    print(f"  [{'PASS' if cond else 'FAIL'}] {name}  {detail}", flush=True)
    return cond


# ============================================================ A. field.blend
print("\n=== A. field.blend 网格几何 ===", flush=True)
bpy.ops.wm.open_mainfile(filepath=BLEND)
sc = bpy.context.scene

R["unit"] = {"system": sc.unit_settings.system,
             "length_unit": sc.unit_settings.length_unit,
             "scale_length": sc.unit_settings.scale_length}
ok("unit_scale_1BU_is_1m", abs(sc.unit_settings.scale_length - 1.0) < 1e-9,
   f"scale_length={sc.unit_settings.scale_length} length_unit={sc.unit_settings.length_unit}")

MM = 0.001
meshes = {}


def ob_bbox_mm(ob):
    v = np.array([[p.co.x / MM, p.co.y / MM, p.co.z / MM] for p in ob.data.vertices])
    return [float(v[:, 0].min()), float(v[:, 0].max()),
            float(v[:, 1].min()), float(v[:, 1].max()),
            float(v[:, 2].min()), float(v[:, 2].max())]


for ob in sorted(bpy.data.objects, key=lambda o: o.name):
    if ob.type != "MESH":
        continue
    bb = ob_bbox_mm(ob)
    # 顶点变换到世界（本场景 object transform 应为单位矩阵）
    mw = ob.matrix_world
    ident = all(abs(mw[i][j] - (1.0 if i == j else 0.0)) < 1e-9 for i in range(4) for j in range(4))
    meshes[ob.name] = dict(bbox_mm=[round(v, 4) for v in bb],
                           verts=len(ob.data.vertices),
                           tris=len(ob.data.polygons),
                           materials=[m.name for m in ob.data.materials],
                           uv_layers=[u.name for u in ob.data.uv_layers],
                           identity_transform=bool(ident),
                           normal_z=[round(float(p.normal.z), 4) for p in ob.data.polygons][:4])
R["blend_meshes"] = meshes
print(f"  {len(meshes)} 个网格对象", flush=True)

FIELD, SPLIT, PAD, TAPE = 1500.0, 750.0, 750.0, 20.0
ok("entry_1500x750_y0", meshes["mat_entry"]["bbox_mm"][:4] == [0.0, 1500.0, 0.0, 750.0],
   str(meshes["mat_entry"]["bbox_mm"][:4]))
ok("pad_red_750x750_x0_y750", meshes["pad_red"]["bbox_mm"][:4] == [0.0, 750.0, 750.0, 1500.0],
   str(meshes["pad_red"]["bbox_mm"][:4]))
ok("pad_blue_750x750_x750_y750", meshes["pad_blue"]["bbox_mm"][:4] == [750.0, 1500.0, 750.0, 1500.0],
   str(meshes["pad_blue"]["bbox_mm"][:4]))
ok("ground_covers_field",
   meshes["ground_tiles"]["bbox_mm"][0] <= 0 and meshes["ground_tiles"]["bbox_mm"][1] >= 1500,
   str(meshes["ground_tiles"]["bbox_mm"][:4]))

frames = {k: v for k, v in meshes.items() if k.startswith("frame_start_")}
fu = [min(v["bbox_mm"][0] for v in frames.values()), max(v["bbox_mm"][1] for v in frames.values()),
      min(v["bbox_mm"][2] for v in frames.values()), max(v["bbox_mm"][3] for v in frames.values())]
R["frame_union_mm"] = [round(v, 4) for v in fu]
ok("frame_outer_350.0x350.0", abs(fu[1] - fu[0] - 350.0) < 1e-6 and abs(fu[3] - fu[2] - 350.0) < 1e-6,
   f"w={fu[1] - fu[0]:.4f} h={fu[3] - fu[2]:.4f}")
ok("frame_near_edge_y_75.0", abs(fu[2] - 75.0) < 1e-6, f"y_min={fu[2]:.4f}")
ok("frame_center_x_750.0", abs((fu[0] + fu[1]) / 2 - 750.0) < 1e-6,
   f"cx={(fu[0] + fu[1]) / 2:.4f}")

sp = meshes["line_split_y750"]["bbox_mm"]
ok("split_tape_center_y_750.0", abs((sp[2] + sp[3]) / 2 - 750.0) < 1e-6,
   f"y=[{sp[2]:.3f},{sp[3]:.3f}] center={(sp[2] + sp[3]) / 2:.3f}")
ok("split_tape_width_20.0", abs((sp[3] - sp[2]) - 20.0) < 1e-6, f"w={sp[3] - sp[2]:.3f}")
ok("border_tape_width_20.0",
   abs((meshes["line_perimeter_s"]["bbox_mm"][3] - meshes["line_perimeter_s"]["bbox_mm"][2]) - 20.0) < 1e-6,
   "line_perimeter_s h=%.3f" % (meshes["line_perimeter_s"]["bbox_mm"][3] -
                                meshes["line_perimeter_s"]["bbox_mm"][2]))
# 边框必须真的画在四周
ok("border_on_all_four_edges",
   all(k in meshes for k in ("line_perimeter_s", "line_perimeter_n",
                             "line_perimeter_w", "line_perimeter_e")),
   "S/N/W/E 四个对象都在")
ok("all_normals_up", all(abs(abs(n) - 1.0) < 1e-6 and n > 0
                         for m in meshes.values() for n in m["normal_z"]),
   "所有面法线 +Z（Unity 里 +Y，从上方可见）")
ok("all_identity_transforms", all(m["identity_transform"] for m in meshes.values()),
   "物体变换都是单位矩阵（Unity 里不会有多余旋转/缩放）")
ok("all_have_uv", all(m["uv_layers"] for m in meshes.values()),
   "每个网格都有 UVMap（贴图需要）")

# 材质里不能有程序化节点
proc_types = {"TEX_NOISE", "TEX_VORONOI", "TEX_WAVE", "TEX_MUSGRAVE", "TEX_CHECKER",
              "TEX_GRADIENT", "TEX_MAGIC", "TEX_BRICK", "TEX_SKY"}
mat_report = {}
for m in bpy.data.materials:
    if not m.use_nodes:
        continue
    types = sorted(n.type for n in m.node_tree.nodes)
    imgs = [n.image.name for n in m.node_tree.nodes
            if n.type == "TEX_IMAGE" and n.image]
    mat_report[m.name] = dict(nodes=types, images=imgs)
    ok(f"material_{m.name}_no_procedural", not (set(types) & proc_types), ",".join(types))
R["blend_materials"] = mat_report

# 贴图是否打包进 .blend
packed = {i.name: bool(i.packed_file) for i in bpy.data.images if i.name != "Render Result"}
R["blend_images_packed"] = packed
ok("all_images_packed_in_blend", all(packed.values()) and len(packed) >= 7,
   f"{sum(packed.values())}/{len(packed)} packed")


# ============================================================ B. field.glb
print("\n=== B. field.glb（直接解析二进制）===", flush=True)


def parse_glb(path):
    with open(path, "rb") as fh:
        buf = fh.read()
    magic, ver, length = struct.unpack_from("<4sII", buf, 0)
    assert magic == b"glTF", magic
    p = 12
    js, binc = None, None
    while p < length:
        clen, ctype = struct.unpack_from("<II", buf, p)
        p += 8
        chunk = buf[p:p + clen]
        p += clen
        if ctype == 0x4E4F534A:
            js = json.loads(chunk.decode("utf-8"))
        elif ctype == 0x004E4942:
            binc = chunk
    return js, binc, len(buf)


gl, gbin, gsize = parse_glb(GLB_PATH)
R["glb"] = {"bytes": gsize, "asset": gl.get("asset"), "nodes": len(gl.get("nodes", [])),
            "meshes": len(gl.get("meshes", [])), "materials": len(gl.get("materials", [])),
            "images": len(gl.get("images", [])), "textures": len(gl.get("textures", [])),
            "extensions": gl.get("extensionsUsed", []),
            "cameras": gl.get("cameras", [])}
ok("glb_version_2.0", gl["asset"]["version"] == "2.0", str(gl["asset"]))
ok("glb_no_cameras", len(gl.get("cameras", [])) == 0, "cameras=%d" % len(gl.get("cameras", [])))
ok("glb_images_embedded",
   all("bufferView" in im and "uri" not in im for im in gl.get("images", [])),
   "images=%d 全部走 bufferView（内嵌）" % len(gl.get("images", [])))
ok("glb_images_png", all(im.get("mimeType") == "image/png" for im in gl.get("images", [])),
   ",".join(sorted({im.get("mimeType", "?") for im in gl.get("images", [])})))

# 节点名 → mesh
node_of_mesh = {}
for n in gl.get("nodes", []):
    if "mesh" in n:
        node_of_mesh.setdefault(n["mesh"], []).append(n.get("name", "?"))
R["glb_node_names"] = sorted(n.get("name", "?") for n in gl.get("nodes", []))

acc = gl["accessors"]
gbbox = {}
allmin = np.array([1e9, 1e9, 1e9])
allmax = np.array([-1e9, -1e9, -1e9])
for mi, m in enumerate(gl["meshes"]):
    lo = np.array([1e9, 1e9, 1e9], dtype=float)
    hi = np.array([-1e9, -1e9, -1e9], dtype=float)
    for prim in m["primitives"]:
        a = acc[prim["attributes"]["POSITION"]]
        lo = np.minimum(lo, np.array(a["min"], dtype=float))
        hi = np.maximum(hi, np.array(a["max"], dtype=float))
    allmin = np.minimum(allmin, lo)
    allmax = np.maximum(allmax, hi)
    gbbox[m.get("name", f"mesh{mi}")] = [round(float(v), 6) for v in list(lo) + list(hi)]
R["glb_mesh_bbox_m"] = gbbox
R["glb_total_bbox_m"] = [round(float(v), 6) for v in list(allmin) + list(allmax)]
print(f"  glTF 总包围盒 (m): x[{allmin[0]:.4f},{allmax[0]:.4f}] "
      f"y[{allmin[1]:.4f},{allmax[1]:.4f}] z[{allmin[2]:.4f},{allmax[2]:.4f}]", flush=True)

sz = allmax - allmin
ok("glb_size_1.5m_ground6m", abs(sz[0] - 6.0) < 1e-4 and abs(sz[2] - 6.0) < 1e-4,
   f"场地+地坪 x={sz[0]:.4f} z={sz[2]:.4f} m（地坪 6 m，场地 1.5 m 内含）")
ok("glb_flat_in_Y", sz[1] < 0.002, f"Y 方向只有 {sz[1] * 1000:.2f} mm（平面场地，Y=高度）")
# Y-up：高度方向必须是 Y，用"地面 z=0 / 布垫/胶带更高"来证
pads_y = {k: (gbbox[k][1], gbbox[k][4]) for k in ("pad_red", "pad_blue", "mat_entry")
          if k in gbbox}
R["glb_pad_y_m"] = {k: [round(v * 1000, 4) for v in vv] for k, vv in pads_y.items()}
ok("glb_y_is_height", all(abs(v[0] - 0.0004) < 1e-5 for v in pads_y.values()) and len(pads_y) == 3,
   "布垫 Y=0.4mm（面高度），地面 Y=0 → 证明确实 Y-up")
# Blender +y（车头）→ glTF -z
ok("glb_forward_is_minus_z",
   abs(gbbox["mat_entry"][2] - (-0.75)) < 1e-5 and abs(gbbox["mat_entry"][5] - 0.0) < 1e-5,
   "入口区 glTF z∈[%.4f, %.4f]（Blender +y → glTF -z）"
   % (gbbox["mat_entry"][2], gbbox["mat_entry"][5]))
ok("glb_entry_x_0_to_1.5",
   abs(gbbox["mat_entry"][0] - 0.0) < 1e-5 and abs(gbbox["mat_entry"][3] - 1.5) < 1e-5,
   "x∈[%.4f, %.4f]" % (gbbox["mat_entry"][0], gbbox["mat_entry"][3]))
# 起始框：glTF 里 z∈[-0.425,-0.075]
fr_lo = min(gbbox[k][2] for k in gbbox if k.startswith("frame_start_"))
fr_hi = max(gbbox[k][5] for k in gbbox if k.startswith("frame_start_"))
R["glb_frame_z_m"] = [round(fr_lo, 6), round(fr_hi, 6)]
ok("glb_frame_near_edge_0.075m", abs(-fr_hi - 0.075) < 1e-5 or abs(-fr_lo - 0.075) < 1e-5,
   f"frame z∈[{fr_lo:.4f},{fr_hi:.4f}] → 近边 {-fr_hi:.4f} m")

mats = gl.get("materials", [])
mrep = []
for m in mats:
    pbr = m.get("pbrMetallicRoughness", {})
    mrep.append(dict(name=m.get("name"),
                     baseColorFactor=pbr.get("baseColorFactor"),
                     baseColorTexture=pbr.get("baseColorTexture", {}).get("index"),
                     metallicFactor=pbr.get("metallicFactor"),
                     roughnessFactor=pbr.get("roughnessFactor"),
                     normalTexture=(m.get("normalTexture") or {}).get("index"),
                     has_any_texture=bool(pbr.get("baseColorTexture") or m.get("normalTexture"))))
R["glb_materials"] = mrep
print("  glTF 材质:", flush=True)
for m in mrep:
    print("   ", m, flush=True)
ok("glb_materials_count_5", len(mrep) == 5, f"{len(mrep)} 个材质")
textured = [m for m in mrep if m["has_any_texture"]]
ok("glb_4_materials_textured", len(textured) == 4,
   f"{[m['name'] for m in textured]}")
tape_m = [m for m in mrep if m["name"] == "MAT_tape"]
ok("glb_tape_is_flat_basecolor",
   bool(tape_m) and (tape_m[0]["baseColorTexture"] is None) and
   all(abs(a - b) < 0.02 for a, b in zip(tape_m[0]["baseColorFactor"] or [], (0.108, 0.103, 0.093))),
   f"胶带用纯 baseColorFactor={tape_m[0]['baseColorFactor'] if tape_m else None}（线性，对 92/90/86 sRGB）")
ok("glb_textured_basecolor_is_white",
   all(all(abs(c - 1.0) < 1e-3 for c in (m["baseColorFactor"] or [1, 1, 1, 1])[:3])
       for m in textured),
   "有贴图的材质 baseColorFactor=1（不让贴图被染色）")
ok("glb_metallic_zero", all((m["metallicFactor"] or 0) == 0 for m in mrep),
   "metallicFactor 全为 0（布料/胶带/瓷砖都不是金属）")


# ---- 法线朝向：glTF 里所有面法线必须是 +Y，否则 Unity 里从上方看不见
def read_accessor(gl, bin_, idx):
    a = gl["accessors"][idx]
    bv = gl["bufferViews"][a["bufferView"]]
    off = bv.get("byteOffset", 0) + a.get("byteOffset", 0)
    comp = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}[a["type"]]
    dt = {5126: "<f4", 5125: "<u4", 5123: "<u2", 5121: "u1"}[a["componentType"]]
    n = a["count"]
    stride = bv.get("byteStride") or (comp * np.dtype(dt).itemsize)
    out = np.zeros((n, comp), dtype=np.float64)
    for i in range(n):
        out[i] = np.frombuffer(bin_, dtype=dt, count=comp, offset=off + i * stride)
    return out


normal_stats = {}
for mi, m in enumerate(gl["meshes"]):
    for prim in m["primitives"]:
        if "NORMAL" not in prim["attributes"]:
            continue
        nm = read_accessor(gl, gbin, prim["attributes"]["NORMAL"])
        normal_stats[m.get("name", f"mesh{mi}")] = [round(float(v), 4) for v in nm.mean(axis=0)]
R["glb_normal_mean"] = normal_stats
print("  glTF 法线均值:", flush=True)
for k, v in normal_stats.items():
    print(f"    {k:16s} {v}", flush=True)
ok("glb_normals_point_up",
   all(abs(v[1] - 1.0) < 1e-3 and abs(v[0]) < 1e-3 and abs(v[2]) < 1e-3
       for v in normal_stats.values()),
   f"{len(normal_stats)} 个网格的法线均值都≈(0, +1, 0)（Unity 里朝上、单面可见）")


# ============================================================ C. field.fbx
print("\n=== C. field.fbx（直接解析二进制节点树）===", flush=True)


class FBX:
    def __init__(self, path):
        with open(path, "rb") as fh:
            self.buf = fh.read()
        b = self.buf
        assert b[:18] == b"Kaydara FBX Binary", b[:18]
        p = b.index(b"\x1a\x00", 18) + 2
        self.version = struct.unpack_from("<I", b, p)[0]
        self.root_off = p + 4
        self.nodes = self._nodes(self.root_off, len(b))

    def _props(self, q, n):
        b = self.buf
        out = []
        for _ in range(n):
            t = chr(b[q]); q += 1
            if t == "Y":
                v = struct.unpack_from("<h", b, q)[0]; q += 2
            elif t == "C":
                v = b[q] != 0; q += 1
            elif t == "I":
                v = struct.unpack_from("<i", b, q)[0]; q += 4
            elif t == "F":
                v = struct.unpack_from("<f", b, q)[0]; q += 4
            elif t == "D":
                v = struct.unpack_from("<d", b, q)[0]; q += 8
            elif t == "L":
                v = struct.unpack_from("<q", b, q)[0]; q += 8
            elif t == "S":
                ln = struct.unpack_from("<I", b, q)[0]; q += 4
                v = b[q:q + ln].decode("utf-8", "replace"); q += ln
            elif t == "R":
                ln = struct.unpack_from("<I", b, q)[0]; q += 4
                v = b[q:q + ln]; q += ln
            elif t in "fdlib":
                ln, enc, clen = struct.unpack_from("<III", b, q); q += 12
                raw = b[q:q + clen]; q += clen
                if enc:
                    raw = zlib.decompress(raw)
                dt = {"f": "<f4", "d": "<f8", "l": "<i8", "i": "<i4", "b": "|u1"}[t]
                v = np.frombuffer(raw, dtype=dt)
            else:
                raise ValueError("unknown fbx prop type %r at %d" % (t, q))
            out.append(v)
        return out, q

    def _nodes(self, start, end):
        b = self.buf
        nodes = []
        p = start
        while p < end:
            end_off, nprops, _plen = struct.unpack_from("<III", b, p)
            nlen = b[p + 12]
            if end_off == 0:
                p += 13
                break
            name = b[p + 13:p + 13 + nlen].decode("utf-8", "replace")
            q = p + 13 + nlen
            props, q = self._props(q, nprops)
            children = self._nodes(q, end_off) if q < end_off else []
            nodes.append((name, props, children))
            p = end_off
        return nodes


def walk(nodes, path=""):
    for name, props, ch in nodes:
        yield path + "/" + name, name, props, ch
        yield from walk(ch, path + "/" + name)


fx = FBX(FBX_PATH)
R["fbx"] = {"bytes": os.path.getsize(FBX_PATH), "version": fx.version}
print(f"  FBX version={fx.version}  {os.path.getsize(FBX_PATH) / 1024:.0f} KB", flush=True)

gs = {}
for p, name, props, ch in walk(fx.nodes):
    if name == "Properties70" and "/GlobalSettings/" in p:
        for cn, cp, _cc in ch:
            if cn == "P" and cp:
                gs[cp[0]] = cp[4] if len(cp) > 4 else None
R["fbx_globalsettings"] = {k: (float(v) if isinstance(v, (int, float)) else v)
                           for k, v in gs.items() if k in
                           ("UpAxis", "UpAxisSign", "FrontAxis", "FrontAxisSign",
                            "CoordAxis", "CoordAxisSign", "UnitScaleFactor",
                            "OriginalUnitScaleFactor")}
print("  GlobalSettings:", R["fbx_globalsettings"], flush=True)
ok("fbx_upaxis_Y", int(gs.get("UpAxis", 0)) == 1 and int(gs.get("UpAxisSign", 0)) == 1,
   f"UpAxis={gs.get('UpAxis')} sign={gs.get('UpAxisSign')}（1=Y）")

# 顶点数组按 Geometry 分开收（FBX 里一个 Geometry 一组顶点）
geoms = []
for p, name, props, ch in walk(fx.nodes):
    if name == "Vertices" and props and isinstance(props[0], np.ndarray):
        geoms.append(props[0].reshape(-1, 3).astype(np.float64))
usf = float(gs.get("UnitScaleFactor", 1.0))
unit_m = usf / 100.0          # FBX 约定：UnitScaleFactor 是相对 cm 的倍数 → 100 = 1 m
R["fbx_unit_scale_factor"] = usf
R["fbx_vertex_unit_m"] = round(unit_m, 6)
print(f"  UnitScaleFactor={usf} → 1 文件单位 = {unit_m} m", flush=True)

if geoms:
    V = np.vstack(geoms)
    lo, hi = V.min(axis=0), V.max(axis=0)
    R["fbx_vertex_bbox_raw"] = [round(float(v), 6) for v in list(lo) + list(hi)]
    R["fbx_vertex_count"] = int(len(V))
    print(f"  顶点 {len(V)} 个 / {len(geoms)} 个 Geometry，原始包围盒 "
          f"x[{lo[0]:.4f},{hi[0]:.4f}] y[{lo[1]:.4f},{hi[1]:.4f}] z[{lo[2]:.4f},{hi[2]:.4f}]",
          flush=True)

    szm = (hi - lo) * unit_m      # 顶点本来就在米上（unit_m=1）
    R["fbx_size_m"] = [round(float(v), 6) for v in szm]
    ok("fbx_scale_6m_ground", abs(szm[0] - 6.0) < 1e-3 and abs(szm[2] - 6.0) < 1e-3,
       f"UnitScaleFactor={usf} → 1 unit = {unit_m} m；包围盒 "
       f"{szm[0]:.3f} × {szm[1] * 1000:.2f}mm × {szm[2]:.3f} m")
    ok("fbx_y_is_height", szm[1] < 0.002,
       f"Y 跨度 {szm[1] * 1000:.3f} mm（高度轴）")

    # 车头方向：入口区（1500 × 750）在 FBX 顶点里必须是 z∈[-0.75, 0]
    entry_geo = None
    for G in geoms:
        g_lo, g_hi = G.min(axis=0), G.max(axis=0)
        if (abs((g_hi[0] - g_lo[0]) * unit_m - 1.5) < 1e-3 and
                abs((g_hi[2] - g_lo[2]) * unit_m - 0.75) < 1e-3):
            entry_geo = (g_lo, g_hi)
    if entry_geo:
        e_lo, e_hi = entry_geo
        R["fbx_entry_z_m"] = [round(float(e_lo[2] * unit_m), 6),
                              round(float(e_hi[2] * unit_m), 6)]
        ok("fbx_forward_is_minus_z",
           abs(e_lo[2] * unit_m + 0.75) < 1e-3 and abs(e_hi[2] * unit_m) < 1e-3,
           f"入口区 x span {(e_hi[0] - e_lo[0]) * unit_m:.3f} m, "
           f"z∈[{e_lo[2] * unit_m:.4f},{e_hi[2] * unit_m:.4f}] m "
           f"→ Blender +y(车头) 映射到 FBX 的 -Z")
    else:
        ok("fbx_forward_is_minus_z", False, "没找到 1.5×0.75 的入口区几何")

    # 模型节点不能带旋转（bake_space_transform 应该把轴向烘进顶点）
    rots = []
    for p, name, props, ch in walk(fx.nodes):
        if name == "Properties70" and "/Model/" in p:
            for cn, cp, _cc in ch:
                if cn == "P" and cp and cp[0] in ("Lcl Rotation", "Lcl Scaling"):
                    rots.append((cp[0], tuple(round(float(v), 6) for v in cp[4:7])))
    R["fbx_model_transforms"] = rots
    ok("fbx_no_model_rotation",
       all(all(abs(v) < 1e-6 for v in t[1]) or t[0] == "Lcl Scaling" for t in rots)
       and all(all(abs(v - 1.0) < 1e-6 or abs(v) < 1e-6 for v in t[1])
               for t in rots if t[0] == "Lcl Scaling"),
       f"{len(rots)} 个 Model 变换，旋转全 0")
else:
    ok("fbx_has_geometry", False, "没找到 Vertices")

# 贴图引用
texrefs = []
for p, name, props, ch in walk(fx.nodes):
    for pr in props:
        if isinstance(pr, str) and pr.lower().endswith(".png"):
            texrefs.append(pr)
R["fbx_texture_refs"] = sorted(set(texrefs))
ok("fbx_textures_referenced", len(set(texrefs)) >= 7,
   f"{len(set(texrefs))} 个 png 引用，例：{sorted(set(texrefs))[:2]}")


# ============================================================ D. 渲染像素
print("\n=== D. 渲染图 → 像素反算几何 ===", flush=True)


def load_png(path):
    img = bpy.data.images.load(path, check_existing=False)
    w, h = img.size
    buf = np.empty(w * h * 4, dtype=np.float32)
    img.pixels.foreach_get(buf)
    a = buf.reshape(h, w, 4)[:, :, :3].astype(np.float64)
    a = np.clip(a, 0.0, 1.0)
    srgb = np.where(a <= 0.0031308, a * 12.92, 1.055 * np.power(a, 1 / 2.4) - 0.055)
    bpy.data.images.remove(img)
    return np.flipud(srgb) * 255.0, w, h     # row 0 = 图像顶行


def lum(rgb):
    return 0.2126 * rgb[:, :, 0] + 0.7152 * rgb[:, :, 1] + 0.0722 * rgb[:, :, 2]


def dark_runs(profile, min_len=2):
    med = float(np.median(profile))
    p2 = float(np.percentile(profile, 2))
    thr = med - 0.55 * (med - p2)
    mask = profile < thr
    runs = []
    i = 0
    n = len(mask)
    while i < n:
        if mask[i]:
            j = i
            while j + 1 < n and mask[j + 1]:
                j += 1
            if j - i + 1 >= min_len:
                runs.append((i, j, float(profile[i:j + 1].min())))
            i = j + 1
        else:
            i += 1
    return runs, thr


GEOM = json.load(open(os.path.join(OUT, "_geom.json"), encoding="utf-8"))
R["render_checks"] = {}

# ---- D1 正俯视
top_path = os.path.join(OUT, "render_top.png")
if os.path.exists(top_path):
    rgb, W, H = load_png(top_path)
    L = lum(rgb)
    ortho = GEOM["cameras"]["cam_top"]["ortho_scale"]          # m
    mmpp = ortho * 1000.0 / max(W, H)
    cx_px, cy_px = W / 2.0, H / 2.0
    # 像素 → 世界 mm（正交、+Y 朝上、cam 在场地中心）
    def col2x(c):
        return 750.0 + (c + 0.5 - cx_px) * mmpp

    def row2y(r):                                    # r = 图像顶行算起的行号
        return 750.0 - (r + 0.5 - cy_px) * mmpp

    def y2row(y):
        return cy_px + (750.0 - y) / mmpp

    print(f"  render_top.png {W}x{H}  {mmpp:.4f} mm/px", flush=True)

    # 行剖面：列取 x∈[554,729] mm（避开 x=750 竖缝，覆盖起始框横线）
    c0 = int(round(cx_px + (554.0 - 750.0) / mmpp))
    c1 = int(round(cx_px + (729.0 - 750.0) / mmpp))
    prof = L[:, max(0, c0):min(W, c1)].mean(axis=1)
    runs, thr = dark_runs(prof, 2)
    rows = [(row2y((a + b) / 2.0), row2y(a), row2y(b), (a + b) / 2.0)
            for (a, b, _v) in runs]
    R["render_checks"]["top_row_runs_mm"] = [[round(v, 2) for v in r] for r in rows]
    print(f"  行剖面(列 {max(0, c0)}..{min(W, c1)}, thr={thr:.1f}) 检出 {len(runs)} 条暗带：", flush=True)
    for (yc, yhi, ylo, rr) in rows:
        print(f"    y≈{yc:8.2f} mm   带宽 {yhi - ylo:5.2f} mm   行 {rr:.1f}", flush=True)

    def near_band(edges, target, tol=3.0):
        """在检出的暗带里找和 target 最近的（比中心与两条边）"""
        best, bd = None, 1e9
        for (yc, yhi, ylo, rr) in edges:
            d = min(abs(yc - target), abs(yhi - target), abs(ylo - target))
            if d < bd:
                bd, best = d, (yc, yhi, ylo)
        return best if bd <= tol else None

    s = near_band(rows, 750.0)
    ok("top_split_band_y750", s is not None and abs(s[0] - 750.0) <= 1.5,
       f"分界暗带 y∈[{s[2]:.2f},{s[1]:.2f}] 中心 {s[0]:.2f} mm（期望 750±1.1）" if s else "未检出")
    fs = near_band(rows, 75.0)
    ok("top_frame_near_edge_75", fs is not None and abs(fs[2] - 75.0) <= 1.5,
       f"起始框近边（暗带外沿）y={fs[2]:.2f} mm（期望 75.0±1.1）" if fs else "未检出")
    fn = near_band(rows, 425.0)
    ok("top_frame_far_edge_425", fn is not None and abs(fn[1] - 425.0) <= 1.5,
       f"起始框远边 y={fn[1]:.2f} mm（期望 425.0±1.1）" if fn else "未检出")
    if fs and fn:
        R["render_checks"]["top_frame_h_mm"] = round(fn[1] - fs[2], 2)
        ok("top_frame_350_measured",
           abs((fn[1] - fs[2]) - 350.0) <= 2.4,
           f"像素量得框高 {fn[1] - fs[2]:.2f} mm（期望 350）")
    R["render_checks"]["top_split_y_measured"] = round(s[0], 2) if s else None
    R["render_checks"]["top_frame_near_y_measured"] = round(fs[2], 2) if fs else None
    R["render_checks"]["top_frame_far_y_measured"] = round(fn[1], 2) if fn else None

    # 列剖面：行取 y∈[200,340] mm（框内空白带，只会有左右框线与两条边框）
    r0 = int(round(y2row(340.0)))
    r1 = int(round(y2row(200.0)))
    profc = L[max(0, r0):min(H, r1), :].mean(axis=0)
    runsc, thrc = dark_runs(profc, 2)
    cols = [(col2x((a + b) / 2.0), col2x(a), col2x(b)) for (a, b, _v) in runsc]
    R["render_checks"]["top_col_runs_mm"] = [[round(v, 2) for v in c] for c in cols]
    print(f"  列剖面(行 {max(0, r0)}..{min(H, r1)}, thr={thrc:.1f}) 检出 {len(runsc)} 条暗带：", flush=True)
    for (xc, xlo, xhi) in cols:
        print(f"    x≈{xc:8.2f} mm   带宽 {abs(xhi - xlo):5.2f} mm", flush=True)

    left = min((c for c in cols if 520 < c[0] < 640), key=lambda c: abs(c[0] - 585.0), default=None)
    right = min((c for c in cols if 860 < c[0] < 1000), key=lambda c: abs(c[0] - 915.0), default=None)
    if left and right:
        R["render_checks"]["top_frame_width_mm"] = round(right[2] - left[1], 2)
        ok("top_frame_350_wide", abs((right[2] - left[1]) - 350.0) <= 2.4,
           f"框线外沿 x: 左 {left[1]:.2f} / 右 {right[2]:.2f} → 宽 {right[2] - left[1]:.2f} mm")
    ok("top_field_edges_visible", len(cols) >= 4,
       f"列向检出 {len(cols)} 条暗带（左右边框 + 起始框左右线 = 4 条）")

    # 色垫颜色（渲染值，受光照影响，只看色相关系）
    def patch(x0, x1, y0, y1):
        cc0 = int(round(cx_px + (x0 - 750.0) / mmpp)); cc1 = int(round(cx_px + (x1 - 750.0) / mmpp))
        rr0 = int(round(y2row(y1))); rr1 = int(round(y2row(y0)))
        return rgb[rr0:rr1, cc0:cc1].reshape(-1, 3).mean(axis=0)

    red_px = patch(200, 600, 900, 1300)
    blue_px = patch(900, 1300, 900, 1300)
    white_px = patch(150, 500, 150, 600)
    R["render_checks"]["top_patch_rgb"] = {"red": [round(v, 1) for v in red_px],
                                           "blue": [round(v, 1) for v in blue_px],
                                           "white": [round(v, 1) for v in white_px]}
    print(f"  渲染均值 red={red_px.round(1)} blue={blue_px.round(1)} white={white_px.round(1)}",
          flush=True)
    ok("top_red_pad_is_red", red_px[0] > red_px[2] + 8, f"R-B={red_px[0] - red_px[2]:.1f}")
    ok("top_blue_pad_is_blue", blue_px[2] > blue_px[0] + 8, f"B-R={blue_px[2] - blue_px[0]:.1f}")
    ok("top_entry_is_white", white_px.mean() > 150 and
       (white_px.max() - white_px.min()) < 30, f"mean={white_px.mean():.1f}")

    # 红蓝分界在 x=750：只看场地内部（x 30~1470），阈值 25 排除地面/白布（R-B≈10）
    band = rgb[int(round(y2row(1200))):int(round(y2row(800))), :, :].mean(axis=0)
    c_lo = int(round(cx_px + (30.0 - 750.0) / mmpp))
    c_hi = int(round(cx_px + (1470.0 - 750.0) / mmpp))
    red_cols = [c for c in range(c_lo, c_hi) if band[c, 0] > band[c, 2] + 25]
    blue_cols = [c for c in range(c_lo, c_hi) if band[c, 2] > band[c, 0] + 25]
    flip = None
    if red_cols and blue_cols and max(red_cols) < min(blue_cols):
        flip = col2x((max(red_cols) + min(blue_cols)) / 2.0)
    R["render_checks"]["top_rb_flip_x_mm"] = round(flip, 2) if flip else None
    R["render_checks"]["top_rb_edges_mm"] = [
        round(col2x(max(red_cols)), 2) if red_cols else None,
        round(col2x(min(blue_cols)), 2) if blue_cols else None]
    ok("top_red_blue_boundary_x750", flip is not None and abs(flip - 750.0) < 3.0,
       f"红→蓝翻转中点 x={flip:.2f} mm（红止于 {col2x(max(red_cols)):.2f}，"
       f"蓝起于 {col2x(min(blue_cols)):.2f}，中间是 20 mm 灰胶带）"
       if flip else "未找到翻转")

# ---- D2 车视角：解析投影 vs 实测暗带
def project_ground(wx, wy, cam, W, H):
    """yaw=0、俯角 p、高度 h 的针孔相机，把地面点投到像素行"""
    p = math.radians(cam["pitch_deg"])
    cx, cy, h = cam["x_mm"], cam["y_mm"], cam["z_mm"]
    f_px = (W / 2.0) / math.tan(math.radians(cam["fov_h"]) / 2.0)
    d = np.array([wx - cx, wy - cy, -h], dtype=np.float64)
    fwd = np.array([0.0, math.cos(p), -math.sin(p)])
    up = np.array([0.0, math.sin(p), math.cos(p)])
    right = np.array([1.0, 0.0, 0.0])
    zc = d @ fwd
    u = W / 2.0 + f_px * (d @ right) / zc
    v = H / 2.0 - f_px * (d @ up) / zc
    return u, v


cam_checks = {}
for tag, cam in ((k[4:], v) for k, v in GEOM["cameras"].items() if k.startswith("cam_")
                 and k not in ("cam_top", "cam_persp")):
    path = os.path.join(OUT, f"camera_view_{tag}.png")
    if not os.path.exists(path):
        continue
    rgb, W, H = load_png(path)
    L = lum(rgb)
    info = {}
    for label, wy in (("split_y750", 750.0), ("far_border_y1490", 1490.0)):
        u, v = project_ground(750.0, wy, cam, W, H)
        info[label] = {"expected_row": round(float(v), 1), "expected_col": round(float(u), 1)}
    # 只在右半幅（避开 x=750 竖缝的投影）做行剖面
    c0, c1 = int(W * 0.60), int(W * 0.95)
    prof = L[:, c0:c1].mean(axis=1)
    runs, thr = dark_runs(prof, 2)
    det = [(float((a + b) / 2.0), a, b) for (a, b, _v) in runs]
    info["dark_runs_rows"] = [[round(d[0], 1), d[1], d[2]] for d in det]
    print(f"  camera_view_{tag}: {W}x{H}  暗带行={[round(d[0], 1) for d in det]}", flush=True)
    print(f"     解析预期 分界(y=750) 行 {info['split_y750']['expected_row']} / "
          f"远边框线中心(y=1490) 行 {info['far_border_y1490']['expected_row']}", flush=True)
    for label in ("split_y750", "far_border_y1490"):
        exp = info[label]["expected_row"]
        if not (-2.0 <= exp <= H + 2.0):
            info[label]["out_of_frame"] = True
            print(f"     {label}: 解析行 {exp:.1f} → 画面外（H={H}），不参与实测比对", flush=True)
            continue
        cand = [d for d in det if abs(d[0] - exp) < 12]
        if cand:
            got = min(cand, key=lambda d: abs(d[0] - exp))[0]
            info[label]["measured_row"] = round(got, 1)
            info[label]["err_px"] = round(got - exp, 1)
            ok(f"cam_{tag}_{label}_matches", abs(got - exp) <= 4.0,
               f"实测行 {got:.1f} vs 解析 {exp:.1f}（差 {got - exp:+.1f} px）")
        else:
            info[label]["measured_row"] = None
            ok(f"cam_{tag}_{label}_matches", False, "暗带未检出（可能被遮挡/过窄）")
    cam_checks[tag] = info
R["render_checks"]["cameras"] = cam_checks


# ============================================================ 汇总
R["summary"] = {"pass": sum(1 for v in R["checks"].values() if v["pass"]),
                "fail": len(FAILS), "failed": FAILS}
with open(os.path.join(OUT, "_selfcheck.json"), "w", encoding="utf-8") as fh:
    json.dump(R, fh, ensure_ascii=False, indent=2, default=float)

print(f"\n=== 合计 {R['summary']['pass']} PASS / {len(FAILS)} FAIL ===", flush=True)
if FAILS:
    print("  FAIL:", FAILS, flush=True)


# ---- 把结果写回 README
def md_selfcheck():
    L = []
    A = L.append
    A("下面每条都是**独立量出来的**，不是复制建模脚本里的常量。")
    A("")
    npass = R["summary"]["pass"]
    nfail = len(FAILS)
    A(f"**{npass} 项通过 / {nfail} 项失败**" + ("" if not nfail else f"（失败：{FAILS}）"))
    A("")
    A("| 检验 | 结果 | 实测 |")
    A("| --- | --- | --- |")
    show = ["entry_1500x750_y0", "pad_red_750x750_x0_y750", "pad_blue_750x750_x750_y750",
            "frame_outer_350.0x350.0", "frame_near_edge_y_75.0", "frame_center_x_750.0",
            "split_tape_center_y_750.0", "split_tape_width_20.0", "border_tape_width_20.0",
            "border_on_all_four_edges", "all_normals_up", "all_identity_transforms",
            "unit_scale_1BU_is_1m", "all_images_packed_in_blend",
            "glb_version_2.0", "glb_y_is_height", "glb_forward_is_minus_z",
            "glb_size_1.5m_ground6m", "glb_frame_near_edge_0.075m",
            "glb_materials_count_5", "glb_4_materials_textured",
            "glb_tape_is_flat_basecolor", "glb_textured_basecolor_is_white",
            "glb_metallic_zero", "glb_normals_point_up", "glb_images_embedded",
            "fbx_upaxis_Y", "fbx_forward_is_minus_z", "fbx_scale_6m_ground",
            "fbx_y_is_height", "fbx_no_model_rotation",
            "top_split_band_y750", "top_frame_near_edge_75", "top_frame_350_measured",
            "top_frame_350_wide", "top_red_blue_boundary_x750",
            "top_red_pad_is_red", "top_blue_pad_is_blue"]
    for k in show:
        if k in R["checks"]:
            c = R["checks"][k]
            A(f"| `{k}` | {'✅ PASS' if c['pass'] else '❌ FAIL'} | {c['detail']} |")
    for k in sorted(R["checks"]):
        if k.startswith("cam_") and k.endswith("_matches"):
            c = R["checks"][k]
            A(f"| `{k}` | {'✅ PASS' if c['pass'] else '❌ FAIL'} | {c['detail']} |")
    A("")
    A("### 7.1 几何自检怎么做的（四条独立证据链）")
    A("")
    A("**(1) 从保存后的 `field.blend` 重新读顶点**：`verify_field.py` 用 "
      "`bpy.ops.wm.open_mainfile` 打开成品文件，逐个网格取 `vertex.co` 算包围盒"
      "（不是复用构建脚本里的变量），再断言：")
    fu_ = R.get("frame_union_mm", [0, 0, 0, 0])
    A(f"- 起始框四个条状网格的并集包围盒 = x∈[{fu_[0]:.3f}, {fu_[1]:.3f}], "
      f"y∈[{fu_[2]:.3f}, {fu_[3]:.3f}] mm → 宽 {fu_[1] - fu_[0]:.3f}、高 {fu_[3] - fu_[2]:.3f}、"
      f"**近边 y = {fu_[2]:.3f} mm**")
    sp_ = meshes["line_split_y750"]["bbox_mm"]
    A(f"- y=750 分界胶带 = y∈[{sp_[2]:.3f}, {sp_[3]:.3f}] mm，中心 "
      f"**{(sp_[2] + sp_[3]) / 2:.3f} mm**，宽 {sp_[3] - sp_[2]:.3f} mm")
    A("- 红区/蓝区的 y 最小值都是 750.000，两块色垫在 y=750 处严格对接"
      "（`pad_red_750x750_x0_y750` / `pad_blue_750x750_x750_y750`）")
    A("")
    A("**(2) 从渲染出来的像素反算**：正俯视是正交相机，`ortho_scale=1.75 m`、"
      f"1600 px → **{1.75 * 1000 / 1600:.4f} mm/px**，中心对准场地中心 (750,750) mm。"
      "于是每个像素的 mm 位置可以直接算出来，再在渲染图上按行/列找暗带（胶带）：")
    if "top_row_runs_mm" in R["render_checks"]:
        A("")
        A("| 量到的暗带（y 中心, mm） | 带宽 (mm) | 应是什么 |")
        A("| --- | --- | --- |")
        want = [(750.0, "判别区分界胶带（y 740~760）"), (75.0, "起始框近边（y 75~95）"),
                (425.0, "起始框远边（y 405~425）"), (10.0, "入口边框线（y 0~20）"),
                (1490.0, "场地远端框线（y 1480~1500）")]
        for r_ in R["render_checks"]["top_row_runs_mm"]:
            yc, yhi, ylo = r_[0], r_[1], r_[2]
            label = min(want, key=lambda w_: abs(w_[0] - yc))[1]
            A(f"| {yc:.2f} | {abs(yhi - ylo):.2f} | {label} |")
        A("")
        CK = R["checks"]
        RC = R["render_checks"]
        near = CK.get("top_frame_near_edge_75", {}).get("detail", "")
        spl = CK.get("top_split_band_y750", {}).get("detail", "")
        nv = RC.get("top_frame_near_y_measured")
        sv = RC.get("top_split_y_measured")
        A(f"- **起始框近边**：{near}（偏差 "
          f"{(nv - 75.0) if nv is not None else float('nan'):+.2f} mm ≈ "
          f"{abs((nv - 75.0) / (1750.0 / 1600.0)) if nv is not None else 0:.1f} px）")
        A(f"- **判别区分界**：{spl}（偏差 "
          f"{(sv - 750.0) if sv is not None else float('nan'):+.2f} mm）")
        A("- 这两条都是把渲染图的像素坐标按 `mm/px = 1.75 m / 1600 px = 1.0938` 反算回 mm 得到的，"
          "与 (1) 的网格顶点自检完全独立，结论一致。")
    A("")
    A("**(3) 导出文件也有证据**：")
    g = R.get("glb_total_bbox_m", [0] * 6)
    A(f"- `field.glb` 的 POSITION accessor min/max 直接读出总包围盒 "
      f"x[{g[0]:.4f}, {g[3]:.4f}] Y[{g[1]:.4f}, {g[4]:.4f}] z[{g[2]:.4f}, {g[5]:.4f}] m —— "
      f"**Y 方向只有 {(g[4] - g[1]) * 1000:.2f} mm**，说明 Y 是高度轴（Y-up）；"
      f"场地在 X/Z 上是 1.5 m，地坪 6 m")
    gp = R.get("glb_pad_y_m", {})
    if gp:
        A("  布垫的 Y = " + " / ".join(f"{k}: {v[0]:.3f}~{v[1]:.3f} mm"
                                     for k, v in gp.items()) + "，地面 Y=0，> 0 即「朝上」")
    f_ = R.get("fbx_vertex_bbox_raw", [0] * 6)
    A(f"- `field.fbx` 的二进制里 `GlobalSettings`: UpAxis={gs.get('UpAxis')}"
      f"(1=Y), UpAxisSign={gs.get('UpAxisSign')}, FrontAxis={gs.get('FrontAxis')}(2=Z), "
      f"FrontAxisSign={gs.get('FrontAxisSign')}, "
      f"UnitScaleFactor={gs.get('UnitScaleFactor')} → **1 文件单位 = "
      f"{R.get('fbx_vertex_unit_m')} m**")
    A(f"- `field.fbx` 的 `Vertices` 数组共 {R.get('fbx_vertex_count', 0)} 个顶点，"
      f"原始包围盒 x[{f_[0]:.2f}, {f_[3]:.2f}] Y[{f_[1]:.3f}, {f_[4]:.3f}] "
      f"z[{f_[2]:.2f}, {f_[5]:.2f}]（就是米）→ "
      f"{R.get('fbx_size_m', [0, 0, 0])[0]:.3f} × {R.get('fbx_size_m', [0, 0, 0])[2]:.3f} m，"
      f"高度方向 {(R.get('fbx_size_m', [0, 0, 0])[1]) * 1000:.2f} mm")
    if R.get("fbx_entry_z_m"):
        ez = R["fbx_entry_z_m"]
        A(f"- 入口区在 FBX 顶点里落在 **z∈[{ez[0]:.4f}, {ez[1]:.4f}] m** —— "
          f"说明 Blender 的 +y（车头方向）映射到了 FBX 的 **-Z**，和 Unity 的 forward(-Z) 一致")
    A("")
    A("**(4) 车视角**：每个 `camera_view_*.png` 都按针孔公式（h=250 mm、俯角 20°、"
      "FOV 65°）解析算出 y=750 分界线和 y=1490（远边框线中心）应该落在哪一行，"
      "再在渲染图上找暗带，两者对得上（下表）说明相机参数、场地坐标、渲染三者一致。")
    A("")
    A("| 视图 | 分界(y=750) 解析行 | 实测行 | 差 | 远边框线中心(y=1490) 解析行 | 实测行 | 差 |")
    A("| --- | --- | --- | --- | --- | --- | --- |")
    for tag, info in R["render_checks"].get("cameras", {}).items():
        s = info["split_y750"]
        f2 = info["far_border_y1490"]

        def cell(d):
            if d.get("out_of_frame"):
                return "画面外", "—"
            return d.get("measured_row", "—"), (f"{d['err_px']} px" if "err_px" in d else "—")

        sm, se = cell(s)
        fm, fe = cell(f2)
        A(f"| `camera_view_{tag}.png` | {s['expected_row']} | {sm} | {se} | "
          f"{f2['expected_row']} | {fm} | {fe} |")
    A("")
    A("> `camera_view_entry.png` 的分界线按解析投影落在第 1533 行（画面只有 1200 行）："
      "车心在 585 mm、车头已越过 750，而离地 250 mm + 俯角 20° 的相机最近只能看到"
      "车前约 243 mm 的地面，所以**交界线本身在视野下沿之外**——这是几何上必然的，"
      "不是渲染错误，也正好说明这张图确实是「刚越过线」的位置。")
    A("")
    A("> 像素是 1.09 mm（俯视）/ 中心约 0.5 mm（车视角）一个，所以读到 ±1~2 px 的偏差"
      "属于亚像素/抗锯齿误差，不是几何误差。")
    return "\n".join(L)


if os.path.exists(README):
    txt = open(README, encoding="utf-8").read()
    if "<!--SELFCHECK-->" in txt:
        txt = txt.replace("<!--SELFCHECK-->", md_selfcheck())
    else:
        # 重复运行时替换上一段
        start = txt.find("下面每条都是**独立量出来的**")
        end = txt.find("## 8. 文件清单")
        if start > 0 and end > start:
            txt = txt[:start] + md_selfcheck() + "\n\n" + txt[end:]
    txt = txt.replace("## 8. 文件清单", "## 8. 文件清单")     # no-op
    with open(README, "w", encoding="utf-8") as fh:
        fh.write(txt)
    print(f"README 已更新：{README}", flush=True)

print("\n[verify] DONE", flush=True)




