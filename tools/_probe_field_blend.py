# -*- coding: utf-8 -*-
"""_probe_field_blend.py —— 看 field.blend 里有什么（对象/灯光/渲染设置/贴图是否内嵌）

    blender -b -P tools\\_probe_field_blend.py

只读，不保存。
"""
import json
import sys

import bpy

BLEND = r"D:\robot_vision\hardware\field\field.blend"
bpy.ops.wm.open_mainfile(filepath=BLEND)
sc = bpy.context.scene
print("[probe] engine", sc.render.engine, "res", sc.render.resolution_x, sc.render.resolution_y)
print("[probe] view", sc.view_settings.view_transform, "exposure", sc.view_settings.exposure)
try:
    print("[probe] eevee samples", sc.eevee.taa_render_samples, "shadows", sc.eevee.use_shadows)
except Exception as e:
    print("[probe] eevee attrs err", e)
print("[probe] camera", sc.camera.name if sc.camera else None)
objs = [(o.name, o.type) for o in bpy.data.objects]
print("[probe] n_objects", len(objs))
print("[probe] objects", json.dumps(objs, ensure_ascii=False))
for o in bpy.data.objects:
    if o.type == "LIGHT":
        d = o.data
        print(f"[probe] light {o.name}: type={d.type} energy={d.energy} color={tuple(round(c,3) for c in d.color)} loc={tuple(round(v,3) for v in o.location)}")
print("[probe] images", [(i.name, tuple(i.size), i.filepath, i.packed_file is not None) for i in bpy.data.images])
print("[probe] world", sc.world.name if sc.world else None)
if sc.world and sc.world.use_nodes:
    bg = sc.world.node_tree.nodes.get("Background")
    if bg:
        print("[probe] world bg", tuple(round(c,3) for c in bg.inputs["Color"].default_value),
              "strength", round(bg.inputs["Strength"].default_value,3))
sys.exit(0)
