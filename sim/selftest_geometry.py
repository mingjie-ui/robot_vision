# -*- coding: utf-8 -*-
"""geometry.py 自检：投影公式必须与固件 zone2_nav.ino 的 1-D 公式逐项一致。

跑法：  .venv\\Scripts\\python.exe sim\\selftest_geometry.py
输出全 ASCII（避免 Windows 控制台编码问题），有任何一项不通过就 exit(1)。

检查项
------
1) 横向/纵向内参：fx=fy=(W/2)/tan(FOV/2)，k=H/fy 与固件 k=(H/W)·2·tan(FOV/2) 相等；
2) row_of_distance() == 真实针孔投影的行号（同一地面点，误差 < 1e-9）；
3) distance_of_row(row_of_distance(d)) == d（往返）；
4) est_y_from_row(row_of_distance(1500−ycam), edge=1500) == ycam（远边反推 → 相机 y）；
5) est_y_from_row(..., edge=750) 用近边反推同样准确；
6) 起点 bbox 的 top/btm 与固件 simDets() 的近似式一致（±0.005）；
7) R5 判据：车心 (1125,900) 全在蓝区 → 1.00；(1125,630) → 0.00。
"""

import math
import sys

sys.path.insert(0, __file__.rsplit("\\", 1)[0])
from geometry import (Camera, Pose, BLUE_RECT, PAD_Y0, PAD_Y1, IMG_H,  # noqa: E402
                      distance_of_row, est_y_from_row, ground_to_cam, pad_view,
                      project_cam, r5_overlap, row_of_distance)

fails = []


def check(name, cond, detail=""):
    print(("[ OK ] " if cond else "[FAIL] ") + name + ("  " + detail if detail else ""))
    if not cond:
        fails.append(name)


cam = Camera(250.0, 20.0)
print("fx=%.2f fy=%.2f k=%.4f vfov=%.2f" % (cam.fx, cam.fy, cam.k, cam.vfov_deg))
check("k == (H/W)*2*tan(FOV/2)",
      abs(cam.k - (IMG_H / 320.0) * 2.0 * math.tan(math.radians(32.5))) < 1e-12,
      "k=%.6f" % cam.k)
check("fx == fy (square pixels)", abs(cam.fx - cam.fy) < 1e-12)

pose = Pose(750.0, 250.0, 0.0)          # start-box centre, heading +y
ycam = pose.cam_xy[1]                   # 270

# 2) 行号公式 == 真实针孔
print("\n-- row_of_distance vs true pinhole projection --")
for d in (200.0, 480.0, 1230.0, 3000.0):
    P3 = ground_to_cam(pose, cam, [(750.0, ycam + d)])
    v = project_cam(cam, P3)[0][1] / IMG_H
    err = abs(row_of_distance(cam, d) - v)
    check("d=%5.0f mm  row err=%.2e" % (d, err), err < 1e-9, "row=%.5f" % v)

# 3) 往返
print("\n-- round trips --")
for d in (150.0, 480.0, 800.0, 1230.0, 2000.0):
    r = distance_of_row(cam, row_of_distance(cam, d))
    check("distance_of_row(row_of_distance(%.0f)) = %.3f" % (d, r), abs(r - d) < 1e-6)

# 4) 远边反推 → 相机 y
for d in (480.0, 1230.0):
    guess = est_y_from_row(cam, row_of_distance(cam, d), PAD_Y1)
    check("far-edge est: d=%.0f -> y=%.3f (expect %.3f)" % (d, guess, PAD_Y1 - d),
          abs(guess - (PAD_Y1 - d)) < 1e-6)

# 5) 近边反推
guess = est_y_from_row(cam, row_of_distance(cam, 480.0), PAD_Y0)
check("near-edge est: -> y=%.3f (expect 270.000)" % guess, abs(guess - 270.0) < 1e-6)

# 6) 与固件 simDets() 的近似式对比
pv = pad_view(pose, BLUE_RECT, cam, "blue")
top_fw = 0.5 + math.tan(math.atan2(250.0, 1500.0 - ycam) - math.radians(20)) / cam.k
btm_fw = 0.5 + math.tan(math.atan2(250.0, 750.0 - ycam) - math.radians(20)) / cam.k
print("\n-- start bbox: pinhole vs firmware simDets approximation --")
print("   pinhole  top=%.4f btm=%.4f  vis=%.4f area=%.4f e=%+.3f"
      % (pv.top, pv.btm, pv.vis_frac, pv.area_bbox, pv.e))
print("   firmware top=%.4f btm=%.4f" % (top_fw, btm_fw))
check("top matches firmware (+-0.005)", abs(pv.top - top_fw) < 0.005)
check("btm matches firmware (+-0.005)", abs(pv.btm - btm_fw) < 0.005)

# 7) R5
print("\n-- R5 overlap (car footprint inside blue pad) --")
a = r5_overlap(Pose(1125.0, 900.0, 0.0))
b = r5_overlap(Pose(1125.0, 630.0, 0.0))
print("   car@(1125,900)=%.2f   car@(1125,630)=%.2f" % (a, b))
check("car at (1125,900) fully inside", abs(a - 1.0) < 1e-9)
check("car at (1125,630) fully outside", abs(b) < 1e-9)

print("\n%s  (%d failures)" % ("ALL PASS" if not fails else "FAILED: " + ", ".join(fails),
                              len(fails)))
sys.exit(0 if not fails else 1)
