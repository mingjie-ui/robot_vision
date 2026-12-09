import math
W,H = 320,240
FOV_H = 65.0
FX = (W/2)/math.tan(math.radians(FOV_H/2))
FY = FX
CX, CY = W/2, H/2
CAM_H = 250.0
PITCH = 25.0

# ???????????? mm???? y=0?
F = {
 "C_LL (0,0)     ???":        (0,0),
 "C_LR (1500,0)  ???":        (1500,0),
 "C_UL (0,1500)  ???":        (0,1500),
 "C_UR (1500,1500)???":       (1500,1500),
 "T (0,750)     ??T":          (0,750),
 "T (750,750)   ??????":    (750,750),
 "T (1500,750)  ??T":          (1500,750),
 "S (575,75)    ?????":      (575,75),
 "S (925,75)    ?????":      (925,75),
 "S (575,425)   ?????":      (575,425),
 "S (925,425)   ?????":      (925,425),
 "P (750,1500)  ??????":    (750,1500),
}

def project(px,py, cx,cy,yaw_deg):
    yaw = math.radians(yaw_deg); p = math.radians(PITCH)
    fwd = (math.sin(yaw), math.cos(yaw), 0.0)
    rgt = (math.cos(yaw), -math.sin(yaw), 0.0)
    up  = (0.0,0.0,1.0)
    Zc = (fwd[0]*math.cos(p)-up[0]*math.sin(p), fwd[1]*math.cos(p)-up[1]*math.sin(p), fwd[2]*math.cos(p)-up[2]*math.sin(p))
    Yc = (-(up[0]*math.cos(p)+fwd[0]*math.sin(p)), -(up[1]*math.cos(p)+fwd[1]*math.sin(p)), -(up[2]*math.cos(p)+fwd[2]*math.sin(p)))
    d = (px-cx, py-cy, -CAM_H)
    z = sum(d[i]*Zc[i] for i in range(3))
    if z <= 1.0: return None
    x = sum(d[i]*rgt[i] for i in range(3))
    y = sum(d[i]*Yc[i] for i in range(3))
    u = FX*x/z + CX; v = FY*y/z + CY
    dist = math.hypot(px-cx, py-cy)
    if 0 <= u < W and 0 <= v < H:
        return (u,v,dist)
    return None

print("="*100)
print("?????????X=?? mm, Y=???? mm???? +y?")
print("="*100)
for cx in (750, 1100):
    for cy in (250, 400, 550, 700, 850, 1000, 1050):
        vis = []
        for name,(px,py) in F.items():
            r = project(px,py,cx,cy,0.0)
            if r: vis.append("%s @(%.0f,%.0f)d=%.0f" % (name.split()[0]+name.split()[1], r[0], r[1], r[2]))
        print("\n[X=%4d Y=%4d]" % (cx,cy))
        if vis:
            for x in vis: print("    " + x)
        else:
            print("    ?????????")

print()
print("="*100)
print("???????????????")
print("="*100)
for name,(px,py) in F.items():
    cnt = 0; tot = 0
    for cx in (750,1100):
        for cy in (250,400,550,700,850,1000,1050):
            tot += 1
            if project(px,py,cx,cy,0.0): cnt += 1
    print("  %-28s ?? %d/%d" % (name, cnt, tot))
