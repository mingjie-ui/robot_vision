import math, random

W,H = 320,240
FX = (W/2)/math.tan(math.radians(65.0/2)); FY = FX
CX, CY0 = W/2, H/2
H_CAM = 250.0
Y_NEAR_LINE = 750.0    # ???????? y?
Y_FAR_LINE  = 1500.0   # ????????? y?
D_LINES = Y_FAR_LINE - Y_NEAR_LINE   # = 750 mm

def row_of(dy, pitch_deg):
    """???????? dy(mm) ?????????? v"""
    t = math.tan(math.radians(pitch_deg))
    z = dy + H_CAM*t
    if abs(z) < 1e-9: return None
    yc = H_CAM - dy*t
    return FY*(yc/z) + CY0

def solve_pitch(v1, v2):
    """????????????????? D_LINES?????"""
    a1 = (v1-CY0)/FY
    a2 = (v2-CY0)/FY
    def f(t):
        if abs(a1+t) < 1e-9 or abs(a2+t) < 1e-9: return 1e9
        dy1 = H_CAM*(1-a1*t)/(a1+t)
        dy2 = H_CAM*(1-a2*t)/(a2+t)
        return (dy2-dy1) - D_LINES
    lo, hi = 0.05, 1.4          # tan(2.9deg) ~ tan(54deg)
    flo, fhi = f(lo), f(hi)
    if flo*fhi > 0: return None, None
    for _ in range(200):
        mid = (lo+hi)/2; fm = f(mid)
        if flo*fm <= 0: hi, fhi = mid, fm
        else: lo, flo = mid, fm
    t = (lo+hi)/2
    dy1 = H_CAM*(1-a1*t)/(a1+t)
    car_y = Y_NEAR_LINE - dy1
    return math.degrees(math.atan(t)), car_y

print("="*104)
print("???????? ?? ???????")
print("="*104)
print("%6s %6s %8s %8s | %9s %9s | %8s %8s" % ("?pitch","?y","v1(y750)","v2(y1500)","??pitch","???y","pitch??","????"))
for pitch in (20.0, 22.0, 25.0, 28.0, 30.0):
    for car_y in (200.0, 250.0, 300.0, 350.0, 400.0):
        dy1 = Y_NEAR_LINE - car_y
        dy2 = Y_FAR_LINE - car_y
        v1 = row_of(dy1, pitch); v2 = row_of(dy2, pitch)
        ok1 = (v1 is not None) and (0 <= v1 < H)
        ok2 = (v2 is not None) and (0 <= v2 < H)
        if not (ok1 and ok2):
            continue
        pe, ce = solve_pitch(v1, v2)
        if pe is None:
            print("%6.1f %6.0f %8.2f %8.2f | %9s %9s" % (pitch, car_y, v1, v2, "????",""))
            continue
        print("%6.1f %6.0f %8.2f %8.2f | %9.3f %9.1f | %+8.3f %+8.1f" % (pitch, car_y, v1, v2, pe, ce, pe-pitch, ce-car_y))

print()
print("="*104)
print("?????????????? ?0.5 / ?1 ?????????? pitch ??")
print("="*104)
random.seed(7)
print("%6s %6s | %14s %14s %14s" % ("?pitch","?y","?0.5px ??/??","?1.0px ??/??","?2.0px ??/??"))
for pitch in (25.0,):
    for car_y in (250.0, 350.0):
        dy1 = Y_NEAR_LINE - car_y; dy2 = Y_FAR_LINE - car_y
        v1 = row_of(dy1, pitch); v2 = row_of(dy2, pitch)
        row = "%6.1f %6.0f |" % (pitch, car_y)
        for sig in (0.5, 1.0, 2.0):
            errs = []
            for _ in range(3000):
                pe, ce = solve_pitch(v1+random.gauss(0,sig), v2+random.gauss(0,sig))
                if pe is not None: errs.append(abs(pe-pitch))
            if errs:
                errs.sort()
                row += " %7.2f/%7.2f" % (sum(errs)/len(errs), errs[int(len(errs)*0.95)])
            else:
                row += "     fail/fail"
        print(row)

print()
print("="*104)
print("????????????????????")
print("="*104)
print("%6s %6s | %10s %10s %10s" % ("pitch","?y","v1","v2","????"))
for pitch in (20.0, 25.0, 30.0):
    for car_y in (200.0, 300.0, 400.0, 500.0, 600.0):
        dy1 = Y_NEAR_LINE - car_y; dy2 = Y_FAR_LINE - car_y
        v1 = row_of(dy1, pitch); v2 = row_of(dy2, pitch)
        tag = ""
        if v1 is None or not (0 <= v1 < H): tag = "  <- y750 ???"
        elif v2 is None or not (0 <= v2 < H): tag = "  <- y1500 ???"
        else: tag = "  %.1f px" % (v1-v2)
        print("%6.1f %6.0f | %10s %10s %s" % (pitch, car_y, "%.1f"%v1 if v1 else "-", "%.1f"%v2 if v2 else "-", tag))
