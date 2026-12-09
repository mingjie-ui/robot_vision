import math, random
W,H = 320,240
FX = (W/2)/math.tan(math.radians(32.5)); FY = FX
CX, CY0 = W/2, H/2
HC = 250.0
Y1, Y2 = 750.0, 1500.0
D = Y2 - Y1

def row_of(dy, pitch_deg):
    t = math.tan(math.radians(pitch_deg))
    z = dy + HC*t
    if abs(z) < 1e-9: return None
    return FY*(HC - dy*t)/z + CY0

def solve(v1, v2):
    a1 = (v1-CY0)/FY; a2 = (v2-CY0)/FY
    A = D - HC*(a1-a2)
    B = D*(a1+a2)
    C = D*a1*a2 - HC*(a1-a2)
    if abs(A) < 1e-12: return None
    disc = B*B - 4*A*C
    if disc < 0: return None
    cands = []
    for s in (1,-1):
        t = (-B + s*math.sqrt(disc))/(2*A)
        if t > 0.02: cands.append(t)
    if not cands: return None
    t = min(cands)
    dy1 = HC*(1-a1*t)/(a1+t)
    return math.degrees(math.atan(t)), Y1-dy1

print("="*96)
print("TEST 1: exact recovery (no noise)")
print("="*96)
print("%7s %7s %9s %9s | %10s %9s | %9s %9s" % ("pitch","car_y","v1","v2","pitch_est","car_y_est","err_pitch","err_y"))
for pitch in (18.0,20.0,22.0,25.0,28.0,30.0,32.0):
    for cy in (150.0,200.0,250.0,300.0,350.0,400.0,450.0,500.0):
        v1 = row_of(Y1-cy,pitch); v2 = row_of(Y2-cy,pitch)
        if v1 is None or v2 is None: continue
        if not (0<=v1<H) or not (0<=v2<H): continue
        pe, ce = solve(v1,v2)
        if pe is None:
            print("%7.1f %7.0f %9.2f %9.2f | %10s" % (pitch,cy,v1,v2,"FAIL")); continue
        print("%7.1f %7.0f %9.2f %9.2f | %10.3f %9.1f | %+9.3f %+9.1f" % (pitch,cy,v1,v2,pe,ce,pe-pitch,ce-cy))

print()
print("="*96)
print("TEST 2: noise sensitivity (both rows perturbed by gaussian, 3000 trials)")
print("="*96)
random.seed(11)
print("%7s %7s | %16s %16s %16s" % ("pitch","car_y","sigma=0.5px","sigma=1.0px","sigma=2.0px"))
for pitch in (22.0,25.0,28.0):
    for cy in (250.0,350.0,450.0):
        v1 = row_of(Y1-cy,pitch); v2 = row_of(Y2-cy,pitch)
        if v1 is None or not(0<=v1<H) or v2 is None or not(0<=v2<H): continue
        line = "%7.1f %7.0f |" % (pitch,cy)
        for sig in (0.5,1.0,2.0):
            errs=[]
            for _ in range(3000):
                r = solve(v1+random.gauss(0,sig), v2+random.gauss(0,sig))
                if r and r[0] is not None: errs.append(abs(r[0]-pitch))
            if errs:
                errs.sort()
                line += "  mean%6.2f p95%6.2f" % (sum(errs)/len(errs), errs[int(len(errs)*0.95)])
            else:
                line += "        FAIL/FAIL "
        print(line)

print()
print("="*96)
print("TEST 3: pixel separation between the two lines (detectability)")
print("="*96)
print("%7s %7s | %9s %9s %10s" % ("pitch","car_y","v1","v2","sep_px"))
for pitch in (22.0,25.0,28.0):
    for cy in (150.0,250.0,350.0,450.0,550.0):
        v1 = row_of(Y1-cy,pitch); v2 = row_of(Y2-cy,pitch)
        if v1 is None or v2 is None: continue
        ok1, ok2 = (0<=v1<H), (0<=v2<H)
        tag = "%.1f" % (v1-v2) if (ok1 and ok2) else ("y750 OUT" if not ok1 else "y1500 OUT")
        print("%7.1f %7.0f | %9s %9s %10s" % (pitch,cy,"%.1f"%v1 if ok1 else "OUT","%.1f"%v2 if ok2 else "OUT",tag))
