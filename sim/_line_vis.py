import math
W,H=320,240; FOV=65.0
FX=(W/2)/math.tan(math.radians(FOV/2)); FY=FX; CX,CY=W/2,H/2
HC=250.0; P=math.radians(25.0)

def proj(px,py,cx,cy,yaw_deg):
    y=math.radians(yaw_deg)
    fwd=(math.sin(y),math.cos(y),0.0); rgt=(math.cos(y),-math.sin(y),0.0)
    Zc=(fwd[0]*math.cos(P),fwd[1]*math.cos(P),-math.sin(P))
    Yc=(-fwd[0]*math.sin(P),-fwd[1]*math.sin(P),-math.cos(P))
    d=(px-cx,py-cy,-HC)
    z=d[0]*Zc[0]+d[1]*Zc[1]+d[2]*Zc[2]
    if z<=1e-6: return None
    xc=d[0]*rgt[0]+d[1]*rgt[1]
    yc=d[0]*Yc[0]+d[1]*Yc[1]+d[2]*Yc[2]
    u=FX*xc/z+CX; v=FY*yc/z+CY
    return u,v

LINES={
 "H750 ": [(t,750.0) for t in range(0,1501,25)],
 "H1500": [(t,1500.0) for t in range(0,1501,25)],
 "V750 ": [(750.0,t) for t in range(750,1501,25)],
 "H0   ": [(t,0.0) for t in range(0,1501,25)],
}
def vis(pts,cx,cy,yaw):
    inside=[]; 
    for px,py in pts:
        r=proj(px,py,cx,cy,yaw)
        if r and 0<=r[0]<W and 0<=r[1]<H: inside.append(r)
    if len(inside)<3: return 0,None
    us=[a for a,b in inside]; vs=[b for a,b in inside]
    span=math.hypot(max(us)-min(us), max(vs)-min(vs))
    if span<12: return 0,None
    return len(inside), span

print("="*104)
print("????????????????????320x240, pitch=25, h=250, FOV=65, yaw=0?")
print("="*104)
print("%5s %5s | %-16s %-16s %-16s | %s" % ("x","y","H750","H1500","V750","????"))
for cx in (750,900,1050,1150):
    for cy in (250,350,450,550,650,750,850,950,1000,1050):
        out={}; ok={}
        for name,pts in LINES.items():
            n,sp=vis(pts,cx,cy,0.0)
            ok[name]=(n>0); out[name]=sp
        def fmt(name):
            return ("%-4s %5.1fpx" % ("YES",out[name])) if ok[name] else ("%-4s   -   " % "no")
        pairs=[]
        if ok["H750 "] and ok["H1500"]: pairs.append("H750+H1500")
        if ok["H750 "] and ok["V750 "]: pairs.append("H750+V750")
        if ok["H1500"] and ok["V750 "]: pairs.append("H1500+V750")
        tag = pairs[0] if pairs else ("??(???)" if any(ok.values()) else "??")
        print("%5d %5d | %-16s %-16s %-16s | %s" % (cx,cy,fmt("H750 "),fmt("H1500"),fmt("V750 "),tag))
    print()

print("="*104)
print("???????x=1050????????????????????")
print("="*104)
print("%5s | %10s %10s %10s" % ("y","H750","H1500","V750"))
for cy in range(250,1101,50):
    row="%5d |"%cy
    for name in ("H750 ","H1500","V750 "):
        n,sp=vis(LINES[name],1050,cy,0.0)
        row += " %10s" % ("%.1f"%sp if n else "OUT")
    print(row)
