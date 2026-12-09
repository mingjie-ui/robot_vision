import os, shutil, sys, glob
try: sys.stdout.reconfigure(encoding="utf-8")
except Exception: pass
R = r"D:\robot_vision\runs"
def mk(*a):
    p = os.path.join(R,*a); os.makedirs(p, exist_ok=True); return p
d_data = mk("archive","数据")
d_tbl  = mk("archive","表格")
d_bin  = mk("archive","测试素材")
d_err  = r"D:\robot_vision\logs\temp"
os.makedirs(d_err, exist_ok=True)
sd = r"D:\robot_vision\没用的\scripts"
n = {"json":0,"md":0,"bin":0,"err":0,"py":0}
for p in sorted(glob.glob(os.path.join(R,"*"))):
    if not os.path.isfile(p): continue
    f = os.path.basename(p); e = os.path.splitext(f)[1].lower()
    if f == ".shutter_ui.json": continue          # 快门工具的配置，必须留
    if e == ".json": shutil.move(p, os.path.join(d_data,f)); n["json"]+=1
    elif e == ".md": shutil.move(p, os.path.join(d_tbl,f)); n["md"]+=1
    elif e == ".bin": shutil.move(p, os.path.join(d_bin,f)); n["bin"]+=1
    elif e == ".err": shutil.move(p, os.path.join(d_err,f)); n["err"]+=1
    elif e == ".py": shutil.move(p, os.path.join(sd,f)); n["py"]+=1
print("=== 移动统计 ===")
for k,v in n.items(): print("  %-5s %d 个" % (k,v))
print()
print("=== runs\\ 最终结构 ===")
for d in sorted(os.listdir(R)):
    p = os.path.join(R,d)
    if os.path.isdir(p):
        files = glob.glob(os.path.join(p,"**","*.*"), recursive=True)
        print("  %-16s %d 个文件" % (d+os.sep, len(files)))
    else:
        print("  " + d)
print()
print("=== archive 分类 ===")
for d in sorted(os.listdir(os.path.join(R,"archive"))):
    p = os.path.join(R,"archive",d)
    print("  %-10s %d 个文件" % (d+os.sep, len(glob.glob(os.path.join(p,"**","*.*"), recursive=True))))
