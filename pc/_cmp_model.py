import zlib, os
for n in ["zone2_site.tflite","zone2_lit.tflite"]:
    p = os.path.join("weights", n)
    d = open(p,"rb").read()
    print("%-22s %d B  zlib.crc32=0x%08X" % (n, len(d), zlib.crc32(d)&0xFFFFFFFF))
p = r"E:\zone2\model.tflite"
if os.path.exists(p):
    d = open(p,"rb").read()
    print("%-22s %d B  zlib.crc32=0x%08X" % ("SD 卡上的", len(d), zlib.crc32(d)&0xFFFFFFFF))
