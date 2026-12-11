import os, zlib
a = open(r"D:\robot_vision\视觉模型V2.0（增强蓝色识别）\zone2_lit.tflite","rb").read()
b = open(r"E:\zone2\model.tflite","rb").read()
print("源  crc32=0x%08X  %d B" % (zlib.crc32(a)&0xFFFFFFFF, len(a)))
print("卡上 crc32=0x%08X  %d B" % (zlib.crc32(b)&0xFFFFFFFF, len(b)))
print("逐字节一致:", a == b)
