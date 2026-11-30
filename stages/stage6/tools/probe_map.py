# -*- coding: utf-8 -*-
"""用原厂库扫描 raw -> °C 与 fpa -> °C 的关系。

输入口径与 PC 端 MagViewerPC.py 一致：temp_raw = raw * 0.42
（该系数是 PC 端作者用广域室温拟合出来的，原厂完整标定解析器跑不了）
"""
import os, sys, time
import numpy as np

sys.path.insert(0, r"C:\Users\18383\mag160-bundle-read")
os.chdir(r"C:\Users\18383\mag160-bundle-read")
from apk_thermal import ApkThermalEngine

at = ApkThermalEngine(so_path=os.path.join("apk_extract", "libcoresdk.so"),
                      cali_path="mag_cali.bin")
print("引擎就绪")

def conv(raw_val, fpa):
    r = np.full((120, 160), int(raw_val * 0.42) & 0xFFFF, dtype=np.uint16)
    return float(at.convert(r, fpa=fpa).mean())

print("\n=== A. 找使室温落在合理值的 fpa（场景 raw 均值 29220）===")
for fpa in [9000, 11000, 13000, 15000, 17000, 19000, 21000, 23000, 25000, 27000, 29000]:
    print("  fpa=%5d -> %7.2f C" % (fpa, conv(29220, fpa)))

print("\n=== B. 固定 fpa=20000，扫 raw（模拟画面 29000~29700 跨度 700）===")
base = None
for rv in [28800, 29000, 29200, 29400, 29600, 29800, 30000, 31000, 32000]:
    t = conv(rv, 20000)
    if base is None:
        base = t
    print("  raw=%6d -> %7.3f C   (Δ%+.3f)" % (rv, t, t - base))

print("\n=== C. 线性度检验：每 100 counts 的温度增量 ===")
prev = None
for rv in range(28800, 30100, 100):
    t = conv(rv, 20000)
    d = "" if prev is None else "  Δ/100counts = %+.3f C" % (t - prev)
    print("  raw=%6d -> %7.3f C%s" % (rv, t, d))
    prev = t
