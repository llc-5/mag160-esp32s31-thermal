# -*- coding: utf-8 -*-
"""验证：一帧内填充不同 raw 值，是否等价于逐点单独转换。
若等价，则扫表可以从 3 分钟压缩到 2 秒。"""
import os, sys
import numpy as np

sys.path.insert(0, r"C:\Users\18383\mag160-bundle-read")
os.chdir(r"C:\Users\18383\mag160-bundle-read")
from apk_thermal import ApkThermalEngine

at = ApkThermalEngine(so_path=os.path.join("apk_extract", "libcoresdk.so"),
                      cali_path="mag_cali.bin")

FPA = 27050


def conv_single(raw_val, fpa=FPA):
    r = np.full((120, 160), int(raw_val * 0.42) & 0xFFFF, dtype=np.uint16)
    return float(at.convert(r, fpa=fpa)[0, 0])


def conv_multi(raw_vals, fpa=FPA):
    flat = (np.asarray(raw_vals, float) * 0.42).astype(np.uint16)
    buf = np.zeros((120, 160), dtype=np.uint16)
    buf.ravel()[:flat.size] = flat
    out = at.convert(buf, fpa=fpa)
    return out.ravel()[:flat.size].astype(float)


probe = [27000, 28000, 29000, 29600, 30000, 31000, 32000, 33000]
print("--- 单独转换 ---")
single = [conv_single(v) for v in probe]
for v, t in zip(probe, single):
    print("   raw=%6d -> %8.3f C" % (v, t))

print("\n--- 一帧内多值 ---")
multi = conv_multi(probe)
err = []
for v, t1, t2 in zip(probe, single, multi):
    d = t2 - t1
    err.append(abs(d))
    print("   raw=%6d -> %8.3f C   单独=%8.3f  差=%+.4f" % (v, t2, t1, d))

print("\n最大偏差 %.4f C  → %s" % (
    max(err), "等价，可用一帧扫表" if max(err) < 0.02 else "不等价，必须逐点"))
