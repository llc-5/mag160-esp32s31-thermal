# -*- coding: utf-8 -*-
"""生成阶段 6 的二维温度查找表：T(raw, fpa)

口径与 PC 端 MagViewerPC.py 完全一致：raw*0.42 送原厂 libcoresdk.so 的整帧测温。
原理：一帧 19200 像素可同时承载 3025 个不同 raw 值（已验证与逐点转换零偏差），
所以 25 帧即可扫完 121(raw) x 25(fpa) 的网格。

输出 temp_lut.c：int16，单位 0.01℃。
"""
import os, sys, time
import numpy as np

sys.path.insert(0, r"C:\Users\18383\mag160-bundle-read")
os.chdir(r"C:\Users\18383\mag160-bundle-read")
from apk_thermal import ApkThermalEngine

RAW_MIN, RAW_MAX, RAW_STEP = 24000, 36000, 100
FPA_MIN, FPA_MAX, FPA_STEP = 20000, 32000, 500

raws = np.arange(RAW_MIN, RAW_MAX + 1, RAW_STEP)
fpas = np.arange(FPA_MIN, FPA_MAX + 1, FPA_STEP)
NR, NF = len(raws), len(fpas)
print("网格 %d(raw) x %d(fpa) = %d 点" % (NR, NF, NR * NF))
assert NR * NF <= 19200, "一帧装不下"

at = ApkThermalEngine(so_path=os.path.join("apk_extract", "libcoresdk.so"),
                      cali_path="mag_cali.bin")

tbl = np.zeros((NF, NR), dtype=np.float64)
t0 = time.time()
for k, fpa in enumerate(fpas):
    buf = np.zeros((120, 160), dtype=np.uint16)
    flat = np.clip(raws.astype(np.float64) * 0.42, 0, 65535).astype(np.uint16)
    buf.ravel()[:NR] = flat
    out = at.convert(buf, fpa=int(fpa))
    tbl[k, :] = out.ravel()[:NR].astype(np.float64)
    if k % 5 == 0 or k == NF - 1:
        print("  fpa=%5d  raw %d..%d -> %.2f..%.2f C  (%.1fs)" % (
            fpa, raws[0], raws[-1], tbl[k, 0], tbl[k, -1], time.time() - t0))

print("\n总耗时 %.1fs" % (time.time() - t0))
print("温度范围 %.2f ~ %.2f C" % (tbl.min(), tbl.max()))

# 抽 6 点回验（单独转换）
print("\n--- 回验（单独转换 vs 表内）---")
worst = 0.0
for _ in range(6):
    ri = np.random.randint(0, NR)
    fi = np.random.randint(0, NF)
    raw_v, fpa_v = int(raws[ri]), int(fpas[fi])
    buf = np.full((120, 160), int(raw_v * 0.42) & 0xFFFF, dtype=np.uint16)
    single = float(at.convert(buf, fpa=fpa_v)[0, 0])
    d = abs(single - tbl[fi, ri])
    worst = max(worst, d)
    print("  raw=%5d fpa=%5d  单独=%8.3f  表=%8.3f  差=%.4f" % (
        raw_v, fpa_v, single, tbl[fi, ri], d))
print("最大回验偏差 %.4f C" % worst)

q = np.round(tbl * 100).astype(np.int32)
q = np.clip(q, -32768, 32767).astype(np.int16)

lines = []
lines.append("/* 自动生成，勿手改 —— gen_temp_lut.py")
lines.append(" * 阶段 6 温度查找表：T(raw, fpa)，单位 0.01℃")
lines.append(" * 口径：raw*0.42 送原厂 libcoresdk.so 整帧测温（与 PC 端 MagViewerPC.py 一致）")
lines.append(" * raw: %d..%d step %d (%d 点)   fpa: %d..%d step %d (%d 点)" % (
    RAW_MIN, RAW_MAX, RAW_STEP, NR, FPA_MIN, FPA_MAX, FPA_STEP, NF))
lines.append(" * 表值范围 %.2f ~ %.2f ℃" % (tbl.min(), tbl.max()))
lines.append(" */")
lines.append("#ifndef TEMP_LUT_H")
lines.append("#define TEMP_LUT_H")
lines.append("")
lines.append("#include <stdint.h>")
lines.append("")
lines.append("#define TEMP_RAW_MIN   %d" % RAW_MIN)
lines.append("#define TEMP_RAW_STEP  %d" % RAW_STEP)
lines.append("#define TEMP_RAW_N     %d" % NR)
lines.append("#define TEMP_FPA_MIN   %d" % FPA_MIN)
lines.append("#define TEMP_FPA_STEP  %d" % FPA_STEP)
lines.append("#define TEMP_FPA_N     %d" % NF)
lines.append("")
lines.append("/* [fpa][raw]，单位 0.01℃ */")
lines.append("static const int16_t s_temp_lut[TEMP_FPA_N][TEMP_RAW_N] = {")
for k in range(NF):
    row = ", ".join("%6d" % v for v in q[k])
    lines.append("    { %s },  /* fpa=%d */" % (row, fpas[k]))
lines.append("};")
lines.append("")
lines.append("#endif /* TEMP_LUT_H */")

out_path = r"E:\ESP32S31\rcx\stages\stage6\temp_lut.h"
os.makedirs(os.path.dirname(out_path), exist_ok=True)
with open(out_path, "w", encoding="utf-8", newline="\n") as f:
    f.write("\n".join(lines) + "\n")
print("\n已写入 %s (%d 字节)" % (out_path, os.path.getsize(out_path)))
