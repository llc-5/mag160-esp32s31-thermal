# -*- coding: utf-8 -*-
"""生成「无设备请插入设备」提示用的汉字字模。

24x24 1bpp，每字 72 字节（3 字节/行 × 24 行）。
汉字去重后 6 个：无 设 备 请 插 入（"设备"重复使用）。

渲染方式：先用 4 倍尺寸渲染再缩到 24x24，二值化，比直接按 24px 渲染更清晰
（小字号直接渲染汉字容易笔画粘连）。
"""
import os
from PIL import Image, ImageDraw, ImageFont

CW, CH = 24, 24
FONT = "C:/Windows/Fonts/simhei.ttf"

# 分两行显示，避免竖屏（图像区仅 180px 宽）放不下一行 8 字：
#   第一行：无设备      （3 字 = 72px）
#   第二行：请插入设备   （5 字 = 120px）
CHARS = ["无", "设", "备", "请", "插", "入"]
LINE1_IDX = [0, 1, 2]              # 无 设 备
LINE2_IDX = [3, 4, 5, 1, 2]        # 请 插 入 设 备


def render_char(ch):
    """4 倍尺寸渲染后缩放到 24x24，保留笔画细节"""
    S = 96                       # 渲染尺寸（4 倍）
    big = Image.new("L", (S, S), 0)
    d = ImageDraw.Draw(big)
    f = ImageFont.truetype(FONT, 88)
    d.text((S // 2, S // 2), ch, font=f, fill=255, anchor="mm")
    bbox = big.getbbox()
    if not bbox:
        return Image.new("1", (CW, CH), 0)

    crop = big.crop(bbox)
    w, h = crop.size
    # 等比缩放到 cell 内，留 1px 边距
    maxw, maxh = CW - 2, CH - 2
    s = min(maxw / float(w), maxh / float(h))
    nw, nh = max(1, int(round(w * s))), max(1, int(round(h * s)))
    crop = crop.resize((nw, nh), Image.LANCZOS)

    cell = Image.new("L", (CW, CH), 0)
    cell.paste(crop, ((CW - nw) // 2, (CH - nh) // 2))
    # 二值化：阈值取高一点，避免糊成一团
    return cell.point(lambda v: 255 if v >= 128 else 0).convert("1")


def pack(img):
    """按 1bpp 行对齐打包，高位在前，每行 3 字节"""
    px = img.load()
    out = []
    for y in range(CH):
        row = [0, 0, 0]
        for x in range(CW):
            if px[x, y]:
                row[x >> 3] |= 1 << (7 - (x & 7))
        out.extend(row)
    return out


items = [(ch, render_char(ch)) for ch in CHARS]

lines = []
lines.append("/* 自动生成，勿手改 —— gen_msg_glyphs.py")
lines.append(" * 「无设备请插入设备」提示字模：24x24 1bpp，每字 72 字节（3B/行 × 24 行）")
lines.append(" * 字符顺序：%s" % " ".join(CHARS))
lines.append(" * 分两行显示：第一行 无设备，第二行 请插入设备")
lines.append(" */")
lines.append("#ifndef MSG_GLYPHS_H")
lines.append("#define MSG_GLYPHS_H")
lines.append("")
lines.append("#include <stdint.h>")
lines.append("")
lines.append("#define MSG_GLYPH_W      %d" % CW)
lines.append("#define MSG_GLYPH_H      %d" % CH)
lines.append("#define MSG_GLYPH_BYTES  %d" % (CW // 8 * CH))
lines.append("#define MSG_GLYPH_COUNT  %d" % len(items))
lines.append("#define MSG_LINE1_LEN    %d" % len(LINE1_IDX))
lines.append("#define MSG_LINE2_LEN    %d" % len(LINE2_IDX))
lines.append("")
lines.append("static const uint8_t s_msg_glyphs[MSG_GLYPH_COUNT][MSG_GLYPH_BYTES] = {")
for ch, img in items:
    data = pack(img)
    lines.append("    {   /* %s */" % ch)
    per = 3
    for r in range(0, CH, 4):
        seg = []
        for k in range(4):
            if r + k < CH:
                base = (r + k) * per
                seg.append("0x%02X,0x%02X,0x%02X" % (data[base], data[base + 1], data[base + 2]))
        lines.append("        " + ",".join(seg) + ("," if r + 4 < CH else ""))
    lines.append("    },")
lines.append("};")
lines.append("")
lines.append("/* 第一行：无 设 备 */")
lines.append("static const uint8_t s_msg_line1[MSG_LINE1_LEN] = { %s };"
             % ", ".join(str(i) for i in LINE1_IDX))
lines.append("")
lines.append("/* 第二行：请 插 入 设 备 */")
lines.append("static const uint8_t s_msg_line2[MSG_LINE2_LEN] = { %s };"
             % ", ".join(str(i) for i in LINE2_IDX))
lines.append("")
lines.append("#endif /* MSG_GLYPHS_H */")

out = r"E:\ESP32S31\rcx\stages\stage6\msg_glyphs.h"
os.makedirs(os.path.dirname(out), exist_ok=True)
with open(out, "w", encoding="utf-8", newline="\n") as f:
    f.write("\n".join(lines) + "\n")
print("已写入", out, os.path.getsize(out), "字节，", len(items), "个字模")

# 预览两行
W1, W2 = CW * len(LINE1_IDX), CW * len(LINE2_IDX)
total_w = max(W1, W2)
canvas = Image.new("1", (total_w, CH * 2 + 6), 0)
for i, k in enumerate(LINE1_IDX):
    canvas.paste(items[k][1], ((total_w - W1) // 2 + i * CW, 0))
for i, k in enumerate(LINE2_IDX):
    canvas.paste(items[k][1], ((total_w - W2) // 2 + i * CW, CH + 6))
canvas.convert("L").resize((total_w * 3, (CH * 2 + 6) * 3), Image.NEAREST).save(
    r"C:\Users\18383\msg_preview.png")
print("预览已存 C:/Users/18383/msg_preview.png （%dx%d 放大 3 倍）"
      % (total_w, CH * 2 + 6))
print("预览已存 C:/Users/18383/msg_preview.png （%dx%d 放大 3 倍）" % (total_w, CH))
