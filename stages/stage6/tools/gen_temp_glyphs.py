# -*- coding: utf-8 -*-
"""生成阶段 6 温度数字字模：0-9 . - ° C
每字符 16x20 1bpp，每字符 40 字节（2 字节/行 x 20 行）。

数字用自动包围盒居中，小数点/负号/度符号手工绘制以保证落在正确基线位置。
"""
import os
from PIL import Image, ImageDraw, ImageFont

CW, CH = 16, 20
FONT = "C:/Windows/Fonts/simhei.ttf"


def render_char(ch, size=20):
    """渲染字符，按包围盒缩放到 cell 内并居中"""
    big = Image.new("L", (96, 96), 0)
    d = ImageDraw.Draw(big)
    f = ImageFont.truetype(FONT, size)
    d.text((32, 32), ch, font=f, fill=255)
    bbox = big.getbbox()
    if not bbox:
        return Image.new("1", (CW, CH), 0)
    crop = big.crop(bbox)
    w, h = crop.size
    # 超过 cell 高度就等比缩一点
    if h > CH - 2:
        s = (CH - 2) / float(h)
        crop = crop.resize((max(1, int(round(w * s))), CH - 2), Image.LANCZOS)
        w, h = crop.size
    if w > CW:
        crop = crop.crop((0, 0, CW, h))
        w = CW
    cell = Image.new("L", (CW, CH), 0)
    cell.paste(crop, ((CW - w) // 2, (CH - h) // 2))
    return cell.point(lambda v: 255 if v >= 110 else 0).convert("1")


def manual_dot():
    """小数点：3x3 实心，坐在基线上"""
    im = Image.new("1", (CW, CH), 0)
    for y in range(CH - 5, CH - 2):
        for x in range(7, 10):
            im.putpixel((x, y), 1)
    return im


def manual_minus():
    """负号：8px 宽的横线，略高于中线"""
    im = Image.new("1", (CW, CH), 0)
    for x in range(4, 12):
        for y in (9, 10):
            im.putpixel((x, y), 1)
    return im


def manual_deg():
    """度符号：6x6 空心方框，置于左上"""
    im = Image.new("1", (CW, CH), 0)
    for x in range(3, 9):
        for y in range(2, 8):
            if x in (3, 8) or y in (2, 7):
                im.putpixel((x, y), 1)
    return im


items = []
for i in range(10):
    items.append(("%d" % i, "%d" % i, render_char("%d" % i)))
items.append((".", "DOT", manual_dot()))
items.append(("-", "MINUS", manual_minus()))
items.append(("\u00b0", "DEG", manual_deg()))
items.append(("C", "C", render_char("C")))


def pack(img):
    px = img.load()
    out = []
    for y in range(CH):
        b0 = b1 = 0
        for x in range(CW):
            if px[x, y]:
                if x < 8:
                    b0 |= 1 << (7 - x)
                else:
                    b1 |= 1 << (15 - x)
        out.append(b0)
        out.append(b1)
    return out


lines = []
lines.append("/* 自动生成，勿手改 —— gen_temp_glyphs.py")
lines.append(" * 阶段 6 温度数字字模：16x20 1bpp，每字符 40 字节（2B/行 x 20 行）")
lines.append(" * 顺序：0 1 2 3 4 5 6 7 8 9 . - ° C")
lines.append(" */")
lines.append("#ifndef TEMP_GLYPHS_H")
lines.append("#define TEMP_GLYPHS_H")
lines.append("")
lines.append("#include <stdint.h>")
lines.append("")
lines.append("#define TGLYPH_W        %d" % CW)
lines.append("#define TGLYPH_H        %d" % CH)
lines.append("#define TGLYPH_BYTES    40")
lines.append("#define TGLYPH_COUNT    %d" % len(items))
lines.append("")
lines.append("/* 字符索引 */")
idx = 0
for ch, name, _ in items:
    if ch.isdigit():
        lines.append("#define TGLYPH_%s        %d" % (ch, idx))
    else:
        lines.append("#define TGLYPH_%-7s %d" % (name, idx))
    idx += 1
lines.append("")
lines.append("static const uint8_t s_temp_glyphs[TGLYPH_COUNT][TGLYPH_BYTES] = {")
for ch, name, img in items:
    data = pack(img)
    rows = ["0x%02X,0x%02X" % (data[r * 2], data[r * 2 + 1]) for r in range(CH)]
    lines.append("    {   /* %s */" % name)
    for r in range(0, CH, 4):
        seg = rows[r:r + 4]
        lines.append("        " + ",".join(seg) + ("," if r + 4 < CH else ""))
    lines.append("    },")
lines.append("};")
lines.append("")
lines.append("#endif /* TEMP_GLYPHS_H */")

out = r"E:\ESP32S31\rcx\stages\stage6\temp_glyphs.h"
os.makedirs(os.path.dirname(out), exist_ok=True)
with open(out, "w", encoding="utf-8", newline="\n") as f:
    f.write("\n".join(lines) + "\n")
print("已写入", out, os.path.getsize(out), "字节,", len(items), "个字符")

# 预览：字符表 + 实际温度串
canvas = Image.new("1", (CW * len(items) + 8, CH), 0)
for i, (ch, name, img) in enumerate(items):
    canvas.paste(img, (i * CW + 4, 0))
canvas.convert("L").resize(((CW * len(items) + 8) * 3, CH * 3), Image.NEAREST).save(
    r"C:\Users\18383\temp_glyphs_preview.png")

# 拼一个实际温度串出来看效果
def compose(txt):
    w = CW * len(txt)
    im = Image.new("1", (w, CH), 0)
    m = {".": 10, "-": 11, "\u00b0": 12, "C": 13}
    for i, c in enumerate(txt):
        k = int(c) if c.isdigit() else m[c]
        im.paste(items[k][2], (i * CW, 0))
    return im

samples = ["23.5\u00b0C", "-3.2\u00b0C", "37.1\u00b0C", "100.0\u00b0C"]
total_w = max(CW * len(s) for s in samples) + 8
out2 = Image.new("1", (total_w, CH * len(samples) + 4 * len(samples)), 0)
for i, s in enumerate(samples):
    out2.paste(compose(s), (4, i * (CH + 4)))
out2.convert("L").resize((total_w * 3, (CH * len(samples) + 4 * len(samples)) * 3),
                         Image.NEAREST).save(r"C:\Users\18383\temp_string_preview.png")
print("预览已存 temp_glyphs_preview.png / temp_string_preview.png")
