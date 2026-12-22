#!/usr/bin/env python3
"""Генератор include/gfx_data.h: кириллические растровые шрифты (X11 koi, Cronyx) + сглаженные цифры (Inter Bold).
Запуск: python3 tools/gen_fonts.py   (нужен Pillow; не требуется для сборки прошивки)"""
import gzip, io, math, sys
from PIL import PcfFontFile, ImageFont, Image

OUT = sys.argv[1] if len(sys.argv) > 1 else 'include/gfx_data.h'

# порядок глифов: ASCII 32..126, А..я (64), Ё, ё, °, ·
CPS = list(range(0x20, 0x7F)) + list(range(0x410, 0x450)) + [0x401, 0x451, 0xB0, 0xB7]

def pcf(name):
    with gzip.open(f'/usr/share/fonts/X11/cyrillic/{name}.pcf.gz') as f:
        return PcfFontFile.PcfFontFile(io.BytesIO(f.read())).glyph

lines = []
lines.append('// АВТОГЕНЕРАЦИЯ: tools/gen_fonts.py. Не править вручную.')
lines.append('// Растровые шрифты: X11 cyrillic (Cronyx koi5x8, koi6x13, koi6x13b), сглаженные цифры: Liberation Sans Narrow Bold (OFL).')
lines.append('#pragma once')
lines.append('#include <stdint.h>')
lines.append(f'#define GLYPH_COUNT {len(CPS)}')
lines.append('')

for cname, fname, w, h in [('F_5X8', 'koi5x8', 5, 8), ('F_6X13', 'koi6x13', 6, 13), ('F_6X13B', 'koi6x13b', 6, 13)]:
    g = pcf(fname)
    data = []
    for cp in CPS:
        b = chr(cp).encode('koi8-r')[0]
        gl = g[b]
        if gl is None:
            raise SystemExit(f'нет глифа U+{cp:04X} в {fname}')
        im = gl[3].convert('1')
        assert im.size == (w, h), (fname, hex(cp), im.size)
        px = im.load()
        for y in range(h):
            v = 0
            for x in range(w):
                if px[x, y]:
                    v |= 0x80 >> x
            data.append(v)
    lines.append(f'static const uint8_t {cname}[{len(data)}] = {{')
    for i in range(0, len(data), 16):
        lines.append('  ' + ','.join(f'0x{v:02X}' for v in data[i:i+16]) + ',')
    lines.append('};')
    lines.append('')

# --- сглаженные цифры ---
def alpha_font(path, cap_h, chars, tabular_digits=True, pad=1, name='BIG'):
    # подбор размера так, чтобы высота '8' была cap_h
    size = cap_h
    while True:
        f = ImageFont.truetype(path, size)
        bb = f.getbbox('8', anchor='ls')
        if -bb[1] >= cap_h: break
        size += 1
    f = ImageFont.truetype(path, size)
    digit_adv = max(math.ceil(f.getlength(c)) for c in '0123456789')
    glyphs = []
    for ch in chars:
        adv = math.ceil(f.getlength(ch))
        if ch in '0123456789' and tabular_digits:
            cw = digit_adv + 2*pad
        else:
            cw = adv + 2*pad
        im = Image.new('L', (cw, cap_h), 0)
        # центрирование по реальной ширине глифа
        bb = f.getbbox(ch, anchor='ls')
        gw = bb[2] - bb[0]
        x0 = (cw - gw)//2 - bb[0]
        from PIL import ImageDraw
        d = ImageDraw.Draw(im)
        d.text((x0, cap_h - 1), ch, font=f, fill=255, anchor='ls')
        glyphs.append((ch, cw, im))
    return size, glyphs

def emit_alpha(name, cap_h, chars, path):
    size, glyphs = alpha_font(path, cap_h, chars, name=name)
    data = []
    offs = []
    for ch, cw, im in glyphs:
        offs.append((len(data), cw))
        px = im.load()
        for y in range(cap_h):
            for x in range(cw):
                data.append(px[x, y])
    lines.append(f'// {name}: высота {cap_h}, символы "{chars}", кегль {size}')
    lines.append(f'static const char {name}_CHARS[] = "{chars}";')
    lines.append(f'static const uint16_t {name}_OFF[] = {{ ' + ','.join(str(o) for o, _ in offs) + ' };')
    lines.append(f'static const uint8_t  {name}_W[]   = {{ ' + ','.join(str(w) for _, w in offs) + ' };')
    lines.append(f'#define {name}_H {cap_h}')
    lines.append(f'static const uint8_t {name}_DATA[{len(data)}] = {{')
    for i in range(0, len(data), 24):
        lines.append('  ' + ','.join(str(v) for v in data[i:i+24]) + ',')
    lines.append('};')
    lines.append('')
    return glyphs

INTER = '/usr/share/fonts/truetype/liberation/LiberationSansNarrow-Bold.ttf'
big = emit_alpha('BIG', 30, '0123456789.- ', INTER)
mid = emit_alpha('MID', 15, '0123456789.:-% ', INTER)

open(OUT, 'w').write('\n'.join(lines) + '\n')
print('written', OUT, sum(len(l) for l in lines)//1024, 'KB text')

# превью цифр
import os
prev = Image.new('L', (400, 80), 0)
x = 4
for ch, cw, im in big:
    prev.paste(im, (x, 4)); x += cw
x = 4
for ch, cw, im in mid:
    prev.paste(im, (x, 44)); x += cw
prev.resize((800, 160), Image.NEAREST).save('/tmp/digits_preview.png')
