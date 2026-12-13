#!/usr/bin/env python3
"""Printed looks of the real items for tools/build_usd.py (2026-12-07, user: the Coca-Cola can's aluminium ends look
white in sim; compare with the real D435 images, check the PET bottle and carton too).
v12 uses textures cut from the real photos instead (tools/make_photo_textures.py); these stay for older scenes.

  textures/can_body.png   wrap-around can print: red body with the white script logo twice, "ORIGINAL TASTE", the
                          white ribbon and "250 mL"; bare aluminium for the drawn bottom 5 mm and the necked top 9 mm.
                          u = angle around the axis from +X (0..1), v = height / can height (row 0 = top).
  textures/pet_label.png  Pokemon soda label: sky blue with a white cloud, red "포켓몬" / pink "스파클링" twice.
                          u = angle around the axis, v = 12..98 mm of the bottle (row 0 = top).

These are look-alikes for the camera (colours, white letter areas, metal ends), not copies of the artwork.
  python3 tools/make_item_textures.py
"""
import math
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
SERIF = '/usr/share/fonts/truetype/dejavu/DejaVuSerifCondensed-BoldItalic.ttf'
SANS = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
CJK = '/usr/share/fonts/opentype/noto/NotoSansCJK-Black.ttc'
CAN_H, CAN_R = .133, .02625


def rotated_text(img, xy, text, font, fill, angle, wrap=True):
    """Paste text rotated by angle (deg) centred at xy; repeated across the u seam when wrap is set."""
    box = font.getbbox(text)
    layer = Image.new('RGBA', (box[2] - box[0] + 20, box[3] - box[1] + 20), (0, 0, 0, 0))
    ImageDraw.Draw(layer).text((10 - box[0], 10 - box[1]), text, font=font, fill=fill)
    layer = layer.rotate(angle, resample=Image.BICUBIC, expand=True)
    x, y = int(xy[0] - layer.width/2), int(xy[1] - layer.height/2)
    for dx in ((-img.width, 0, img.width) if wrap else (0,)):
        img.alpha_composite(layer, (x + dx, y))


def can_body():
    w = 1024
    h = round(w * CAN_H / (2*math.pi*CAN_R))            # true aspect: 1024 x 826
    img = Image.new('RGBA', (w, h), (226, 26, 33, 255))
    d = ImageDraw.Draw(img)
    v = lambda z: round(h * (1 - z/CAN_H))             # height (m) -> row
    # Bare aluminium: drawn bottom (0-5 mm) and necked top (124-133 mm), a little shading band at the edges.
    for z0, z1 in ((0., .0055), (CAN_H - .009, CAN_H)):
        d.rectangle([0, v(z1), w, v(z0)], fill=(176, 178, 184, 255))
    d.rectangle([0, v(.0060), w, v(.0055)], fill=(140, 140, 146, 255))
    d.rectangle([0, v(CAN_H - .009), w, v(CAN_H - .0095)], fill=(140, 140, 146, 255))
    # White ribbon low on the body.
    pts = [(x, v(.020 + .006*math.sin(4*math.pi*x/w))) for x in range(0, w + 1, 4)]
    d.line(pts, fill=(250, 250, 250, 255), width=7)
    logo = ImageFont.truetype(SERIF, 96)
    small = ImageFont.truetype(SANS, 26)
    tiny = ImageFont.truetype(SANS, 20)
    for u in (.25, .75):
        rotated_text(img, (u*w, v(.083)), 'Coca-Cola', logo, (250, 250, 250, 255), 8)
        rotated_text(img, (u*w + 10, v(.060)), 'ORIGINAL TASTE', small, (250, 250, 250, 255), 0)
        rotated_text(img, ((u + .2)*w, v(.011)), '250 mL', tiny, (250, 250, 250, 255), 0)
    path = ROOT/'textures/can_body.png'
    img.convert('RGB').save(path)
    print('wrote', path, img.size)


def pet_label():
    w, h = 1024, 512
    img = Image.new('RGBA', (w, h), (138, 205, 236, 255))
    d = ImageDraw.Draw(img)
    big, mid = ImageFont.truetype(CJK, 92), ImageFont.truetype(CJK, 64)
    small = ImageFont.truetype(SANS, 30)
    for u in (.25, .75):
        cx = u*w
        d.ellipse([cx - 210, 70, cx + 210, 440], fill=(250, 252, 255, 255))
        rotated_text(img, (cx, 110), 'POKEMON', small, (220, 30, 50, 255), 0)
        rotated_text(img, (cx, 210), '포켓몬', big, (225, 28, 48, 255), 0)
        rotated_text(img, (cx, 330), '스파클링', mid, (236, 70, 140, 255), 0)
        # Small coloured spots (characters on the real label).
        for k, col in enumerate(((250, 205, 40), (240, 120, 60), (90, 170, 90))):
            d.ellipse([cx + 230 + 20*k, 360 - 30*k, cx + 280 + 20*k, 410 - 30*k], fill=(*col, 255))
    path = ROOT/'textures/pet_label.png'
    img.convert('RGB').save(path)
    print('wrote', path, img.size)


if __name__ == '__main__':
    can_body()
    pet_label()
