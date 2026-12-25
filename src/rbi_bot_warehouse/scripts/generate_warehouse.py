#!/usr/bin/env python3
"""Builds the warehouse world, its meshes and the traffic vehicles from warehouse_layout.py.

Run after changing the layout, then rebuild:  python3 src/rbi_bot_warehouse/scripts/generate_warehouse.py
Everything is original and made here; nothing is downloaded. Needs numpy and Pillow.
"""
import math
import os
import random

import numpy as np
from PIL import Image, ImageDraw, ImageEnhance, ImageFont
from warehouse_layout import (BAY, DEPTH, DOCKS, HALF_X, HALF_Y, LEVELS, OBJECTS, RACK_HEIGHT, RACKS, VEHICLES,
                              WALL_HEIGHT)

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MESHES = os.path.join(PKG, 'meshes')
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
rnd = random.Random(26)
noise = np.random.default_rng(26)

COLORS = {
    'steel': (.55, .57, .60), 'dark': (.10, .10, .11), 'rubber': (.05, .05, .05), 'white': (.90, .90, .88),
    'upright': (.05, .27, .33), 'beam': (.93, .42, .08), 'deck': (.62, .64, .66), 'guard': (.98, .80, .05),
    'wood': (.72, .54, .33), 'wood_dark': (.55, .40, .24), 'lift_yellow': (.96, .70, .04), 'red': (.80, .10, .08),
    'teal': (.02, .50, .47), 'violet': (.36, .20, .58), 'lime': (.55, .80, .12), 'glass': (.30, .42, .48),
    'drum': (.10, .28, .62), 'wrap': (.78, .84, .87), 'bin': (.16, .42, .22), 'lamp': (1.0, .45, .0), 'led': (1.0, 1.0, .96),
}


def font(size):
    return ImageFont.truetype(FONT, size)


class Mesh:
    """Boxes, cylinders and quads collected per material and written as one OBJ file."""

    def __init__(self, name):
        self.name, self.parts, self.v, self.t, self.n = name, {}, [], [], []

    def quad(self, corners, material, uv=((0, 0), (1, 0), (1, 1), (0, 1))):
        """Corners counter-clockwise seen from outside, starting bottom left."""
        c = np.array(corners, float)
        normal = np.cross(c[1] - c[0], c[2] - c[0])
        normal /= np.linalg.norm(normal)
        base = len(self.v) + 1
        self.v += [tuple(p) for p in c]
        self.t += list(uv)
        self.n.append(tuple(normal))
        k = len(self.n)
        self.parts.setdefault(material, []).extend(
            [[(base, k), (base + 1, k), (base + 2, k)], [(base, k), (base + 2, k), (base + 3, k)]])

    def box(self, centre, size, material, yaw=0.0, pitch=0.0):
        x, y, z = (s / 2 for s in size)
        cy, sy, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
        rot = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
        for face in ([(x, -y, -z), (x, y, -z), (x, y, z), (x, -y, z)], [(-x, y, -z), (-x, -y, -z), (-x, -y, z), (-x, y, z)],
                     [(x, y, -z), (-x, y, -z), (-x, y, z), (x, y, z)], [(-x, -y, -z), (x, -y, -z), (x, -y, z), (-x, -y, z)],
                     [(-x, -y, z), (x, -y, z), (x, y, z), (-x, y, z)], [(-x, y, -z), (x, y, -z), (x, -y, -z), (-x, -y, -z)]):
            self.quad([rot @ np.array(p) + centre for p in face], material)

    def cylinder(self, centre, radius, length, material, axis='z', sides=20):
        ex, ey, ez = {'z': ((1, 0, 0), (0, 1, 0), (0, 0, 1)), 'y': ((0, 0, 1), (1, 0, 0), (0, 1, 0)),
                      'x': ((0, 1, 0), (0, 0, 1), (1, 0, 0))}[axis]
        ex, ey, ez, c = (np.array(q, float) for q in (ex, ey, ez, centre))
        ring = [c + radius * (math.cos(a) * ex + math.sin(a) * ey) for a in np.linspace(0, 2 * math.pi, sides + 1)]
        up = ez * length / 2
        for p, q in zip(ring[:-1], ring[1:]):
            self.quad([p - up, q - up, q + up, p + up], material)
            self.quad([c + up, p + up, q + up, c + up + (q - c) * .5], material)
            self.quad([c - up, q - up, p - up, c - up + (p - c) * .5], material)

    def write(self):
        with open(os.path.join(MESHES, self.name + '.mtl'), 'w') as f:
            for m in self.parts:
                f.write(f'newmtl {m}\n')
                if m in COLORS:
                    rgb = '%.3f %.3f %.3f' % COLORS[m]
                    f.write(f'Ka {rgb}\nKd {rgb}\nKs 0.05 0.05 0.05\nNs 10\n' + (f'Ke {rgb}\n' if m in ('led', 'lamp') else '') + '\n')
                else:
                    f.write(f'Ka 1 1 1\nKd 1 1 1\nKs 0.02 0.02 0.02\nNs 5\nmap_Kd {m}.png\n\n')
        with open(os.path.join(MESHES, self.name + '.obj'), 'w') as f:
            f.write(f'mtllib {self.name}.mtl\no {self.name}\n')
            f.writelines('v %.4f %.4f %.4f\n' % p for p in self.v)
            f.writelines('vt %.4f %.4f\n' % tuple(p) for p in self.t)
            f.writelines('vn %.4f %.4f %.4f\n' % p for p in self.n)
            for m, faces in self.parts.items():
                f.write(f'usemtl {m}\n')
                f.writelines('f ' + ' '.join(f'{i}/{i}/{k}' for i, k in t) + '\n' for t in faces)


def save(image, name):
    image.save(os.path.join(MESHES, name + '.png'), optimize=True)


def sign(name, text, back, front='white', size=(256, 256)):
    im = Image.new('RGB', size, back)
    d = ImageDraw.Draw(im)
    d.rectangle([8, 8, size[0] - 9, size[1] - 9], outline=front, width=7)
    s = size[1]
    while d.textlength(text, font(s)) > size[0] * .8:
        s -= 4
    d.text((size[0] / 2, size[1] / 2), text, font=font(s), fill=front, anchor='mm')
    save(im, name)


def textures():
    # floor: light epoxy with painted lanes; 40 pixels per metre
    k = 40
    w, h = int(2 * HALF_X * k), int(2 * HALF_Y * k)
    base = np.zeros((h, w))
    for cell, gain in ((160, 5), (40, 4), (6, 3), (1, 3)):
        g = noise.normal(0, gain, (h // cell + 1, w // cell + 1))
        base += np.asarray(Image.fromarray(g).resize((w, h), Image.BILINEAR))
    im = Image.fromarray(np.clip(np.stack([168 + base, 172 + base, 174 + base], -1), 0, 255).astype(np.uint8))
    d = ImageDraw.Draw(im)

    def px(x, y):
        return (x + HALF_X) * k, (HALF_Y - y) * k

    def area(x0, y0, x1, y1, fill):
        d.rectangle([*px(x0, y1), *px(x1, y0)], fill=fill)

    def line(x0, y0, x1, y1, fill, width=4):
        d.line([px(x0, y0), px(x1, y1)], fill=fill, width=width)

    def dashed(x0, y0, x1, y1, fill):
        n = int(math.hypot(x1 - x0, y1 - y0) / 1.2)
        for i in range(n):
            a, b = i / n, (i + .5) / n
            line(x0 + (x1 - x0) * a, y0 + (y1 - y0) * a, x0 + (x1 - x0) * b, y0 + (y1 - y0) * b, fill)
    yellow, white, blue, green = (236, 186, 30), (244, 244, 240), (28, 104, 190), (92, 160, 112)
    for x in range(-24, 30, 6):
        line(x, -HALF_Y, x, HALF_Y, (146, 150, 152), 1)
    for y in range(-14, 20, 6):
        line(-HALF_X, y, HALF_X, y, (146, 150, 152), 1)
    area(-29.8, -12.3, -25.0, 12.3, (196, 188, 160))        # dock staging
    area(16.9, -.9, 28.2, 1.8, (178, 196, 206))             # packing
    area(17.9, -19.6, 28.2, -12.6, (186, 190, 204))         # mobile shelves
    area(-29.6, -19.6, -20.6, -16.4, (176, 200, 190))       # charging
    area(-24.6, -15.4, -18.9, -14.2, green)                 # walkway
    area(-24.6, -15.4, -23.6, 13.6, green)
    for y0, y1 in ((10.0, 13.6), (-.4, 3.2), (-10.8, -7.2)):
        for y in (y0, y1):
            line(-12, y, 9.6, y, yellow, 5)
        dashed(-12, (y0 + y1) / 2, 9.6, (y0 + y1) / 2, white)
    for x in (-24.9, 16.7):
        line(x, -12.3, x, 12.3, yellow, 6)
    dashed(-15, -14.9, 16, -14.9, blue)
    dashed(-15, 16.9, 12, 16.9, blue)
    for i in range(14):           # crossings where rbi_bot should expect vehicles
        for x, y in ((-18.6, -12.9), (12.2, 8.0), (-18.6, 8.0), (12.4, -12.9)):
            area(x + i * .27, y, x + i * .27 + .13, y + 1.0, white)
    code = random.Random(5)       # floor codes that guide the small robots
    for i in range(10):
        for j in range(7):
            x, y = 18.0 + i * 1.1, -13.05 - j * 1.0
            area(x - .14, y - .14, x + .14, y + .14, (20, 20, 20))
            for a in range(5):
                for b in range(5):
                    if code.random() < .5:
                        area(x - .1 + a * .04, y - .1 + b * .04, x - .06 + a * .04, y - .06 + b * .04, white)
    for i in range(6):
        d.rectangle([*px(-29.6 + 1.5 * i, -16.6), *px(-28.4 + 1.5 * i, -19.4)], outline=blue, width=4)
    for i, y in enumerate(DOCKS):
        d.text(px(-26.2, y), str(i + 1), font=font(70), fill=yellow, anchor='mm')
    for text, x, y, c, s in (('PACKING', 22.5, -.5, blue, 34), ('CHARGING', -25, -15.9, blue, 34), ('NORTH AISLE', 0, 11.2, white, 40),
                             ('CENTRE AISLE', -3, 1.7, white, 40), ('SOUTH AISLE', 3, -8.7, white, 40), ('ROBOTS ONLY', 22.5, -12.2, blue, 34),
                             ('W1', -14.2, 17.6, blue, 60), ('E1', 14.5, 17.6, blue, 60), ('W4', -14.2, -18.5, blue, 60), ('E4', 14.5, -18.5, blue, 60)):
        d.text(px(x, y), text, font=font(s), fill=c, anchor='mm')
    for _ in range(90):           # tyre marks
        x, y, a = rnd.uniform(-24, 16), rnd.uniform(-19, 19), rnd.uniform(0, math.pi)
        r = rnd.uniform(.4, 1.6)
        line(x, y, x + r * math.cos(a), y + r * math.sin(a), (140, 143, 145), rnd.randint(2, 5))
    save(im.quantize(96, dither=Image.NONE), 'floor')

    brands = (((190, 148, 100), (60, 45, 30), 'KAVERI'), ((176, 132, 84), (150, 30, 25), 'NILA'), ((204, 166, 120), (25, 60, 120), 'TERRA'),
              ((222, 216, 204), (20, 110, 90), 'MONSOON'), ((160, 118, 76), (20, 20, 20), 'ORBIT 7'))
    for i, (tone, ink, name) in enumerate(brands):
        im = Image.new('RGB', (192, 128), tone)
        d = ImageDraw.Draw(im)
        d.rectangle([0, 0, 191, 127], outline=tuple(int(c * .72) for c in tone), width=3)
        d.rectangle([84, 0, 108, 127], fill=tuple(int(c * .88) for c in tone))
        d.text((8, 8), name, font=font(20), fill=ink)
        d.rectangle([118, 66, 184, 118], fill=(242, 242, 238))
        x = 123
        while x < 178:
            b = rnd.randint(1, 4)
            d.rectangle([x, 72, x + b - 1, 98], fill=(15, 15, 15))
            x += b + rnd.randint(1, 3)
        d.text((123, 101), str(rnd.randint(10000, 99999)), font=font(12), fill=(15, 15, 15))
        d.polygon([(14 + 9 * i, 112), (30 + 9 * i, 112), (22 + 9 * i, 92)], fill=ink)
        save(im, f'carton{i}')
        stack = Image.new('RGB', (288, 192))   # a whole pallet of the same cartons, for the high levels
        for a in range(3):
            for b in range(3):
                stack.paste(ImageEnhance.Brightness(im.resize((96, 64))).enhance(rnd.uniform(.9, 1.05)), (96 * a, 64 * b))
        save(stack, f'stack{i}')
    tints = ('#8c1c3a', '#1c4f8c', '#1c8c5a', '#8c5a1c', '#5a1c8c', '#2b6f77', '#a03c14', '#14507a', '#3c6e14', '#7a1460', '#50505a', '#aa7800')
    for r, tint in zip(RACKS, tints):
        for side in (1, 2):
            sign(f'sign_{r}{side}', f'{r}{side}', tint)
    for i in range(1, 17):
        sign(f'wall_{i}', f'{i:02d}', ('#22303c', '#e0a010', '#7a2020', '#205a30')[i % 4], size=(256, 192))
    for n, t, c in (('packing', 'PACKING', '#305010'), ('charging', 'CHARGING', '#104a7a'), ('office', 'CONTROL ROOM', '#404048'),
                    ('cube', 'ROBOTIC STORAGE', '#a01c28'), ('cell', 'ROBOT CELL', '#b05a00'),
                    *((f'dock{i + 1}', f'DOCK {i + 1}', ('#103050', '#503010')[i % 2]) for i in range(len(DOCKS)))):
        sign(f'sign_{n}', t, c, size=(512, 128))
    im = Image.new('RGB', (256, 512), (226, 230, 231))       # insulated wall panels, blue band at the floor
    d = ImageDraw.Draw(im)
    d.rectangle([0, 410, 255, 511], fill=(40, 84, 116))
    d.rectangle([0, 396, 255, 409], fill=(236, 186, 30))
    for x in range(0, 256, 64):
        d.line([(x, 0), (x, 511)], fill=(196, 201, 203), width=2)
    save(im, 'panel')
    im = Image.new('RGB', (128, 64), (240, 200, 20))
    d = ImageDraw.Draw(im)
    for x in range(-64, 128, 32):
        d.polygon([(x, 64), (x + 16, 64), (x + 80, 0), (x + 64, 0)], fill=(20, 20, 20))
    save(im, 'hazard')
    for v in range(3):            # storage cube: aluminium grid filled with bins
        im = Image.new('RGB', (440, 432), (200, 204, 207))
        d = ImageDraw.Draw(im)
        for i in range(8):
            for j in range(14):
                c = rnd.choice(((52, 56, 62), (52, 56, 62), (70, 76, 84), (170, 30, 40), (30, 90, 150), (225, 225, 222)))
                d.rectangle([i * 55 + 6, j * 30 + 14, i * 55 + 49, j * 30 + 39], fill=c)
                d.rectangle([i * 55 + 20, j * 30 + 18, i * 55 + 35, j * 30 + 22], fill=tuple(int(q * .6) for q in c))
        save(im, f'cube{v}')
    im = Image.new('RGB', (512, 288), (8, 16, 28))            # wall screen
    d = ImageDraw.Draw(im)
    d.text((20, 14), 'ORDERS  1 284', font=font(40), fill=(90, 220, 150))
    for i in range(12):
        b = rnd.randint(30, 150)
        d.rectangle([24 + i * 40, 265 - b, 50 + i * 40, 265], fill=(40, 140, 220) if i % 3 else (240, 170, 40))
    save(im, 'screen')


def pallet(m, x, y, z, along=1.2, across=1.0):
    for k in (-1, 0, 1):
        m.box((x, y + k * (across / 2 - .05), z + .05), (along, .1, .1), 'wood_dark')
    m.box((x, y, z + .125), (along, across, .05), 'wood')


def load(m, x, y, z, limit, along=1.2, across=1.0, detailed=True):
    """Goods on a pallet; returns the height of the goods."""
    kind = rnd.choices(('large', 'small', 'drums', 'wrapped', 'totes'), (38, 22, 8, 16, 16))[0]
    if kind == 'drums':
        for i in (-1, 1):
            for j in (-1, 1):
                m.cylinder((x + i * along / 4, y + j * across / 4, z + .44), .235, .88, 'drum', sides=12 if detailed else 8)
        return .88
    if kind == 'wrapped':
        h = rnd.uniform(.7, limit)
        band = rnd.choice(('teal', 'red', 'violet'))
        m.box((x, y, z + h / 2), (along - .08, across - .06, h), 'wrap')
        m.box((x, y, z + h * .6), (along - .07, across - .05, .12), band)
        return h
    if kind == 'totes':       # stacked plastic boxes
        layers, color = rnd.randint(2, int(limit / .3)), rnd.choice(('drum', 'red', 'bin', 'dark'))
        for layer in range(layers):
            for i in (-1, 1):
                m.box((x + i * .3, y, z + (layer + .5) * .3), (.57, across - .1, .27), color)
        return layers * .3
    a, b, c = (.6, .4, .4) if kind == 'large' else (.4, .3, .3)
    nx, ny, layers = int(along / a + .01), int(across / b + .01), rnd.randint(2, int(limit / c))
    texture = rnd.randrange(5)
    if not detailed:
        m.box((x, y, z + layers * c / 2), (nx * a - .02, ny * b - .02, layers * c), f'stack{texture}')
        return layers * c
    for layer in range(layers):
        for i in range(nx):
            for j in range(ny):
                if layer == layers - 1 and rnd.random() < .3:
                    continue
                m.box((x + (i - (nx - 1) / 2) * a, y + (j - (ny - 1) / 2) * b, z + (layer + .5) * c), (a - .01, b - .01, c - .005),
                      f'carton{texture if rnd.random() < .85 else rnd.randrange(5)}', yaw=rnd.uniform(-.03, .03))
    return layers * c


def warehouse():
    racks, goods, building, machines, roof = (Mesh(n) for n in ('racks', 'goods', 'building', 'machines', 'roof'))
    solid = []   # name, centre, size

    def block(name, centre, size):
        solid.append((name, centre, size))
    for r, (x0, bays, y) in RACKS.items():
        for i in range(bays + 1):
            for j in (-1, 1):
                c = (x0 + i * BAY, y + j * (DEPTH / 2 - .05), RACK_HEIGHT / 2)
                racks.box(c, (.1, .08, RACK_HEIGHT), 'upright')
            for z in (.7, 2.6, 4.6, 6.6):
                racks.box((x0 + i * BAY, y, z), (.04, DEPTH - .12, .05), 'upright')
        middle, length = x0 + bays * BAY / 2, bays * BAY
        for z in LEVELS:
            for j in (-1, 1):
                racks.box((middle, y + j * (DEPTH / 2 - .04), z), (length - .1, .05, .13), 'beam')
            racks.box((middle, y, z + .05), (length - .1, DEPTH - .14, .02), 'deck')
        # goods fill the rack up to the first beam, so one solid box keeps the simulation fast
        block(f'rack_{r}', (middle, y, (LEVELS[0] + .07) / 2), (length + .1, DEPTH, LEVELS[0] + .07))
        for side, x, out in ((1, x0 - .1, -1), (2, x0 + length + .1, 1)):
            racks.box((x, y, .2), (.1, DEPTH, .4), 'hazard')
            block(f'rack_{r}_guard_{side}', (x, y, .2), (.1, DEPTH, .4))
            f = x0 + (0 if side == 1 else length) + out * .07
            racks.quad([(f, y - out * .4, 1.8), (f, y + out * .4, 1.8), (f, y + out * .4, 2.6), (f, y - out * .4, 2.6)], f'sign_{r}{side}')
        for i in range(bays):
            for j in (-1, 1):
                x = x0 + (i + .5) * BAY + j * .64
                for level, z in enumerate((0, *(q + .06 for q in LEVELS))):
                    if level and rnd.random() < .22:
                        continue   # empty place on an upper level
                    pallet(goods, x, y, z)
                    empty = level == 0 and rnd.random() < .05
                    if not empty:
                        load(goods, x, y, z + .15, 1.5, detailed=level < 2)

    b = building
    X, Y, H = HALF_X, HALF_Y, WALL_HEIGHT
    b.quad([(-X, -Y, 0), (X, -Y, 0), (X, Y, 0), (-X, Y, 0)], 'floor')
    for name, x, y, sx, sy, p, q in (('n', 0, Y + .1, 2 * X + .4, .2, (X, Y), (-X, Y)), ('s', 0, -Y - .1, 2 * X + .4, .2, (-X, -Y), (X, -Y)),
                                     ('e', X + .1, 0, .2, 2 * Y, (X, -Y), (X, Y)), ('w', -X - .1, 0, .2, 2 * Y, (-X, Y), (-X, -Y))):
        block(f'wall_{name}', (x, y, H / 2), (sx, sy, H))
        n = int(math.dist(p, q) / 5)
        p, step = np.array(p, float), (np.array(q, float) - p) / n
        for i in range(n):
            u, v = p + step * i, p + step * (i + 1)
            b.quad([(*v, 0), (*u, 0), (*u, H), (*v, H)], 'panel')
    k = 0
    for x in (-22, -14, -6, 2, 10, 18, 26):
        for y, d in ((Y - .02, -1), (-Y + .02, 1)):
            if y > 0 and x < -22.5:
                continue
            k += 1
            b.quad([(x + d * .8, y, 2.4), (x - d * .8, y, 2.4), (x - d * .8, y, 3.6), (x + d * .8, y, 3.6)], f'wall_{k}')
    for k, y in ((15, 4.0), (16, -14.0)):
        b.quad([(X - .02, y + .8, 2.4), (X - .02, y - .8, 2.4), (X - .02, y - .8, 3.6), (X - .02, y + .8, 3.6)], f'wall_{k}')
    for i, y in enumerate(DOCKS):      # sectional doors with windows, bumpers and signal lamps
        b.box((-X + .03, y, 1.8), (.06, 3.0, 3.6), 'white')
        for z in np.arange(.6, 3.6, .6):
            b.box((-X + .065, y, z), (.02, 2.95, .03), 'steel')
        for j in (-.9, 0, .9):
            b.box((-X + .07, y + j, 2.1), (.02, .6, .3), 'glass')
        for j in (-1, 1):
            b.box((-X + .12, y + j * 1.62, 1.8), (.24, .2, 3.6), 'dark')
            b.box((-X + .2, y + j * 1.62, .45), (.12, .24, .9), 'hazard')
        b.box((-X + .08, y + 2.0, 1.7), (.14, .2, .4), 'lime' if i % 2 else 'red')
        b.quad([(-X + .02, y - 1.2, 3.8), (-X + .02, y + 1.2, 3.8), (-X + .02, y + 1.2, 4.4), (-X + .02, y - 1.2, 4.4)], f'sign_dock{i + 1}')
    b.quad([(-23.2, -Y + .02, 2), (-27.2, -Y + .02, 2), (-27.2, -Y + .02, 3), (-23.2, -Y + .02, 3)], 'sign_charging')
    b.quad([(X - .02, 1.5, 2), (X - .02, -1.5, 2), (X - .02, -1.5, 2.75), (X - .02, 1.5, 2.75)], 'sign_packing')
    b.quad([(X - .02, 2.0, 4.2), (X - .02, -2.0, 4.2), (X - .02, -2.0, 6.4), (X - .02, 2.0, 6.4)], 'screen')

    for x in range(-25, 30, 10):       # open roof structure with LED lines, very thin
        for z in (9.3, 9.9):
            roof.box((x, 0, z), (.08, 2 * Y, .08), 'white')
        for y in np.arange(-Y + 1, Y, 2):
            roof.box((x, y, 9.6), (.05, .05, .6), 'white')
    for y in (17.4, 11.7, 6.6, 1.4, -3.8, -9.0, -16.0):
        for x in range(-24, 30, 8):
            roof.box((x, y, 9.1), (5.0, .14, .06), 'led')

    m = machines
    for name, (x, y, a, c, h) in OBJECTS.items():
        kind = name.rsplit('_', 1)[0] if name[-1].isdigit() else name
        if name.startswith('pod_'):
            kind = 'pod'
        if kind != 'robot_cell':
            block(name, (x, y, h / 2), (a, c, h))
        if kind == 'office':           # two floors, glass front
            m.box((x, y, h / 2), (a, c, h), 'white')
            m.box((x, y, .2), (a + .03, c + .03, .4), 'teal')
            for z in (1.7, 4.8):
                m.box((x, y, z), (a + .04, c - .5, 1.7), 'glass')
                m.box((x, y, z), (a - .5, c + .04, 1.7), 'glass')
                for t in np.arange(-a / 2 + .6, a / 2, 1.15):
                    m.box((x + t, y, z), (.07, c + .08, 1.75), 'dark')
            m.box((x, y, 3.2), (a + .1, c + .1, .25), 'teal')
            f = y - c / 2 - .07
            m.quad([(x - 1.6, f, 2.75), (x + 1.6, f, 2.75), (x + 1.6, f, 3.5), (x - 1.6, f, 3.5)], 'sign_office')
        elif kind == 'cube':
            m.box((x, y, h / 2), (a - .04, c - .04, h - .02), 'steel')
            for i in range(2):
                for j, yy in ((-1, y - c / 2), (1, y + c / 2)):
                    p, q = x - j * -a / 2 + j * -i * a / 2, x - j * -a / 2 + j * -(i + 1) * a / 2
                    m.quad([(p, yy, 0), (q, yy, 0), (q, yy, h), (p, yy, h)], f'cube{(i + j) % 3}')
                for j, xx in ((-1, x - a / 2), (1, x + a / 2)):
                    p, q = y + j * -c / 2 + j * i * c / 2, y + j * -c / 2 + j * (i + 1) * c / 2
                    m.quad([(xx, p, 0), (xx, q, 0), (xx, q, h), (xx, p, h)], f'cube{(i - j) % 3}')
            for i in range(9):         # robots on top
                rx, ry = x - 4.8 + rnd.randrange(17) * .6, y - 3.8 + rnd.randrange(16) * .5
                m.box((rx, ry, h + .25), (.7, .5, .5), 'red')
                m.box((rx, ry, h + .52), (.5, .36, .04), 'dark')
            for i in (-4.2, 4.2):      # ports beside the feed conveyors
                m.box((x + i, y - c / 2 - .02, .9), (1.3, .3, 1.8), 'dark')
                m.box((x + i, y - c / 2 - .18, 1.2), (.9, .02, .5), 'lime')
            f = y - c / 2 - .05
            m.quad([(x - 2.4, f, 3.7), (x + 2.4, f, 3.7), (x + 2.4, f, 4.9), (x - 2.4, f, 4.9)], 'sign_cube')
        elif kind.startswith('conveyor'):   # closed sides, rollers on top
            m.box((x, y, h / 2 - .06), (a, c, h - .12), 'white')
            m.box((x, y, .1), (a + .01, c + .01, .2), 'dark')
            m.box((x, y, h - .2), (a + .015, c + .015, .06), 'teal')
            long_x = a > c
            for t in np.arange(-max(a, c) / 2 + .08, max(a, c) / 2, .16):
                m.cylinder((x + t, y, h - .035) if long_x else (x, y + t, h - .035), .035, min(a, c) - .08, 'steel', axis='y' if long_x else 'x', sides=6)
            for t in np.arange(-max(a, c) / 2 + .6, max(a, c) / 2 - .4, 1.7):
                goods.box((x + t, y, h + .16) if long_x else (x, y + t, h + .16), (.6, .4, .3) if long_x else (.4, .6, .3), rnd.choice(('drum', 'red', 'carton1', 'carton3')))
        elif kind == 'table':          # packing station with cabinet and screen
            m.box((x, y, h / 2 - .02), (a - .08, c - .08, h - .04), 'white')
            m.box((x, y, h - .02), (a, c, .04), 'wood')
            m.box((x + .6, y + .3, h + .35), (.05, .05, .7), 'dark')
            m.box((x + .6, y + .27, h + .6), (.5, .04, .3), 'screen')
            goods.box((x + .1, y + .15, h + .15), (.4, .4, .3), f'carton{rnd.randrange(5)}')
            block(f'{name}_carton', (x + .1, y + .15, h + .15), (.4, .4, .3))
        elif kind == 'robot_cell':
            for i, (cx, cy, sx, sy) in enumerate(((x, y - c / 2, a, .06), (x, y + c / 2, a, .06), (x - a / 2, y, .06, c), (x + a / 2, y, .06, c))):
                block(f'fence_{i}', (cx, cy, h / 2), (sx, sy, h))
                m.box((cx, cy, .3), (sx, sy, .6), 'guard')
                for z in (1.25, h - .03):
                    m.box((cx, cy, z), (sx, sy, .05), 'dark')
                n = int(max(sx, sy) / .15)
                for t in range(n + 1):
                    d = -max(sx, sy) / 2 + t * max(sx, sy) / n
                    m.box((cx + d, cy, 1.3) if sx > sy else (cx, cy + d, 1.3), (.02, .02, 1.4) if t % 10 else (.07, .07, 1.5), 'dark')
            m.quad([(x + 1.2, y + c / 2 + .04, 1.0), (x - 1.2, y + c / 2 + .04, 1.0), (x - 1.2, y + c / 2 + .04, 1.6), (x + 1.2, y + c / 2 + .04, 1.6)], 'sign_cell')
            m.cylinder((x, y, .3), .4, .6, 'dark')         # palletising arm
            m.cylinder((x, y, .75), .32, .3, 'beam')
            m.box((x + .15, y, 1.5), (.3, .3, 1.5), 'beam', pitch=.2)
            m.cylinder((x + .32, y, 2.25), .22, .4, 'dark', axis='y')
            m.box((x + 1.0, y, 2.35), (1.5, .24, .24), 'beam', pitch=.15)
            m.box((x + 1.72, y, 1.95), (.14, .14, .6), 'dark')
            m.box((x + 1.72, y, 1.62), (.5, .5, .08), 'steel')
            for t, s in ((-1.9, 1.0), (1.72, 1.2)):
                pallet(goods, x + t, y, 0)
                goods.box((x + t, y, .15 + s / 2), (1.15, .95, s), f'stack{int(s * 2)}')
        elif kind == 'pillar':
            b.box((x, y, h / 2), (a, c, h), 'white')
            b.box((x, y, .75), (a + .02, c + .02, 1.5), 'hazard')
        elif kind == 'charger':
            m.box((x, y, h / 2), (a, c, h), 'white')
            m.box((x, y + c / 2, .25), (a * .7, .04, .16), 'dark')
            m.box((x, y + c / 2, .95), (.34, .02, .16), 'lime')
        elif kind == 'wrapper':
            m.box((x, y, h / 2), (a, c, h), 'wrap')
            m.box((x, y, .1), (a + .02, c + .02, .2), 'dark')
            m.box((x - a / 2, y - c / 2, h / 2), (.2, .2, h + .1), 'beam')
        elif kind == 'shelf_unit':
            for z in (.12, .72, 1.25, 1.75, 2.2):
                m.box((x, y, z - .02), (a, c, .04), 'teal')
            for i in (-1, 1):
                for j in (-1, 1):
                    m.box((x + i * (a / 2 - .03), y + j * (c / 2 - .03), h / 2), (.05, .05, h), 'dark')
            for z, t in ((.12, .5), (.72, .36), (1.25, .3), (1.75, .28)):
                for i in range(4):
                    goods.box((x - .56 + i * .373, y, z + t / 2), (.34, c - .1, t), rnd.choice(('red', 'drum', 'guard', 'bin')))
        elif kind == 'pod':            # fabric shelf with coloured bins on four sides
            m.box((x, y, .27), (a, c, .06), 'guard')
            for i in (-1, 1):
                for j in (-1, 1):
                    m.box((x + i * (a / 2 - .04), y + j * (c / 2 - .04), .12), (.06, .06, .24), 'dark')
            for i in range(5):
                m.box((x, y, .47 + i * .38), (a - .06, c - .06, .33), rnd.choice(('white', 'drum', 'carton0', 'carton3', 'teal', 'violet', 'lime')))
                m.box((x, y, .65 + i * .38), (a, c, .04), 'dark')
        elif kind == 'bin':
            m.box((x, y, h / 2), (a, c, h), 'bin')
            m.box((x, y, h), (a + .04, c + .04, .06), 'dark')
        elif kind == 'empty_pallets':
            for i in range(round(h / .15)):
                pallet(goods, x + rnd.uniform(-.02, .02), y, i * .15)
        elif kind == 'dock_pallet':
            for q in (-1, 0, 1):
                goods.box((x + q * .45, y, .05), (.1, c, .1), 'wood_dark')
            goods.box((x, y, .125), (a, c, .05), 'wood')
            t = rnd.randrange(5)
            for i in range(round((h - .15) / .4)):
                for j in (-1, 0, 1):
                    for q in (-1, 1):
                        goods.box((x + q * .25, y + j * .4, .35 + i * .4), (.49, .39, .395), f'carton{t}')
        else:
            raise ValueError(f'no model for {name}')
    for q in (racks, goods, building, machines, roof):
        q.write()
    return solid


def forklift(m, color):
    """x forward, forks in front, origin in the middle of 3.6 m"""
    m.box((-.75, 0, .55), (1.9, 1.1, .5), color)
    m.box((-1.5, 0, .75), (.55, 1.14, .85), 'dark')           # counterweight
    m.box((-1.79, 0, .75), (.02, .9, .3), 'hazard')
    m.box((-1.05, 0, .93), (.5, .6, .28), 'dark')             # seat
    m.box((-1.3, 0, 1.2), (.12, .55, .5), 'dark')
    m.box((-.1, 0, .95), (.3, .9, .4), color)
    m.box((-.32, 0, 1.25), (.05, .32, .32), 'rubber', pitch=.5)
    for x in (-1.45, .0):
        for y in (-.5, .5):
            m.box((x, y, 1.45), (.07, .07, 1.2), 'dark')
    m.box((-.72, 0, 2.06), (1.6, 1.1, .07), 'dark')
    m.cylinder((-1.2, .4, 2.12), .06, .08, 'lamp')
    for y in (-.33, .33):
        m.box((.33, y, 1.1), (.12, .09, 2.0), 'steel')         # mast
        m.box((1.2, y * .75, .1), (1.2, .12, .04), 'dark')     # forks
    for z in (.5, 1.2, 1.9):
        m.box((.33, 0, z), (.08, .6, .07), 'steel')
    m.box((.5, 0, .45), (.05, 1.0, .5), 'dark')
    for x, r in ((-1.25, .24), (.05, .3)):
        for y in (-.51, .51):
            m.cylinder((x, y, r), r, .18, 'rubber', axis='y')
            m.cylinder((x, y * 1.02, r), r * .5, .18, 'white', axis='y')
    pallet(m, 1.2, 0, .12)
    for i in (-1, 1):
        for j in (-1, 1):
            for k in range(2):
                m.box((1.2 + i * .3, j * .22, .47 + k * .4), (.59, .43, .395), 'carton3' if (i + j + k) % 3 else 'carton1')


def transport_amr(m, color):
    """low teal platform with rounded ends, carrying a shelf"""
    m.box((0, 0, .17), (.62, .65, .2), color)
    for x in (-.31, .31):
        m.cylinder((x, 0, .17), .165, .2, color)
        m.box((x * 1.02, 0, .17), (.32, .5, .2), color)
    m.box((0, 0, .285), (.7, .5, .03), 'dark')
    m.box((.475, 0, .19), (.01, .4, .05), 'lime')
    for y in (-.28, .28):
        m.cylinder((0, y, .09), .09, .06, 'rubber', axis='y')
    for x in (-.46, .46):
        for y in (-.36, .36):
            m.box((x, y, .8), (.04, .04, 1.56), 'steel')
            m.cylinder((x, y, .04), .04, .03, 'rubber', axis='y', sides=10)
    for z in (.34, .8, 1.25, 1.56):
        m.box((0, 0, z), (.98, .78, .03), 'steel')
    for z in (.34, .8, 1.25):
        for i in range(3):
            m.box((-.3 + .3 * i, .0, z + .135), (.26, .6, .24), ('violet', 'lime', 'carton2')[(i + int(z * 3)) % 3])


def tugger(m, color):
    """slim violet tractor with an upright mast"""
    m.box((.05, 0, .32), (1.2, .7, .36), 'violet')
    m.box((.68, 0, .24), (.12, .78, .2), 'rubber')
    m.box((-.35, 0, .54), (.6, .6, .08), 'dark')
    m.box((.3, 0, .8), (.22, .5, .64), 'white')
    m.box((.42, 0, .95), (.02, .36, .16), 'glass')
    m.cylinder((.3, 0, 1.16), .07, .08, 'lamp')
    m.box((-.68, 0, .3), (.14, .12, .1), 'steel')
    for x in (-.4, .45):
        for y in (-.35, .35):
            m.cylinder((x, y, .15), .15, .1, 'rubber', axis='y')


def tugger_cart(m, color):
    """low cart with a tow bar"""
    m.box((0, 0, .28), (1.5, .8, .08), 'lime')
    m.box((.95, 0, .28), (.45, .06, .06), 'steel')            # tow bar
    for x in (-.72, .72):
        for y in (-.37, .37):
            m.box((x, y, .72), (.04, .04, .8), 'dark')
    for z in (.7, 1.1):
        for y in (-.37, .37):
            m.box((0, y, z), (1.44, .03, .04), 'dark')
    for x in (-.5, .5):
        for y in (-.34, .34):
            m.cylinder((x, y, .12), .12, .07, 'rubber', axis='y')
    for i in range(3):
        m.box((-.45 + .45 * i, .1, .47), (.4, .5, .3), f'carton{i + 1}')


def vehicles():
    # name: mass, collision boxes (centre, size)
    bodies = {
        'forklift': (3800, [((-.6, 0, 1.08), (2.3, 1.2, 2.0)), ((1.2, 0, .6), (1.2, 1.0, 1.0))]),
        'transport_amr': (180, [((0, 0, .82), (1.0, .8, 1.52))]),
        'tugger': (420, [((0, 0, .32), (1.5, .8, .5)), ((.3, 0, .85), (.24, .5, .7))]),
        'tugger_cart': (200, [((0, 0, .6), (1.5, .8, 1.04))]),
    }
    fleet = {n: (c['model'], c['color']) for n, c in VEHICLES.items()}
    fleet.update({n + '_cart': ('tugger_cart', 'lime') for n, c in VEHICLES.items() if 'trailer' in c})
    draw = {'forklift': forklift, 'transport_amr': transport_amr, 'tugger': tugger, 'tugger_cart': tugger_cart}
    for name, (model, color) in fleet.items():
        mesh = Mesh(name)
        draw[model](mesh, color)
        mesh.write()
        mass, boxes = bodies[model]
        lx, ly, lz = (max(abs(c[i]) + s[i] / 2 for c, s in boxes) * 2 for i in range(3))
        inertia = [mass / 12 * (p * p + q * q) for p, q in ((ly, lz), (lx, lz), (lx, ly))]
        hit = ''.join(f'''
      <collision name="c{i}"><pose>{c[0]} {c[1]} {c[2]} 0 0 0</pose><geometry><box><size>{s[0]} {s[1]} {s[2]}</size></box></geometry></collision>'''
                      for i, (c, s) in enumerate(boxes))
        with open(os.path.join(PKG, 'models', name + '.sdf'), 'w') as f:
            f.write(f'''<?xml version="1.0"?>
<!-- Made by generate_warehouse.py. Moved by traffic_node.py; it hovers a little, so gravity is off. -->
<sdf version="1.8">
  <model name="{name}">
    <link name="body">
      <gravity>false</gravity>
      <inertial><pose>0 0 {lz / 4:.2f} 0 0 0</pose><mass>{mass}</mass><inertia><ixx>{inertia[0]:.2f}</ixx><iyy>{inertia[1]:.2f}</iyy><izz>{inertia[2]:.2f}</izz></inertia></inertial>
      <visual name="v"><geometry><mesh><uri>model://rbi_bot_warehouse/meshes/{name}.obj</uri></mesh></geometry></visual>{hit}
    </link>
    <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl">
      <topic>/traffic/{name}/cmd_vel</topic>
    </plugin>
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <odom_frame>world</odom_frame><robot_base_frame>{name}</robot_base_frame>
      <odom_topic>/traffic/{name}/pose</odom_topic><tf_topic>/traffic/{name}/tf</tf_topic><odom_publish_frequency>20</odom_publish_frequency>
    </plugin>
  </model>
</sdf>
''')


def world(solid):
    parts = [f'''
        <collision name="{n}"><pose>{c[0]:.3f} {c[1]:.3f} {c[2]:.3f} 0 0 0</pose><geometry><box><size>{s[0]:.3f} {s[1]:.3f} {s[2]:.3f}</size></box></geometry></collision>'''
             for n, c, s in solid]
    visuals = ''.join(f'''
        <visual name="{m}"><geometry><mesh><uri>model://rbi_bot_warehouse/meshes/{m}.obj</uri></mesh></geometry></visual>'''
                      for m in ('building', 'racks', 'goods', 'machines'))
    visuals += '''
        <visual name="roof"><cast_shadows>false</cast_shadows><geometry><mesh><uri>model://rbi_bot_warehouse/meshes/roof.obj</uri></mesh></geometry></visual>'''
    small = ''
    for i, (x, rgb) in enumerate(((17.8, '.8 .1 .1'), (18.05, '.1 .5 .2'), (18.3, '.1 .3 .8'))):   # for the gripper
        small += f'''
    <model name="small_box_{i + 1}">
      <pose>{x} 0.12 0.81 0 0 0</pose>
      <link name="link">
        <inertial><mass>0.2</mass><inertia><ixx>0.00025</ixx><iyy>0.00025</iyy><izz>0.00012</izz></inertia></inertial>
        <collision name="c"><geometry><box><size>0.06 0.06 0.11</size></box></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
        <visual name="v"><geometry><box><size>0.06 0.06 0.11</size></box></geometry><material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse></material></visual>
      </link>
    </model>'''
    with open(os.path.join(PKG, 'worlds', 'warehouse.sdf'), 'w') as f:
        f.write(f'''<?xml version="1.0"?>
<!-- Made by generate_warehouse.py; do not edit. The roof is open, so the Gazebo window can look inside. -->
<sdf version="1.8">
  <world name="warehouse">
    <physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <scene><ambient>0.65 0.65 0.65 1</ambient><background>0.70 0.74 0.78 1</background><shadows>true</shadows></scene>
    <light type="directional" name="sun">
      <pose>0 0 12 0 0 0</pose><diffuse>0.75 0.75 0.72 1</diffuse><specular>0.1 0.1 0.1 1</specular>
      <direction>-0.25 0.35 -0.9</direction><cast_shadows>true</cast_shadows>
    </light>
    <model name="floor">
      <static>true</static>
      <link name="link"><collision name="floor"><geometry><plane><normal>0 0 1</normal><size>80 60</size></plane></geometry></collision></link>
    </model>
    <model name="building">
      <static>true</static>
      <link name="link">{visuals}{''.join(parts)}
      </link>
    </model>{small}
  </world>
</sdf>
''')


if __name__ == '__main__':
    for folder in ('meshes', 'models', 'worlds'):
        os.makedirs(os.path.join(PKG, folder), exist_ok=True)
        for old in os.scandir(os.path.join(PKG, folder)):   # generated files only
            if old.name.endswith(('.obj', '.mtl', '.png', '.sdf')):
                os.remove(old.path)
    textures()
    solids = warehouse()
    vehicles()
    world(solids)
    print(f'{len(solids)} solid shapes, meshes {sum(e.stat().st_size for e in os.scandir(MESHES)) / 1e6:.1f} MB')
