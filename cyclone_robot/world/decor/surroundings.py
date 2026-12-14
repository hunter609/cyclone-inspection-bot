"""Alentours, hors de l'enceinte (invisibles au LiDAR) : maisons voisines, cocotiers, buissons."""
import math

from .buildings import house
from .sdf import Link, box, cylinder, ellipsoid, mat, sphere

HOUSES = [(1.6, 6.4, 1.8, 1.2, 1.0), (5.6, 6.9, 2.0, 1.3, 1.2), (9.2, 6.3, 1.4, 1.1, 0.9),
          (2.4, -6.6, 1.9, 1.2, 1.1), (7.0, -6.5, 1.6, 1.3, 0.9), (12.3, 1.6, 1.2, 1.8, 1.0),
          (12.4, -2.4, 1.3, 1.6, 1.2), (-3.2, 2.2, 1.2, 1.7, 1.0), (-3.1, -2.1, 1.3, 1.5, 0.9)]
PALMS = [(-2.2, 4.6), (-2.0, -0.3), (-2.4, -4.4), (3.6, 5.9), (7.6, 5.7), (11.3, 4.2), (11.0, -0.4),
         (11.4, -4.6), (4.6, -5.8), (0.4, -5.9), (-0.6, 6.2), (10.4, 6.4), (9.6, -6.2), (13.4, 0.4)]


def surroundings(d, after, rng):
    link = Link('alentours')
    for k, (cx, cy, sx, sy, h) in enumerate(HOUSES):
        house(d, link, f'ext{k}', (cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2, h), after, rng,
              collide=False, damaged_roof=after and k % 3 == 0)
    for k, p in enumerate(PALMS):
        palm(d, link, p, rng, broken=after and k % 4 == 1, fallen=after and k % 7 == 3, after=after)
    bushes(d, link, rng)
    return link.sdf()


def palm(d, link, p, rng, broken, fallen, after):
    px, py = p
    trunk = mat(d.T['ecorce'], rough=0.95)
    ln = rng.uniform(1.6, 2.4) * (0.45 if broken else 1)
    lean, yaw = rng.uniform(0.05, 0.2), rng.uniform(0, 6.3)
    if fallen:
        link.visual(cylinder(0.07, ln), (px, py, 0.07, 0, math.pi / 2, yaw), trunk)
        return
    tx, ty = px + math.sin(lean) * ln * math.cos(yaw), py + math.sin(lean) * ln * math.sin(yaw)
    tz = math.cos(lean) * ln
    link.visual(cylinder(0.07, ln), ((px + tx) / 2, (py + ty) / 2, tz / 2,
                                     -math.sin(yaw) * lean, math.cos(yaw) * lean, 0), trunk)
    if broken:                     # tronc cassé net, sans palmes
        return
    fronds = [mat(d.T['palme'], rough=0.7, spec=0.15), mat(d.T['palme'], color=(0.85, 0.95, 0.75), rough=0.7),
              mat(d.T['palme'], color=(1.0, 0.8, 0.45), rough=0.9)]   # vertes, vertes, sèches
    n = 7 if after else 12         # le vent a arraché des palmes
    for j in range(n):
        fy = j * 2 * math.pi / n + rng.uniform(-0.2, 0.2)
        droop = rng.uniform(-0.15, 0.25) + (0.5 if after else 0)
        lf = rng.uniform(0.4, 0.55)
        m = fronds[2 if (after and j % 2) else j % 2]
        # palme en deux segments : la base monte un peu, la pointe retombe
        x, y, z = tx, ty, tz
        for seg_droop, width in ((droop, 0.16), (droop + rng.uniform(0.6, 1.0), 0.12)):
            dx, dy, dz = math.cos(fy) * math.cos(seg_droop), math.sin(fy) * math.cos(seg_droop), -math.sin(seg_droop)
            link.visual(box(lf, width, 0.008), (x + dx * lf / 2, y + dy * lf / 2, z + dz * lf / 2, 0, seg_droop, fy), m)
            x, y, z = x + dx * lf, y + dy * lf, z + dz * lf
    for j in range(4):  # noix de coco
        link.visual(sphere(0.05), (tx + 0.06 * math.cos(j * 1.6), ty + 0.06 * math.sin(j * 1.6), tz - 0.06, 0, 0, 0),
                    mat(color=(0.35, 0.28, 0.12), rough=0.8))


def bushes(d, link, rng, n=40):
    bx0, bx1, by0, by1 = d.sc['bounds']
    colors = [mat(d.T['feuillage'], rough=0.9, spec=0.02),
              mat(d.T['feuillage'], color=(0.8, 0.9, 0.65), rough=0.9, spec=0.02)]
    for _ in range(n):
        side = rng.integers(4)
        if side == 0:
            x, y = rng.uniform(bx0 - 2, bx1 + 2), rng.uniform(by1 + 0.4, by1 + 1.2)
        elif side == 1:
            x, y = rng.uniform(bx0 - 2, bx1 + 2), rng.uniform(by0 - 1.2, by0 - 0.4)
        elif side == 2:
            x, y = rng.uniform(bx0 - 1.2, bx0 - 0.4), rng.uniform(by0, by1)
        else:
            x, y = rng.uniform(bx1 + 0.4, bx1 + 1.2), rng.uniform(by0, by1)
        rs = rng.uniform(0.12, 0.3)
        link.visual(ellipsoid(rs, rs * 0.9, rs * 0.7), (x, y, rs * 0.4, 0, 0, 0), colors[rng.integers(2)])
