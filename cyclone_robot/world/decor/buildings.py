"""Maisons (murs enduits, toit en tôle, fenêtres, volets, porte), piliers et auvents."""
import math

import numpy as np

from .roofs import roof_meshes
from .rules import LIDAR_Z
from .sdf import box, mat, mesh, obstacle_box
from .textures import PALETTE

WINDOW_Z_MIN = LIDAR_Z + 0.3     # bas des fenêtres bien au-dessus du plan du LiDAR
WINDOW_SPACING = 0.48            # m


def house(d, link, name, r, after, rng, collide=True, door=True, damaged_roof=False, color=None):
    """Maison posée sur la boîte r ; d est le District (textures, dossier des maillages)."""
    x0, x1, y0, y1, h = r
    color = color or list(PALETTE)[rng.integers(len(PALETTE))]
    wall_tex = d.T[f'enduit_{color}_sale' if after else f'enduit_{color}']
    obstacle_box(link, r, mat(wall_tex, rough=0.9), collide)
    _roof(d, link, name, r, after, rng, wall_tex, damaged_roof)
    _openings(d, link, r, after, rng, door)


def _roof(d, link, name, r, after, rng, wall_tex, damaged):
    x0, x1, y0, y1, h = r
    cx, cy, sx, sy = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0
    along_x = sx >= sy                       # faîtage selon le grand côté
    L, W = (sx, sy) if along_x else (sy, sx)
    color = ['tole_rouge', 'tole_grise', 'tole_bleue'][rng.integers(3)]
    tex = d.T['tole_rouillee' if after and rng.random() < 0.5 else color]
    gap = (-0.2 * L, 0.35 * L) if damaged else None
    roof, gable, ridge = roof_meshes(d.root / 'meshes', name, L, W, gap=gap)
    yaw = 0 if along_x else math.pi / 2
    link.visual(mesh(roof), (cx, cy, h, 0, 0, yaw), mat(tex, rough=0.45, metal=0.6))
    link.visual(mesh(gable), (cx, cy, h, 0, 0, yaw), mat(wall_tex, rough=0.9))
    if not damaged:
        return
    # intérieur sombre vu par le trou du toit, puis charpente apparente
    link.visual(box(sx - 0.02, sy - 0.02, 0.004), (cx, cy, h + 0.003, 0, 0, 0),
                mat(color=(0.10, 0.08, 0.07), rough=1.0))
    # (le pan arraché est le pan +y local, soit -x dans le monde quand le faîtage suit y)
    pitch = math.atan2(ridge, W / 2)
    length = W / 2 / math.cos(pitch)
    for k in np.linspace(gap[0], gap[1], 5):
        if along_x:
            link.visual(box(0.02, length, 0.02), (cx + k, cy + W / 4, h + ridge / 2, -pitch, 0, 0),
                        mat(d.T['bois'], rough=0.8))
        else:
            link.visual(box(length, 0.02, 0.02), (cx - W / 4, cy + k, h + ridge / 2, 0, -pitch, 0),
                        mat(d.T['bois'], rough=0.8))


def _openings(d, link, r, after, rng, door):
    """Fenêtres (cadre, vitre parfois brisée, volets parfois arrachés) et porte côté rue."""
    x0, x1, y0, y1, h = r
    cx, cy, sx, sy = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0
    # face : (longueur, point sur la face, tangente, normale sortante)
    faces = {'S': (sx, (cx, y0), (1, 0), (0, -1)), 'N': (sx, (cx, y1), (1, 0), (0, 1)),
             'W': (sy, (x0, cy), (0, 1), (-1, 0)), 'E': (sy, (x1, cy), (0, 1), (1, 0))}
    door_face = ('S' if cy > 0 else 'N') if door else None
    win_z = max(WINDOW_Z_MIN, 0.55 * h)
    glass = mat(color=(0.12, 0.16, 0.20), rough=0.08, metal=0.2, spec=0.6)
    broken = mat(color=(0.03, 0.03, 0.035), rough=0.9)
    frame = mat(color=(0.86, 0.85, 0.80), rough=0.6)
    shutter = mat(d.T['bois_vert'] if rng.random() < 0.6 else d.T['bois'], rough=0.8)

    def place(face, off, z, w, ht, depth, protrude, material, tilt=0.0):
        _, (px, py), (tx, ty), (nx, ny) = faces[face]
        c = protrude - depth / 2
        size = (w, depth, ht) if tx else (depth, w, ht)
        rot = (0, tilt, 0) if tx else (tilt, 0, 0)
        link.visual(box(*size), (px + tx * off + nx * c, py + ty * off + ny * c, z, *rot), material)

    for face, (length, *_) in faces.items():
        if length < 0.8:
            continue
        n = max(1, int((length - 0.25) / WINDOW_SPACING))
        offs = [(i - (n - 1) / 2) * (length - 0.3) / n for i in range(n)]
        if face == door_face:
            offs = [o for o in offs if abs(o) > 0.3]
        for o in offs:
            place(face, o, win_z, 0.25, 0.30, 0.008, 0.005, frame)
            place(face, o, win_z, 0.20, 0.25, 0.010, 0.008, broken if after and rng.random() < 0.45 else glass)
            for side in (-1, 1):
                if after and rng.random() < 0.3:
                    continue                     # volet arraché
                tilt = rng.uniform(0.3, 0.7) * side if after and rng.random() < 0.3 else 0.0
                place(face, o + side * 0.18, win_z - (0.03 if tilt else 0.0), 0.10, 0.28, 0.008, 0.009,
                      shutter, tilt)
    if door_face:
        hd = min(0.5, 0.62 * h)
        # le cadre dépasse moins que la porte : pas de scintillement entre les deux surfaces
        place(door_face, 0, hd / 2, 0.26, hd + 0.02, 0.006, 0.002, frame)
        place(door_face, 0, hd / 2, 0.22, hd, 0.006, 0.004, mat(d.T['bois'], rough=0.7))
        _, (px, py), (tx, _), (nx, ny) = faces[door_face]
        link.visual(box(0.34, 0.12, 0.03) if tx else box(0.12, 0.34, 0.03),
                    (px + nx * 0.06, py + ny * 0.06, 0.015, 0, 0, 0), mat(d.T['beton'], rough=0.9))


def post(d, link, r, kind):
    """Pilier en béton coiffé, ou auvent (poteau et petite toiture en tôle inclinée)."""
    x0, x1, y0, y1, h = r
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    obstacle_box(link, r, mat(d.T['beton'], rough=0.9))
    if kind == 'pilier':
        link.visual(box(x1 - x0 + 0.04, y1 - y0 + 0.04, 0.04), (cx, cy, h + 0.02, 0, 0, 0),
                    mat(d.T['beton'], rough=0.9))
    else:
        link.visual(box(x1 - x0 + 0.2, y1 - y0 + 0.2, 0.008), (cx, cy, h + 0.05, 0.2, 0, 0),
                    mat(d.T['tole_grise'], rough=0.45, metal=0.6))
