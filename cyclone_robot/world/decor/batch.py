"""Regroupement du décor en maillages : un fichier OBJ par modèle et par matériau.

Gazebo dessine chaque visuel séparément, et une sphère ou un ellipsoïde SDF y fait environ
2 000 triangles. Les ~1 400 cailloux, gravats, cadres et feuillages du quartier saturaient donc la
fenêtre Gazebo. Ici, les primitives de décor (boîte, ellipsoïde, sphère, cylindre) sont converties
en polyèdres légers (cailloux à 20 faces, feuillage à 80) et fusionnées : quelques dizaines de
visuels au lieu de 1 400, même aspect. Chaque primitive reste un objet `o` du fichier OBJ, ce qui
permet au test de vérifier la règle du LiDAR primitive par primitive.
"""
import math
import re

import numpy as np

from .rules import URI


def rotation(r, p, y):
    """Rotation SDF (roulis, tangage, lacet en axes fixes) : Rz · Ry · Rx."""
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def _icosphere(level):
    t = (1 + 5 ** 0.5) / 2
    v = [(-1, t, 0), (1, t, 0), (-1, -t, 0), (1, -t, 0), (0, -1, t), (0, 1, t), (0, -1, -t), (0, 1, -t),
         (t, 0, -1), (t, 0, 1), (-t, 0, -1), (-t, 0, 1)]
    v = [np.array(p, float) / np.linalg.norm(p) for p in v]
    faces = [(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4), (11, 10, 2),
             (10, 7, 6), (7, 1, 8), (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8), (3, 8, 9), (4, 9, 5),
             (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1)]
    for _ in range(level):
        cache, out = {}, []

        def mid(a, b):
            k = (min(a, b), max(a, b))
            if k not in cache:
                m = v[a] + v[b]
                v.append(m / np.linalg.norm(m))
                cache[k] = len(v) - 1
            return cache[k]
        for a, b, c in faces:
            ab, bc, ca = mid(a, b), mid(b, c), mid(c, a)
            out += [(a, ab, ca), (b, bc, ab), (c, ca, bc), (ab, bc, ca)]
        faces = out
    return np.array(v), faces


SPHERES = {0: _icosphere(0), 1: _icosphere(1)}


def _ellipsoid(a, b, c):
    unit, faces = SPHERES[1 if max(a, b, c) > 0.05 else 0]
    pts = unit * (a, b, c)
    normals = unit / (a, b, c)
    uv = np.stack([0.5 + np.arctan2(unit[:, 1], unit[:, 0]) / (2 * math.pi),
                   np.arccos(np.clip(unit[:, 2], -1, 1)) / math.pi], 1)
    return pts, normals, uv, faces


def _box(sx, sy, sz):
    pts, normals, uv, faces = [], [], [], []
    h = np.array([sx, sy, sz]) / 2
    for axis in range(3):
        for sign in (-1, 1):
            n = np.zeros(3)
            n[axis] = sign
            u, w = [i for i in range(3) if i != axis]
            base = len(pts)
            for du, dw in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                p = np.zeros(3)
                p[axis], p[u], p[w] = sign * h[axis], du * h[u], dw * h[w]
                pts.append(p)
                normals.append(n)
                uv.append(((du + 1) / 2, (dw + 1) / 2))
            faces += [(base, base + 1, base + 2), (base, base + 2, base + 3)]
    return np.array(pts), np.array(normals), np.array(uv), faces


def _cylinder(r, length, n=10):
    pts, normals, uv, faces = [], [], [], []
    for k in range(n + 1):
        a = 2 * math.pi * k / n
        for z in (-length / 2, length / 2):
            pts.append((r * math.cos(a), r * math.sin(a), z))
            normals.append((math.cos(a), math.sin(a), 0))
            uv.append((k / n, z / length + 0.5))
    for k in range(n):
        i = 2 * k
        faces += [(i, i + 2, i + 3), (i, i + 3, i + 1)]
    for z, s in ((-length / 2, -1), (length / 2, 1)):      # fonds
        centre = len(pts)
        pts.append((0, 0, z))
        normals.append((0, 0, s))
        uv.append((0.5, 0.5))
        ring = []
        for k in range(n):
            a = 2 * math.pi * k / n
            pts.append((r * math.cos(a), r * math.sin(a), z))
            normals.append((0, 0, s))
            uv.append((0.5 + 0.5 * math.cos(a), 0.5 + 0.5 * math.sin(a)))
            ring.append(len(pts) - 1)
        faces += [(centre, ring[k], ring[(k + 1) % n]) for k in range(n)]
    return np.array(pts, float), np.array(normals, float), np.array(uv, float), faces


def primitive(geom):
    """Sommets, normales, uv et faces (centrés) d'une géométrie SDF, ou None si non regroupable."""
    tag = re.match(r'<(\w+)>', geom).group(1)
    nums = [float(x) for x in re.findall(r'-?\d+\.?\d*(?:e-?\d+)?', geom)]
    if tag == 'box':
        return _box(*nums[:3])
    if tag == 'ellipsoid':
        return _ellipsoid(*nums[:3])
    if tag == 'sphere':
        return _ellipsoid(nums[0], nums[0], nums[0])
    if tag == 'cylinder':
        return _cylinder(nums[0], nums[1])
    return None


class MeshBatch:
    """Accumule des primitives placées, puis écrit un OBJ (un objet `o` par primitive)."""

    def __init__(self):
        self.v, self.vn, self.vt, self.lines = [], [], [], []

    def add(self, geom, pose):
        prim = primitive(geom)
        if prim is None:
            return False
        pts, normals, uv, faces = prim
        rot = rotation(*pose[3:])
        world = pts @ rot.T + np.array(pose[:3])
        wn = normals @ rot.T
        wn /= np.linalg.norm(wn, axis=1, keepdims=True)
        base = len(self.v)
        self.lines.append(f'o p{len(self.lines)}')
        for a, b, c in faces:          # faces orientées vers l'extérieur (primitives convexes centrées)
            if np.dot(np.cross(pts[b] - pts[a], pts[c] - pts[a]), pts[a] + pts[b] + pts[c]) < 0:
                b, c = c, b
            self.lines.append('f ' + ' '.join(f'{base + i + 1}/{base + i + 1}/{base + i + 1}' for i in (a, b, c)))
        self.v += [tuple(p) for p in world]
        self.vn += [tuple(n) for n in wn]
        self.vt += [tuple(t) for t in uv]
        return True

    def write(self, path):
        fmt = lambda tag, rows: [f'{tag} ' + ' '.join(f'{x:.4f}' for x in r) for r in rows]
        text = ['# décor regroupé, généré par cyclone_robot/world/decor/batch.py', 'mtllib quartier.mtl',
                'usemtl quartier', *fmt('v', self.v), *fmt('vn', self.vn), *fmt('vt', self.vt), *self.lines]
        path.write_text('\n'.join(text) + '\n')
        return f'{URI}/meshes/{path.name}'
