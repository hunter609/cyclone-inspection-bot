"""Cailloux, gravats, branches et tôles posés au sol (tous sous LOW_H, sans collision).

Ils s'accumulent au pied des murs et des débris, là où le robot ne passe pas (il garde
au moins 0,3 m de marge), et autour des nids-de-poule.
"""
import math

import numpy as np

from ...common.scenario import obstacles
from .rules import GROUND_Z, LOW_H
from .sdf import box, cylinder, ellipsoid, mat

STONES = [(0.40, 0.38, 0.36), (0.48, 0.46, 0.43), (0.28, 0.27, 0.26), (0.46, 0.34, 0.25),
          (0.38, 0.29, 0.21), (0.54, 0.52, 0.49)]          # gris, basalte, latérite (tons mats)
RUBBLE = [(1.0, 1.0, 1.0), (1.0, 0.72, 0.6), (0.85, 0.85, 0.85)]   # teintes appliquées à la texture


class Scatter:
    def __init__(self, d, link, after, rng):
        self.d, self.link, self.rng = d, link, rng
        self.sc = d.sc
        self.solid = obstacles(d.sc, damaged=False)
        self.damage = [list(r) for r in d.sc['damage'].values()] if after else []
        self.rects = self.solid + self.damage

    def free(self, x, y):
        bx0, bx1, by0, by1 = self.sc['bounds']
        if not (bx0 + 0.02 < x < bx1 - 0.02 and by0 + 0.02 < y < by1 - 0.02):
            return False
        return not any(r[0] - 0.005 <= x <= r[1] + 0.005 and r[2] - 0.005 <= y <= r[3] + 0.005 for r in self.rects)

    def stone(self, x, y, big=1.0):
        rng = self.rng
        a = rng.uniform(0.008, 0.026) * big
        b, c = a * rng.uniform(0.55, 0.95), a * rng.uniform(0.3, 0.55)     # galets aplatis
        assert c * 1.7 < LOW_H
        shade = (0.86, 0.97, 1.08)[rng.integers(3)]     # 3 nuances : regroupables en maillages
        color = tuple(v * shade for v in STONES[rng.integers(len(STONES))])
        self.link.visual(ellipsoid(a, b, c),          # à moitié enfoncés dans le sol
                         (x, y, GROUND_Z + c * 0.35, rng.uniform(-0.25, 0.25), rng.uniform(-0.25, 0.25), rng.uniform(0, 6.3)),
                         mat(color=color, rough=0.95, spec=0.03), shadows=False)

    def rubble(self, x, y):
        rng = self.rng
        a, b, c = rng.uniform(0.025, 0.07), rng.uniform(0.02, 0.05), rng.uniform(0.012, 0.035)
        assert c + max(a, b) * 0.3 < LOW_H
        self.link.visual(box(a, b, c), (x, y, GROUND_Z + c / 2, rng.uniform(-0.25, 0.25), rng.uniform(-0.25, 0.25),
                                        rng.uniform(0, 6.3)),
                         mat(self.d.T['gravats'], color=RUBBLE[rng.integers(len(RUBBLE))], rough=0.95, spec=0.03),
                         shadows=False)

    def mixed(self, x, y):
        (self.rubble if self.rng.random() < 0.55 else self.stone)(x, y)

    def along_edges(self, pool, n, band, put):
        """n objets au pied des rectangles de pool, à moins de band mètres de leur bord."""
        rng = self.rng
        perimeter = np.array([2 * ((r[1] - r[0]) + (r[3] - r[2])) for r in pool])
        placed = 0
        for _ in range(n * 6):
            if placed >= n:
                break
            r = pool[rng.choice(len(pool), p=perimeter / perimeter.sum())]
            side, dist = rng.integers(4), rng.uniform(0.005, band)
            if side == 0:
                x, y = rng.uniform(r[0], r[1]), r[2] - dist
            elif side == 1:
                x, y = rng.uniform(r[0], r[1]), r[3] + dist
            elif side == 2:
                x, y = r[0] - dist, rng.uniform(r[2], r[3])
            else:
                x, y = r[1] + dist, rng.uniform(r[2], r[3])
            if self.free(x, y):
                put(x, y)
                placed += 1

    def around_potholes(self):
        for x, y, r, _ in self.sc['decor']['nids_de_poule']:      # cailloux éjectés des trous
            for _ in range(9):
                a, dist = self.rng.uniform(0, 6.3), r * self.rng.uniform(1.05, 1.6)
                px, py = x + dist * math.cos(a), y + dist * math.sin(a)
                if self.free(px, py):
                    self.stone(px, py, big=1.3)

    def twigs(self, n=16):
        rng, pool = self.rng, self.damage + self.solid
        for _ in range(n):
            r = pool[rng.integers(len(pool))]
            x, y = rng.uniform(r[0] - 0.12, r[1] + 0.12), rng.uniform(r[2] - 0.12, r[3] + 0.12)
            if self.free(x, y):
                rad = rng.uniform(0.006, 0.014)
                self.link.visual(cylinder(rad, rng.uniform(0.15, 0.4)),
                                 (x, y, GROUND_Z + rad, 0, math.pi / 2, rng.uniform(0, 6.3)),
                                 mat(self.d.T['ecorce'], rough=0.95), shadows=False)

    def torn_sheets(self):
        """Tôles arrachées tombées au pied des maisons au toit endommagé (côté du pan arraché)."""
        for name in self.sc['decor'].get('toits_arraches', []):
            b = self.sc['buildings'][name]
            for _ in range(2):
                x, y = self.rng.uniform(b[0] + 0.2, b[1] - 0.2), b[3] + 0.13
                if self.free(x, y):
                    self.link.visual(box(0.3, 0.2, 0.005),
                                     (x, y, GROUND_Z + 0.012, self.rng.uniform(-0.1, 0.1),
                                      self.rng.uniform(-0.1, 0.1), self.rng.uniform(0, 6.3)),
                                     mat(self.d.T['tole_rouillee'], rough=0.5, metal=0.6))


def gravel(d, link, after, rng):
    s = Scatter(d, link, after, rng)
    s.along_edges(s.solid, 220 if after else 80, 0.14, s.stone)
    if after:
        s.along_edges(s.damage, 160, 0.22, s.mixed)
        s.along_edges(s.solid, 60, 0.12, s.rubble)
        s.around_potholes()
        s.twigs()
        s.torn_sheets()
