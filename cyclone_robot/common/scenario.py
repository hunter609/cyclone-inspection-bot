"""Description du quartier (config/scenario.yaml) et obstacles qui en découlent.

Boîtes : [x_min, x_max, y_min, y_max, hauteur], en mètres, repère monde = repère carte.
"""
from pathlib import Path

import yaml

from .paths import SOURCE

WALL_THICKNESS = 0.1
WALL_HEIGHT = 0.6


def load(root=None):
    return yaml.safe_load((Path(root or SOURCE) / 'config/scenario.yaml').read_text())


def walls(sc):
    """Murs d'enceinte, juste à l'extérieur des limites du quartier."""
    x0, x1, y0, y1 = sc['bounds']
    t, h = WALL_THICKNESS, WALL_HEIGHT
    return {'mur_ouest': [x0 - t, x0, y0, y1, h], 'mur_est': [x1, x1 + t, y0, y1, h],
            'mur_sud': [x0, x1, y0 - t, y0, h], 'mur_nord': [x0, x1, y1, y1 + t, h]}


def obstacles(sc, damaged=True):
    """Toutes les boîtes solides : bâtiments, murs et, après le cyclone, dégâts."""
    rects = [*sc['buildings'].values(), *walls(sc).values()]
    if damaged:
        rects += sc['damage'].values()
    return [list(r) for r in rects]


def in_rect(x, y, r):
    return r[0] < x < r[1] and r[2] < y < r[3]
