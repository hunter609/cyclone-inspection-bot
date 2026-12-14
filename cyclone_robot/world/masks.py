"""Masques Nav2 (zone interdite, zone lente) et carte vraie, rastérisés depuis scenario.yaml."""
import numpy as np
import yaml

from ..common.maps import write_pgm
from ..common.paths import SOURCE

RES = 0.05     # m par case
PAD = 0.3      # m autour du quartier


def grid_spec(sc):
    x0, x1, y0, y1 = sc['bounds']
    ox, oy = x0 - PAD, y0 - PAD
    return ox, oy, int(round((x1 + PAD - ox) / RES)), int(round((y1 + PAD - oy) / RES))


def raster(sc, rects):
    """Masque booléen [ligne=y croissant, colonne=x] des cases couvertes par les rectangles."""
    ox, oy, w, h = grid_spec(sc)
    xs = ox + (np.arange(w) + 0.5) * RES
    ys = oy + (np.arange(h) + 0.5) * RES
    m = np.zeros((h, w), bool)
    for r in rects:
        m |= np.outer((ys >= r[2]) & (ys <= r[3]), (xs >= r[0]) & (xs <= r[1]))
    return m


def save(sc, name, img, mode='trinary', root=SOURCE):
    ox, oy, _, _ = grid_spec(sc)
    write_pgm(root / f'maps/{name}.pgm', img)
    meta = {'image': f'{name}.pgm', 'mode': mode, 'resolution': RES,
            'origin': [round(ox, 3), round(oy, 3), 0.0], 'negate': 0,
            'occupied_thresh': 0.65, 'free_thresh': 0.196 if mode == 'trinary' else 0.0}
    (root / f'maps/{name}.yaml').write_text(yaml.safe_dump(meta, sort_keys=False))


def write_all(sc, solid, root=SOURCE):
    save(sc, 'verite_apres', np.where(raster(sc, solid), 0, 254), root=root)
    save(sc, 'keepout_mask', np.where(raster(sc, [sc['flood']]), 0, 254), root=root)
    # mode scale : valeur d'occupation = pourcentage de la vitesse maximale
    pct = sc['mud_speed_percent']
    save(sc, 'speed_mask', np.where(raster(sc, [sc['mud']]), round(255 * (1 - pct / 100)), 255),
         mode='scale', root=root)
