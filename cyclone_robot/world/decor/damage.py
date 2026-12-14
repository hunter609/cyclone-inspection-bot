"""Dégâts du cyclone : amas de gravats, mur effondré, tôles, route effondrée, arbre couché."""
import math

from .rules import HIGH_MIN, LIDAR_Z
from .sdf import box, cylinder, ellipsoid, mat, obstacle_box

SURFACE = {'mur_effondre': 'brique_sale', 'toles_nord': 'tole_rouillee', 'route_effondree': 'gravats'}


def damage(d, link, name, r, rng):
    if name == 'arbre_couche':
        fallen_tree(d, link, r, rng)
        return
    x0, x1, y0, y1, h = r
    cx, cy, sx, sy = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0
    tex = SURFACE.get(name, 'gravats')
    obstacle_box(link, r, mat(d.T[tex], rough=0.9, metal=0.5 if tex.startswith('tole') else 0.0))
    # amas au sommet : dans l'emprise, au-dessus du plan du LiDAR
    chunks = [mat(d.T['gravats'], rough=0.95), mat(d.T['brique_sale'], rough=0.9), mat(d.T['beton'], rough=0.9)]
    for _ in range(int(4 + 10 * sx * sy)):
        a, b, c = rng.uniform(0.04, min(0.16, sx * 0.6)), rng.uniform(0.04, min(0.16, sy * 0.6)), rng.uniform(0.03, 0.09)
        link.visual(box(a, b, c), (rng.uniform(x0 + a / 2, x1 - a / 2), rng.uniform(y0 + b / 2, y1 - b / 2),
                                   h + c / 2 - 0.01, rng.uniform(-0.4, 0.4), rng.uniform(-0.4, 0.4),
                                   rng.uniform(0, math.pi)), chunks[rng.integers(3)])
    if name in ('toles_nord', 'debris_ruelle', 'debris_csb'):
        for _ in range(3):   # tôles froissées posées en travers
            link.visual(box(min(0.4, sx), min(0.3, sy), 0.006),
                        (cx + rng.uniform(-0.05, 0.05), cy + rng.uniform(-0.05, 0.05), h + rng.uniform(0.04, 0.12),
                         rng.uniform(-0.5, 0.5), rng.uniform(-0.5, 0.5), rng.uniform(0, math.pi)),
                        mat(d.T['tole_rouillee'], rough=0.5, metal=0.6))
    if name in ('debris_rue_centrale', 'debris_csb', 'route_effondree'):
        for _ in range(2):   # planches dressées
            link.visual(box(0.35, 0.05, 0.012),
                        (cx + rng.uniform(-sx / 4, sx / 4), cy + rng.uniform(-sy / 4, sy / 4), h + 0.12,
                         rng.uniform(-0.3, 0.3), rng.uniform(-0.9, -0.4), rng.uniform(0, math.pi)),
                        mat(d.T['bois'], rough=0.8))
    if name == 'route_effondree':
        for _ in range(5):   # dalles de bitume soulevées
            link.visual(box(rng.uniform(0.2, 0.35), rng.uniform(0.2, 0.4), 0.05),
                        (cx + rng.uniform(-0.1, 0.1), rng.uniform(y0 + 0.2, y1 - 0.2), h + 0.06,
                         rng.uniform(-0.5, 0.5), rng.uniform(-0.5, 0.5), rng.uniform(0, 1)),
                        mat(color=(0.28, 0.28, 0.29), rough=0.9))


def fallen_tree(d, link, r, rng):
    """Tronc couché : dans le plan du LiDAR, sa largeur est exactement celle de la boîte."""
    x0, x1, y0, y1, h = r
    cx, cy, sx, sy = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0
    along_y = sy > sx
    width, length = (sx, sy) if along_y else (sy, sx)
    rot = (math.pi / 2, 0, 0) if along_y else (0, math.pi / 2, 0)
    link.collision(box(sx, sy, h), (cx, cy, h / 2, 0, 0, 0))
    link.visual(cylinder(width / 2, length), (cx, cy, LIDAR_Z, *rot), mat(d.T['ecorce'], rough=0.95), lidar=True)
    # motte racinaire à une extrémité (dans l'emprise)
    root = (cx, y1 - 0.03) if along_y else (x1 - 0.03, cy)
    link.visual(cylinder(min(h, width) / 2, 0.05), (*root, h / 2 + 0.02, *rot), mat(color=(0.36, 0.24, 0.14), rough=1.0))
    # houppier à l'autre extrémité : bas du feuillage au-dessus de HIGH_MIN
    leaves = [mat(d.T['feuillage'], color=(1.0, 1.0, 1.0), rough=0.9, spec=0.02),
              mat(d.T['feuillage'], color=(0.8, 0.85, 0.7), rough=0.9, spec=0.02)]
    crown = y0 if along_y else x0
    for k in range(22):           # petites touffes irrégulières plutôt que de grosses boules
        rs = rng.uniform(0.06, 0.13)
        z = HIGH_MIN + rs + rng.uniform(0, 0.2)
        off, along = rng.uniform(-0.3, 0.3), crown + rng.uniform(-0.15, 0.5)
        p = (cx + off, along, z) if along_y else (along, cy + off, z)
        link.visual(ellipsoid(rs, rs * rng.uniform(0.7, 1.0), rs * rng.uniform(0.6, 0.9)),
                    (*p, 0, 0, rng.uniform(0, 6.3)), leaves[k % 2])
    for _ in range(4):   # branches cassées au-dessus du tronc
        ln = rng.uniform(0.2, 0.4)
        p = ((cx + rng.uniform(-0.05, 0.05), rng.uniform(y0 + 0.3, y1 - 0.2), h + 0.05) if along_y
             else (rng.uniform(x0 + 0.3, x1 - 0.2), cy, h + 0.05))
        link.visual(cylinder(0.012, ln), (*p, rng.uniform(-0.8, 0.8), rng.uniform(-0.8, 0.8), 0), mat(d.T['ecorce']))
