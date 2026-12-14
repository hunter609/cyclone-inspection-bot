"""Sol peint du quartier : bitume, trottoirs, marquages ; après le cyclone, fissures, nids-de-poule,
boue, limon, flaques, poussière et feuilles. Le relief passe par une carte de normales, la
brillance (eau, boue) par une carte de rugosité : rien ne dépasse du sol."""
import math

import numpy as np
from scipy import ndimage

from .noise import fbm, normal_map, shared_noise
from .rules import MARGIN, PPM

MANHOLES = [(1.6, -0.55), (6.9, 0.45), (9.6, -1.9), (-0.6, 2.6)]


class Canvas:
    """Grille de pixels alignée sur le monde : ligne 0 au nord (y max), colonne 0 à l'ouest."""

    def __init__(self, sc, rng):
        bx0, bx1, by0, by1 = sc['bounds']
        self.extent = (bx0 - MARGIN, bx1 + MARGIN, by0 - MARGIN, by1 + MARGIN)
        gx0, gx1, gy0, gy1 = self.extent
        self.W, self.H = round((gx1 - gx0) * PPM), round((gy1 - gy0) * PPM)
        xs = gx0 + (np.arange(self.W) + 0.5) / PPM
        ys = gy1 - (np.arange(self.H) + 0.5) / PPM
        self.X, self.Y = np.meshgrid(xs, ys)
        self.rng = rng
        H, W = self.H, self.W
        self.n1, self.n2, self.fine = fbm(rng, H, W, 8, 5), fbm(rng, H, W, 40, 3), fbm(rng, H, W, 200, 2)
        self.col = np.zeros((H, W, 3))
        self.height = np.zeros((H, W))
        self.rough = np.zeros((H, W))
        self.crack = np.zeros((H, W), np.float32)   # tracé des fissures, adouci à la fin

    def mark(self, x, y, strength):
        p = self.pixel(x, y)
        if p:
            self.crack[p] = max(self.crack[p], strength)

    def inside(self, r, pad=0.0):
        X, Y = self.X, self.Y
        return (X >= r[0] - pad) & (X <= r[1] + pad) & (Y >= r[2] - pad) & (Y <= r[3] + pad)

    def pixel(self, x, y):
        """(ligne, colonne) du point, ou None hors de l'image."""
        i, j = int((self.extent[3] - y) * PPM), int((x - self.extent[0]) * PPM)
        return (i, j) if 0 <= i < self.H and 0 <= j < self.W else None


def paint(sc, after, rng):
    """Renvoie (emprise, albédo, normales, rugosité) du sol."""
    c = Canvas(sc, rng)
    _asphalt(c)
    outside = ~c.inside(sc['bounds'], 0.1)
    _surroundings_soil(c, outside)
    _sidewalks(c, sc)
    _base_pad(c)
    _markings(c, worn=after)
    _manholes(c)
    streets = ~outside & ~np.any([c.inside(b) for b in sc['buildings'].values()], axis=0)
    _cracks(c, sc, after)
    if after:
        _mud(c, sc, streets)
        _flood(c, sc, streets)
        _puddles(c, streets)
        _potholes(c, sc)
        _dust(c, sc, streets)
        _leaves(c, sc, streets)
    else:
        _oil_stains(c, streets)
    _apply_cracks(c, streets)
    return c.extent, c.col, normal_map(c.height, PPM, 1.0), c.rough


def _asphalt(c):
    speck = c.rng.random((c.H, c.W))
    c.col[:] = np.array([0.30, 0.30, 0.31])[None, None] * (0.82 + 0.25 * c.n1 + 0.12 * c.fine)[..., None]
    light = ndimage.gaussian_filter((speck > 0.975).astype(np.float32), 0.7) * 0.3    # granulats clairs
    dark = ndimage.gaussian_filter((speck < 0.02).astype(np.float32), 0.7) * 0.15
    c.col += (light - dark)[..., None]
    c.height[:] = 0.0015 * c.n2 + 0.0008 * c.fine
    c.rough[:] = 0.86 + 0.08 * c.n2


def _surroundings_soil(c, outside):
    """Terre latéritique et herbe rase hors de l'enceinte."""
    dirt = np.array([0.55, 0.35, 0.22])[None, None] * (0.75 + 0.35 * c.n1 + 0.15 * c.fine)[..., None]
    grass = np.array([0.32, 0.42, 0.18])[None, None] * (0.75 + 0.35 * c.n2)[..., None]
    soil = np.where((c.n2 > 0.5)[..., None], grass, dirt)
    c.col[outside] = soil[outside]
    c.rough[outside] = 0.95


def _sidewalks(c, sc):
    """Trottoirs en dalles de 40 cm, avec bordure claire, autour des maisons."""
    X, Y = c.X, c.Y
    for name, b in sc['buildings'].items():
        if not name.startswith('b'):
            continue
        m = c.inside(b, 0.3) & ~c.inside(b)
        slab = np.array([0.60, 0.58, 0.54]) * (0.85 + 0.18 * c.n1 + 0.1 * c.fine)[..., None]
        c.col[m] = slab[m]
        joint = m & ((((X - b[0]) % 0.4) < 0.012) | (((Y - b[2]) % 0.4) < 0.012))
        c.col[joint] *= 0.7
        curb = m & ~c.inside(b, 0.26)
        c.col[curb] *= 1.15
        c.height[m] += 0.006
        c.rough[m] = 0.8


def _base_pad(c):
    base = (-0.45, 0.45, -0.45, 0.45)
    m = c.inside(base)
    c.col[m] = (np.array([0.62, 0.61, 0.58]) * (0.88 + 0.15 * c.n1)[..., None])[m]
    c.col[m & ~c.inside(base, -0.04)] = (0.85, 0.68, 0.12)     # liseré jaune
    c.height[m] += 0.004


def _markings(c, worn):
    """Ligne médiane pointillée, axes des rues transversales, passage piéton ; peinture usée."""
    X, Y = c.X, c.Y
    paint = (np.abs(Y) < 0.02) & ((X % 0.6) < 0.3) & (X > 0.55) & (X < 9.9)
    for xc in (3.7, 7.3):
        paint |= (np.abs(X - xc) < 0.02) & ((Y % 0.6) < 0.3) & (np.abs(Y) > 1.05) & (np.abs(Y) < 2.55)
    paint |= (X > 0.95) & (X < 1.25) & (np.abs(Y) < 0.85) & (((Y + 0.85) % 0.16) < 0.08)
    paint &= fbm(c.rng, c.H, c.W, 30, 3) > (0.45 if worn else 0.25)
    c.col[paint] = c.col[paint] * 0.3 + np.array([0.86, 0.86, 0.82]) * 0.7
    c.rough[paint] = 0.6


def _manholes(c):
    for mx, my in MANHOLES:
        d = np.hypot(c.X - mx, c.Y - my)
        m = d < 0.09
        ring = (d > 0.075) & m
        grid = m & (((c.X - mx) % 0.03 < 0.006) | ((c.Y - my) % 0.03 < 0.006))
        c.col[m] = (0.16, 0.16, 0.17)
        c.col[grid | ring] = (0.26, 0.26, 0.27)
        c.rough[m] = 0.45
        c.height[ring] += 0.002


def _cracks(c, sc, after):
    """Fissures en marche aléatoire (pas de 4 mm), ramifiées après le cyclone."""
    rng = c.rng
    bx0, bx1, by0, by1 = sc['bounds']
    step = 0.004
    for _ in range(70 if after else 14):
        x, y = rng.uniform(bx0, bx1), rng.uniform(by0, by1)
        a = rng.uniform(0, 2 * math.pi)
        strength = rng.uniform(0.5, 1.0) if after else rng.uniform(0.25, 0.5)
        for k in range(int(rng.uniform(100, 560 if after else 220))):
            if k % 6 == 0:
                a += rng.normal(0, 0.35)
            x, y = x + step * math.cos(a), y + step * math.sin(a)
            c.mark(x, y, strength)
            if after and k % 6 == 0 and rng.random() < 0.08:   # ramification
                b = a + rng.choice([-1, 1]) * rng.uniform(0.6, 1.2)
                bx, by = x, y
                for _ in range(int(rng.uniform(20, 70))):
                    bx, by = bx + step * math.cos(b), by + step * math.sin(b)
                    c.mark(bx, by, strength * 0.7)


def _apply_cracks(c, streets):
    """Assombrit et creuse le tracé des fissures, adouci pour éviter l'effet pointillé."""
    soft = ndimage.gaussian_filter(np.maximum(c.crack, ndimage.grey_dilation(c.crack, size=2) * 0.5), 0.6)
    soft = np.clip(soft * 1.6, 0, 1) * streets
    c.col *= (1 - 0.6 * soft)[..., None]
    c.height -= 0.004 * soft


def _oil_stains(c, streets):
    for _ in range(6):
        cx, cy = c.rng.uniform(-0.8, 9.8), c.rng.uniform(-4.2, 4.2)
        d = np.hypot(c.X - cx, (c.Y - cy) * 1.4)
        a = np.clip(1 - d / c.rng.uniform(0.1, 0.25), 0, 1) * 0.35 * streets
        c.col *= (1 - a)[..., None]


def _irregular_inside(c, r, pad, wobble):
    """Rectangle aux bords irréguliers (distance signée au bord + bruit)."""
    d = np.minimum.reduce([c.X - r[0], r[1] - c.X, c.Y - r[2], r[3] - c.Y])
    return d > -pad + wobble * fbm(c.rng, c.H, c.W, 12, 3), d


def _mud(c, sc, streets):
    """Zone boueuse (vitesse réduite) : ornières, traces de pneus, flaques brillantes."""
    mud, _ = _irregular_inside(c, sc['mud'], 0.15, 0.25)
    mud &= streets
    mcol = np.array([0.34, 0.23, 0.13]) * (0.75 + 0.35 * c.n1 + 0.15 * c.fine)[..., None]
    c.col[mud] = mcol[mud]
    c.rough[mud] = 0.45
    for yr in (3.35, 3.62, 4.05, 4.32):
        rut = mud & (np.abs(c.Y - yr - 0.04 * np.sin(c.X * 3)) < 0.035)
        c.col[rut] *= 0.75
        c.height[rut] -= 0.006
        c.rough[rut] = 0.3
    pud = mud & (c.n2 > 0.68)
    c.col[pud] = c.col[pud] * 0.55 + np.array([0.20, 0.22, 0.24]) * 0.45
    c.rough[pud] = 0.06
    c.height[mud] += 0.003 * c.n2[mud]


def _flood(c, sc, streets):
    """Zone inondée : limon sombre sous l'eau, berge détrempée."""
    wet, d = _irregular_inside(c, sc['flood'], 0.35, 0.2)
    silt = d > 0
    c.col[silt] = (np.array([0.24, 0.20, 0.14]) * (0.8 + 0.3 * c.n1)[..., None])[silt]
    c.rough[silt] = 0.1
    bank = wet & ~silt & streets
    c.col[bank] *= 0.62
    c.rough[bank] = 0.3


def _puddles(c, streets):
    edge = shared_noise((c.H, c.W))
    for _ in range(12):
        cx, cy = c.rng.uniform(-0.9, 9.9), c.rng.uniform(-4.4, 4.4)
        d = np.hypot((c.X - cx) / c.rng.uniform(0.6, 1.4), c.Y - cy)
        p = (d < c.rng.uniform(0.12, 0.3) * (0.7 + 0.6 * edge)) & streets
        c.col[p] = c.col[p] * 0.5 + np.array([0.22, 0.25, 0.28]) * 0.5
        c.rough[p] = 0.05


def _potholes(c, sc):
    """Creux à bord cassé (relief par normales), gravillons au fond, parfois remplis d'eau."""
    rng = c.rng
    for x, y, r, water in sc['decor']['nids_de_poule']:
        ang = np.arctan2(c.Y - y, c.X - x)
        k = rng.uniform(0.7, 1.0)
        rr = r * (1 + 0.18 * np.sin(3 * ang + rng.uniform(0, 6)) + 0.1 * np.sin(7 * ang + rng.uniform(0, 6)))
        d = np.hypot(c.X - x, (c.Y - y) / k) / rr
        hole, rim = d < 1, (d >= 1) & (d < 1.3)
        c.height[hole] -= (0.04 * np.clip(1 - d ** 2, 0, 1))[hole]
        c.col[hole] = (np.array([0.20, 0.18, 0.16]) * (0.7 + 0.5 * c.fine)[..., None])[hole]
        grit = ndimage.gaussian_filter((rng.random((c.H, c.W)) > 0.9).astype(np.float32), 0.6)
        c.col[hole] += (grit[..., None] * np.array([0.25, 0.24, 0.22]))[hole]     # gravillons au fond
        c.col[rim] *= 1.18
        c.height[rim] += 0.003
        c.rough[hole] = 0.9
        if water:
            w = d < 0.82
            c.col[w] = c.col[w] * 0.35 + np.array([0.24, 0.24, 0.22]) * 0.65
            c.rough[w] = 0.04
            c.height[w] = c.height[w].mean()
        for _ in range(4):          # fissures rayonnantes
            a = rng.uniform(0, 2 * math.pi)
            for k, s in enumerate(np.arange(r, r + rng.uniform(0.15, 0.4), 0.004)):
                if k % 3 == 0:
                    a += rng.normal(0, 0.1)
                c.mark(x + s * math.cos(a), y + s * math.sin(a), 0.9)


def _dust(c, sc, streets):
    """Poussière et éclats de gravats autour des débris."""
    for b in sc['damage'].values():
        d = np.maximum(np.maximum(b[0] - c.X, c.X - b[1]), np.maximum(b[2] - c.Y, c.Y - b[3]))
        halo = (d > 0) & (d < 0.25 + 0.3 * c.n2) & streets
        a = np.clip(1 - d / 0.5, 0, 1) * 0.6
        c.col[halo] = c.col[halo] * (1 - a[halo, None]) + np.array([0.55, 0.50, 0.44]) * a[halo, None]
        chips = ndimage.gaussian_filter((c.rng.random((c.H, c.W)) > 0.95).astype(np.float32), 0.6) * halo
        c.col += chips[..., None] * 0.35


def _leaves(c, sc, streets):
    """Feuilles arrachées, plus denses autour de l'arbre couché."""
    rng = c.rng
    n = 2600
    lx, ly = rng.uniform(-1.1, 10.1, n), rng.uniform(-4.6, 4.6, n)
    tree = sc['damage'].get('arbre_couche')
    if tree:
        m = n // 3
        lx[:m] = rng.normal((tree[0] + tree[1]) / 2, 0.6, m)
        ly[:m] = rng.normal(tree[2], 0.6, m)
    colors = np.array([[0.22, 0.38, 0.12], [0.35, 0.45, 0.15], [0.45, 0.35, 0.15], [0.30, 0.25, 0.12]])
    for x, y in zip(lx, ly):
        p = c.pixel(x, y)
        if p and 1 <= p[0] < c.H - 2 and 1 <= p[1] < c.W - 3 and streets[p]:
            i, j = p
            color = colors[rng.integers(len(colors))]
            c.col[i:i + rng.integers(1, 3), j:j + rng.integers(1, 4)] = color
