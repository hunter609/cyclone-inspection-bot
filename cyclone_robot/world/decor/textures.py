"""Textures procédurales des matériaux (murs, tôles, bois, gravats...), écrites en JPEG/PNG."""
import math

import numpy as np
from PIL import Image
from scipy import ndimage

from .noise import fbm, normal_map, smooth1d
from .rules import URI

# couleurs des maisons enduites, typiques de la côte est malgache
PALETTE = {'ocre': (0.84, 0.64, 0.38), 'rose': (0.86, 0.62, 0.58), 'bleu': (0.56, 0.70, 0.80),
           'blanc': (0.88, 0.86, 0.80), 'vert': (0.62, 0.76, 0.58), 'jaune': (0.90, 0.80, 0.48)}


class Textures:
    def __init__(self, out, rng):
        self.out, self.rng = out, rng
        out.mkdir(parents=True, exist_ok=True)

    def save(self, img, name, quality=90):
        """Écrit l'image (valeurs dans [0, 1]) et renvoie son URI Gazebo."""
        a = (np.clip(img, 0, 1) * 255).astype(np.uint8)
        im = Image.fromarray(a, 'L' if a.ndim == 2 else 'RGB')
        if name.endswith('.jpg'):
            im.save(self.out / name, quality=quality, optimize=True)
        else:
            im.save(self.out / name, optimize=True)
        return f'{URI}/textures/{name}'

    def plaster(self, name, color, dirty, S=512):
        """Enduit avec coulures ; après le cyclone, la marque de l'eau sur le bas des murs."""
        r = self.rng
        n, fine = fbm(r, S, S, 10, 6), fbm(r, S, S, 64, 2)
        img = np.array(color)[None, None] * (0.92 + 0.08 * n + 0.06 * fine)[..., None]
        v = np.linspace(0, 1, S)[:, None]
        grime = np.clip((v - 0.82) / 0.18, 0, 1) * 0.28
        cols = np.repeat(smooth1d(r, S // 4, S // 16), 4)[None, :S]
        streak = np.clip((cols - 0.62) * 3, 0, 1) * np.clip(1 - v * 1.6, 0, 1) * (0.10 + 0.08 * n)
        img *= (1 - grime - streak)[..., None]
        if dirty:
            wave = 0.66 + 0.025 * np.sin(np.linspace(0, 14, S)) + 0.03 * (smooth1d(r, S, 24) - 0.5)
            below = v > wave[None, :]
            mud = np.array([0.66, 0.55, 0.42]) * (0.85 + 0.2 * fine[..., None])
            img = np.where(below[..., None], img * mud, img)
            img[np.abs(v - wave[None, :]) < 0.006] *= 0.6
            damp = ndimage.gaussian_filter((fbm(r, S, S, 10, 3) > 0.7).astype(np.float32), 6)
            img *= (1 - 0.1 * damp)[..., None]            # taches d'humidité diffuses
        return self.save(img, name + '.jpg')

    def brick(self, name, dirty, S=512):
        r = self.rng
        img = np.zeros((S, S, 3))
        rows, cols = 16, 6
        bh, bw = S // rows, S // cols
        noise = fbm(r, S, S, 32, 3)
        for i in range(rows):
            off = (bw // 2) * (i % 2)
            for j in range(-1, cols + 1):
                x0, y0 = j * bw + off, i * bh
                img[y0:y0 + bh, max(0, x0):max(0, min(S, x0 + bw))] = np.array([0.62, 0.30, 0.20]) * r.uniform(0.75, 1.15)
        row, col = np.arange(S)[:, None], np.arange(S)[None, :]
        mortar = (row % bh < 3) | (((col - (bw // 2) * ((row // bh) % 2)) % bw) < 3)
        img[mortar] = (0.68, 0.65, 0.6)
        img *= (0.85 + 0.25 * noise)[..., None]
        if dirty:
            img *= (1 - 0.25 * (fbm(r, S, S, 6, 4) > 0.6))[..., None]
        return self.save(img, name + '.jpg')

    def concrete(self, name, tint=(0.62, 0.61, 0.58), S=512):
        r = self.rng
        n, fine = fbm(r, S, S, 5, 6), fbm(r, S, S, 64, 2)
        img = np.array(tint)[None, None] * (0.82 + 0.2 * n + 0.1 * fine)[..., None]
        img[r.random((S, S)) > 0.992] *= 0.55                     # bulles
        img[np.arange(S) % 128 < 2, :] *= 0.88                    # reprises de coffrage
        return self.save(img, name + '.jpg')

    def sheet_metal(self, name, base, rust, S=512):
        """Tôle ondulée (40 ondes par tuile) plus ou moins rouillée."""
        r = self.rng
        u = np.linspace(0, 1, S)[None, :]
        wave = 0.5 + 0.5 * np.sin(2 * math.pi * 40 * u)
        img = np.array(base)[None, None] * (0.72 + 0.3 * wave)[..., None] * np.ones((S, 1, 1))
        rmask = fbm(r, S, S, 16, 5)
        rcol = np.array([0.46, 0.24, 0.11]) * (0.8 + 0.4 * fbm(r, S, S, 40, 2))[..., None]
        a = np.clip((rmask - (1 - rust)) * 6, 0, 1)[..., None]
        img = img * (1 - a) + rcol * a * (0.8 + 0.25 * wave[..., None])
        v = np.linspace(0, 1, S)[:, None]
        drip = np.clip((np.repeat(smooth1d(r, S // 2, 30), 2)[None, :S] - 0.7) * 4, 0, 1) * v * rust
        img = img * (1 - drip[..., None]) + np.array([0.42, 0.22, 0.1]) * drip[..., None]
        return self.save(img, name + '.jpg')

    def wood(self, name, color=(0.45, 0.30, 0.18), S=256):
        r = self.rng
        grain = np.repeat(smooth1d(r, S, 60)[None, :], S, 0) + 0.15 * fbm(r, S, S, 3, 4)
        img = np.array(color)[None, None] * (0.75 + 0.4 * grain)[..., None]
        img[:, np.arange(S) % (S // 4) < 3] *= 0.5               # joints des planches
        return self.save(img, name + '.jpg')

    def rubble(self, name, S=512, n=180):
        """Tas de gravats : morceaux (cellules de Voronoï) de béton, brique et parpaing,
        chacun éclairé comme une facette, séparés par des interstices sombres."""
        from scipy.spatial import cKDTree
        r = self.rng
        seeds = r.random((n, 2)) * S
        yy, xx = np.mgrid[0:S, 0:S]
        pix = np.stack([yy.ravel(), xx.ravel()], 1)
        dist, idx = cKDTree(seeds, boxsize=S).query(pix, k=2)
        cell = idx[:, 0].reshape(S, S)
        gap = (dist[:, 1] - dist[:, 0]).reshape(S, S)
        palette = np.array([[0.66, 0.64, 0.60], [0.60, 0.58, 0.55], [0.72, 0.70, 0.66],   # béton
                            [0.62, 0.38, 0.28], [0.55, 0.34, 0.26],                        # brique
                            [0.50, 0.49, 0.46], [0.45, 0.40, 0.33]])                      # parpaing, terre
        colors = palette[r.integers(len(palette), size=n)] * r.uniform(0.85, 1.1, (n, 1))
        img = colors[cell]
        light = r.normal(size=(n, 2))                      # orientation de chaque facette
        rel = np.stack([yy - seeds[cell, 0], xx - seeds[cell, 1]], -1) / (S / np.sqrt(n))
        shade = 0.9 + 0.12 * np.clip((rel * light[cell]).sum(-1), -1.5, 1.5)
        img *= shade[..., None]
        img *= (0.9 + 0.15 * fbm(r, S, S, 80, 2))[..., None]
        img *= (0.45 + 0.55 * np.clip(gap / 4, 0, 1))[..., None]   # interstices dans l'ombre
        img = 0.75 * img + 0.25 * img.mean(axis=(0, 1))            # contraste adouci (poussière)
        return self.save(img, name + '.jpg')

    def bark(self, name, S=256):
        r = self.rng
        v = np.linspace(0, 1, S)[:, None]
        rings = 0.5 + 0.5 * np.sin(2 * math.pi * 22 * v + 2 * fbm(r, S, S, 4, 3))
        img = np.array([0.42, 0.36, 0.28])[None, None] * (0.7 + 0.35 * rings)[..., None]
        return self.save(img, name + '.jpg')

    def blocks(self, name, dirty, S=512):
        """Parpaings de 50 x 20 cm pour une face de 1 m x 0,6 m (3 rangs, 2 blocs, joints décalés)."""
        r = self.rng
        rows, cols = 3, 2
        bh, bw = S // rows, S // cols
        img = np.zeros((S, S, 3))
        for i in range(rows):
            off = (bw // 2) * (i % 2)
            for j in range(-1, cols + 1):
                x0 = j * bw + off
                img[i * bh:(i + 1) * bh, max(0, x0):max(0, min(S, x0 + bw))] = np.array([0.58, 0.57, 0.54]) * r.uniform(0.9, 1.08)
        row, col = np.arange(S)[:, None], np.arange(S)[None, :]
        joint = (row % bh < 5) | (((col - (bw // 2) * ((row // bh) % 2)) % bw) < 5)
        img[joint] = (0.50, 0.49, 0.47)
        img *= (0.82 + 0.22 * fbm(r, S, S, 10, 5) + 0.08 * fbm(r, S, S, 90, 2))[..., None]
        img[r.random((S, S)) > 0.993] *= 0.6
        v = np.linspace(0, 1, S)[:, None]
        if dirty:            # éclaboussures de boue en pied de mur
            splash = np.clip((v - 0.55) / 0.45, 0, 1) * (0.5 + 0.5 * fbm(r, S, S, 12, 3))
            img = img * (1 - 0.6 * splash[..., None]) + np.array([0.40, 0.30, 0.20]) * 0.6 * splash[..., None]
        return self.save(img, name + '.jpg')

    def foliage(self, name, S=256):
        r = self.rng
        n, fine = fbm(r, S, S, 8, 4), fbm(r, S, S, 64, 2)
        dark, light = np.array([0.10, 0.22, 0.07]), np.array([0.30, 0.45, 0.14])
        a = np.clip(n * 0.6 + fine * 0.6 - 0.2, 0, 1)[..., None]
        img = dark * (1 - a) + light * a
        img[r.random((S, S)) > 0.97] *= 1.35
        return self.save(img, name + '.jpg')

    def palm_leaf(self, name, S=256):
        """Palme : nervure centrale claire et folioles en travers."""
        r = self.rng
        u, v = np.linspace(0, 1, S)[None, :], np.linspace(0, 1, S)[:, None]
        leaflets = 0.65 + 0.35 * np.abs(np.sin(2 * math.pi * 22 * u + 3 * np.abs(v - 0.5)))
        img = np.array([0.20, 0.38, 0.11])[None, None] * leaflets[..., None] * np.ones((S, 1, 1))
        rib = np.abs(v - 0.5) < 0.03
        img[np.broadcast_to(rib, (S, S))] = (0.55, 0.55, 0.30)
        img *= (0.85 + 0.2 * fbm(r, S, S, 6, 3))[..., None]
        return self.save(img, name + '.jpg')

    def water_normal(self, name, S=512):
        """Rides de l'eau (carte de normales)."""
        r = self.rng
        x = np.linspace(0, 1, S)[None, :]
        y = np.linspace(0, 1, S)[:, None]
        h = 0.002 * np.sin(2 * math.pi * (9 * x + 4 * y)) + 0.0015 * np.sin(2 * math.pi * (3 * x - 11 * y))
        h += 0.003 * fbm(r, S, S, 12, 3)
        return self.save(normal_map(h, S / 2.0, 1.0), name + '.png')

    def grass(self, name, S=1024):
        r = self.rng
        n, fine, dirt = fbm(r, S, S, 12, 5), fbm(r, S, S, 120, 2), fbm(r, S, S, 5, 4)
        green = np.array([0.30, 0.42, 0.17]) * (0.75 + 0.35 * n + 0.15 * fine)[..., None]
        soil = np.array([0.52, 0.33, 0.20]) * (0.8 + 0.3 * fine)[..., None]
        a = np.clip((dirt - 0.62) * 5, 0, 1)[..., None]
        return self.save(green * (1 - a) + soil * a, name + '.jpg')


def material_textures(t):
    """Toutes les textures de matériaux, par nom (les deux mondes partagent le même jeu)."""
    T = {}
    for k, c in PALETTE.items():
        T[f'enduit_{k}'] = t.plaster(f'enduit_{k}', c, dirty=False)
        T[f'enduit_{k}_sale'] = t.plaster(f'enduit_{k}_sale', c, dirty=True)
    T['brique'] = t.brick('brique', dirty=False)
    T['brique_sale'] = t.brick('brique_sale', dirty=True)
    T['beton'] = t.concrete('beton')
    T['parpaing'] = t.blocks('parpaing', dirty=False)
    T['parpaing_sale'] = t.blocks('parpaing_sale', dirty=True)
    T['feuillage'] = t.foliage('feuillage')
    T['palme'] = t.palm_leaf('palme')
    T['eau_n'] = t.water_normal('eau_n')
    T['tole_grise'] = t.sheet_metal('tole_grise', (0.66, 0.68, 0.70), rust=0.15)
    T['tole_rouge'] = t.sheet_metal('tole_rouge', (0.62, 0.22, 0.16), rust=0.12)
    T['tole_bleue'] = t.sheet_metal('tole_bleue', (0.30, 0.42, 0.55), rust=0.12)
    T['tole_rouillee'] = t.sheet_metal('tole_rouillee', (0.60, 0.60, 0.60), rust=0.75)
    T['bois'] = t.wood('bois')
    T['bois_vert'] = t.wood('bois_vert', (0.25, 0.42, 0.32))
    T['gravats'] = t.rubble('gravats')
    T['ecorce'] = t.bark('ecorce')
    T['herbe'] = t.grass('herbe')
    return T
