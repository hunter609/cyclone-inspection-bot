"""Bruits procéduraux et carte de normales."""
import numpy as np
from PIL import Image


def fbm(rng, h, w, cells=6, octaves=5, persistence=0.5):
    """Bruit fractal lissé dans [0, 1], de taille h x w."""
    out, amp, tot = np.zeros((h, w), np.float32), 1.0, 0.0
    for o in range(octaves):
        c = cells * 2 ** o
        gh = max(2, round(c * h / max(h, w)) + 1)
        gw = max(2, round(c * w / max(h, w)) + 1)
        g = Image.fromarray(rng.random((gh, gw)).astype(np.float32), 'F')
        out += amp * np.asarray(g.resize((w, h), Image.BICUBIC))
        tot += amp
        amp *= persistence
    out -= out.min()
    return out / (out.max() + 1e-9)


def smooth1d(rng, n, cells):
    """Bruit lissé sur une ligne de n valeurs."""
    g = Image.fromarray(rng.random((1, cells)).astype(np.float32), 'F')
    return np.asarray(g.resize((n, 1), Image.BICUBIC))[0]


_SHARED = {}


def shared_noise(shape):
    """Bruit commun (calculé une fois par taille) pour déformer les bords des flaques."""
    if shape not in _SHARED:
        _SHARED[shape] = fbm(np.random.default_rng(7), *shape, 20, 3)
    return _SHARED[shape]


def normal_map(height, ppm, strength=1.0):
    """Carte de normales (espace tangent, convention OpenGL) d'un champ de hauteur en mètres."""
    gy, gx = np.gradient(height)
    gx, gy = gx * ppm * strength, gy * ppm * strength
    n = np.stack([-gx, gy, np.ones_like(height)], -1)   # les lignes de l'image vont vers -y
    n /= np.linalg.norm(n, axis=-1, keepdims=True)
    return n * 0.5 + 0.5
