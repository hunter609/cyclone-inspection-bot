"""Filtre LiDAR contre les faux échos (pluie) et simulation de la pluie (fonctions pures).

Filtre : médiane sur 3 faisceaux voisins, puis rejet des échos isolés (aucun voisin à moins
de 0,15 m). Il supprime les faux échos de pluie, au prix des objets de moins de deux
faisceaux de large (environ 3 cm à 1 m).
"""
import math
import warnings

import numpy as np


def filter_ranges(r, max_gap=0.15):
    """Médiane circulaire sur 3 faisceaux puis rejet des échos isolés (inf = pas d'écho)."""
    prev, nxt = np.roll(r, 1), np.roll(r, -1)
    stack = np.vstack([prev, r, nxt])
    finite = np.isfinite(stack)
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)       # colonnes sans aucun écho
        med = np.nanmedian(np.where(finite, stack, np.nan), axis=0)
    med = np.where(finite.sum(0) >= 2, med, np.inf)
    mp, mn = np.roll(med, 1), np.roll(med, -1)
    with np.errstate(invalid='ignore'):
        isolated = np.isfinite(med) & ~(np.abs(med - mp) < max_gap) & ~(np.abs(med - mn) < max_gap)
    med[isolated] = np.inf
    return med


def rain(r, rng):
    """Forte pluie : bruit de mesure, 10 % d'échos perdus, 1 % de gouttes vues de près."""
    r = r + rng.normal(0.0, 0.04, r.size)
    u = rng.random(r.size)
    r[u < 0.10] = math.inf
    drops = (u >= 0.10) & (u < 0.11)
    r[drops] = rng.uniform(0.3, 1.5, int(drops.sum()))
    return r
