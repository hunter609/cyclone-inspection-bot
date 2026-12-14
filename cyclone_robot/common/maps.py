"""Cartes d'occupation : lecture/écriture au format Nav2 et comparaison à la carte vraie."""
import numpy as np


def read_pgm(path):
    """Image PGM binaire (P5), renvoyée avec la ligne 0 en bas (y croissant)."""
    with open(path, 'rb') as f:
        assert f.readline().strip() == b'P5'
        line = f.readline()
        while line.startswith(b'#'):
            line = f.readline()
        w, h = map(int, line.split())
        f.readline()
        return np.flipud(np.frombuffer(f.read(), np.uint8).reshape(h, w))


def write_pgm(path, img):
    """Écrit une image (ligne 0 en bas) au format PGM binaire."""
    with open(path, 'wb') as f:
        f.write(f'P5\n{img.shape[1]} {img.shape[0]}\n255\n'.encode())
        f.write(np.flipud(img).astype(np.uint8).tobytes())


def map_quality(grid, res, origin, truth, t_res, t_origin, tol=2):
    """Compare une grille d'occupation (-1/0..100) à la carte vraie (True = occupé).

    Une case est correcte si sa classe se retrouve à moins de `tol` cases dans la vérité.
    Renvoie : exactitude des cases connues, précision des cases occupées, couverture.
    """
    rows, cols = np.nonzero(grid >= 0)
    tx = ((origin[0] + (cols + 0.5) * res - t_origin[0]) / t_res).astype(int)
    ty = ((origin[1] + (rows + 0.5) * res - t_origin[1]) / t_res).astype(int)
    inside = (tx >= 0) & (ty >= 0) & (tx < truth.shape[1]) & (ty < truth.shape[0])
    rows, cols, tx, ty = rows[inside], cols[inside], tx[inside], ty[inside]
    near_occ, near_free = truth.copy(), ~truth
    for _ in range(tol):
        for m in (near_occ, near_free):
            p = np.pad(m, 1)
            m |= p[:-2, 1:-1] | p[2:, 1:-1] | p[1:-1, :-2] | p[1:-1, 2:]
    occ = grid[rows, cols] >= 65
    good = np.where(occ, near_occ[ty, tx], near_free[ty, tx])
    seen = np.zeros_like(truth)
    seen[ty, tx] = True
    return {'map_accuracy_pct': round(100 * float(good.mean()), 1),
            'map_occupied_precision_pct': round(100 * float(good[occ].mean()), 1),
            'map_coverage_pct': round(100 * float(seen.mean()), 1)}


def save_map(stem, grid, res, origin):
    """Écrit une grille d'occupation (-1/0..100) au format carte Nav2 (stem.pgm + stem.yaml)."""
    img = np.full(grid.shape, 205, np.uint8)
    img[(grid >= 0) & (grid <= 25)] = 254
    img[grid >= 65] = 0
    write_pgm(f'{stem}.pgm', img)
    name = str(stem).rsplit('/', 1)[-1]
    with open(f'{stem}.yaml', 'w') as f:
        f.write(f'image: {name}.pgm\nmode: trinary\nresolution: {res}\n'
                f'origin: [{origin[0]:.3f}, {origin[1]:.3f}, 0.0]\nnegate: 0\n'
                'occupied_thresh: 0.65\nfree_thresh: 0.196\n')
