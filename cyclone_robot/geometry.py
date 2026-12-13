"""Fonctions pures : modèle cinématique et métriques géométriques (testées par pytest)."""
import math

import numpy as np

WHEEL_RADIUS = 0.033      # m
WHEEL_SEPARATION = 0.287  # m
# Empreinte du Waffle dans le repère base_footprint
FOOTPRINT = [(0.08, 0.155), (0.08, -0.155), (-0.197, -0.155), (-0.197, 0.155)]


def body_velocity(w_right, w_left, r=WHEEL_RADIUS, sep=WHEEL_SEPARATION):
    """Vitesses (v, omega) d'un robot différentiel à partir des vitesses de roues."""
    return r * (w_right + w_left) / 2.0, r * (w_right - w_left) / sep


def integrate_pose(x, y, theta, v, omega, dt):
    """Intègre x' = v cos(theta), y' = v sin(theta), theta' = omega (exact sur un arc)."""
    if abs(omega) < 1e-9:
        return x + v * math.cos(theta) * dt, y + v * math.sin(theta) * dt, theta
    t2 = theta + omega * dt
    return (x + v / omega * (math.sin(t2) - math.sin(theta)),
            y - v / omega * (math.cos(t2) - math.cos(theta)), t2)


def point_rect_distance(px, py, rect):
    x0, x1, y0, y1 = rect[:4]
    return math.hypot(max(x0 - px, 0.0, px - x1), max(y0 - py, 0.0, py - y1))


def footprint_points(x, y, yaw, step=0.03):
    """Points du contour du robot, exprimés dans le monde."""
    c, s = math.cos(yaw), math.sin(yaw)
    pts = []
    for (ax, ay), (bx, by) in zip(FOOTPRINT, FOOTPRINT[1:] + FOOTPRINT[:1]):
        n = max(1, int(math.hypot(bx - ax, by - ay) / step))
        for i in range(n):
            u, v = ax + (bx - ax) * i / n, ay + (by - ay) * i / n
            pts.append((x + c * u - s * v, y + s * u + c * v))
    return pts


def clearance(x, y, yaw, rects):
    """Distance entre le contour du robot et l'obstacle le plus proche (0 = contact)."""
    return min(point_rect_distance(px, py, r) for px, py in footprint_points(x, y, yaw) for r in rects)


def path_length(poses):
    return sum(math.dist(a[:2], b[:2]) for a, b in zip(poses, poses[1:]))


def rmse(errors):
    return math.sqrt(sum(e * e for e in errors) / len(errors)) if errors else float('nan')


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
    with open(f'{stem}.pgm', 'wb') as f:
        f.write(f'P5\n{grid.shape[1]} {grid.shape[0]}\n255\n'.encode())
        f.write(np.flipud(img).tobytes())
    name = str(stem).rsplit('/', 1)[-1]
    with open(f'{stem}.yaml', 'w') as f:
        f.write(f'image: {name}.pgm\nmode: trinary\nresolution: {res}\n'
                f'origin: [{origin[0]:.3f}, {origin[1]:.3f}, 0.0]\nnegate: 0\n'
                'occupied_thresh: 0.65\nfree_thresh: 0.196\n')
