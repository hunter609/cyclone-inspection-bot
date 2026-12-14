"""Toits à deux pans en tôle : maillages OBJ générés aux dimensions de chaque maison."""
import math

import numpy as np

from .rules import URI
from .sdf import f

TILE = 2.4   # m couverts par une tuile de texture


def write_obj(path, polygons):
    """OBJ minimal : polygones donnés par (sommets, uv), normales par face."""
    v, vt, vn, faces = [], [], [], []
    for pts, uvs in polygons:
        a, b, c = (np.array(p, float) for p in pts[:3])
        n = np.cross(b - a, c - a)
        vn.append(n / np.linalg.norm(n))
        idx = []
        for p, uv in zip(pts, uvs):
            v.append(p)
            vt.append(uv)
            idx.append((len(v), len(vt), len(vn)))
        faces.append(idx)
    lines = ['# généré par cyclone_robot/world/decor/roofs.py', 'mtllib quartier.mtl', 'usemtl quartier']
    lines += [f'v {f(*p)}' for p in v] + [f'vt {f(*t)}' for t in vt] + [f'vn {f(*n)}' for n in vn]
    lines += ['f ' + ' '.join(f'{a}/{b}/{c}' for a, b, c in face) for face in faces]
    path.write_text('\n'.join(lines) + '\n')
    mtl = path.parent / 'quartier.mtl'
    if not mtl.exists():      # matériau neutre : le SDF impose le vrai matériau
        mtl.write_text('newmtl quartier\nKd 1 1 1\n')


def roof_meshes(mesh_dir, name, L, W, pitch=math.radians(20), ov=0.06, gap=None):
    """Toit (faîtage selon x local, centré, base au sommet des murs) et ses deux pignons.

    gap = (x_debut, x_fin) : portion arrachée du pan +y (dégâts du cyclone).
    Renvoie les URI du toit et des pignons, et la hauteur du faîtage.
    """
    t = math.tan(pitch)
    ridge, eave = W / 2 * t, -ov * t
    xa, xb, ye = -(L / 2 + ov), L / 2 + ov, W / 2 + ov
    slope_len = math.hypot(ye, ridge - eave)

    def pan(x0, x1, side):
        s = -1 if side == 'S' else 1
        pts = [(x0, s * ye, eave), (x1, s * ye, eave), (x1, 0, ridge), (x0, 0, ridge)]
        if side == 'N':                     # sens direct vu de l'extérieur
            pts = [pts[1], pts[0], pts[3], pts[2]]
        uvs = [((p[0] - xa) / TILE, 1 - (ye - abs(p[1])) / ye * slope_len / TILE) for p in pts]
        return pts, uvs

    pans = [pan(xa, xb, 'S')]
    if gap:
        if gap[0] > xa:
            pans.append(pan(xa, gap[0], 'N'))
        if gap[1] < xb:
            pans.append(pan(gap[1], xb, 'N'))
    else:
        pans.append(pan(xa, xb, 'N'))
    write_obj(mesh_dir / f'toit_{name}.obj', pans)

    gables = []
    for sx in (-1, 1):
        x = sx * L / 2
        pts = [(x, -W / 2, 0), (x, W / 2, 0), (x, 0, W / 2 * t)]
        if sx < 0:
            pts = [pts[1], pts[0], pts[2]]
        gables.append((pts, [((p[1] + W / 2) / TILE, 1 - p[2] / TILE) for p in pts]))
    write_obj(mesh_dir / f'pignon_{name}.obj', gables)
    return f'{URI}/meshes/toit_{name}.obj', f'{URI}/meshes/pignon_{name}.obj', ridge
