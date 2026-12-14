"""Petits constructeurs SDF : matériaux PBR, géométries, modèles statiques à visuels multiples."""


# Masques de visibilité Gazebo : le LiDAR (visibility_mask = LIDAR_MASK) ne rend que les visuels
# dont les drapeaux ont ce bit. Le décor porte DECOR_FLAG seul : les caméras et l'interface le
# voient, le LiDAR non. Il n'aurait de toute façon rien touché (règle d'or, voir rules.py), mais
# le LiDAR n'a plus à le rendre : 10 fois moins de visuels par balayage.
LIDAR_MASK = 0x1
DECOR_FLAG = 0x2


def f(*v):
    return ' '.join(f'{x:.4f}' for x in v)


def mat(tex=None, color=(1, 1, 1), rough=0.85, metal=0.0, normal=None, rough_map=None, spec=0.1):
    """Matériau PBR ; avec une texture, la couleur sert de multiplicateur (blanc par défaut)."""
    c = f(*color)
    maps = ''
    if tex:
        maps += f'<albedo_map>{tex}</albedo_map>'
    if normal:
        maps += f'<normal_map>{normal}</normal_map>'
    if rough_map:
        maps += f'<roughness_map>{rough_map}</roughness_map>'
    return (f'<material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse><specular>{f(spec, spec, spec)} 1</specular>'
            f'<pbr><metal><metalness>{metal}</metalness><roughness>{rough}</roughness>{maps}</metal></pbr></material>')


def box(sx, sy, sz):
    return f'<box><size>{f(sx, sy, sz)}</size></box>'


def cylinder(radius, length):
    return f'<cylinder><radius>{radius:.4f}</radius><length>{length:.4f}</length></cylinder>'


def sphere(radius):
    return f'<sphere><radius>{radius:.4f}</radius></sphere>'


def ellipsoid(a, b, c):
    return f'<ellipsoid><radii>{f(a, b, c)}</radii></ellipsoid>'


def mesh(uri):
    return f'<mesh><uri>{uri}</uri></mesh>'


BATCH = {'dir': None, 'prefix': ''}     # regroupement du décor en maillages (voir batch.py)
BATCHABLE = ('<box>', '<ellipsoid>', '<sphere>', '<cylinder>')


def batch_into(directory, prefix):
    """Active le regroupement : maillages écrits dans directory, noms préfixés (avant/apres)."""
    BATCH.update(dir=directory, prefix=prefix)


class Link:
    """Accumule les visuels (et collisions éventuelles) d'un modèle statique à un seul lien."""

    def __init__(self, name):
        self.name, self.items, self.n, self.batches = name, [], 0, {}

    def visual(self, geom, pose, material, transparency=None, shadows=True, lidar=False):
        """lidar=False : pur décor, exclu du rendu du LiDAR (voir DECOR_FLAG) et regroupé
        avec le décor de même matériau dans un seul maillage."""
        if not lidar and transparency is None and BATCH['dir'] and geom.startswith(BATCHABLE):
            self.batches.setdefault((material, shadows), []).append((geom, pose))
            return
        self.n += 1
        t = f'<transparency>{transparency}</transparency>' if transparency else ''
        s = '' if shadows else '<cast_shadows>false</cast_shadows>'
        v = '' if lidar else f'<visibility_flags>{DECOR_FLAG}</visibility_flags>'
        self.items.append(f'<visual name="v{self.n}"><pose>{f(*pose)}</pose><geometry>{geom}</geometry>'
                          f'{material}{t}{s}{v}</visual>')

    def collision(self, geom, pose):
        self.items.append(f'<collision name="c{len(self.items)}"><pose>{f(*pose)}</pose>'
                          f'<geometry>{geom}</geometry></collision>')

    def _flush_batches(self):
        from .batch import MeshBatch
        for k, ((material, shadows), prims) in enumerate(self.batches.items()):
            mb = MeshBatch()
            for geom, pose in prims:
                mb.add(geom, pose)
            uri = mb.write(BATCH['dir'] / f"lot_{BATCH['prefix']}_{self.name}_{k}.obj")
            s = '' if shadows else '<cast_shadows>false</cast_shadows>'
            self.items.append(f'<visual name="lot{k}"><pose>0 0 0 0 0 0</pose><geometry>{mesh(uri)}</geometry>'
                              f'{material}{s}<visibility_flags>{DECOR_FLAG}</visibility_flags></visual>')
        self.batches = {}

    def sdf(self):
        self._flush_batches()
        if not self.items:
            return ''
        return (f'<model name="{self.name}"><static>true</static><link name="l">'
                + ''.join(self.items) + '</link></model>')


def obstacle_box(link, r, material, collide=True):
    """Boîte d'obstacle : collision ET visuel identiques (c'est ce que voit le LiDAR)."""
    x0, x1, y0, y1, h = r
    g, pose = box(x1 - x0, y1 - y0, h), ((x0 + x1) / 2, (y0 + y1) / 2, h / 2, 0, 0, 0)
    if collide:
        link.collision(g, pose)
    link.visual(g, pose, material, lidar=True)
