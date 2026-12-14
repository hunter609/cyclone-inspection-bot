"""Petits constructeurs SDF : matériaux PBR, géométries, modèles statiques à visuels multiples."""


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


class Link:
    """Accumule les visuels (et collisions éventuelles) d'un modèle statique à un seul lien."""

    def __init__(self, name):
        self.name, self.items, self.n = name, [], 0

    def visual(self, geom, pose, material, transparency=None, shadows=True):
        self.n += 1
        t = f'<transparency>{transparency}</transparency>' if transparency else ''
        s = '' if shadows else '<cast_shadows>false</cast_shadows>'
        self.items.append(f'<visual name="v{self.n}"><pose>{f(*pose)}</pose><geometry>{geom}</geometry>'
                          f'{material}{t}{s}</visual>')

    def collision(self, geom, pose):
        self.items.append(f'<collision name="c{len(self.items)}"><pose>{f(*pose)}</pose>'
                          f'<geometry>{geom}</geometry></collision>')

    def sdf(self):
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
    link.visual(g, pose, material)
