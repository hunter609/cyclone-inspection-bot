"""Le décor ne change rien à ce que mesure le LiDAR (voir cyclone_robot/world/decor/rules.py).

Vérifié sur les mondes générés (worlds/*.sdf) :
  * les seules collisions sont celles de scenario.yaml (+ le plan du sol) ;
  * dans l'enceinte, tout visuel qui traverse le plan du LiDAR reste dans un obstacle ;
  * chaque obstacle reste visible du LiDAR, qui ignore le décor (masque de visibilité).
"""
import math
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from cyclone_robot.common import scenario
from cyclone_robot.common.paths import SOURCE
from cyclone_robot.common.robot import LIDAR_HEIGHT
from cyclone_robot.world.decor.sdf import DECOR_FLAG, LIDAR_MASK

SC = scenario.load()
TOL = 0.006   # m : portes et cadres dépassent de 4 mm, sous le bruit du LiDAR (1 cm)


def rotation(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def half_extents(geom):
    g = geom[0]
    if g.tag == 'box':
        return np.array([float(v) for v in g.find('size').text.split()]) / 2
    if g.tag == 'cylinder':
        r, ln = float(g.find('radius').text), float(g.find('length').text)
        return np.array([r, r, ln / 2])
    if g.tag == 'sphere':
        return np.full(3, float(g.find('radius').text))
    if g.tag == 'ellipsoid':
        return np.array([float(v) for v in g.find('radii').text.split()])
    return None     # plan (sol) ou maillage (toit, au sommet des murs)


def elements(world, tag):
    """(nom du modèle, pose, géométrie) de chaque visuel ou collision du monde."""
    root = ET.parse(SOURCE / f'worlds/{world}.sdf').getroot()
    for model in root.iter('model'):
        assert model.find('pose') is None, 'les poses sont portées par les visuels'
        for el in model.iter(tag):
            pose = el.find('pose')
            p = [float(v) for v in pose.text.split()] if pose is not None else [0.0] * 6
            yield model.get('name'), p, el.find('geometry')


def lidar_visible(world):
    """Visuels que rend le LiDAR (drapeaux de visibilité compatibles avec son masque)."""
    root = ET.parse(SOURCE / f'worlds/{world}.sdf').getroot()
    for model in root.iter('model'):
        for v in model.iter('visual'):
            flags = v.find('visibility_flags')
            if flags is None or int(flags.text) & LIDAR_MASK:
                pose = v.find('pose')
                p = [float(x) for x in pose.text.split()] if pose is not None else [0.0] * 6
                yield model.get('name'), p, v.find('geometry')


def batch_objects(uri):
    """Boîtes englobantes des primitives (objets `o`) d'un maillage de décor regroupé."""
    path = SOURCE / 'models/quartier/meshes' / uri.rsplit('/', 1)[1]
    verts, groups = [], []
    for line in path.read_text().splitlines():
        if line.startswith('v '):
            verts.append([float(x) for x in line.split()[1:]])
        elif line.startswith('o '):
            groups.append(set())
        elif line.startswith('f '):
            groups[-1].update(int(t.split('/')[0]) - 1 for t in line.split()[1:])
    verts = np.array(verts)
    return [(verts[list(g)].min(0), verts[list(g)].max(0)) for g in groups]


def aabb(pose, geom):
    h = half_extents(geom)
    if h is None:
        return None
    ext = np.abs(rotation(*pose[3:])) @ h
    c = np.array(pose[:3])
    return c - ext, c + ext


@pytest.mark.parametrize('world', ['avant', 'apres'])
def test_collisions_are_exactly_the_scenario(world):
    found = []
    for _, pose, geom in elements(world, 'collision'):
        h = half_extents(geom)
        if h is None:
            assert geom[0].tag == 'plane'
            continue
        found.append(tuple(round(v, 3) for v in (pose[0] - h[0], pose[0] + h[0], pose[1] - h[1], pose[1] + h[1])))
    expected = [tuple(round(v, 3) for v in r[:4]) for r in scenario.obstacles(SC, damaged=world == 'apres')]
    assert sorted(found) == sorted(expected)


@pytest.mark.parametrize('world', ['avant', 'apres'])
def test_lidar_plane_sees_only_obstacles(world):
    x0, x1, y0, y1 = SC['bounds']
    solid = scenario.obstacles(SC, damaged=world == 'apres')
    for name, pose, geom in elements(world, 'visual'):
        if geom[0].tag == 'mesh':
            uri = geom[0].find('uri').text
            if '/lot_' not in uri:
                assert pose[2] > LIDAR_HEIGHT + 0.3, name   # toits posés sur les murs
                continue
            boxes = batch_objects(uri)                      # décor regroupé : primitive par primitive
        else:
            box = aabb(pose, geom)
            if box is None:
                continue
            boxes = [box]
        for lo, hi in boxes:
            check(world, name, lo, hi, solid, x0, x1, y0, y1)


def check(world, name, lo, hi, solid, x0, x1, y0, y1):
    """Dans l'enceinte, un visuel qui traverse le plan du LiDAR doit rester dans un obstacle."""
    crosses = lo[2] <= LIDAR_HEIGHT <= hi[2]
    inside = lo[0] < x1 - TOL and hi[0] > x0 + TOL and lo[1] < y1 - TOL and hi[1] > y0 + TOL
    if crosses and inside:
        assert any(lo[0] >= r[0] - TOL and hi[0] <= r[1] + TOL and lo[1] >= r[2] - TOL and hi[1] <= r[3] + TOL
                   for r in solid), (world, name, lo, hi)


def test_damage_only_after_the_cyclone():
    avant = {n for n, _, _ in elements('avant', 'visual')}
    assert not avant & set(SC['damage']) and 'zone_inondee' not in avant
    apres = {n for n, _, _ in elements('apres', 'visual')}
    assert set(SC['damage']) <= apres


def test_lidar_ignores_decor_but_sees_every_obstacle():
    robot = (SOURCE / 'models/waffle_cyclone/model.sdf').read_text()
    assert f'<visibility_mask>{LIDAR_MASK}</visibility_mask>' in robot
    assert not DECOR_FLAG & LIDAR_MASK
    for world in ('avant', 'apres'):
        boxes = [aabb(p, g) for _, p, g in lidar_visible(world)]
        boxes = [b for b in boxes if b is not None]
        n_all = sum(1 for _ in elements(world, 'visual'))
        assert n_all < 400, f'{n_all} visuels : la fenêtre Gazebo serait trop lente'
        root = ET.parse(SOURCE / f'worlds/{world}.sdf').getroot()
        for v in root.iter('visual'):
            uri = v.find('geometry/mesh/uri')
            if uri is not None and '/lot_' in uri.text:
                assert int(v.find('visibility_flags').text) == DECOR_FLAG
        for r in scenario.obstacles(SC, damaged=world == 'apres'):
            cx, cy = (r[0] + r[1]) / 2, (r[2] + r[3]) / 2
            assert any(lo[0] <= cx <= hi[0] and lo[1] <= cy <= hi[1] and lo[2] <= LIDAR_HEIGHT <= hi[2]
                       for lo, hi in boxes), (world, r)
