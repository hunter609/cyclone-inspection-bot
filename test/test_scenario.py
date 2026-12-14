"""Cohérence du quartier (config/scenario.yaml) et de la configuration Nav2."""
import math

import yaml

from cyclone_robot.common import geometry as geo
from cyclone_robot.common import scenario
from cyclone_robot.common.paths import SOURCE

SC = scenario.load()


def test_scenario_pois_are_free_and_flood_case():
    solid = [*SC['buildings'].values(), *SC['damage'].values()]
    for p in SC['pois']:
        assert min(geo.point_rect_distance(p['x'], p['y'], r) for r in solid) > 0.35, p['name']
        assert scenario.in_rect(p['x'], p['y'], SC['flood']) != p['reachable'], p['name']
    for p in SC['mapping_route']:
        assert min(geo.point_rect_distance(*p, r) for r in SC['buildings'].values()) > 0.35, p


def test_no_ambiguous_passage():
    """Chaque passage est soit fermé (< 0,4 m), soit franchissable avec marge (> 0,8 m).

    Le robot fait 0,31 m de large ; un passage de 0,4 à 0,8 m serait planifiable
    mais impossible à suivre sans déclencher l'arrêt d'urgence.
    """
    rects = {**SC['buildings'], **SC['damage'], **scenario.walls(SC)}
    names = list(rects)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            ra, rb = rects[a], rects[b]
            d = math.hypot(max(0, rb[0] - ra[1], ra[0] - rb[1]), max(0, rb[2] - ra[3], ra[2] - rb[3]))
            assert not 0.4 <= d <= 0.8, (a, b, round(d, 2))


def test_potholes_stay_in_the_streets():
    solid = scenario.obstacles(SC)
    for x, y, r, _ in SC['decor']['nids_de_poule']:
        assert min(geo.point_rect_distance(x, y, o) for o in solid) > r, (x, y)
        assert not scenario.in_rect(x, y, SC['flood']) and not scenario.in_rect(x, y, SC['mud'])


def test_costmaps_keep_lidar_points():
    """Nav2 Jazzy rejette par défaut tout point au-dessus de 0 m : le LiDAR est à ~0,13 m."""
    nav = yaml.safe_load((SOURCE / 'config/nav2.yaml').read_text())
    for name in ('local_costmap', 'global_costmap'):
        src = nav[name][name]['ros__parameters']['obstacle_layer']['scan']
        assert src['max_obstacle_height'] >= 0.5, name
