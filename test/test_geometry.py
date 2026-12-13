import math
from pathlib import Path

import numpy as np
import pytest
import yaml

from cyclone_robot import geometry as geo

SC = yaml.safe_load((Path(__file__).parents[1] / 'config/scenario.yaml').read_text())


def test_straight_line_and_spin():
    v, w = geo.body_velocity(5.0, 5.0)
    assert v == pytest.approx(0.165) and w == 0
    v, w = geo.body_velocity(5.0, -5.0)
    assert v == 0 and w == pytest.approx(2 * 0.033 * 5 / 0.287)


def test_full_circle_returns_to_start():
    x, y, th = geo.integrate_pose(0, 0, 0, 0.2, 0.5, 2 * math.pi / 0.5)
    assert (x, y) == pytest.approx((0, 0), abs=1e-9)
    assert th == pytest.approx(2 * math.pi)


def test_metrics():
    assert geo.rmse([3, 4]) == pytest.approx(math.sqrt(12.5))
    assert geo.path_length([(0, 0), (3, 4), (3, 5)]) == pytest.approx(6)
    assert geo.clearance(0, 0, 0, [[0.5, 1, -1, 1]]) == pytest.approx(0.42)


def test_scenario_pois_are_free_and_flood_case():
    solid = [*SC['buildings'].values(), *SC['damage'].values()]
    for p in SC['pois']:
        assert min(geo.point_rect_distance(p['x'], p['y'], r) for r in solid) > 0.35, p['name']
        x0, x1, y0, y1 = SC['flood']
        assert (x0 < p['x'] < x1 and y0 < p['y'] < y1) != p['reachable'], p['name']
    for p in SC['mapping_route']:
        assert min(geo.point_rect_distance(*p, r) for r in SC['buildings'].values()) > 0.35, p


def test_map_quality():
    truth = np.zeros((20, 20), bool)
    truth[:, 10] = True
    grid = np.where(truth, 100, 0)
    q = geo.map_quality(grid, 0.05, (0, 0), truth, 0.05, (0, 0))
    assert q['map_accuracy_pct'] == 100 and q['map_coverage_pct'] == 100
    wrong = np.full((20, 20), -1)
    wrong[:, 2] = 100                       # mur fantôme loin du vrai mur
    assert geo.map_quality(wrong, 0.05, (0, 0), truth, 0.05, (0, 0))['map_occupied_precision_pct'] == 0


def test_no_ambiguous_passage():
    """Chaque passage est soit fermé (< 0,4 m), soit franchissable avec marge (> 0,8 m).

    Le robot fait 0,31 m de large ; un passage de 0,4 à 0,8 m serait planifiable
    mais impossible à suivre sans déclencher l'arrêt d'urgence.
    """
    x0, x1, y0, y1 = SC['bounds']
    walls = [[x0 - .1, x0, y0, y1], [x1, x1 + .1, y0, y1], [x0, x1, y0 - .1, y0], [x0, x1, y1, y1 + .1]]
    rects = {**SC['buildings'], **SC['damage'], **{f'mur{i}': w for i, w in enumerate(walls)}}
    names = list(rects)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            ra, rb = rects[a], rects[b]
            d = math.hypot(max(0, rb[0] - ra[1], ra[0] - rb[1]), max(0, rb[2] - ra[3], ra[2] - rb[3]))
            assert not 0.4 <= d <= 0.8, (a, b, round(d, 2))


def test_costmaps_keep_lidar_points():
    """Nav2 Jazzy rejette par défaut tout point au-dessus de 0 m : le LiDAR est à ~0,17 m."""
    nav = yaml.safe_load((Path(__file__).parents[1] / 'config/nav2.yaml').read_text())
    for name in ('local_costmap', 'global_costmap'):
        src = nav[name][name]['ros__parameters']['obstacle_layer']['scan']
        assert src['max_obstacle_height'] >= 0.5, name


def test_scan_filter_removes_isolated_echoes():
    import sys
    sys.path.insert(0, str(Path(__file__).parents[1] / 'scripts'))
    from scan_injector import filter_ranges
    r = np.full(360, 2.0)
    r[100] = 0.5                 # faux écho isolé (goutte de pluie)
    r[200] = np.inf              # écho perdu isolé
    r[300:310] = 1.0             # vrai obstacle large de 10 faisceaux
    f = filter_ranges(r)
    assert np.isclose(f[100], 2.0) and np.isclose(f[200], 2.0)
    assert np.allclose(f[301:309], 1.0)
