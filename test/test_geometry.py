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
