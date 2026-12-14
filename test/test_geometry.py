import math

import pytest

from cyclone_robot.common import geometry as geo


def test_metrics():
    assert geo.rmse([3, 4]) == pytest.approx(math.sqrt(12.5))
    assert math.isnan(geo.rmse([]))
    assert geo.path_length([(0, 0), (3, 4), (3, 5)]) == pytest.approx(6)
    assert geo.clearance(0, 0, 0, [[0.5, 1, -1, 1]]) == pytest.approx(0.42)


def test_point_rect_distance():
    r = [0, 1, 0, 1]
    assert geo.point_rect_distance(0.5, 0.5, r) == 0
    assert geo.point_rect_distance(2, 1, r) == pytest.approx(1)
    assert geo.point_rect_distance(2, 2, r) == pytest.approx(math.sqrt(2))
