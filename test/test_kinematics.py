import math

import pytest

from cyclone_robot.kinematics.model import body_velocity, integrate_pose


def test_straight_line_and_spin():
    v, w = body_velocity(5.0, 5.0)
    assert v == pytest.approx(0.165) and w == 0
    v, w = body_velocity(5.0, -5.0)
    assert v == 0 and w == pytest.approx(2 * 0.033 * 5 / 0.287)


def test_full_circle_returns_to_start():
    x, y, th = integrate_pose(0, 0, 0, 0.2, 0.5, 2 * math.pi / 0.5)
    assert (x, y) == pytest.approx((0, 0), abs=1e-9)
    assert th == pytest.approx(2 * math.pi)


def test_straight_line_integration():
    assert integrate_pose(1, 2, math.pi / 2, 0.2, 0.0, 5) == pytest.approx((1, 3, math.pi / 2))
