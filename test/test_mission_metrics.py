import pytest

from cyclone_robot.mission.metrics import MissionMetrics, success_rate

WALL = [1.0, 2.0, -1.0, 1.0]
FLOOD = [-3.0, -2.0, -1.0, 1.0]


def test_contact_and_flood_are_counted_once_per_entry():
    m = MissionMetrics([WALL], FLOOD)
    for x in (0.0, 0.93, 0.95, 0.0, 0.93):        # deux contacts distincts (avant du robot à x + 0,08)
        m.on_pose(x, 0.0, 0.0)
    for x in (-2.5, -2.4, 0.0, -2.5):              # deux entrées dans l'eau
        m.on_pose(x, 0.0, 0.0)
    s = m.summary()
    assert s['collisions'] == 2 and s['flood_entries'] == 2
    assert s['min_clearance_m'] == 0


def test_rmse_and_scan_minimum():
    m = MissionMetrics([WALL], FLOOD)
    m.on_pose(0, 0, 0, estimate=(0.3, 0.4))
    m.on_ranges([0.1, 0.8, 2.0, float('inf')], 0.12, 3.5)
    s = m.summary()
    assert s['loc_rmse_m'] == pytest.approx(0.5) and s['min_scan_m'] == pytest.approx(0.8)
    rain = MissionMetrics([WALL], FLOOD, ignore_scan=True)
    rain.on_ranges([0.5], 0.12, 3.5)
    assert rain.summary()['min_scan_m'] is None


def test_success_rate_counts_return_and_ignores_unreachable():
    goals = [{'reachable': True}, {'reachable': True}, {'reachable': False}]
    results = [{'reachable': True, 'result': 'ok', 'error_m': 0.2},
               {'reachable': True, 'result': 'timeout', 'error_m': 1.0},
               {'reachable': False, 'result': 'inaccessible', 'error_m': None}]
    reached, n, rate = success_rate(goals, results, returned=True)
    assert (reached, n) == (1, 2) and rate == pytest.approx(2 / 3)
