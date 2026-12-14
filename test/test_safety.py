import numpy as np

from cyclone_robot.safety.scan_filter import filter_ranges, rain
from cyclone_robot.safety.states import LOCALIZATION_LOST, OK, SENSOR_LOSS, safety_state


def test_scan_filter_removes_isolated_echoes():
    r = np.full(360, 2.0)
    r[100] = 0.5                 # faux écho isolé (goutte de pluie)
    r[200] = np.inf              # écho perdu isolé
    r[300:310] = 1.0             # vrai obstacle large de 10 faisceaux
    f = filter_ranges(r)
    assert np.isclose(f[100], 2.0) and np.isclose(f[200], 2.0)
    assert np.allclose(f[301:309], 1.0)


def test_rain_degrades_the_scan():
    r = rain(np.full(3600, 2.0), np.random.default_rng(0))
    lost = np.isinf(r).mean()
    assert 0.08 < lost < 0.12
    assert (r < 1.6).sum() > 10              # gouttes vues de près


def test_safety_state_priorities():
    assert safety_state(10.0, 9.5, 0.1) == OK
    assert safety_state(10.0, 9.5, 2.0) == LOCALIZATION_LOST
    assert safety_state(10.0, 8.0, 2.0) == SENSOR_LOSS       # le capteur prime
