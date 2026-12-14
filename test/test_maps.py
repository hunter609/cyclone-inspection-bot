import numpy as np

from cyclone_robot.common.maps import map_quality, read_pgm, save_map


def test_map_quality():
    truth = np.zeros((20, 20), bool)
    truth[:, 10] = True
    grid = np.where(truth, 100, 0)
    q = map_quality(grid, 0.05, (0, 0), truth, 0.05, (0, 0))
    assert q['map_accuracy_pct'] == 100 and q['map_coverage_pct'] == 100
    wrong = np.full((20, 20), -1)
    wrong[:, 2] = 100                       # mur fantôme loin du vrai mur
    assert map_quality(wrong, 0.05, (0, 0), truth, 0.05, (0, 0))['map_occupied_precision_pct'] == 0


def test_save_and_read_map(tmp_path):
    grid = np.full((4, 6), -1)
    grid[0, :] = 0
    grid[3, 2] = 100
    save_map(tmp_path / 'carte', grid, 0.05, (1.0, -2.0))
    img = read_pgm(tmp_path / 'carte.pgm')
    assert img.shape == (4, 6)
    assert img[3, 2] == 0 and img[0, 0] == 254 and img[1, 1] == 205   # ligne 0 en bas
    assert 'origin: [1.000, -2.000, 0.0]' in (tmp_path / 'carte.yaml').read_text()
