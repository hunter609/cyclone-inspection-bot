"""Chargement et résumé statistique des rapports d'essais (results/raw/*.json)."""
import json

import pandas as pd

from ..common.paths import SOURCE

RESULTS = SOURCE / 'results'
METRICS = {'success_rate': 'Taux de succès (%)', 'time_s': 'Temps de mission (s)',
           'path_length_m': 'Longueur du trajet (m)', 'min_scan_m': 'Distance min. LiDAR (m)',
           'min_clearance_m': 'Dégagement min. réel (m)', 'loc_rmse_m': 'RMSE de localisation (m)'}
WELCH_METRICS = ('time_s', 'path_length_m', 'min_clearance_m', 'loc_rmse_m')


def load(pattern):
    rows = []
    for f in sorted((RESULTS / 'raw').glob(pattern)):
        r = json.loads(f.read_text())
        rows.append({'essai': f.stem, **{k: v for k, v in r.items()
                                         if k not in ('goals', 'events', 'trajectory')},
                     'echecs': ' '.join(f"{g['name']}:{g['result']}" for g in r['goals']
                                        if g['result'] != 'ok')})
    return pd.DataFrame(rows)


def trajectories(arch):
    for f in sorted((RESULTS / 'raw').glob(f'essai_{arch}_*.json')):
        yield json.loads(f.read_text())['trajectory']


def summary(trials):
    """Moyenne et écart-type par architecture."""
    cols = [*METRICS, 'collisions', 'flood_entries'] + [c for c in trials.columns if c.startswith('map_')]
    g = trials.groupby('arch')
    out = pd.DataFrame({'n': g.size(), 'missions_reussies': g.mission_success.sum()})
    for c in cols:
        out[f'{c}_moy'] = g[c].mean().round(3)
        out[f'{c}_ec'] = g[c].std().round(3)
    return out


def welch_tests(trials):
    """Test de Welch (variances inégales) entre A et B pour chaque métrique continue."""
    from scipy.stats import ttest_ind
    tests = []
    for c in WELCH_METRICS:
        a, b = trials[trials.arch == 'A'][c], trials[trials.arch == 'B'][c]
        if len(a) > 1 and len(b) > 1:
            t = ttest_ind(a, b, equal_var=False)
            tests.append({'metrique': c, 'moyenne_A': round(a.mean(), 3), 'moyenne_B': round(b.mean(), 3),
                          'ecart_B_moins_A': round(b.mean() - a.mean(), 3), 'p_welch': float(f'{t.pvalue:.2g}')})
    return pd.DataFrame(tests)
