#!/usr/bin/env python3
"""Résume results/raw/*.json : CSV, moyenne ± écart-type et graphiques A contre B."""
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import pandas as pd
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

PKG = Path(__file__).resolve().parents[1]
RES = PKG / 'results'
METRICS = {'success_rate': 'Taux de succès (%)', 'time_s': 'Temps de mission (s)',
           'path_length_m': 'Longueur du trajet (m)', 'min_scan_m': 'Distance min. LiDAR (m)',
           'min_clearance_m': 'Dégagement min. réel (m)', 'loc_rmse_m': 'RMSE de localisation (m)'}


def load(pattern):
    rows = []
    for f in sorted((RES / 'raw').glob(pattern)):
        r = json.loads(f.read_text())
        rows.append({'essai': f.stem, **{k: v for k, v in r.items()
                                         if k not in ('goals', 'events', 'trajectory')},
                     'echecs': ' '.join(f"{g['name']}:{g['result']}" for g in r['goals']
                                        if g['result'] != 'ok')})
    return pd.DataFrame(rows)


def draw_scene(ax, sc):
    def rect(r, color, alpha=1.0):
        ax.add_patch(plt.Rectangle((r[0], r[2]), r[1] - r[0], r[3] - r[2], color=color, alpha=alpha))
    for r in sc['buildings'].values():
        rect(r, '0.6')
    for r in sc['damage'].values():
        rect(r, 'saddlebrown')
    rect(sc['flood'], 'tab:blue', 0.3)
    rect(sc['mud'], 'peru', 0.3)
    for p in sc['pois']:
        ax.plot(p['x'], p['y'], 'g*' if p['reachable'] else 'rx', ms=10)
        ax.annotate(p['name'], (p['x'], p['y']), fontsize=8)
    x0, x1, y0, y1 = sc['bounds']
    ax.set(xlim=(x0, x1), ylim=(y0, y1), aspect='equal', xlabel='x (m)', ylabel='y (m)')


def figures_monde(sc):
    fig, ax = plt.subplots(figsize=(7, 5.8))
    draw_scene(ax, sc)
    ax.plot(*sc['base'][:2], 's', color='tab:orange', ms=10)
    ax.annotate('base', sc['base'][:2], fontsize=8)
    fig.tight_layout()
    fig.savefig(RES / 'scene_apres.png', dpi=150)
    plt.close(fig)


def figure_cartes():
    from cyclone_robot.geometry import read_pgm
    maps = [('Carte d\'avant (utilisée par A)', PKG / 'maps' / 'carte_avant.pgm')]
    last_b = sorted((RES / 'raw').glob('essai_B_*.pgm'))
    if last_b:
        maps.append(('Carte construite par B (essai 0)', last_b[0]))
    maps.append(('Carte vraie après le cyclone', PKG / 'maps' / 'verite_apres.pgm'))
    fig, axes = plt.subplots(1, len(maps), figsize=(4.2 * len(maps), 3.8))
    for ax, (title, f) in zip(axes, maps):
        ax.imshow(read_pgm(f), cmap='gray', origin='lower', vmin=0, vmax=255)
        ax.set_title(title, fontsize=10)
        ax.axis('off')
    fig.tight_layout()
    fig.savefig(RES / 'cartes.png', dpi=150)
    plt.close(fig)


def main():
    sc = yaml.safe_load((PKG / 'config/scenario.yaml').read_text())
    figures_monde(sc)
    figure_cartes()
    trials = load('essai_*.json')
    if trials.empty:
        raise SystemExit('Aucun essai dans results/raw')
    trials.to_csv(RES / 'essais.csv', index=False)
    cases = load('cas_*.json')
    if not cases.empty:
        cases.to_csv(RES / 'cas_limites.csv', index=False)

    cols = [*METRICS, 'collisions', 'flood_entries']
    cols += [c for c in trials.columns if c.startswith('map_')]
    g = trials.groupby('arch')
    summary = pd.DataFrame({'n': g.size(), 'missions_reussies': g.mission_success.sum()})
    for c in cols:
        summary[f'{c}_moy'] = g[c].mean().round(3)
        summary[f'{c}_ec'] = g[c].std().round(3)
    summary.T.to_csv(RES / 'resume.csv', header=[f'arch_{a}' for a in summary.index])
    print(summary.T.to_string())
    from scipy.stats import ttest_ind
    tests = []
    for c in ('time_s', 'path_length_m', 'min_clearance_m', 'loc_rmse_m'):
        a, b = trials[trials.arch == 'A'][c], trials[trials.arch == 'B'][c]
        if len(a) > 1 and len(b) > 1:
            t = ttest_ind(a, b, equal_var=False)
            tests.append({'metrique': c, 'moyenne_A': round(a.mean(), 3), 'moyenne_B': round(b.mean(), 3),
                          'ecart_B_moins_A': round(b.mean() - a.mean(), 3), 'p_welch': float(f'{t.pvalue:.2g}')})
    pd.DataFrame(tests).to_csv(RES / 'tests_welch.csv', index=False)
    print(pd.DataFrame(tests).to_string(index=False))

    fig, axes = plt.subplots(2, 3, figsize=(11, 6.5))
    for ax, (col, label) in zip(axes.flat, METRICS.items()):
        data = [trials[trials.arch == a][col].dropna() for a in ('A', 'B')]
        ax.boxplot(data, labels=['A (AMCL)', 'B (SLAM)'])
        for i, d in enumerate(data, 1):
            ax.plot([i] * len(d), d, 'k.', alpha=0.5)
        ax.set_title(label, fontsize=10)
    fig.tight_layout()
    fig.savefig(RES / 'comparaison_AB.png', dpi=150)

    fig, axes = plt.subplots(1, 2, figsize=(12, 5.5))
    for ax, arch in zip(axes, 'AB'):
        draw_scene(ax, sc)
        for f in sorted((RES / 'raw').glob(f'essai_{arch}_*.json')):
            t = json.loads(f.read_text())['trajectory']
            ax.plot([p[0] for p in t], [p[1] for p in t], lw=0.8, alpha=0.7)
        ax.set_title(f'Trajectoires réelles, architecture {arch}')
    fig.tight_layout()
    fig.savefig(RES / 'trajectoires.png', dpi=150)


if __name__ == '__main__':
    main()
