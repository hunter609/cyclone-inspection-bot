"""Figures du rapport : scène, cartes, comparaison A/B, trajectoires."""
import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

from ..common.maps import read_pgm  # noqa: E402
from ..common.paths import SOURCE  # noqa: E402
from .data import METRICS, RESULTS, trajectories  # noqa: E402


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


def _save(fig, name):
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=150)
    plt.close(fig)


def scene(sc):
    fig, ax = plt.subplots(figsize=(7, 5.8))
    draw_scene(ax, sc)
    ax.plot(*sc['base'][:2], 's', color='tab:orange', ms=10)
    ax.annotate('base', sc['base'][:2], fontsize=8)
    _save(fig, 'scene_apres.png')


def maps():
    items = [('Carte d\'avant (utilisée par A)', SOURCE / 'maps' / 'carte_avant.pgm')]
    first_b = sorted((RESULTS / 'raw').glob('essai_B_*.pgm'))
    if first_b:
        items.append(('Carte construite par B (essai 0)', first_b[0]))
    items.append(('Carte vraie après le cyclone', SOURCE / 'maps' / 'verite_apres.pgm'))
    fig, axes = plt.subplots(1, len(items), figsize=(4.2 * len(items), 3.8))
    for ax, (title, f) in zip(axes, items):
        ax.imshow(read_pgm(f), cmap='gray', origin='lower', vmin=0, vmax=255)
        ax.set_title(title, fontsize=10)
        ax.axis('off')
    _save(fig, 'cartes.png')


def comparison(trials):
    fig, axes = plt.subplots(2, 3, figsize=(11, 6.5))
    for ax, (col, label) in zip(axes.flat, METRICS.items()):
        data = [trials[trials.arch == a][col].dropna() for a in ('A', 'B')]
        ax.boxplot(data, labels=['A (AMCL)', 'B (SLAM)'])
        for i, d in enumerate(data, 1):
            ax.plot([i] * len(d), d, 'k.', alpha=0.5)
        ax.set_title(label, fontsize=10)
    _save(fig, 'comparaison_AB.png')


def trajectories_figure(sc):
    fig, axes = plt.subplots(1, 2, figsize=(12, 5.5))
    for ax, arch in zip(axes, 'AB'):
        draw_scene(ax, sc)
        for t in trajectories(arch):
            ax.plot([p[0] for p in t], [p[1] for p in t], lw=0.8, alpha=0.7)
        ax.set_title(f'Trajectoires réelles, architecture {arch}')
    _save(fig, 'trajectoires.png')
