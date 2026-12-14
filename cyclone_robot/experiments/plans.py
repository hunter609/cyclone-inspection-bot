"""Plans d'expérience : carte d'avant, essais A/B, cas limites, améliorations.

  run_trials.py trials        # 10 essais A + 10 essais B (monde après)
  run_trials.py cases         # cas limites pour A et B
  run_trials.py map           # construit la carte d'avant par SLAM
  run_trials.py one --arch B  # un essai de test
  run_trials.py improve       # filtre LiDAR et relocalisation globale
"""
import argparse
import random
import signal

from ..common.paths import SOURCE
from .runner import run_one

LIMIT_CASES = ('debris', 'pluie', 'coupure', 'localisation')


def start_pose(i):
    """Position de départ légèrement différente à chaque essai, identique pour A et B."""
    rng = random.Random(1000 + i)
    return {'x': round(rng.uniform(-0.15, 0.15), 3), 'y': round(rng.uniform(-0.15, 0.15), 3),
            'yaw': round(rng.uniform(-0.17, 0.17), 3)}


def build_map(_):
    run_one('carte_avant', {'arch': 'B', 'world': 'avant', 'route': 'mapping'}, record=False,
            save_map=SOURCE / 'maps' / 'carte_avant', timeout=1500)


def one(a):
    for arch in a.arch:
        run_one(f'test_{arch}_{a.case}', {'arch': arch, 'case': a.case, **start_pose(a.first)}, record=a.bag)


def trials(a):
    for i in range(a.first, a.first + a.n):
        for arch in a.arch:        # A et B alternés : mêmes conditions machine
            run_one(f'essai_{arch}_{i:02d}', {'arch': arch, **start_pose(i)}, record=a.bag)


def cases(a):
    for case in LIMIT_CASES:
        for arch in a.arch:
            run_one(f'cas_{case}_{arch}', {'arch': arch, 'case': case, **start_pose(0)}, record=a.bag)


def improve(a):
    """Améliorations testées à part (préfixe amel_) : filtre LiDAR et relocalisation globale."""
    for arch in 'BA':
        run_one(f'amel_pluie_filtre_{arch}', {'arch': arch, 'case': 'pluie', 'filtre_lidar': 'true',
                                              **start_pose(0)}, record=a.bag)
    for arch in 'AB':
        run_one(f'amel_localisation_reloc_{arch}', {'arch': arch, 'case': 'localisation',
                                                     'relocalisation': 'true', **start_pose(0)}, record=a.bag)
    for i in range(a.first, a.first + a.n):     # le filtre ne dégrade-t-il pas le cas nominal ?
        run_one(f'amel_nominal_filtre_B_{i:02d}', {'arch': 'B', 'filtre_lidar': 'true', **start_pose(i)},
                record=a.bag)


PLANS = {'map': build_map, 'one': one, 'trials': trials, 'cases': cases, 'improve': improve}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('what', choices=list(PLANS))
    ap.add_argument('--arch', default='AB')
    ap.add_argument('-n', type=int, default=10)
    ap.add_argument('--first', type=int, default=0)
    ap.add_argument('--case', default='nominal')
    ap.add_argument('--no-bag', dest='bag', action='store_false')
    a = ap.parse_args(argv)
    # un arrêt externe doit quand même passer par les blocs finally
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(SystemExit(1)))
    PLANS[a.what](a)
