#!/usr/bin/env python3
"""Lance des essais automatiques (une simulation neuve par essai) avec enregistrement rosbag2.

  run_trials.py trials        # 10 essais A + 10 essais B (monde après)
  run_trials.py cases         # cas limites pour A et B
  run_trials.py map           # construit la carte d'avant par SLAM
"""
import argparse
import json
import os
import random
import shutil
import signal
import subprocess
import time
from pathlib import Path

PKG = Path(__file__).resolve().parents[1]
RESULTS = PKG / 'results'
TOPICS = ['/clock', '/scan', '/tf', '/tf_static', '/odom', '/imu', '/ground_truth', '/cmd_vel', '/map',
          '/plan', '/amcl_pose', '/pose', '/safety_state', '/fault', '/collision_monitor_state', '/speed_limit']
ENV = {**os.environ, 'ROS_DOMAIN_ID': '42', 'GZ_PARTITION': 'cyclone_essais',
       'FASTDDS_BUILTIN_TRANSPORTS': 'UDPv4'}


def stop(proc, sig=signal.SIGINT):
    """Arrête uniquement le groupe de processus démarré par ce script."""
    for s, wait in ((sig, 15), (signal.SIGTERM, 8), (signal.SIGKILL, 5)):
        try:
            os.killpg(proc.pid, s)
        except ProcessLookupError:
            return
        end = time.time() + wait
        while time.time() < end:
            proc.poll()
            try:
                os.killpg(proc.pid, 0)
            except ProcessLookupError:
                return
            time.sleep(0.3)


def run_one(name, launch_args, record=True, save_map=None, timeout=2400):
    """Un essai ; relancé si Nav2 ne démarre pas (panne d'infrastructure, pas du robot)."""
    managers = 3 if launch_args['arch'] == 'A' else 2
    for attempt in (1, 2, 3):
        result = attempt_run(name, launch_args, record, save_map, timeout, managers)
        if result != 'startup':
            return result
        print(f'{name}: démarrage de Nav2 bloqué, tentative {attempt}/3', flush=True)
    return None


def attempt_run(name, launch_args, record, save_map, timeout, managers):
    out = RESULTS / 'raw' / f'{name}.json'
    out.parent.mkdir(parents=True, exist_ok=True)
    (RESULTS / 'logs').mkdir(exist_ok=True)
    out.unlink(missing_ok=True)
    log = open(RESULTS / 'logs' / f'{name}.log', 'w')
    args = [f'{k}:={v}' for k, v in {**launch_args, 'output': out}.items()]
    bag = None
    if record:
        bag_dir = RESULTS / 'bags' / name
        shutil.rmtree(bag_dir, ignore_errors=True)
        bag_dir.parent.mkdir(exist_ok=True)
        bag = subprocess.Popen(['ros2', 'bag', 'record', '-s', 'mcap', '--use-sim-time', '-o', str(bag_dir),
                                *TOPICS], env=ENV, stdout=log, stderr=log, start_new_session=True)
    sim = subprocess.Popen(['ros2', 'launch', 'cyclone_robot', 'bringup.launch.py', *args],
                           env=ENV, stdout=log, stderr=log, start_new_session=True)
    start = time.time()
    try:
        while not out.exists() and sim.poll() is None and time.time() - start < timeout:
            time.sleep(2)
            text = (RESULTS / 'logs' / f'{name}.log').read_text(errors='ignore')
            if 'process has died' in text and not out.exists():   # pas les arrêts de fin de mission
                print(f'{name}: un nœud est mort', flush=True)
                break
            if time.time() - start > 90 and text.count('Managed nodes are active') < managers:
                return 'startup'
        time.sleep(3)
    finally:
        stop(sim)
        if bag:
            stop(bag)
    if not out.exists():
        print(f'{name}: ÉCHEC INFRASTRUCTURE (voir results/logs/{name}.log)', flush=True)
        return None
    r = json.loads(out.read_text())
    if save_map:
        pgm = out.with_suffix('.pgm')
        shutil.copy(pgm, f'{save_map}.pgm')
        Path(f'{save_map}.yaml').write_text(out.with_suffix('.yaml').read_text().replace(pgm.name, f'{Path(save_map).name}.pgm'))
    print(f"{name}: {r['status']} succès={r['success_rate']}% t={r['time_s']}s L={r['path_length_m']}m "
          f"rmse={r['loc_rmse_m']} dmin={r['min_clearance_m']} coll={r['collisions']} "
          f"flood={r['flood_entries']} [{time.time()-start:.0f}s réelles] "
          f"{[(g['name'], g['result']) for g in r['goals'] if g['result'] != 'ok']}", flush=True)
    return r


def start_pose(i):
    """Position de départ légèrement différente à chaque essai, identique pour A et B."""
    rng = random.Random(1000 + i)
    return {'x': round(rng.uniform(-0.15, 0.15), 3), 'y': round(rng.uniform(-0.15, 0.15), 3),
            'yaw': round(rng.uniform(-0.17, 0.17), 3)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('what', choices=['map', 'trials', 'cases', 'one', 'improve'])
    ap.add_argument('--arch', default='AB')
    ap.add_argument('-n', type=int, default=10)
    ap.add_argument('--first', type=int, default=0)
    ap.add_argument('--case', default='nominal')
    ap.add_argument('--no-bag', action='store_true')
    a = ap.parse_args()
    # un arrêt externe doit quand même passer par les blocs finally
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(SystemExit(1)))
    if a.what == 'map':
        run_one('carte_avant', {'arch': 'B', 'world': 'avant', 'route': 'mapping'}, record=False,
                save_map=PKG / 'maps' / 'carte_avant', timeout=1500)
    elif a.what == 'one':
        for arch in a.arch:
            run_one(f'test_{arch}_{a.case}', {'arch': arch, 'case': a.case, **start_pose(a.first)},
                    record=not a.no_bag)
    elif a.what == 'trials':
        for i in range(a.first, a.first + a.n):
            for arch in a.arch:        # A et B alternés : mêmes conditions machine
                run_one(f'essai_{arch}_{i:02d}', {'arch': arch, **start_pose(i)}, record=not a.no_bag)
    elif a.what == 'improve':
        # améliorations testées à part (préfixe amel_) : filtre LiDAR et relocalisation globale
        for arch in 'BA':
            run_one(f'amel_pluie_filtre_{arch}', {'arch': arch, 'case': 'pluie', 'filtre_lidar': 'true',
                                                  **start_pose(0)}, record=not a.no_bag)
        for arch in 'AB':
            run_one(f'amel_localisation_reloc_{arch}', {'arch': arch, 'case': 'localisation',
                                                         'relocalisation': 'true', **start_pose(0)},
                    record=not a.no_bag)
        for i in range(a.first, a.first + a.n):     # le filtre ne dégrade-t-il pas le cas nominal ?
            run_one(f'amel_nominal_filtre_B_{i:02d}', {'arch': 'B', 'filtre_lidar': 'true', **start_pose(i)},
                    record=not a.no_bag)
    else:
        for case in ('debris', 'pluie', 'coupure', 'localisation'):
            for arch in a.arch:
                run_one(f'cas_{case}_{arch}', {'arch': arch, 'case': case, **start_pose(0)},
                        record=not a.no_bag)


if __name__ == '__main__':
    main()
