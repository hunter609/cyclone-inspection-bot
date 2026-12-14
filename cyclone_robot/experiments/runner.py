"""Un essai = une simulation neuve (ros2 launch) + enregistrement rosbag2, jusqu'au rapport JSON."""
import json
import os
import shutil
import signal
import subprocess
import time
from pathlib import Path

from ..common.paths import SOURCE

RESULTS = SOURCE / 'results'
TOPICS = ['/clock', '/scan', '/tf', '/tf_static', '/odom', '/imu', '/ground_truth', '/cmd_vel', '/map',
          '/plan', '/amcl_pose', '/pose', '/safety_state', '/fault', '/collision_monitor_state', '/speed_limit']
# domaine et partition à part : les essais n'interfèrent pas avec une démo ouverte
ENV = {**os.environ, 'ROS_DOMAIN_ID': '42', 'GZ_PARTITION': 'cyclone_essais',
       'FASTDDS_BUILTIN_TRANSPORTS': 'UDPv4'}
STARTUP_TIMEOUT = 90   # s réelles pour que Nav2 soit actif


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
        result = _attempt(name, launch_args, record, save_map, timeout, managers)
        if result != 'startup':
            return result
        print(f'{name}: démarrage de Nav2 bloqué, tentative {attempt}/3', flush=True)
    return None


def _attempt(name, launch_args, record, save_map, timeout, managers):
    out = RESULTS / 'raw' / f'{name}.json'
    log_path = RESULTS / 'logs' / f'{name}.log'
    out.parent.mkdir(parents=True, exist_ok=True)
    log_path.parent.mkdir(exist_ok=True)
    out.unlink(missing_ok=True)
    log = open(log_path, 'w')
    args = [f'{k}:={v}' for k, v in {**launch_args, 'output': out}.items()]
    bag = _record(name, log) if record else None
    sim = subprocess.Popen(['ros2', 'launch', 'cyclone_robot', 'bringup.launch.py', *args],
                           env=ENV, stdout=log, stderr=log, start_new_session=True)
    start = time.time()
    try:
        while not out.exists() and sim.poll() is None and time.time() - start < timeout:
            time.sleep(2)
            text = log_path.read_text(errors='ignore')
            if 'process has died' in text and not out.exists():   # pas les arrêts de fin de mission
                print(f'{name}: un nœud est mort', flush=True)
                break
            if time.time() - start > STARTUP_TIMEOUT and text.count('Managed nodes are active') < managers:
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
        _copy_map(out, save_map)
    _print_summary(name, r, time.time() - start)
    return r


def _record(name, log):
    bag_dir = RESULTS / 'bags' / name
    shutil.rmtree(bag_dir, ignore_errors=True)
    bag_dir.parent.mkdir(exist_ok=True)
    return subprocess.Popen(['ros2', 'bag', 'record', '-s', 'mcap', '--use-sim-time', '-o', str(bag_dir), *TOPICS],
                            env=ENV, stdout=log, stderr=log, start_new_session=True)


def _copy_map(report, stem):
    pgm = report.with_suffix('.pgm')
    shutil.copy(pgm, f'{stem}.pgm')
    yaml_text = report.with_suffix('.yaml').read_text().replace(pgm.name, f'{Path(stem).name}.pgm')
    Path(f'{stem}.yaml').write_text(yaml_text)


def _print_summary(name, r, wall):
    failed = [(g['name'], g['result']) for g in r['goals'] if g['result'] != 'ok']
    print(f"{name}: {r['status']} succès={r['success_rate']}% t={r['time_s']}s L={r['path_length_m']}m "
          f"rmse={r['loc_rmse_m']} dmin={r['min_clearance_m']} coll={r['collisions']} "
          f"flood={r['flood_entries']} [{wall:.0f}s réelles] {failed}", flush=True)
