"""Nœud de mission : visite les points d'intérêt, mesure, revient à la base, écrit le rapport JSON.

Paramètres : arch (A/B), case (nominal, debris, pluie, coupure, localisation), route (pois/mapping),
relocalisation, output.
"""
import json
import math

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TwistStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from ..common import maps, scenario
from ..common.geometry import yaw_of
from ..common.paths import share
from .faults import FaultInjector
from .metrics import MissionMetrics, success_rate

GOAL_TIMEOUT = 150.0   # s simulées par point
SAMPLE_PERIOD = 0.2    # s entre deux mesures de la pose


class Mission(BasicNavigator):
    def __init__(self):
        super().__init__('mission')
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.arch = self.declare_parameter('arch', 'A').value
        self.output = self.declare_parameter('output', '/tmp/mission.json').value
        self.case = self.declare_parameter('case', 'nominal').value
        self.route = self.declare_parameter('route', 'pois').value
        self.relocalize = self.declare_parameter('relocalisation', False).value
        damaged = self.declare_parameter('damaged', True).value and self.route == 'pois'
        self.share = share()
        self.sc = scenario.load(self.share)
        self.metrics = MissionMetrics(scenario.obstacles(self.sc, damaged), self.sc['flood'],
                                      ignore_scan=self.case == 'pluie')
        self.faults = FaultInjector(self, self.case, self.arch)
        self.truth, self.slam_map = None, None
        self.state, self.events = 'INIT', []

        self.tf = Buffer()
        TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Odometry, 'ground_truth', self.on_truth, qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, 'safety_state', self.on_state, latched)
        if self.arch == 'B':
            self.create_subscription(OccupancyGrid, 'map', self.on_map, latched)
        self.fault = self.create_publisher(String, 'fault', 10)
        self.initpose = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        self.stop_pub = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.slam_pose = self.create_publisher(PoseWithCovarianceStamped, 'pose', 10)

    # ---------- abonnements et mesures ----------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def log_event(self, text):
        self.events.append([round(self.now(), 1), text])

    def on_truth(self, msg):
        p = msg.pose.pose
        self.truth = (p.position.x, p.position.y, yaw_of(p.orientation))

    def on_scan(self, msg):
        self.metrics.on_ranges(msg.ranges, msg.range_min, msg.range_max)

    def on_map(self, msg):
        self.slam_map = msg

    def on_state(self, msg):
        self.state = msg.data
        self.log_event(msg.data)

    def sample(self):
        if self.truth is None:
            return
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform.translation
            estimate = (t.x, t.y)
        except TransformException:
            estimate = None
        self.metrics.on_pose(*self.truth, estimate)

    def spin_for(self, seconds):
        end = self.now() + seconds
        while self.now() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def grid(self):
        i = self.slam_map.info
        data = np.array(self.slam_map.data, dtype=np.int16).reshape(i.height, i.width)
        return data, round(i.resolution, 3), (i.origin.position.x, i.origin.position.y)

    def map_quality(self):
        if self.slam_map is None:
            return {}
        meta = yaml.safe_load(open(self.share / 'maps/verite_apres.yaml'))
        truth = maps.read_pgm(self.share / 'maps' / meta['image']) == 0
        return maps.map_quality(*self.grid(), truth, meta['resolution'], meta['origin'])

    # ---------- navigation ----------
    def pose(self, x, y):
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.w = 1.0
        return p

    def halt(self):
        self.cancelTask()
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        self.stop_pub.publish(msg)

    def drive(self, x, y, t_mission, safety=True):
        """Retourne 'ok', 'echec', 'timeout', 'capteur' ou 'localisation'."""
        if not self.goToPose(self.pose(x, y)):
            return 'echec'
        start = last = self.now()
        while not self.isTaskComplete():
            debris = self.faults.step(self.now() - t_mission, self.truth)
            if debris:
                self.metrics.add_obstacle(debris)
            if self.now() - last >= SAMPLE_PERIOD:
                self.sample()
                last = self.now()
            if self.state == 'SENSOR_LOSS':
                self.halt()
                return 'capteur'
            if safety and self.state == 'LOCALIZATION_LOST':
                self.halt()
                return 'localisation'
            if self.now() - start > GOAL_TIMEOUT:
                self.halt()
                return 'timeout'
        return 'ok' if self.getResult() == TaskResult.SUCCEEDED else 'echec'

    def recover_localization(self):
        """A : relance la localisation globale d'AMCL puis tourne sur place jusqu'à convergence."""
        if self.arch == 'A':
            from std_srvs.srv import Empty
            cli = self.create_client(Empty, 'reinitialize_global_localization')
            if cli.wait_for_service(timeout_sec=5.0):
                fut = cli.call_async(Empty.Request())
                rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
                self.log_event('relocalisation_globale')
        for _ in range(4):
            if self.state == 'OK':
                break
            self.spin(spin_dist=2 * math.pi, time_allowance=40)
            while not self.isTaskComplete():
                self.sample()
                self.spin_for(SAMPLE_PERIOD)
            self.spin_for(2.0)
        self.log_event(f'relocalisation:{self.state}')

    def plannable(self, x, y):
        path = self.getPath(self.pose(0, 0), self.pose(x, y), use_start=False)
        return path is not None and len(path.poses) > 0

    # ---------- déroulé ----------
    def goals(self):
        if self.route == 'mapping':
            return [{'name': f'm{i}', 'x': p[0], 'y': p[1], 'reachable': True}
                    for i, p in enumerate(self.sc['mapping_route'])]
        return self.sc['pois']

    def visit(self, goals, t0):
        """Visite les points dans l'ordre ; renvoie (résultats, statut)."""
        results, status = [], 'termine'
        for g in goals:
            if not self.plannable(g['x'], g['y']):
                self.spin_for(2.0)
                if not self.plannable(g['x'], g['y']):
                    results.append({**g, 'result': 'inaccessible', 'error_m': None,
                                    't_end': round(self.now() - t0, 1)})
                    self.get_logger().warn(f"{g['name']} inaccessible : point abandonné")
                    continue
            r = self.drive(g['x'], g['y'], t0, safety=self.route != 'mapping')
            err = math.dist(self.truth[:2], (g['x'], g['y']))
            results.append({**g, 'result': r, 'error_m': round(err, 3), 't_end': round(self.now() - t0, 1)})
            self.get_logger().info(f"{g['name']} : {r} (écart réel {err:.2f} m, position réelle "
                                   f"{self.truth[0]:.2f} {self.truth[1]:.2f} {self.truth[2]:.2f})")
            if r == 'capteur':
                return results, 'arret_sur_capteur'
            if r == 'localisation':
                return results, 'arret_sur_localisation'
        return results, status

    def go_home(self, status, t0):
        """Retour à la base, sauf sans capteur (le robot reste arrêté, en sécurité)."""
        if status == 'arret_sur_capteur':
            return None
        if status == 'arret_sur_localisation':
            self.spin_for(3.0)
            if self.relocalize:
                self.recover_localization()
        bx, by = self.sc['base'][:2]
        r = self.drive(bx, by, t0, safety=False)
        self.get_logger().info(f"base : {r} (position réelle {self.truth[0]:.2f} {self.truth[1]:.2f})")
        return r == 'ok' and math.dist(self.truth[:2], (bx, by)) < 0.5

    def run(self):
        self._waitForNodeToActivate('bt_navigator')
        while self.truth is None or self.state == 'INIT':
            rclpy.spin_once(self, timeout_sec=0.1)
        self.spin_for(5.0)      # cartes et filtres chargés
        t0 = self.now()
        self.metrics.reset()
        goals = self.goals()
        results, status = self.visit(goals, t0)
        returned = self.go_home(status, t0)
        self.spin_for(1.0)
        before = self.truth
        self.spin_for(2.0)
        stopped = math.dist(before[:2], self.truth[:2]) < 0.02
        self.write_report(goals, results, status, returned, stopped, t0)

    def write_report(self, goals, results, status, returned, stopped, t0):
        reached, n_reach, success = success_rate(goals, results, returned)
        m = self.metrics
        report = {
            'arch': self.arch, 'case': self.case, 'status': status, 't0_sim': round(t0, 3),
            'success_rate': round(100 * success, 1),
            'mission_success': bool(reached == n_reach and returned and not m.collisions
                                    and not m.flood_entries),
            'time_s': round(self.now() - t0, 1),
            **m.summary(),
            'returned': returned, 'safe_stop': status.startswith('arret'), 'stopped_at_end': stopped,
            **(self.map_quality() if self.case == 'nominal' and self.route == 'pois' else {}),
            'goals': results, 'events': self.events,
            'trajectory': [[round(v, 3) for v in p] for p in m.traj],
        }
        if self.arch == 'B' and self.slam_map is not None:
            # carte produite pendant l'essai, à côté du rapport
            maps.save_map(self.output.rsplit('.', 1)[0], *self.grid())
        json.dump(report, open(self.output, 'w'), indent=1)
        self.get_logger().info(f"MISSION {status} : succès {report['success_rate']} %, "
                               f"{report['time_s']} s, RMSE {report['loc_rmse_m']} m")


def main():
    rclpy.init()
    node = Mission()
    try:
        node.run()
    finally:
        node.destroy_node()
