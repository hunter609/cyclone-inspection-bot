#!/usr/bin/env python3
"""Mission d'inspection : visite les points d'intérêt, mesure, revient à la base.

Cas (paramètre case) : nominal, debris, pluie, coupure, localisation.
"""
import json
import math
import subprocess
import time

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TwistStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from cyclone_robot import geometry as geo

GOAL_TIMEOUT = 150.0   # s simulées par point


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Mission(BasicNavigator):
    def __init__(self):
        super().__init__('mission')
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.arch = self.declare_parameter('arch', 'A').value
        self.output = self.declare_parameter('output', '/tmp/mission.json').value
        self.case = self.declare_parameter('case', 'nominal').value
        self.route = self.declare_parameter('route', 'pois').value
        self.relocalize = self.declare_parameter('relocalisation', False).value
        share = get_package_share_directory('cyclone_robot')
        self.sc = yaml.safe_load(open(f'{share}/config/scenario.yaml'))
        x0, x1, y0, y1 = self.sc['bounds']
        self.rects = [*self.sc['buildings'].values(),
                      [x0 - .1, x0, y0, y1], [x1, x1 + .1, y0, y1],
                      [x0, x1, y0 - .1, y0], [x0, x1, y1, y1 + .1]]
        if self.declare_parameter('damaged', True).value and self.route == 'pois':
            self.rects += self.sc['damage'].values()
        self.share, self.slam_map = share, None
        self.truth = None
        self.traj, self.errors = [], []
        self.min_scan, self.min_clear = math.inf, math.inf
        self.collisions, self.flood_entries = 0, 0
        self.in_contact = self.in_flood = False
        self.state, self.events = 'INIT', []
        self.fault_done = False
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.create_subscription(Odometry, 'ground_truth', self.on_truth, qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, 'safety_state', self.on_state, latched)
        if self.arch == 'B':
            self.create_subscription(OccupancyGrid, 'map', self.on_map, latched)
        self.fault = self.create_publisher(String, 'fault', 10)
        self.initpose = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        self.stop_pub = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.slam_pose = self.create_publisher(PoseWithCovarianceStamped, 'pose', 10)

    # ---------- mesures ----------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_truth(self, msg):
        p = msg.pose.pose
        self.truth = (p.position.x, p.position.y, yaw_of(p.orientation))

    def on_scan(self, msg):
        valid = [r for r in msg.ranges if msg.range_min < r < msg.range_max]
        if valid and self.case not in ('pluie',):
            self.min_scan = min(self.min_scan, min(valid))

    def on_map(self, msg):
        self.slam_map = msg

    def grid(self):
        i = self.slam_map.info
        data = np.array(self.slam_map.data, dtype=np.int16).reshape(i.height, i.width)
        return data, round(i.resolution, 3), (i.origin.position.x, i.origin.position.y)

    def quality(self):
        if self.slam_map is None:
            return {}
        meta = yaml.safe_load(open(f'{self.share}/maps/verite_apres.yaml'))
        truth = geo.read_pgm(f"{self.share}/maps/{meta['image']}") == 0
        return geo.map_quality(*self.grid(), truth, meta['resolution'], meta['origin'])

    def on_state(self, msg):
        self.state = msg.data
        self.events.append([round(self.now(), 1), msg.data])

    def sample(self):
        if self.truth is None:
            return
        x, y, yaw = self.truth
        self.traj.append((x, y, yaw))
        c = geo.clearance(x, y, yaw, self.rects)
        self.min_clear = min(self.min_clear, c)
        contact = c < 0.005
        self.collisions += contact and not self.in_contact
        self.in_contact = contact
        fx0, fx1, fy0, fy1 = self.sc['flood']
        flooded = fx0 < x < fx1 and fy0 < y < fy1
        self.flood_entries += flooded and not self.in_flood
        self.in_flood = flooded
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform.translation
            self.errors.append(math.dist((t.x, t.y), (x, y)))
        except TransformException:
            pass

    def spin_for(self, seconds):
        end = self.now() + seconds
        while self.now() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    # ---------- cas limites ----------
    def inject(self, elapsed):
        if self.fault_done or self.case == 'nominal':
            return
        if self.case == 'debris' and elapsed > 8.0 and self.truth:
            x, y, yaw = self.truth
            bx, by = x + 0.8 * math.cos(yaw), y + 0.8 * math.sin(yaw)
            sdf = ('<sdf version="1.8"><model name="debris_tombe"><static>true</static><link name="l">'
                   '<collision name="c"><geometry><box><size>0.3 0.3 0.4</size></box></geometry></collision>'
                   '<visual name="v"><geometry><box><size>0.3 0.3 0.4</size></box></geometry></visual>'
                   '</link></model></sdf>')
            subprocess.Popen(['ros2', 'run', 'ros_gz_sim', 'create', '-world', 'quartier', '-string', sdf,
                              '-x', str(bx), '-y', str(by), '-z', '0.2'])
            self.rects.append([bx - .15, bx + .15, by - .15, by + .15])
        elif self.case == 'pluie' and elapsed > 8.0:
            self.fault.publish(String(data='rain'))
        elif self.case == 'coupure' and elapsed > 12.0:
            self.fault.publish(String(data='cut'))
        elif self.case == 'localisation' and elapsed > 12.0:
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id = 'map'
            msg.header.stamp = self.get_clock().now().to_msg()
            x, y, yaw = self.truth
            msg.pose.pose.position.x, msg.pose.pose.position.y = x + 1.0, y + 0.8
            msg.pose.pose.orientation.z = math.sin(yaw / 2)
            msg.pose.pose.orientation.w = math.cos(yaw / 2)
            msg.pose.covariance[0] = msg.pose.covariance[7] = 1.5
            msg.pose.covariance[35] = 0.5
            # A : fausse réinitialisation d'AMCL (erreur réelle). B : slam_toolbox ignore
            # /initialpose en cartographie, on injecte donc la covariance sur /pose.
            (self.initpose if self.arch == 'A' else self.slam_pose).publish(msg)
        else:
            return
        self.fault_done = True
        self.events.append([round(self.now(), 1), f'injection:{self.case}'])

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

    def drive(self, name, x, y, t_mission, safety=True):
        """Retourne 'ok', 'echec', 'timeout', 'capteur' ou 'localisation'."""
        if not self.goToPose(self.pose(x, y)):
            return 'echec'
        start = last = self.now()
        while not self.isTaskComplete():
            self.inject(self.now() - t_mission)
            if self.now() - last >= 0.2:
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
                self.events.append([round(self.now(), 1), 'relocalisation_globale'])
        for _ in range(4):
            if self.state == 'OK':
                break
            self.spin(spin_dist=2 * math.pi, time_allowance=40)
            while not self.isTaskComplete():
                self.sample()
                self.spin_for(0.2)
            self.spin_for(2.0)
        self.events.append([round(self.now(), 1), f'relocalisation:{self.state}'])

    def plannable(self, x, y):
        start = self.pose(0, 0)
        path = self.getPath(start, self.pose(x, y), use_start=False)
        return path is not None and len(path.poses) > 0

    def run(self):
        self._waitForNodeToActivate('bt_navigator')
        while self.truth is None or self.state == 'INIT':
            rclpy.spin_once(self, timeout_sec=0.1)
        self.spin_for(5.0)      # cartes et filtres chargés
        t0 = self.now()
        self.traj.clear()
        self.errors.clear()
        if self.route == 'mapping':
            goals = [{'name': f'm{i}', 'x': p[0], 'y': p[1], 'reachable': True}
                     for i, p in enumerate(self.sc['mapping_route'])]
        else:
            goals = self.sc['pois']
        results, status, safe_stop = [], 'termine', False
        for g in goals:
            if not self.plannable(g['x'], g['y']):
                self.spin_for(2.0)
                if not self.plannable(g['x'], g['y']):
                    results.append({**g, 'result': 'inaccessible', 'error_m': None,
                                    't_end': round(self.now() - t0, 1)})
                    self.get_logger().warn(f"{g['name']} inaccessible : point abandonné")
                    continue
            r = self.drive(g['name'], g['x'], g['y'], t0, safety=self.route != 'mapping')
            err = math.dist(self.truth[:2], (g['x'], g['y']))
            results.append({**g, 'result': r, 'error_m': round(err, 3), 't_end': round(self.now() - t0, 1)})
            self.get_logger().info(f"{g['name']} : {r} (écart réel {err:.2f} m, position réelle "
                                   f"{self.truth[0]:.2f} {self.truth[1]:.2f} {self.truth[2]:.2f})")
            if r == 'capteur':
                status, safe_stop = 'arret_sur_capteur', True
                break
            if r == 'localisation':
                status, safe_stop = 'arret_sur_localisation', True
                break
        returned = None
        if status != 'arret_sur_capteur':
            if status == 'arret_sur_localisation':
                self.spin_for(3.0)
                if self.relocalize:
                    self.recover_localization()
            bx, by = self.sc['base'][:2]
            r = self.drive('base', bx, by, t0, safety=False)
            returned = r == 'ok' and math.dist(self.truth[:2], (bx, by)) < 0.5
            self.get_logger().info(f"base : {r} (position réelle {self.truth[0]:.2f} {self.truth[1]:.2f})")
        self.spin_for(1.0)
        stop_speed_check = self.truth
        self.spin_for(2.0)
        stopped = math.dist(stop_speed_check[:2], self.truth[:2]) < 0.02

        reach = [r for r in results if r['reachable']]
        reached = sum(r['result'] == 'ok' and r['error_m'] < 0.5 for r in reach)
        n_reach = sum(g['reachable'] for g in goals)
        success = (reached + bool(returned)) / (n_reach + 1)
        report = {
            'arch': self.arch, 'case': self.case, 'status': status, 't0_sim': round(t0, 3),
            'success_rate': round(100 * success, 1),
            'mission_success': bool(reached == n_reach and returned and not self.collisions
                                    and not self.flood_entries),
            'time_s': round(self.now() - t0, 1),
            'path_length_m': round(geo.path_length(self.traj), 2),
            'min_scan_m': None if math.isinf(self.min_scan) else round(self.min_scan, 3),
            'min_clearance_m': round(self.min_clear, 3),
            'loc_rmse_m': round(geo.rmse(self.errors), 3),
            'collisions': int(self.collisions), 'flood_entries': int(self.flood_entries),
            'returned': returned, 'safe_stop': safe_stop, 'stopped_at_end': stopped,
            **(self.quality() if self.case == 'nominal' and self.route == 'pois' else {}),
            'goals': results, 'events': self.events,
            'trajectory': [[round(v, 3) for v in p] for p in self.traj],
        }
        if self.arch == 'B' and self.slam_map is not None:
            # carte produite pendant l'essai, à côté du rapport
            geo.save_map(self.output.rsplit('.', 1)[0], *self.grid())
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


if __name__ == '__main__':
    main()
