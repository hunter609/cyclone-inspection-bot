#!/usr/bin/env python3
"""Relais /scan_raw -> /scan : injection de pannes (/fault : clear, rain, cut) puis filtre optionnel.

Filtre (paramètre filter) : médiane sur 3 faisceaux voisins, puis rejet des échos isolés
(aucun voisin à moins de 0,15 m). Il supprime les faux échos de pluie, au prix des objets
de moins de deux faisceaux de large (environ 3 cm à 1 m).
"""
import math
import warnings

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


def filter_ranges(r, max_gap=0.15):
    """Médiane circulaire sur 3 faisceaux puis rejet des échos isolés (inf = pas d'écho)."""
    prev, nxt = np.roll(r, 1), np.roll(r, -1)
    stack = np.vstack([prev, r, nxt])
    finite = np.isfinite(stack)
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)       # colonnes sans aucun écho
        med = np.nanmedian(np.where(finite, stack, np.nan), axis=0)
    med = np.where(finite.sum(0) >= 2, med, np.inf)
    mp, mn = np.roll(med, 1), np.roll(med, -1)
    with np.errstate(invalid='ignore'):
        isolated = np.isfinite(med) & ~(np.abs(med - mp) < max_gap) & ~(np.abs(med - mn) < max_gap)
    med[isolated] = np.inf
    return med


class ScanInjector(Node):
    def __init__(self):
        super().__init__('scan_injector')
        self.mode = 'clear'
        self.filter = self.declare_parameter('filter', False).value
        self.rng = np.random.default_rng(0)
        self.pub = self.create_publisher(LaserScan, 'scan', 10)
        self.create_subscription(LaserScan, 'scan_raw', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, 'fault', self.on_fault, 10)

    def on_fault(self, msg):
        self.mode = msg.data
        self.get_logger().warn(f'Mode LiDAR : {self.mode}')

    def on_scan(self, msg):
        if self.mode == 'cut':
            return
        if self.mode == 'rain':
            r = np.array(msg.ranges, dtype=float)
            r += self.rng.normal(0.0, 0.04, r.size)        # bruit de mesure
            u = self.rng.random(r.size)
            r[u < 0.10] = math.inf                          # échos perdus
            drops = (u >= 0.10) & (u < 0.11)                # gouttes : faux échos proches
            r[drops] = self.rng.uniform(0.3, 1.5, int(drops.sum()))
            msg.ranges = r.astype(np.float32).tolist()
        if self.filter:
            msg.ranges = filter_ranges(np.array(msg.ranges, dtype=float)).astype(np.float32).tolist()
        self.pub.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(ScanInjector())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
