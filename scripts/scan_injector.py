#!/usr/bin/env python3
"""Relais /scan_raw -> /scan avec injection de pannes (commande sur /fault : clear, rain, cut)."""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


class ScanInjector(Node):
    def __init__(self):
        super().__init__('scan_injector')
        self.mode = 'clear'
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
        self.pub.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(ScanInjector())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
