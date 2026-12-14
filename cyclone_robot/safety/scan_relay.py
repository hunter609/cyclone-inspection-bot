"""Nœud relais /scan_raw -> /scan : injection de pannes (/fault : clear, rain, cut) puis filtre optionnel."""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from .scan_filter import filter_ranges, rain


class ScanRelay(Node):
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
            msg.ranges = rain(np.array(msg.ranges, dtype=float), self.rng).astype(np.float32).tolist()
        if self.filter:
            msg.ranges = filter_ranges(np.array(msg.ranges, dtype=float)).astype(np.float32).tolist()
        self.pub.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(ScanRelay())
    except KeyboardInterrupt:
        pass
