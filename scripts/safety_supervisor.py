#!/usr/bin/env python3
"""Surveille le LiDAR et la localisation ; publie l'état de sûreté sur /safety_state."""
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

SCAN_TIMEOUT = 1.0      # s (temps simulé)
MAX_VARIANCE = 1.0      # m² : var(x) + var(y)


class Supervisor(Node):
    def __init__(self):
        super().__init__('safety_supervisor')
        arch = self.declare_parameter('arch', 'A').value
        self.last_scan = None
        self.variance = 0.0
        # le tout premier /pose de slam_toolbox porte une covariance non significative
        self.skip = 0 if arch == 'A' else 1
        self.state = 'INIT'
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(String, 'safety_state', latched)
        self.cmd = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        topic = 'amcl_pose' if arch == 'A' else 'pose'
        qos = latched if arch == 'A' else 10
        self.create_subscription(PoseWithCovarianceStamped, topic, self.on_pose, qos)
        self.create_timer(0.1, self.check)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_scan(self, _):
        self.last_scan = self.now()

    def on_pose(self, msg):
        if self.skip:
            self.skip -= 1
            return
        self.variance = msg.pose.covariance[0] + msg.pose.covariance[7]

    def check(self):
        if self.last_scan is None:
            return
        if self.now() - self.last_scan > SCAN_TIMEOUT:
            state = 'SENSOR_LOSS'
        elif self.variance > MAX_VARIANCE:
            state = 'LOCALIZATION_LOST'
        else:
            state = 'OK'
        if state != self.state:
            self.get_logger().warn(f'État de sûreté : {self.state} -> {state}')
            self.state = state
            self.pub.publish(String(data=state))
        if state == 'SENSOR_LOSS':          # vitesse nulle tant que le capteur manque
            stop = TwistStamped()
            stop.header.stamp = self.get_clock().now().to_msg()
            self.cmd.publish(stop)


def main():
    rclpy.init()
    try:
        rclpy.spin(Supervisor())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
