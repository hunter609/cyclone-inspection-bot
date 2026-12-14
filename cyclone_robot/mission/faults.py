"""Cas limites injectés pendant la mission : débris, pluie, coupure du LiDAR, perte de localisation."""
import math
import subprocess

from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import String

CASES = ('nominal', 'debris', 'pluie', 'coupure', 'localisation')
# instant d'injection (s depuis le début de la mission)
START = {'debris': 8.0, 'pluie': 8.0, 'coupure': 12.0, 'localisation': 12.0}
DEBRIS_SIZE, DEBRIS_AHEAD = 0.3, 0.8     # m

DEBRIS_SDF = ('<sdf version="1.8"><model name="debris_tombe"><static>true</static><link name="l">'
              '<collision name="c"><geometry><box><size>0.3 0.3 0.4</size></box></geometry></collision>'
              '<visual name="v"><geometry><box><size>0.3 0.3 0.4</size></box></geometry></visual>'
              '</link></model></sdf>')


class FaultInjector:
    """Déclenche une seule fois le cas limite demandé, au bon moment."""

    def __init__(self, node, case, arch):
        assert case in CASES, case
        self.node, self.case, self.arch, self.done = node, case, arch, case == 'nominal'

    def step(self, elapsed, truth):
        """Appelé en boucle ; renvoie la boîte du débris ajouté, s'il y en a une."""
        if self.done or elapsed <= START[self.case] or truth is None:
            return None
        self.done = True
        self.node.log_event(f'injection:{self.case}')
        if self.case == 'debris':
            return self._debris(*truth)
        if self.case in ('pluie', 'coupure'):
            self.node.fault.publish(String(data='rain' if self.case == 'pluie' else 'cut'))
        else:
            self._lost(*truth)
        return None

    def _debris(self, x, y, yaw):
        """Un débris tombe devant le robot."""
        bx, by = x + DEBRIS_AHEAD * math.cos(yaw), y + DEBRIS_AHEAD * math.sin(yaw)
        subprocess.Popen(['ros2', 'run', 'ros_gz_sim', 'create', '-world', 'quartier', '-string', DEBRIS_SDF,
                          '-x', str(bx), '-y', str(by), '-z', '0.2'])
        h = DEBRIS_SIZE / 2
        return [bx - h, bx + h, by - h, by + h]

    def _lost(self, x, y, yaw):
        """Fausse pose très incertaine, décalée d'environ 1,3 m."""
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = x + 1.0, y + 0.8
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 1.5
        msg.pose.covariance[35] = 0.5
        # A : fausse réinitialisation d'AMCL (erreur réelle). B : slam_toolbox ignore
        # /initialpose en cartographie, on injecte donc la covariance sur /pose.
        (self.node.initpose if self.arch == 'A' else self.node.slam_pose).publish(msg)
