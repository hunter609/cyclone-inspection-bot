"""Mesures d'une mission (sans ROS) : trajectoire, dégagement, collisions, zone inondée, RMSE."""
import math

from ..common import geometry as geo
from ..common.scenario import in_rect

CONTACT = 0.005   # m : en dessous, le contour du robot touche un obstacle


class MissionMetrics:
    def __init__(self, obstacles, flood, ignore_scan=False):
        self.rects = list(obstacles)
        self.flood = flood
        self.ignore_scan = ignore_scan      # pluie : les faux échos fausseraient la distance min.
        self.reset()

    def reset(self):
        self.traj, self.errors = [], []
        self.min_scan = self.min_clear = math.inf
        self.collisions = self.flood_entries = 0
        self.in_contact = self.in_flood = False

    def add_obstacle(self, rect):
        self.rects.append(rect)

    def on_ranges(self, ranges, range_min, range_max):
        valid = [r for r in ranges if range_min < r < range_max]
        if valid and not self.ignore_scan:
            self.min_scan = min(self.min_scan, min(valid))

    def on_pose(self, x, y, yaw, estimate=None):
        """Pose vraie (et pose estimée par le robot, si disponible)."""
        self.traj.append((x, y, yaw))
        c = geo.clearance(x, y, yaw, self.rects)
        self.min_clear = min(self.min_clear, c)
        contact = c < CONTACT
        self.collisions += contact and not self.in_contact      # on compte les nouveaux contacts
        self.in_contact = contact
        flooded = in_rect(x, y, self.flood)
        self.flood_entries += flooded and not self.in_flood
        self.in_flood = flooded
        if estimate is not None:
            self.errors.append(math.dist(estimate, (x, y)))

    def summary(self):
        return {
            'path_length_m': round(geo.path_length(self.traj), 2),
            'min_scan_m': None if math.isinf(self.min_scan) else round(self.min_scan, 3),
            'min_clearance_m': round(self.min_clear, 3),
            'loc_rmse_m': round(geo.rmse(self.errors), 3),
            'collisions': int(self.collisions), 'flood_entries': int(self.flood_entries),
        }


def success_rate(goals, results, returned):
    """Part des points accessibles atteints (à moins de 0,5 m), retour à la base compris."""
    reached = sum(r['result'] == 'ok' and r['error_m'] < 0.5 for r in results if r['reachable'])
    n_reach = sum(g['reachable'] for g in goals)
    return reached, n_reach, (reached + bool(returned)) / (n_reach + 1)
