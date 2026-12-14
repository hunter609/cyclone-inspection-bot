"""Métriques géométriques pures (testées par pytest)."""
import math

from .robot import FOOTPRINT


def point_rect_distance(px, py, rect):
    x0, x1, y0, y1 = rect[:4]
    return math.hypot(max(x0 - px, 0.0, px - x1), max(y0 - py, 0.0, py - y1))


def footprint_points(x, y, yaw, step=0.03):
    """Points du contour du robot, exprimés dans le monde."""
    c, s = math.cos(yaw), math.sin(yaw)
    pts = []
    for (ax, ay), (bx, by) in zip(FOOTPRINT, FOOTPRINT[1:] + FOOTPRINT[:1]):
        n = max(1, int(math.hypot(bx - ax, by - ay) / step))
        for i in range(n):
            u, v = ax + (bx - ax) * i / n, ay + (by - ay) * i / n
            pts.append((x + c * u - s * v, y + s * u + c * v))
    return pts


def clearance(x, y, yaw, rects):
    """Distance entre le contour du robot et l'obstacle le plus proche (0 = contact)."""
    return min(point_rect_distance(px, py, r) for px, py in footprint_points(x, y, yaw) for r in rects)


def path_length(poses):
    return sum(math.dist(a[:2], b[:2]) for a, b in zip(poses, poses[1:]))


def rmse(errors):
    return math.sqrt(sum(e * e for e in errors) / len(errors)) if errors else float('nan')


def yaw_of(q):
    """Lacet d'un quaternion (x, y, z, w)."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
