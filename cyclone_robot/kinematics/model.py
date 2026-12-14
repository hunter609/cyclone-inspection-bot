"""Cinématique d'un robot différentiel (non holonome) : x' = v cos θ, y' = v sin θ, θ' = ω."""
import math

from ..common.robot import WHEEL_RADIUS, WHEEL_SEPARATION


def body_velocity(w_right, w_left, r=WHEEL_RADIUS, sep=WHEEL_SEPARATION):
    """Vitesses (v, ω) du robot à partir des vitesses angulaires des roues."""
    return r * (w_right + w_left) / 2.0, r * (w_right - w_left) / sep


def integrate_pose(x, y, theta, v, omega, dt):
    """Intègre la pose sur dt à (v, ω) constants (exact sur un arc de cercle)."""
    if abs(omega) < 1e-9:
        return x + v * math.cos(theta) * dt, y + v * math.sin(theta) * dt, theta
    t2 = theta + omega * dt
    return (x + v / omega * (math.sin(t2) - math.sin(theta)),
            y - v / omega * (math.cos(t2) - math.cos(theta)), t2)
