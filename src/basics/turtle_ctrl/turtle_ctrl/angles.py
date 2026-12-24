import math


def wrap_angle(angle: float) -> float:
    """Wrap an angle in radians into [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))
