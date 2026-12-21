import math


def _point_to_segment_dist(
    p: tuple[float, float],
    a: tuple[float, float],
    b: tuple[float, float],
) -> float:
    px, py = p
    ax, ay = a
    bx, by = b
    abx, aby = bx - ax, by - ay
    seg_len_sq = abx * abx + aby * aby
    if seg_len_sq == 0.0:
        return math.hypot(px - ax, py - ay)

    t = ((px - ax) * abx + (py - ay) * aby) / seg_len_sq
    t = max(0.0, min(1.0, t))
    proj_x = ax + t * abx
    proj_y = ay + t * aby
    return math.hypot(px - proj_x, py - proj_y)


def cross_track_error(
    point: tuple[float, float],
    polyline: list[tuple[float, float]],
) -> float:
    """Return the minimum Euclidean distance from point to any segment in polyline."""
    if len(polyline) < 2:
        raise ValueError('polyline must contain at least two points')

    return min(
        _point_to_segment_dist(point, polyline[i], polyline[i + 1])
        for i in range(len(polyline) - 1)
    )
