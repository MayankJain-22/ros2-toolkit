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


def resample_polyline(
    points: list[tuple[float, float]],
    spacing: float = 0.05,
) -> list[tuple[float, float]]:
    """Resample a polyline so consecutive points are at most spacing apart."""
    if len(points) < 2:
        raise ValueError('polyline must contain at least two points')
    if spacing <= 0.0:
        raise ValueError('spacing must be positive')

    dense = [points[0]]
    for i in range(len(points) - 1):
        ax, ay = points[i]
        bx, by = points[i + 1]
        seg_len = math.hypot(bx - ax, by - ay)
        if seg_len < 1e-9:
            continue
        steps = max(1, int(math.ceil(seg_len / spacing)))
        for s in range(1, steps + 1):
            frac = s / steps
            dense.append((ax + frac * (bx - ax), ay + frac * (by - ay)))
    return dense


def _validate_bounds(points: list[tuple[float, float]]) -> None:
    for x, y in points:
        if not (1.0 <= x <= 10.0 and 1.0 <= y <= 10.0):
            raise ValueError(f'Path point ({x:.2f}, {y:.2f}) is outside [1.0, 10.0]')


def make_circle(
    cx: float,
    cy: float,
    r: float,
    n: int = 120,
    laps: int = 1,
) -> list[tuple[float, float]]:
    """Generate a CCW circular path starting at (cx + r, cy)."""
    if r <= 0.0 or n < 8 or laps < 1:
        raise ValueError('r > 0, n >= 8, and laps >= 1 are required')

    pts = []
    total = n * laps
    for i in range(total + 1):
        angle = 2.0 * math.pi * i / n
        pts.append((cx + r * math.cos(angle), cy + r * math.sin(angle)))
    _validate_bounds(pts)
    return pts


def make_square(
    x_min: float = 2.0,
    y_min: float = 2.0,
    x_max: float = 8.0,
    y_max: float = 8.0,
    laps: int = 2,
) -> list[tuple[float, float]]:
    """Generate a CCW sharp square starting and ending at (x_min, y_min)."""
    if laps < 1:
        raise ValueError('laps must be >= 1')
    corners = [
        (x_max, y_min),
        (x_max, y_max),
        (x_min, y_max),
        (x_min, y_min),
    ]
    pts = [(x_min, y_min)]
    for _ in range(laps):
        pts.extend(corners)
    _validate_bounds(pts)
    return pts


def make_rounded_square(
    x_min: float = 2.0,
    y_min: float = 2.0,
    x_max: float = 8.0,
    y_max: float = 8.0,
    corner_r: float = 0.6,
    n_arc: int = 12,
    laps: int = 1,
) -> list[tuple[float, float]]:
    """Generate a CCW rounded square starting at (x_min - corner_r, y_min)."""
    width = x_max - x_min
    height = y_max - y_min
    if corner_r <= 0.0 or 2.0 * corner_r >= min(width, height):
        raise ValueError('corner_r must be positive and < half the shortest side')
    if laps < 1:
        raise ValueError('laps must be >= 1')

    # Four quarter-circle arcs in CCW order: BR, TR, TL, BL
    arcs = [
        (x_max - corner_r, y_min + corner_r, -math.pi / 2.0, 0.0),
        (x_max - corner_r, y_max - corner_r, 0.0, math.pi / 2.0),
        (x_min + corner_r, y_max - corner_r, math.pi / 2.0, math.pi),
        (x_min + corner_r, y_min + corner_r, math.pi, 1.5 * math.pi),
    ]
    one_lap = []
    for acx, acy, a0, a1 in arcs:
        for i in range(n_arc + 1):
            a = a0 + (a1 - a0) * (i / n_arc)
            one_lap.append((acx + corner_r * math.cos(a), acy + corner_r * math.sin(a)))

    pts = [one_lap[0]]
    for _ in range(laps):
        pts.extend(one_lap[1:])
        pts.append(one_lap[0])
    _validate_bounds(pts)
    return pts
