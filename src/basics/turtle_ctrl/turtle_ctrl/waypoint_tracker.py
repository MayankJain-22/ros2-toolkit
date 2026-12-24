import math


class WaypointTracker:
    """ROS-free waypoint sequencer supporting switch radius, final tolerance, and laps."""

    def __init__(
        self,
        waypoints: list[tuple[float, float]],
        switch_radius: float = 0.5,
        tolerance: float = 0.1,
        laps: int = 1,
    ):
        if not waypoints:
            raise ValueError('waypoints must be non-empty')
        if laps < 0:
            raise ValueError('laps must be >= 0 (0 means loop forever)')

        self._waypoints = list(waypoints)
        self.switch_radius = switch_radius
        self.tolerance = tolerance
        self.laps = laps

        self._idx = 0
        self._lap = 1
        self._done = False

    @property
    def target(self) -> tuple[float, float]:
        return self._waypoints[self._idx]

    @property
    def index(self) -> int:
        return self._idx

    @property
    def lap(self) -> int:
        return self._lap

    @property
    def done(self) -> bool:
        return self._done

    def _is_final_waypoint(self) -> bool:
        return (
            self.laps > 0
            and self._lap == self.laps
            and self._idx == len(self._waypoints) - 1
        )

    def update(self, x: float, y: float) -> bool:
        """Advance at most one waypoint if within active radius. Return True if target changed."""
        if self._done:
            return False

        tx, ty = self._waypoints[self._idx]
        dist = math.hypot(tx - x, ty - y)
        radius = self.tolerance if self._is_final_waypoint() else self.switch_radius

        if dist > radius:
            return False

        if self._is_final_waypoint():
            self._done = True
            return False

        if self._idx < len(self._waypoints) - 1:
            self._idx += 1
        else:
            self._idx = 0
            self._lap += 1
        return True
