import math

from turtle_ctrl.path_utils import resample_polyline


class PurePursuit:
    """ROS-free Pure Pursuit path tracker with monotonic progress search."""

    def __init__(
        self,
        path: list[tuple[float, float]],
        lookahead: float = 0.6,
        v_cmd: float = 2.0,
        w_max: float = 4.0,
        tolerance: float = 0.1,
        resample_spacing: float = 0.05,
        search_window_m: float = 2.0,
        k_end: float = 1.5,
    ):
        if len(path) < 2:
            raise ValueError('path must contain at least two points')
        if lookahead <= 0.0:
            raise ValueError('lookahead must be positive')

        self.path = resample_polyline(path, spacing=resample_spacing)
        self.lookahead = lookahead
        self.v_cmd = v_cmd
        self.w_max = w_max
        self.tolerance = tolerance
        self.k_end = k_end
        self._spacing = resample_spacing
        self._search_window = max(10, int(math.ceil(search_window_m / resample_spacing)))
        self._end_margin = max(5, int(math.ceil(lookahead / resample_spacing)))
        self._progress_idx = 0

    @property
    def progress_index(self) -> int:
        return self._progress_idx

    def reset(self) -> None:
        self._progress_idx = 0

    def _update_progress(self, x: float, y: float) -> None:
        """Advance progress_idx monotonically to the nearest point in a forward window."""
        end = min(len(self.path), self._progress_idx + self._search_window + 1)
        best_idx = self._progress_idx
        best_d2 = float('inf')
        for i in range(self._progress_idx, end):
            px, py = self.path[i]
            d2 = (px - x) ** 2 + (py - y) ** 2
            if d2 < best_d2:
                best_d2 = d2
                best_idx = i
        self._progress_idx = best_idx

    def find_lookahead_point(self, x: float, y: float) -> tuple[float, float]:
        """Return the first point ahead of progress_idx at distance >= lookahead."""
        self._update_progress(x, y)
        l_sq = self.lookahead * self.lookahead
        for i in range(self._progress_idx, len(self.path)):
            px, py = self.path[i]
            if (px - x) ** 2 + (py - y) ** 2 >= l_sq:
                return px, py
        return self.path[-1]

    def compute(self, x: float, y: float, theta: float) -> tuple[float, float, bool]:
        """Return (v, w, done) for the current robot pose."""
        gx, gy = self.find_lookahead_point(x, y)

        goal_x, goal_y = self.path[-1]
        dist_to_goal = math.hypot(goal_x - x, goal_y - y)
        near_end = self._progress_idx >= len(self.path) - 1 - self._end_margin

        if near_end and dist_to_goal <= self.tolerance:
            return 0.0, 0.0, True

        # Transform look-ahead point into robot frame
        dx = gx - x
        dy = gy - y
        cos_t = math.cos(theta)
        sin_t = math.sin(theta)
        y_r = -sin_t * dx + cos_t * dy
        ld_sq = dx * dx + dy * dy

        if ld_sq < 1e-9:
            return 0.0, 0.0, False

        v = self.v_cmd
        if near_end and dist_to_goal < self.lookahead:
            v = min(self.v_cmd, self.k_end * dist_to_goal)

        curvature = (2.0 * y_r) / ld_sq
        w = max(-self.w_max, min(self.w_max, v * curvature))
        return v, w, False
