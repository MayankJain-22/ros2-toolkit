import math

from turtle_ctrl.angles import wrap_angle
from turtle_ctrl.pid import PID


class GoToController:
    """ROS-free unicycle go-to-goal controller with PID heading and cosine speed scaling."""

    def __init__(
        self,
        k_lin: float,
        v_max: float,
        w_max: float,
        kp_ang: float,
        ki_ang: float = 0.0,
        kd_ang: float = 0.0,
        integral_limit: float = 1.0,
    ):
        self.k_lin = k_lin
        self.v_max = v_max
        self.w_max = w_max
        self.ang_pid = PID(
            kp=kp_ang,
            ki=ki_ang,
            kd=kd_ang,
            out_min=-w_max,
            out_max=w_max,
            integral_limit=integral_limit,
        )

    def reset(self) -> None:
        """Reset internal angular PID state."""
        self.ang_pid.reset()

    def compute(
        self,
        x: float,
        y: float,
        theta: float,
        goal_x: float,
        goal_y: float,
        dt: float,
    ) -> tuple[float, float, float]:
        """Return (v, w, dist_err) for the current pose and goal."""
        dx = goal_x - x
        dy = goal_y - y
        dist_err = math.hypot(dx, dy)

        if dt <= 0.0:
            return 0.0, 0.0, dist_err

        desired_theta = math.atan2(dy, dx)
        heading_err = wrap_angle(desired_theta - theta)

        v = min(self.k_lin * dist_err, self.v_max) * max(0.0, math.cos(heading_err))
        w = self.ang_pid.update(heading_err, dt)
        return v, w, dist_err
