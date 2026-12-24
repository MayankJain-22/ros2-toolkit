import math

import pytest

from turtle_ctrl.angles import wrap_angle
from turtle_ctrl.goto_controller import GoToController

START_POSES = [
    (2.0, 2.0, 0.785),     # facing goal
    (2.0, 5.0, 0.0),       # slight left turn
    (2.0, 8.0, -1.571),    # 90 deg off
    (8.0, 2.0, 0.0),       # 90 deg off (other side)
    (4.0, 4.0, -2.336),    # directly behind goal
]


@pytest.mark.parametrize('x0,y0,theta0', START_POSES)
def test_closed_loop_reaches_goal_within_limits(x0, y0, theta0):
    goal_x, goal_y = 8.0, 8.0
    v_max, w_max = 2.0, 4.0
    tol = 0.1
    dt = 0.02
    steps = int(20.0 / dt)

    ctrl = GoToController(
        k_lin=1.5,
        v_max=v_max,
        w_max=w_max,
        kp_ang=6.0,
        ki_ang=0.0,
        kd_ang=1.0,
    )

    x, y, theta = x0, y0, theta0
    reached = False

    for _ in range(steps):
        v, w, dist_err = ctrl.compute(x, y, theta, goal_x, goal_y, dt)
        assert v >= 0.0
        assert abs(v) <= v_max + 1e-9
        assert abs(w) <= w_max + 1e-9

        if dist_err < tol:
            reached = True
            break

        x += v * math.cos(theta) * dt
        y += v * math.sin(theta) * dt
        theta = wrap_angle(theta + w * dt)

    assert reached, f'Did not reach goal from ({x0}, {y0}, {theta0}); final dist={dist_err:.3f}'


def test_non_positive_dt_returns_zero_velocity_and_valid_dist():
    ctrl = GoToController(k_lin=1.5, v_max=2.0, w_max=4.0, kp_ang=6.0)
    v, w, dist_err = ctrl.compute(0.0, 0.0, 0.0, 3.0, 4.0, dt=0.0)
    assert v == 0.0
    assert w == 0.0
    assert dist_err == pytest.approx(5.0)
