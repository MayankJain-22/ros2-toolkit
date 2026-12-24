import math

import pytest

from turtle_ctrl.angles import wrap_angle
from turtle_ctrl.path_utils import (
    cross_track_error,
    make_circle,
    make_rounded_square,
    make_square,
)
from turtle_ctrl.pure_pursuit import PurePursuit


def test_lookahead_selection_straight_and_corner():
    # Straight line along x-axis
    straight = [(0.0, 0.0), (5.0, 0.0)]
    pp = PurePursuit(straight, lookahead=1.0, v_cmd=2.0, w_max=4.0, tolerance=0.1)
    gx, gy = pp.find_lookahead_point(0.0, 0.0)
    assert math.hypot(gx, gy) >= 1.0 - 1e-6
    assert gy == pytest.approx(0.0)

    # 90-degree corner at (2, 0) turning up toward (2, 4)
    corner = [(0.0, 0.0), (2.0, 0.0), (2.0, 4.0)]
    pp_c = PurePursuit(corner, lookahead=1.0, v_cmd=2.0, w_max=4.0, tolerance=0.1)
    gx, gy = pp_c.find_lookahead_point(1.6, 0.0)
    assert gx == pytest.approx(2.0, abs=0.06)
    assert gy > 0.5  # look-ahead point has wrapped around the corner onto the vertical leg


def test_omega_sign_left_right_and_straight():
    straight = [(0.0, 0.0), (5.0, 0.0)]
    pp = PurePursuit(straight, lookahead=1.0, v_cmd=2.0, w_max=4.0, tolerance=0.1)

    # Robot on path heading straight along +x -> w == 0
    _, w_straight, _ = pp.compute(0.0, 0.0, 0.0)
    assert w_straight == pytest.approx(0.0, abs=1e-6)

    # Robot below path (y = -0.5) heading +x -> lookahead is to the LEFT -> w > 0
    pp.reset()
    _, w_left, _ = pp.compute(0.0, -0.5, 0.0)
    assert w_left > 0.0

    # Robot above path (y = +0.5) heading +x -> lookahead is to the RIGHT -> w < 0
    pp.reset()
    _, w_right, _ = pp.compute(0.0, 0.5, 0.0)
    assert w_right < 0.0


def test_monotonic_progress_on_two_lap_path():
    sq = make_square(laps=2)
    pp = PurePursuit(sq, lookahead=0.6, v_cmd=2.0, w_max=4.0, tolerance=0.1)

    # Starting at (2, 2) must NOT jump to the end of lap 2 or report done
    _, _, done = pp.compute(2.0, 2.0, 0.0)
    assert done is False
    assert pp.progress_index < len(pp.path) // 4

    # Moving backward slightly must not decrease progress_index
    pp.compute(3.0, 2.0, 0.0)
    idx_forward = pp.progress_index
    pp.compute(2.5, 2.0, 0.0)
    assert pp.progress_index >= idx_forward


def _sim_unicycle(path, x0, y0, theta0, lookahead=0.6, max_time=40.0, tau=0.0):
    pp = PurePursuit(path, lookahead=lookahead, v_cmd=2.0, w_max=4.0, tolerance=0.1)
    dt = 0.02
    x, y, theta = x0, y0, theta0
    v_actual, w_actual = 0.0, 0.0
    max_cte = 0.0
    done = False

    for _ in range(int(max_time / dt)):
        v, w, done = pp.compute(x, y, theta)
        assert abs(w) <= 4.0 + 1e-9
        max_cte = max(max_cte, cross_track_error((x, y), path))
        if done:
            break

        if tau > 0.0:
            v_actual += (v - v_actual) * dt / tau
            w_actual += (w - w_actual) * dt / tau
        else:
            v_actual, w_actual = v, w

        x += v_actual * math.cos(theta) * dt
        y += v_actual * math.sin(theta) * dt
        theta = wrap_angle(theta + w_actual * dt)

    return done, max_cte


def test_closed_loop_circle_and_square():
    circle = make_circle(5.5, 5.5, 3.0, n=120, laps=1)
    done_c, cte_c = _sim_unicycle(
        circle, 8.5, 5.5, math.pi / 2.0, lookahead=0.6, max_time=25.0
    )
    assert done_c is True
    assert cte_c < 0.15

    square = make_square(laps=2)
    done_s, cte_s = _sim_unicycle(square, 2.0, 2.0, 0.0, lookahead=0.6, max_time=45.0)
    assert done_s is True
    assert cte_s < 0.35


def test_closed_loop_square_with_plant_lag():
    square = make_square(laps=2)
    done, max_cte = _sim_unicycle(
        square, 2.0, 2.0, 0.0, lookahead=1.0, max_time=35.0, tau=0.3
    )
    assert done is True
    assert max_cte < 0.40


def test_path_generators_stay_within_window():
    for pts in (
        make_circle(5.5, 5.5, 3.0, n=120, laps=1),
        make_rounded_square(2.0, 2.0, 8.0, 8.0, corner_r=0.6, laps=2),
    ):
        for x, y in pts:
            assert 1.0 <= x <= 10.0
            assert 1.0 <= y <= 10.0
