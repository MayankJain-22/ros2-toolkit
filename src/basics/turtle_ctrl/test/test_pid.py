import pytest
from turtle_ctrl.pid import PID


def test_p_only_output():
    pid = PID(kp=2.0, ki=0.0, kd=0.0)
    assert pid.update(error=3.0, dt=0.1) == pytest.approx(6.0)
    assert pid.update(error=-1.5, dt=0.1) == pytest.approx(-3.0)


def test_integral_accumulation():
    pid = PID(kp=0.0, ki=2.0, kd=0.0)
    # 1st step: integral = 1.0 * 0.5 = 0.5 -> output = 2.0 * 0.5 = 1.0
    assert pid.update(error=1.0, dt=0.5) == pytest.approx(1.0)
    # 2nd step: integral = 0.5 + 1.0 * 0.5 = 1.0 -> output = 2.0 * 1.0 = 2.0
    assert pid.update(error=1.0, dt=0.5) == pytest.approx(2.0)


def test_derivative_term():
    pid = PID(kp=0.0, ki=0.0, kd=0.5)
    # 1st call: no previous error -> D = 0.0
    assert pid.update(error=2.0, dt=0.1) == pytest.approx(0.0)
    # 2nd call: 0.5 * (5.0 - 2.0) / 0.1 = 15.0
    assert pid.update(error=5.0, dt=0.1) == pytest.approx(15.0)
    # 3rd call: 0.5 * (3.0 - 5.0) / 0.2 = -5.0
    assert pid.update(error=3.0, dt=0.2) == pytest.approx(-5.0)


def test_output_clamping():
    pid = PID(kp=10.0, out_min=-5.0, out_max=5.0)
    assert pid.update(error=2.0, dt=0.1) == pytest.approx(5.0)
    assert pid.update(error=-2.0, dt=0.1) == pytest.approx(-5.0)


def test_integral_anti_windup():
    pid = PID(kp=0.0, ki=2.0, kd=0.0, integral_limit=1.5)
    # Raw integral = 10.0 * 0.5 = 5.0 -> clamped to 1.5 -> output = 3.0
    assert pid.update(error=10.0, dt=0.5) == pytest.approx(3.0)
    # Second large step must not wind up past 1.5
    assert pid.update(error=10.0, dt=0.5) == pytest.approx(3.0)
    # Reverse error: 1.5 + (-2.0 * 0.5) = 0.5 -> output = 1.0
    # (Would stay clamped at 3.0 if integral had wound up to 10.0)
    assert pid.update(error=-2.0, dt=0.5) == pytest.approx(1.0)
    # Negative clamp: 0.5 + (-10.0 * 0.5) = -4.5 -> clamped to -1.5 -> output = -3.0
    assert pid.update(error=-10.0, dt=0.5) == pytest.approx(-3.0)


def test_reset_clears_state():
    pid = PID(kp=0.0, ki=1.0, kd=1.0)
    pid.update(error=2.0, dt=0.5)  # integral = 1.0, prev_error = 2.0
    pid.reset()
    # Different error (4.0) catches both leaked integral (+1.0) and leaked prev_error (+4.0):
    # clean state gives integral = 4.0 * 0.5 = 2.0, D = 0.0 -> output = 2.0
    assert pid.update(error=4.0, dt=0.5) == pytest.approx(2.0)


def test_reset_clears_prev_error():
    pid = PID(kp=0.0, ki=0.0, kd=1.0)
    pid.update(error=2.0, dt=0.5)  # sets prev_error = 2.0
    pid.reset()
    # If prev_error were still 2.0, output would be (5.0 - 2.0) / 0.5 = 6.0
    assert pid.update(error=5.0, dt=0.5) == pytest.approx(0.0)


def test_non_positive_dt_returns_zero():
    pid = PID(kp=2.0, ki=1.0, kd=1.0)
    assert pid.update(error=5.0, dt=0.0) == 0.0
    assert pid.update(error=5.0, dt=-0.1) == 0.0
