import math

import pytest

from turtle_ctrl.path_utils import cross_track_error


def test_point_on_segment_is_zero():
    line = [(0.0, 0.0), (10.0, 0.0)]
    assert cross_track_error((4.0, 0.0), line) == pytest.approx(0.0)


def test_point_past_endpoint_uses_endpoint_distance():
    line = [(0.0, 0.0), (5.0, 0.0)]
    assert cross_track_error((8.0, 4.0), line) == pytest.approx(5.0)
    assert cross_track_error((-3.0, 0.0), line) == pytest.approx(3.0)


def test_point_near_corner():
    corner = [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0)]
    # Outside the corner at (5, -1) -> closest point is (4, 0), dist = sqrt(2)
    assert cross_track_error((5.0, -1.0), corner) == pytest.approx(math.sqrt(2.0))
    # Inside the corner at (3.5, 1.0) -> closest to vertical leg (x=4), dist = 0.5
    assert cross_track_error((3.5, 1.0), corner) == pytest.approx(0.5)


def test_zero_length_segment_does_not_divide_by_zero():
    degenerate = [(2.0, 2.0), (2.0, 2.0)]
    assert cross_track_error((5.0, 6.0), degenerate) == pytest.approx(5.0)
