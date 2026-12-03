"""Unit tests for RollingMean in node_zoo.stats."""

from node_zoo.stats import RollingMean
import pytest


def test_empty_rolling_mean_returns_zero():
    """Verify an empty RollingMean returns 0.0."""
    rm = RollingMean(window_size=3)
    assert rm.mean() == 0.0


def test_mean_of_three_values():
    """Verify the average of 10, 20, and 30 is 20.0."""
    rm = RollingMean(window_size=5)
    for val in (10, 20, 30):
        rm.add(val)
    assert rm.mean() == pytest.approx(20.0)


def test_sliding_window_evicts_oldest_value():
    """Verify values older than window_size are evicted."""
    rm = RollingMean(window_size=3)
    for val in (10, 20, 30, 40):
        rm.add(val)
    assert list(rm.values) == [20.0, 30.0, 40.0]
    assert rm.mean() == pytest.approx(30.0)


def test_reset_clears_values_and_resets_mean():
    """Verify reset() empties stored values and returns mean to 0.0."""
    rm = RollingMean(window_size=3)
    for val in (15, 25, 35):
        rm.add(val)
    rm.reset()
    assert len(rm.values) == 0
    assert rm.mean() == 0.0


def test_zero_window_size_raises_value_error():
    """Verify window_size=0 raises ValueError."""
    with pytest.raises(ValueError):
        RollingMean(window_size=0)
