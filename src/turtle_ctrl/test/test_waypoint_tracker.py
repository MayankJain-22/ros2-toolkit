from turtle_ctrl.waypoint_tracker import WaypointTracker


def test_advances_inside_switch_radius_and_not_outside():
    tracker = WaypointTracker([(5.0, 0.0), (5.0, 5.0)], switch_radius=0.5, tolerance=0.1, laps=1)
    assert tracker.update(4.4, 0.0) is False
    assert tracker.target == (5.0, 0.0)
    assert tracker.update(4.6, 0.0) is True
    assert tracker.target == (5.0, 5.0)


def test_final_waypoint_uses_tolerance_not_switch_radius():
    tracker = WaypointTracker([(5.0, 0.0), (5.0, 5.0)], switch_radius=0.5, tolerance=0.1, laps=1)
    assert tracker.update(5.0, 0.0) is True  # advance to final waypoint
    # Inside switch_radius (0.3 <= 0.5) but outside tolerance (0.3 > 0.1)
    assert tracker.update(5.0, 4.7) is False
    assert tracker.done is False
    # Inside tolerance (0.05 <= 0.1)
    assert tracker.update(5.0, 4.95) is False
    assert tracker.done is True


def test_laps_wrap_and_infinite_loop():
    pts = [(2.0, 0.0), (4.0, 0.0)]
    tracker = WaypointTracker(pts, switch_radius=0.5, tolerance=0.1, laps=2)
    assert tracker.update(2.0, 0.0) is True   # idx 0 -> 1 (lap 1)
    # Last waypoint of lap 1 is intermediate -> uses switch_radius and wraps
    assert tracker.update(3.7, 0.0) is True   # idx 1 -> 0 (lap 2)
    assert tracker.lap == 2
    assert tracker.target == (2.0, 0.0)
    assert tracker.done is False

    # laps=0 loops forever
    loop_tracker = WaypointTracker(pts, switch_radius=0.5, tolerance=0.1, laps=0)
    for _ in range(6):
        tx, ty = loop_tracker.target
        assert loop_tracker.update(tx, ty) is True
        assert loop_tracker.done is False


def test_done_stays_true_after_completion():
    tracker = WaypointTracker([(1.0, 1.0)], switch_radius=0.5, tolerance=0.1, laps=1)
    assert tracker.update(1.0, 1.0) is False
    assert tracker.done is True
    assert tracker.update(1.0, 1.0) is False
    assert tracker.update(9.0, 9.0) is False
    assert tracker.done is True


def test_large_switch_radius_advances_once_per_update():
    pts = [(1.0, 0.0), (1.2, 0.0), (5.0, 0.0)]
    tracker = WaypointTracker(pts, switch_radius=1.0, tolerance=0.1, laps=1)
    # Position (1.0, 0.0) is inside switch_radius of BOTH waypoint 0 and waypoint 1
    assert tracker.update(1.0, 0.0) is True
    assert tracker.target == (1.2, 0.0)  # advanced only once, did not skip to (5.0, 0.0)
    assert tracker.update(1.0, 0.0) is True
    assert tracker.target == (5.0, 0.0)
