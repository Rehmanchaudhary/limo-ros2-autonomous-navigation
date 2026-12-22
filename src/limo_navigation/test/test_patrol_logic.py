import math

import pytest

from limo_navigation.patrol_logic import (
    PatrolSequencer, Waypoint, nearest_obstacle_ahead, parse_waypoints,
    safety_stop_required)


def test_parse_waypoints_with_and_without_yaw():
    goals = parse_waypoints('dock,0,0; north,2.0,1.5,90')
    assert [g.name for g in goals] == ['dock', 'north']
    assert goals[1].yaw_deg == 90
    assert goals[0].quaternion() == (0.0, 0.0, 0.0, 1.0)


def test_parse_waypoints_rejects_bad_input():
    with pytest.raises(ValueError):
        parse_waypoints('')
    with pytest.raises(ValueError):
        parse_waypoints('dock,zero,0')
    with pytest.raises(ValueError):
        parse_waypoints('dock,0')


def test_quaternion_for_180_degree_yaw():
    _, _, z, w = Waypoint('a', 0, 0, 180).quaternion()
    assert z == pytest.approx(1.0)
    assert w == pytest.approx(0.0, abs=1e-9)


def test_sequencer_loops_and_records_visits():
    seq = PatrolSequencer(parse_waypoints('a,0,0;b,1,1'), loop=True)
    assert seq.current.name == 'a'
    assert seq.report_success().name == 'b'
    assert seq.report_success().name == 'a'
    assert seq.visited == ['a', 'b']


def test_sequencer_retries_then_skips():
    seq = PatrolSequencer(parse_waypoints('a,0,0;b,1,1'),
                          max_retries=1, loop=False)
    assert seq.report_failure().name == 'a'   # retry
    assert seq.report_failure().name == 'b'   # skipped
    assert seq.skipped == ['a']
    assert seq.report_success() is None
    assert seq.finished


def test_nearest_obstacle_only_counts_forward_sector():
    # 360 one-degree beams starting at -180 degrees.
    ranges = [5.0] * 360
    ranges[180] = 0.8        # straight ahead
    ranges[0] = 0.2          # directly behind: must be ignored
    ranges[200] = float('nan')
    closest = nearest_obstacle_ahead(
        ranges, -math.pi, math.radians(1.0), sector_deg=60)
    assert closest == pytest.approx(0.8)


def test_nearest_obstacle_clear_sector_returns_none():
    ranges = [float('inf')] * 36
    assert nearest_obstacle_ahead(ranges, -math.pi, math.radians(10)) is None


def test_safety_stop_hysteresis():
    assert safety_stop_required(0.30) is True
    assert safety_stop_required(0.40) is False
    # Once stopped, stays stopped until the path is properly clear.
    assert safety_stop_required(0.40, currently_stopped=True) is True
    assert safety_stop_required(0.60, currently_stopped=True) is False
    assert safety_stop_required(None, currently_stopped=True) is False
