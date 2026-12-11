"""Tests for soma_driver.touch_test (pure, no ROS, no hardware)."""
import csv
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from soma_driver.kinematics import load_dimensions  # noqa: E402
from soma_driver.touch_test import (  # noqa: E402
    DEFAULT_POINTS_MM,
    UnwindInterrupted,
    arm_home,
    parse_cli,
    parse_points,
    plan_trials,
    run_trials,
    summarize,
    write_csv,
)


@pytest.fixture(scope='module')
def dims():
    return load_dimensions()


def test_parse_cli_defaults_and_custom_points():
    opts = parse_cli([])
    assert opts.arm == 'left'
    assert opts.parsed_points == list(DEFAULT_POINTS_MM)

    custom = parse_cli(['--arm', 'right', '--points', '-20,30', '10,40', '--tilt', '5'])
    assert custom.arm == 'right'
    assert custom.parsed_points == [(-20.0, 30.0), (10.0, 40.0)]
    assert custom.tilt == 5.0


def test_parse_cli_and_points_reject_unsafe_or_malformed_inputs():
    with pytest.raises(ValueError, match='x,z or x,y,z in mm'):
        parse_points(['10'])
    with pytest.raises(ValueError, match='x,z or x,y,z in mm'):
        parse_points(['10,20,30,40'])
    assert parse_points(['70,90,60']) == [(70.0, 90.0, 60.0)]
    with pytest.raises(ValueError, match='finite'):
        parse_points(['nan,30'])
    with pytest.raises(SystemExit):
        parse_cli(['--dwell', '0'])
    with pytest.raises(SystemExit):
        parse_cli(['--dwell', '-1.5'])
    with pytest.raises(SystemExit):
        parse_cli(['--tilt', 'nan'])


def test_the_default_points_are_reachable_by_both_arms_and_in_the_cameras_view(dims):
    from soma_driver.touch_test import CAMERA_VISIBLE_FROM_X_MM
    for side in ('left', 'right'):
        assert len(plan_trials(side, list(DEFAULT_POINTS_MM), dims=dims)) == 3
    assert all(x >= CAMERA_VISIBLE_FROM_X_MM for x, _ in DEFAULT_POINTS_MM)


def test_no_route_step_swings_toward_the_other_arm(dims):
    # 2026-12-10: one joint-space move home from (60, 81, 60) swung the tool
    # 20 mm past the center line (each joint ramps on its own clock). The
    # route steps keep every joint in proportion.
    from soma_driver.touch_test import JOINT_STEP_RAD
    for side in ('left', 'right'):
        prev = arm_home(side)
        for t in plan_trials(side, list(DEFAULT_POINTS_MM), dims=dims):
            for pose in t.route:
                jump = max(abs(pose[k] - prev[k]) for k in pose if 'finger' not in k and 'roll' not in k)
                assert jump <= JOINT_STEP_RAD + 1e-9
                prev = pose


def test_plan_trials_rejects_unreachable_and_unsafe_points_before_motion(dims):
    trials = plan_trials('left', list(DEFAULT_POINTS_MM), dims=dims)
    assert len(trials) == 3

    with pytest.raises(ValueError, match='required'):
        plan_trials('left', [], dims=dims)
    with pytest.raises(ValueError, match='safety floor'):
        plan_trials('left', [(0.0, 5.0)], dims=dims)
    with pytest.raises(ValueError, match='non-finite'):
        plan_trials('left', [(float('nan'), 30.0)], dims=dims)
    with pytest.raises(ValueError, match='unreachable or unsafe'):
        plan_trials('right', [(500.0, 30.0)], dims=dims)


def test_run_trials_records_errors_rejects_nan_and_returns_home(dims):
    trials = plan_trials('left', [(60.0, 60.0), (80.0, 40.0, 60.0)], dims=dims)
    published = []
    # Includes an invalid 'nan 30' input that must re-prompt safely; the
    # second point is measured in 3D.
    answers = iter(['', 'nan 30', '62.0 61.5', '', '80.0 42.0 62.0'])
    logs = []

    results = run_trials(
        trials, 'left', published.append, lambda _: None,
        lambda _: next(answers), logs.append, dwell=0.1)

    assert len(results) == 2
    assert results[0].dx_mm == pytest.approx(2.0)
    assert results[0].dy_mm is None and results[0].reached_y_mm is None
    assert results[0].dz_mm == pytest.approx(1.5)
    assert results[0].error_mm == pytest.approx(2.5)
    assert results[1].dy_mm == pytest.approx(2.0)
    assert results[1].error_mm == pytest.approx(math.hypot(2.0, 2.0))
    # every route step went out, and the walk home came back through them
    steps = sum(len(t.route) for t in trials)
    assert published[:steps] == [p for t in trials for p in t.route]
    assert published[-1] == arm_home('left')


def test_run_trials_unwinds_home_on_abort_and_interrupt_during_publish(dims):
    trials = plan_trials('left', [(60.0, 60.0), (80.0, 60.0)], dims=dims)
    published = []
    answers = iter(['', 'q'])
    results = run_trials(
        trials, 'left', published.append, lambda _: None,
        lambda _: next(answers), lambda _: None, dwell=0.1)
    assert results == []
    assert published[-1] == arm_home('left')

    # Interrupt inside publish() on the very first move must still unwind home.
    published2 = []

    def flaky_publish(pose):
        published2.append(pose)
        if len(published2) == 1:
            raise KeyboardInterrupt

    with pytest.raises(KeyboardInterrupt):
        run_trials(trials, 'left', flaky_publish, lambda _: None,
                   lambda _: '', lambda _: None, dwell=0.1)
    assert len(published2) == 2
    assert published2[-1] == arm_home('left')


def test_a_second_interrupt_stops_the_unwind_and_never_claims_home(dims):
    # 2026-12-03, mock rehearsal: Ctrl-C, then Ctrl-C again while the arm
    # walked home. The walk stopped half way and the tool still said
    # 'arm returned home'. On the metal that is a lie about where the arm is.
    trials = plan_trials('left', [(60.0, 60.0), (80.0, 60.0)], dims=dims)
    published, said = [], []
    answers = iter(['', 's', ''])

    def ask(_):
        try:
            return next(answers)
        except StopIteration:
            raise KeyboardInterrupt

    sleeps = []
    walk_home = len(trials[0].route) + len(trials[1].route) + 1

    def sleep(_):
        sleeps.append(1)
        if len(sleeps) == walk_home:  # the first sleep of the walk home
            raise KeyboardInterrupt

    with pytest.raises(UnwindInterrupted):
        run_trials(trials, 'left', published.append, sleep, ask,
                   said.append, dwell=0.1)
    assert published[-1] != arm_home('left')
    text = ' '.join(said)
    assert 'NOT home' in text
    assert 'arm back at home' not in text


def test_write_csv_and_summarize(tmp_path, dims):
    trials = plan_trials('left', [(60.0, 60.0), (60.0, 60.0)], dims=dims)
    answers = iter(['', '59.0 60.0', '', '57.0 60.0'])
    results = run_trials(
        trials, 'left', lambda _: None, lambda _: None,
        lambda _: next(answers), lambda _: None, dwell=0.1)

    out_csv = tmp_path / 'touch.csv'
    write_csv(out_csv, results)
    rows = list(csv.DictReader(out_csv.open()))
    assert len(rows) == 2
    assert rows[0]['requested_x_mm'] == '60.00'
    assert rows[0]['requested_y_mm'] == '81.00'
    assert rows[0]['reached_y_mm'] == '' and rows[0]['dy_mm'] == ''
    assert rows[0]['error_mm'] == '1.00'
    assert rows[1]['error_mm'] == '3.00'

    text = summarize(results)
    assert 'mean error 2.00 mm' in text
    assert 'max 3.00 mm' in text
    assert 'repeatability max spread: (60, 81, 60) mm: 2.00 mm (2 trials)' in text


# ------------------------------------------------- the camera measures (2026-12-10)

class FakeCamera:
    """The watcher's LATEST file as a sequence of readings, one per poll."""

    def __init__(self, readings, start=1000.0):
        self.readings = list(readings)
        self.now = start

    def clock(self):
        return self.now

    def sleep(self, s):
        self.now += s

    def read(self):
        if not self.readings:
            return None
        t, tip = self.readings.pop(0)
        return None if tip is None else {'time': t, 'tip': tip}


def test_the_camera_averages_steady_readings_taken_after_the_arm_arrived():
    from soma_driver.touch_test import camera_tip
    cam = FakeCamera([(1000.1, (99.0, 9.0, 9.0)),        # before the settle: ignored
                      (1000.7, (60.0, 81.0, 60.0)),
                      (1000.7, (60.0, 81.0, 60.0)),      # the same reading again: not counted twice
                      (1001.2, (61.0, 81.0, 60.0)),
                      (1001.7, (60.5, 81.5, 60.5))])
    tip = camera_tip(cam.read, cam.sleep, cam.clock, since=1000.0)
    assert tip == pytest.approx((60.5, 81.0, 60.0), abs=1e-3)


def test_a_camera_that_never_settles_gives_nothing_by_the_timeout():
    from soma_driver.touch_test import CAMERA_TIMEOUT_S, camera_tip
    swinging = [(1000.6 + 0.2 * i, (60.0 + 5.0 * (i % 2), 81.0, 60.0)) for i in range(200)]
    cam = FakeCamera(swinging)
    assert camera_tip(cam.read, cam.sleep, cam.clock, since=1000.0) is None
    assert cam.now - 1000.0 >= CAMERA_TIMEOUT_S
    blind = FakeCamera([])
    assert camera_tip(blind.read, blind.sleep, blind.clock, since=1000.0) is None


def test_read_camera_wants_a_fingertip(tmp_path):
    import json
    from soma_driver.touch_test import camera_is_live, read_camera
    p = tmp_path / 'latest.json'
    assert read_camera(str(p)) is None                                   # no watcher
    p.write_text(json.dumps({'time': 5.0, 'tip_mm': None}))
    assert read_camera(str(p)) is None                                   # card only, no rest saved
    p.write_text('{"time": 5.0, "tip_mm": [1, 2')
    assert read_camera(str(p)) is None                                   # half a file
    p.write_text(json.dumps({'time': 5.0, 'tip_mm': [60, 81, float('nan')]}))
    assert read_camera(str(p)) is None
    p.write_text(json.dumps({'time': 5.0, 'tip_mm': [60, 81, 60]}))
    assert read_camera(str(p)) == {'time': 5.0, 'tip': (60.0, 81.0, 60.0)}
    assert camera_is_live(lambda: read_camera(str(p)), lambda: 12.0)
    assert not camera_is_live(lambda: read_camera(str(p)), lambda: 60.0)  # a stale file


def test_with_the_camera_nothing_is_typed_and_a_blind_camera_falls_back(dims):
    trials = plan_trials('left', [(60.0, 60.0), (80.0, 60.0)], dims=dims)
    seen = iter([(61.0, 82.0, 59.0), None])
    asked, said = [], []
    answers = iter(['', '', '80.5 81.0 60.5'])

    def ask(prompt):
        asked.append(prompt)
        return next(answers)

    results = run_trials(trials, 'left', lambda _: None, lambda _: None, ask, said.append,
                         dwell=0.1, camera=lambda: next(seen))
    assert [r.reached_y_mm for r in results] == [82.0, 81.0]
    assert results[0].error_mm == pytest.approx(math.sqrt(3.0))
    assert sum('measured' in a for a in asked) == 1                      # only for the blind one
    assert any('no steady fingertip' in s for s in said)


def test_lean_zero_holds_the_tool_straight_and_results_land_in_the_repo(dims):
    from soma_driver.touch_test import results_dir
    opts = parse_cli(['--arm', 'left', '--points', '50,60', '--lean', '0'])
    assert opts.lean == 0.0 and opts.parsed_points == [(50.0, 60.0)]
    t, = plan_trials('left', opts.parsed_points, dims=dims, lean_deg=opts.lean)
    assert t.phi_deg == pytest.approx(0.0, abs=1e-6)
    leaning, = plan_trials('left', opts.parsed_points, dims=dims)
    assert abs(leaning.phi_deg) > 10.0
    with pytest.raises(SystemExit):
        parse_cli(['--lean', '45'])
    assert results_dir() == Path(__file__).resolve().parents[2] / 'calibration'
