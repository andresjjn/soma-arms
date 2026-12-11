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
