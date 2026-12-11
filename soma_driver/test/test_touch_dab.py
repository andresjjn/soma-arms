"""The dab mode of the touch test: the raised box, the route, the press (pure)."""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from soma_driver.kinematics import load_dimensions  # noqa: E402
from soma_driver.touch_test import (  # noqa: E402
    DAB_BOX_CLEAR_MM,
    DAB_BOX_MARGIN_X_MM,
    DAB_MAX_STEP_RAD,
    DAB_PRESS_MM,
    _q4,
    _ticks,
    arm_home,
    dab_pose_fault,
    parse_cli,
    pen_tip_mm,
    plan_dabs,
    run_dabs,
)

# The bench of 2026-12-09: a box on the wood against the plate's front edge,
# its paper 55 mm over the plate, three dots in front of the left arm.
NOMINAL = dict(side='left', xs_mm=[65.0, 75.0, 85.0], surface_z_mm=55.0, pen_mm=0.0,
               box_near_x_mm=55.0)


@pytest.fixture(scope='module')
def dims():
    return load_dimensions()


@pytest.fixture(scope='module')
def plans(dims):
    return plan_dabs(dims=dims, **NOMINAL)


def _walk(plans):
    """Every pose the runner plays, in order, home first."""
    q = [_q4('left', arm_home('left'))]
    for t in plans:
        q += [_q4('left', p) for p in t.approach]
        q += [_q4('left', p) for p in t.descent]
        q += [_q4('left', p) for p in reversed(t.descent[:-1])] + [_q4('left', t.hover)]
    return q


def test_the_nominal_bench_plans(plans, dims):
    assert [t.x_mm for t in plans] == [65.0, 75.0, 85.0]
    for t in plans:
        assert t.y_mm == pytest.approx(81.0)         # on the arm's lane by default
        (x, y, z), _ = pen_tip_mm(_q4('left', t.touch), 'left', dims, 0.0)
        assert x == pytest.approx(t.x_mm, abs=0.5)
        assert y == pytest.approx(t.y_mm, abs=0.5)
        assert z == pytest.approx(55.0 - DAB_PRESS_MM, abs=0.5)


def test_dots_off_the_lane_and_a_pen_land_where_asked(dims):
    # Since 2026-12-10 the arm reaches across its lane, and a pen runs
    # along the tool, whose direction the solution decides.
    plans = plan_dabs(dims=dims, **{**NOMINAL, 'xs_mm': [70.0], 'pen_mm': 10.0}, y_mm=90.0)
    (x, y, z), _ = pen_tip_mm(_q4('left', plans[0].touch), 'left', dims, 10.0)
    assert (x, y, z) == pytest.approx((70.0, 90.0, 55.0 - DAB_PRESS_MM), abs=0.1)


def test_no_step_hops_between_ik_branches(plans):
    walk = _walk(plans)
    for a, b in zip(walk, walk[1:]):
        assert max(abs(u - v) for u, v in zip(a, b)) <= DAB_MAX_STEP_RAD + 1e-9


def test_every_tick_clears_the_box_except_straight_over_a_target(plans, dims):
    near = NOMINAL['box_near_x_mm'] - DAB_BOX_MARGIN_X_MM
    walk = _walk(plans)
    targets = [(t.x_mm, t.y_mm) for t in plans]
    for a, b in zip(walk, walk[1:]):
        for q0, q1 in ((a, b), (b, a)):
            for q in _ticks(q0, q1, 'left'):
                (x, y, z), _ = pen_tip_mm(q, 'left', dims, 0.0)
                if x >= near and z < 55.0 + DAB_BOX_CLEAR_MM:
                    # only on the way down to a dot, right over it
                    assert min(math.hypot(x - tx, y - ty) for tx, ty in targets) <= 5.0
                    assert z >= 55.0 - DAB_PRESS_MM - 0.5


def test_a_tip_in_the_box_zone_is_a_fault_while_travelling(plans, dims):
    touch = _q4('left', plans[0].touch)
    assert dab_pose_fault(touch, 'left', dims, 0.0, 55.0, 55.0, target_mm=(65.0, 81.0)) is None
    assert 'box zone' in dab_pose_fault(touch, 'left', dims, 0.0, 55.0, 55.0, target_mm=None)
    assert 'strays' in dab_pose_fault(touch, 'left', dims, 0.0, 55.0, 55.0, target_mm=(65.0, 90.0))


def test_a_dot_off_the_box_or_a_long_pen_is_refused(dims):
    with pytest.raises(ValueError, match='not on the box'):
        plan_dabs(dims=dims, **{**NOMINAL, 'xs_mm': [57.0]})
    with pytest.raises(ValueError, match='pen'):
        plan_dabs(dims=dims, **{**NOMINAL, 'pen_mm': 45.0})
    with pytest.raises(ValueError, match='floor'):
        plan_dabs(dims=dims, **{**NOMINAL, 'surface_z_mm': 5.0})


def test_a_surface_out_of_reach_is_refused_before_anything_moves(dims):
    with pytest.raises(ValueError):
        plan_dabs(dims=dims, **{**NOMINAL, 'surface_z_mm': 40.0})


class Bench:
    def __init__(self, answers):
        self.answers = list(answers)
        self.log = []

    def publish(self, pose):
        self.log.append(('pose', dict(pose)))

    def sleep(self, s):
        self.log.append(('sleep', s))

    def ask(self, prompt):
        self.log.append(('ask', prompt))
        if not self.answers:
            raise EOFError
        a = self.answers.pop(0)
        if isinstance(a, BaseException):
            raise a
        return a

    def poses(self):
        return [e[1] for e in self.log if e[0] == 'pose']


def test_the_press_is_never_held_and_the_arm_comes_home(plans):
    bench = Bench(['', '', '', '', '', ''])
    done = run_dabs(plans, 'left', bench.publish, bench.sleep, bench.ask, lambda m: None)
    assert done == 3
    for t in plans:
        i = next(k for k, e in enumerate(bench.log) if e[0] == 'pose' and e[1] == t.touch)
        after = bench.log[i + 1:]
        assert after[0][0] == 'sleep'              # the ramp's arrival only
        assert after[1] == ('pose', t.descent[-2] if len(t.descent) > 1 else t.hover)
    assert bench.poses()[-1] == arm_home('left')
    assert sum(p == t.touch for p in bench.poses() for t in plans) == 3


def test_abort_over_the_first_target_never_touches(plans):
    bench = Bench(['', 'q'])
    assert run_dabs(plans, 'left', bench.publish, bench.sleep, bench.ask, lambda m: None) == 0
    assert all(p != t.touch for p in bench.poses() for t in plans)
    assert bench.poses()[-1] == arm_home('left')


def test_an_interrupt_at_the_bottom_goes_up_first(plans):
    t = plans[0]

    class Stop(Bench):
        def sleep(self, s):
            super().sleep(s)
            if self.poses() and self.poses()[-1] == t.touch:
                raise KeyboardInterrupt

    bench = Stop(['', ''])
    with pytest.raises(KeyboardInterrupt):
        run_dabs(plans, 'left', bench.publish, bench.sleep, bench.ask, lambda m: None)
    poses = bench.poses()
    i = poses.index(t.touch)
    expected_up = list(reversed(t.descent[:-1])) + [t.hover]
    assert poses[i + 1:i + 1 + len(expected_up)] == expected_up
    assert poses[-1] == arm_home('left')


def test_the_cli_wants_both_camera_numbers():
    opts = parse_cli(['--arm', 'left', '--dab', '65', '75', '--surface', '55', '--box-near', '55'])
    assert opts.dab == [65.0, 75.0] and opts.surface == 55.0 and opts.pen == 0.0
    with pytest.raises(SystemExit):
        parse_cli(['--dab', '65', '--surface', '55'])
    with pytest.raises(SystemExit):
        parse_cli(['--dab', '65', '--surface', '55', '--box-near', '55', '--points', '60,60'])


def test_step_mode_asks_before_every_route_step_and_can_stop_anywhere(plans, dims):
    n = len(plans[0].approach)
    bench = Bench([''] * 3 + ['q'])                # move, two steps, then stop at the third
    assert run_dabs(plans, 'left', bench.publish, bench.sleep, bench.ask, lambda m: None,
                    step=True, dims=dims) == 0
    asks = [e[1] for e in bench.log if e[0] == 'ask']
    assert sum('the model puts the tip' in a for a in asks) == 3 and n > 3
    walked = bench.poses()
    assert walked[:2] == list(plans[0].approach[:2])
    assert walked[-1] == arm_home('left')
    assert plans[0].approach[2] not in walked
