"""The hand-off (2026-12-10): take a pencil from a hand, let it go over a cup."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from soma_driver.handoff import (  # noqa: E402
    GRIP_OPEN, GRIP_STEP, finger_joint, plan_handoff, run_handoff)
from soma_driver.kinematics import fk, load_dimensions  # noqa: E402
from soma_driver.touch_test import _q4, arm_home, parse_cli  # noqa: E402


@pytest.fixture(scope='module')
def dims():
    return load_dimensions()


@pytest.mark.parametrize('side', ['left', 'right'])
def test_both_arms_plan_the_default_points_and_land_on_them(side, dims):
    plan = plan_handoff(side, dims=dims)
    for route, target in ((plan.to_take, plan.take_mm), (plan.to_drop, plan.drop_mm)):
        tip = fk(_q4(side, route[-1]), side, dims)[0][-1]
        assert tuple(v * 1000 for v in tip) == pytest.approx(target, abs=0.5)
    s = 1 if side == 'left' else -1
    assert plan.take_mm == (110.0, s * 81.0, 100.0)
    assert plan.drop_mm[1] * s > 81.0                       # outboard, away from the other arm


def test_an_unsafe_or_unreachable_point_is_refused_before_anything_moves(dims):
    with pytest.raises(ValueError, match='no safe route'):
        plan_handoff('left', drop_mm=(400.0, 81.0, 140.0), dims=dims)
    with pytest.raises(ValueError):
        plan_handoff('left', take_mm=(110.0, -60.0, 100.0), dims=dims)   # across the center line


class Bench:
    def __init__(self, answers):
        self.answers, self.poses, self.said = list(answers), [], []

    def ask(self, prompt):
        if not self.answers:
            raise EOFError
        return self.answers.pop(0)


def _run(plan, answers):
    b = Bench(answers)
    done = run_handoff(plan, b.poses.append, lambda s: None, b.ask, b.said.append, dwell=0.1)
    return done, b


def test_the_gripper_closes_step_by_step_and_never_past_where_it_holds(dims):
    plan = plan_handoff('left', dims=dims)
    done, b = _run(plan, ['', '', '', '', 'h', '', ''])      # go, three steps, holds, let go, home
    assert done
    f = finger_joint('left')
    fingers = [p[f] for p in b.poses]
    held = GRIP_OPEN - 3 * GRIP_STEP
    i_open = fingers.index(GRIP_OPEN)                  # it travels closed and empty, opens there
    assert fingers[i_open:i_open + 4] == pytest.approx([1.0, 0.9, 0.8, held])
    # carried at the held value, never squeezed further, then let go
    carried = fingers[i_open + 4:i_open + 4 + len(plan.to_drop)]
    assert carried == pytest.approx([held] * len(plan.to_drop))
    assert fingers[i_open + 4 + len(plan.to_drop)] == GRIP_OPEN
    assert b.poses[-1] == arm_home('left')
    assert any('let go' in s for s in b.said)


def test_abort_before_holding_opens_and_goes_home(dims):
    plan = plan_handoff('left', dims=dims)
    done, b = _run(plan, ['', '', 'q'])
    assert not done
    assert b.poses[-1] == arm_home('left')
    assert any('take the object back' in s for s in b.said)
    fingers = [p[finger_joint('left')] for p in b.poses]
    i_open = fingers.index(GRIP_OPEN)
    assert fingers[i_open:i_open + 3] == pytest.approx([1.0, 0.9, 1.0])   # one step, then open again


def test_an_interrupt_while_carrying_walks_home(dims):
    plan = plan_handoff('left', dims=dims)
    b = Bench(['', 'h'])
    n = {'k': 0}

    def sleep(_):
        n['k'] += 1
        if n['k'] == len(plan.to_take) + 4:                    # on the way to the drop point
            raise KeyboardInterrupt

    with pytest.raises(KeyboardInterrupt):
        run_handoff(plan, b.poses.append, sleep, b.ask, b.said.append, dwell=0.1)
    assert b.poses[-1] == arm_home('left')


def test_the_cli_takes_handoff_points():
    o = parse_cli(['--arm', 'right', '--handoff', '--drop', '140,-120,150'])
    assert o.handoff and o.take is None and o.drop == (140.0, -120.0, 150.0)
    with pytest.raises(SystemExit):
        parse_cli(['--handoff', '--drop', '140,150'])
    with pytest.raises(SystemExit):
        parse_cli(['--take', '110,81,100'])
    with pytest.raises(SystemExit):
        parse_cli(['--handoff', '--points', '60,60'])
