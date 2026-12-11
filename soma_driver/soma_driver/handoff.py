"""The hand-off: take an object from a person's hand, let it go elsewhere (pure).

The first pick and place of SOMA, 2026-12-10, with no vision in the loop:

1. the arm goes to the TAKE point in front of it and opens the gripper;
2. the person puts the object (a pencil) between the fingers; the gripper
   closes one step per ENTER until the person says it holds;
3. the arm carries it to the DROP point and waits; the person puts a cup
   under it; ENTER opens the gripper;
4. the arm walks home along the same route.

Any abort or interrupt while holding walks the route back, and the
gripper opens where it opened before: at the take point, where the
person handed the object over. Home itself closes the gripper, empty.

Routes and checks are the touch test's: small steps, every one checked at
50 Hz both ways against the limits, the torque on every joint, the box,
the plate and the center line, before anything moves.

The gripper never gets a "fully closed" command against the object: a
servo pushing on something it cannot pass stalls and heats, the same as
against a physical stop. It closes in GRIP_STEP steps and stops where the
person says the object holds.
"""
from dataclasses import dataclass

from .kinematics import load_dimensions
from .touch_test import (UnwindInterrupted, _check_moves, _q4, _Route, _unwind_home, arm_home,
                         settle_time_s, TOUCH_LEAN_DEG)

# Defaults for the left arm (y mirrored for the right): the take point in
# front of the arm on its lane, where a hand reaches; the drop point
# forward and outboard, away from the center line, 140 mm up so that a
# 80 mm cup fits under it with room to spare. Both planned and checked on
# 2026-12-10 for both arms.
TAKE_MM = (110.0, 81.0, 100.0)
DROP_MM = (140.0, 130.0, 140.0)
GRIP_OPEN = 1.0
GRIP_STEP = 0.1


def finger_joint(side: str) -> str:
    return f'{side}_arm_finger_l_joint'


def mirror(point_mm, side: str):
    x, y, z = point_mm
    return (x, y if side == 'left' else -y, z)


@dataclass(frozen=True)
class HandoffPlan:
    side: str
    take_mm: tuple[float, float, float]
    drop_mm: tuple[float, float, float]
    to_take: tuple[dict[str, float], ...]
    to_drop: tuple[dict[str, float], ...]


def plan_handoff(side: str, take_mm=None, drop_mm=None, dims=None,
                 margin: float = 0.1) -> HandoffPlan:
    """Plan both routes and check every step, or raise ValueError."""
    if dims is None:
        dims = load_dimensions()
    take = tuple(take_mm) if take_mm is not None else mirror(TAKE_MM, side)
    drop = tuple(drop_mm) if drop_mm is not None else mirror(DROP_MM, side)
    router = _Route(side, dims, 0.0, TOUCH_LEAN_DEG, margin)
    try:
        to_take = router.joints_to(take)
        to_drop = router.joints_to(drop)
    except ValueError as exc:
        raise ValueError(f'no safe route: {exc}') from None
    moves, prev = [], _q4(side, arm_home(side))
    for label, route in (('to the take point', to_take), ('to the drop point', to_drop)):
        for k, pose in enumerate(route, start=1):
            q = _q4(side, pose)
            moves.append((f'{label}, step {k}/{len(route)}', prev, q, None))
            prev = q
    _check_moves(moves, side, dims, {})
    return HandoffPlan(side, take, drop, tuple(to_take), tuple(to_drop))


def _with_finger(pose: dict[str, float], side: str, value: float) -> dict[str, float]:
    out = dict(pose)
    out[finger_joint(side)] = value
    return out


def run_handoff(plan: HandoffPlan, publish, sleep, ask, out,
                dwell: float | None = None) -> bool:
    """Walk the hand-off. True if the object was let go over the drop point.
    Every exit, normal, abort or interrupt, walks home along the route."""
    side = plan.side
    home = arm_home(side)
    walked = [home]

    def go(pose, arrive=False):
        wait = dwell if dwell is not None else max(
            1.0 if arrive else 0.3, settle_time_s(pose, walked[-1]) + (0.3 if arrive else 0.05))
        walked.append(pose)                 # before publishing: an interrupt still unwinds
        publish(pose)
        sleep(wait)

    try:
        if ask(f'{side} arm to the take point ({plan.take_mm[0]:+.0f}, {plan.take_mm[1]:+.0f}, '
               f'{plan.take_mm[2]:+.0f}) mm. ENTER to go, q to abort: ').strip().lower() in ('q', 'quit'):
            return False
        for k, pose in enumerate(plan.to_take, start=1):
            go(pose, arrive=k == len(plan.to_take))
        at = plan.to_take[-1]
        go(_with_finger(at, side, GRIP_OPEN), arrive=True)

        grip = GRIP_OPEN
        out('Put the object between the fingers.')
        while True:
            a = ask(f'  gripper at {grip:.1f} (1 open, 0 closed). ENTER closes a step, '
                    'h when it holds, q to abort: ').strip().lower()
            if a in ('q', 'quit'):
                go(_with_finger(at, side, GRIP_OPEN), arrive=True)
                out('aborted: gripper open, take the object back.')
                return False
            if a == 'h':
                break
            if grip <= 0.0:
                out('  the gripper is closed: if it still does not hold, q and try again.')
                continue
            grip = max(0.0, round(grip - GRIP_STEP, 3))
            go(_with_finger(at, side, grip), arrive=True)
        out(f'holding at {grip:.1f}.')

        for k, pose in enumerate(plan.to_drop, start=1):
            go(_with_finger(pose, side, grip), arrive=k == len(plan.to_drop))
        over = _with_finger(plan.to_drop[-1], side, grip)
        a = ask(f'At the drop point ({plan.drop_mm[0]:+.0f}, {plan.drop_mm[1]:+.0f}, '
                f'{plan.drop_mm[2]:+.0f}) mm. Put the cup under it. ENTER lets go, '
                'q takes it back (it lets go at the take point on the way home): ').strip().lower()
        if a in ('q', 'quit'):
            return False
        go(_with_finger(over, side, GRIP_OPEN), arrive=True)
        out('let go.')
        ask('ENTER to go home: ')
        return True
    except (EOFError, KeyboardInterrupt):
        out('\ninterrupted, returning arm home...')
        raise
    finally:
        _unwind_home(home, walked, publish, sleep, out, dwell)


__all__ = ['DROP_MM', 'GRIP_OPEN', 'GRIP_STEP', 'HandoffPlan', 'TAKE_MM', 'UnwindInterrupted',
           'finger_joint', 'mirror', 'plan_handoff', 'run_handoff']
