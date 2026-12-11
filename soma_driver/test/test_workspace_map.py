"""The reach map must agree with the model the rest of the repo trusts.

Pure tests, no ROS. Coarse grids (5 mm, 5 deg of lean) keep them fast.
Rewritten 2026-12-10 with kinematics.py: the column camera found that the
shoulder, elbow and wrist pitch swing the arm sideways, so the map is now
an area of the deck per arm, not one lane each, and every number the old
file pinned (the yaw scan, the clavicle angle, the planar lane runs)
belonged to a geometry the metal does not have.
"""
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'scripts'))
sys.path.insert(0, str(REPO / 'soma_driver'))

import workspace_map as wm  # noqa: E402
from soma_driver.kinematics import fk  # noqa: E402

COARSE = dict(x_step_mm=5, lean_step_deg=5.0)


@pytest.fixture(scope='module')
def dims():
    return wm.load_dimensions()


def runs(z_mm, side, dims, **kw):
    return wm.reach_runs(z_mm, side, dims, **{**COARSE, **kw})


def test_home_fingertip_height_is_predicted_within_3_mm_of_the_bench(dims):
    # 2026-10-27 the tape read the hanging tip 38 mm over the plate; the
    # plumb and ruler of 2026-12-09 read 40 at 23 forward of the disc axis.
    for side in ('left', 'right'):
        tip = fk((0.0, 0.0, 0.0, 0.0), side, dims)[0][-1]
        assert tip[2] == pytest.approx(0.039, abs=0.003)
        assert tip[1] == pytest.approx(wm.lane_y(side, dims), abs=1e-9)


def test_the_left_elbow_bend_of_the_smoke_test_lifts_the_tool_294_mm(dims):
    # The smoke test clamps the left elbow at its real limit, -1.8850 rad:
    # forearm 76 + direct tool 150 = 226 mm swing up by 1 - cos, in a plane
    # that hangs chain_pitch back, so times cos(chain_pitch). (The URDF
    # builds the tool from its parts, 149.1 mm, and TF there reads 1 mm less.)
    rest = fk((0.0, 0.0, 0.0, 0.0), 'left', dims)[0][-1]
    bent = fk((0.0, 0.0, -1.8850, 0.0), 'left', dims)[0][-1]
    lift = 0.226 * (1 - math.cos(1.8850)) * math.cos(dims['chain_pitch'])
    assert bent[2] - rest[2] == pytest.approx(lift, abs=1e-4)
    assert bent[2] - rest[2] == pytest.approx(0.294, abs=1e-3)


def test_lanes_are_symmetric_and_outboard_of_the_box(dims):
    # 162 mm between the closed tips, both arms hanging (2026-10-27).
    assert wm.lane_y('left', dims) == pytest.approx(0.081, abs=1e-6)
    assert wm.lane_y('right', dims) == pytest.approx(-0.081, abs=1e-6)
    # The model's own geometry lands on the same lane: box, disc, offset.
    assert dims['mount_ly'] / 2 + dims['disc_h'] + dims['plane_offset'] == pytest.approx(0.081)
    assert wm.lane_y('left', dims) > dims['mount_ly'] / 2


def test_nothing_below_the_hanging_tip_is_reachable(dims):
    # The hanging tip (40 mm up) is the lowest the arm gets: the plate is out
    # of reach. The left yaw's stop sits 0.034 rad behind home, so with the
    # 0.1 rad margin the left arm must swing forward to plan anything; the
    # right one swings back too and holds a short band around its hang.
    for side in ('left', 'right'):
        assert runs(20, side, dims) == []
        assert runs(30, side, dims) == []
    assert runs(40, 'left', dims) == []
    (a, b), = runs(40, 'right', dims)
    assert -30 <= a <= 0 <= b <= 30          # a short band at the hang (x 23)


def test_the_lane_reach_widens_with_height(dims):
    widths = []
    for z in (50, 60, 80, 100):
        r = runs(z, 'left', dims)
        assert len(r) == 1, z
        widths.append(r[0][1] - r[0][0])
    assert widths == sorted(widths) and len(set(widths)) == 4


def test_each_arm_reaches_across_its_lane_up_to_the_center_line(dims):
    # The new freedom: at x = 80, z = 80 the left arm covers its lane and
    # well past it both ways, up to (not over) the center line plus the
    # 20 mm the planner allows; the right arm mirrors it.
    left = wm.across_runs(80, 'left', dims, 80, y_step_mm=5, lean_step_deg=5.0)
    right = wm.across_runs(80, 'right', dims, 80, y_step_mm=5, lean_step_deg=5.0)
    (la, lb), = left
    (ra, rb), = right
    assert la <= 0 and lb >= 150 and la >= -20
    assert rb >= 0 and ra <= -150 and rb <= 20


def test_the_right_arm_needs_the_tool_lean_on_its_own_lane(dims):
    # The right wrist bends only 0.40 rad outward: with the tool held along
    # its plane the right arm folds onto its lane at z = 60 only in a 10 mm
    # band; leaning up to 30 deg opens it to more than 100 mm.
    strict = runs(60, 'right', dims, lean_deg=0.0)
    leaning = runs(60, 'right', dims)
    assert sum(b - a for a, b in strict) <= 15
    assert sum(b - a for a, b in leaning) >= 100


def test_every_mapped_point_solves_and_points_past_it_do_not(dims):
    (a, b), = runs(60, 'left', dims)
    y = wm.lane_y('left', dims) * 1000.0
    assert wm.reachable(a, y, 60, 'left', dims, lean_step_deg=5.0)
    assert wm.reachable(b, y, 60, 'left', dims, lean_step_deg=5.0)
    assert not wm.reachable(b + 5, y, 60, 'left', dims, lean_step_deg=5.0)
    assert not wm.reachable(400, y, 60, 'left', dims, lean_step_deg=5.0)


def test_pockets_are_centered_on_the_run_or_refused():
    assert wm.pockets((-120, 120), 70, 3, 46) == [-70.0, 0.0, 70.0]
    assert wm.pockets((-40, 40), 70, 3, 46) is None
    assert wm.longest([(-10, 5), (20, 90)]) == (20, 90)
    assert wm.longest([]) is None


def test_markdown_table_has_one_row_per_deck(dims):
    rows = wm.reach_table([40, 60], 20, dims, step_mm=10, lean_step_deg=10.0)
    table = wm.markdown_table(rows)
    assert table.count('\n') == 3
    assert '| 40 | 60 |' in table
    assert 'y at x = 80' in table


def test_svg_is_well_formed_with_two_lanes_162_mm_apart(dims):
    cells = {'left': [(60, 80), (70, 80)], 'right': [(60, -80)]}
    svg = wm.render_svg(dims, cells, 10, {'left': [-70.0, 0.0, 70.0], 'right': None}, 46, 40)
    root = ET.fromstring(svg)
    ns = {'s': 'http://www.w3.org/2000/svg'}
    lanes = root.findall(".//s:line[@class='lane']", ns)
    assert len(lanes) == 2
    y = {ln.get('id'): float(ln.get('y1')) for ln in lanes}
    assert y['left_lane'] - y['right_lane'] == pytest.approx(-162.0, abs=0.2)
    assert len(root.findall(".//s:rect[@class='reach_left']", ns)) == 2
    assert len(root.findall(".//s:rect[@class='pocket']", ns)) == 3
