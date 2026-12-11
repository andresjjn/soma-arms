#!/usr/bin/env python3
"""Where can each arm put its fingertip? The deck reach map of SOMA.

Each arm hangs from the central box at its lane, 81 mm outboard of the
bench centerline (tip_lane_y, half the 162 mm between the closed tips).
Since 2026-12-10 the model is the one the column camera measured: J1
swings the arm forward, and the shoulder, elbow and wrist pitch swing it
SIDEWAYS (kinematics.py). So an arm is not held to its lane: it reaches
an area of the deck, which this script maps. The lane is still where the
arm hangs and where the v0.3 deck puts its pockets, so the lane runs are
reported too. (Until that day this was a planar map of each lane alone:
the model held all four big joints parallel.)

The tool may lean up to --lean degrees inside its plane, the same freedom
the touch test gives it: the right wrist bends only 0.40 rad outward, too
little to fold the right arm onto its own lane with the tool straight.

Pure Python, no ROS. Inputs are the measured dimensions
(soma_description/config/dimensions.yaml) and the measured joint limits
(soma_driver SERVO_MAP). Output: a markdown table of reachable intervals
per deck height, and an SVG drawing of the deck in millimeters.

    python3 scripts/workspace_map.py --deck 40 60 80 --grasp 20
    python3 scripts/workspace_map.py --deck 40 --svg docs/workspace_map.svg

Frame: the robot frame, mm. x forward (away from the column), y left, z
up from the plate top; the disc axis at x = 0.
"""
import argparse
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / 'soma_driver'))
from soma_driver.kinematics import (  # noqa: E402
    SIDES,
    lane_y,
    load_dimensions,
    solve_pose,
)

LEAN_DEG = 30.0


def reachable(x_mm: float, y_mm: float, z_mm: float, side: str, dims: dict[str, float],
              margin: float = 0.1, lean_deg: float = LEAN_DEG, lean_step_deg: float = 1.0) -> bool:
    """Can `side` put its fingertip at (x, y, z) mm, every check passed?"""
    return solve_pose((x_mm / 1000.0, y_mm / 1000.0, z_mm / 1000.0), side, dims, margin=margin,
                      tool_scan_deg=lean_deg, tool_step_deg=lean_step_deg) is not None


def _runs(values: list[int], ok, step: int) -> list[tuple[int, int]]:
    runs: list[list[int]] = []
    for v in values:
        if ok(v):
            if runs and runs[-1][1] == v - step:
                runs[-1][1] = v
            else:
                runs.append([v, v])
    return [(a, b) for a, b in runs]


def reach_runs(z_mm: float, side: str, dims: dict[str, float], y_mm: float | None = None,
               margin: float = 0.1, x_from_mm: int = -150, x_to_mm: int = 300,
               x_step_mm: int = 1, lean_deg: float = LEAN_DEG, lean_step_deg: float = 1.0
               ) -> list[tuple[int, int]]:
    """Contiguous x intervals (mm, + forward) the fingertip reaches at
    height z_mm along y_mm (default: the arm's lane)."""
    y = lane_y(side, dims) * 1000.0 if y_mm is None else y_mm
    return _runs(list(range(x_from_mm, x_to_mm + 1, x_step_mm)),
                 lambda x: reachable(x, y, z_mm, side, dims, margin, lean_deg, lean_step_deg),
                 x_step_mm)


def across_runs(z_mm: float, side: str, dims: dict[str, float], x_mm: float,
                margin: float = 0.1, y_step_mm: int = 1, lean_deg: float = LEAN_DEG,
                lean_step_deg: float = 1.0) -> list[tuple[int, int]]:
    """Contiguous y intervals (mm, + left) the fingertip reaches at height
    z_mm on the line x = x_mm."""
    return _runs(list(range(-300, 301, y_step_mm)),
                 lambda y: reachable(x_mm, y, z_mm, side, dims, margin, lean_deg, lean_step_deg),
                 y_step_mm)


def reach_cells(z_mm: float, side: str, dims: dict[str, float], step_mm: int = 10,
                margin: float = 0.1, lean_deg: float = LEAN_DEG, lean_step_deg: float = 2.0
                ) -> list[tuple[int, int]]:
    """Every (x, y) grid point, step_mm apart, the fingertip reaches at z_mm."""
    return [(x, y) for x in range(-150, 301, step_mm) for y in range(-300, 301, step_mm)
            if reachable(x, y, z_mm, side, dims, margin, lean_deg, lean_step_deg)]


def pockets(run: tuple[int, int], pitch_mm: float, count: int,
            pocket_mm: float) -> list[float] | None:
    """`count` pocket centers at `pitch_mm`, centered on the run, or None
    when a pocket of `pocket_mm` would not fit inside the run."""
    a, b = run
    mid = (a + b) / 2
    centers = [mid + (i - (count - 1) / 2) * pitch_mm for i in range(count)]
    if centers[0] - pocket_mm / 2 < a or centers[-1] + pocket_mm / 2 > b:
        return None
    return centers


def longest(runs: list[tuple[int, int]]) -> tuple[int, int] | None:
    return max(runs, key=lambda r: r[1] - r[0]) if runs else None


def reach_table(decks_mm: list[float], grasp_mm: float, dims, margin: float = 0.1,
                across_x_mm: float = 80.0, step_mm: int = 1, lean_deg: float = LEAN_DEG,
                lean_step_deg: float = 1.0) -> list[dict]:
    rows = []
    for deck in decks_mm:
        z = deck + grasp_mm
        row = {'deck_mm': deck, 'z_tip_mm': z, 'across_x_mm': across_x_mm}
        for side in SIDES:
            row[side] = reach_runs(z, side, dims, margin=margin, x_step_mm=step_mm,
                                   lean_deg=lean_deg, lean_step_deg=lean_step_deg)
            row[f'{side}_across'] = across_runs(z, side, dims, across_x_mm, margin=margin,
                                                y_step_mm=step_mm, lean_deg=lean_deg,
                                                lean_step_deg=lean_step_deg)
        rows.append(row)
    return rows


def _fmt_runs(runs) -> str:
    return ', '.join(f'[{a:+d}, {b:+d}]' for a, b in runs) if runs else 'none'


def markdown_table(rows: list[dict]) -> str:
    x = rows[0]['across_x_mm'] if rows else 80
    lines = ['| deck (mm) | fingertip height (mm) | left lane x (mm, + forward) | right lane x (mm) '
             f'| left y at x = {x:g} (mm, + left) | right y at x = {x:g} (mm) |',
             '|---|---|---|---|---|---|']
    for r in rows:
        lines.append(f"| {r['deck_mm']:g} | {r['z_tip_mm']:g} | {_fmt_runs(r['left'])} "
                     f"| {_fmt_runs(r['right'])} | {_fmt_runs(r['left_across'])} "
                     f"| {_fmt_runs(r['right_across'])} |")
    return '\n'.join(lines)


def render_svg(dims: dict[str, float], cells_by_side: dict[str, list[tuple[int, int]]],
               cell_mm: float, pockets_by_side: dict[str, list[float] | None], pocket_mm: float,
               deck_mm: float, note: str = '') -> str:
    """Top view of the bench in millimeters: plate, column, box, the area
    each arm reaches, lanes and pockets. Page x = robot forward, page up =
    robot left (a plan seen from above the column)."""
    mm = lambda v: v * 1000.0  # noqa: E731
    plate_x0 = mm(-dims['plate_x_back'] - dims['plate_lx'] / 2)
    plate_x1 = mm(-dims['plate_x_back'] + dims['plate_lx'] / 2)
    plate_y = mm(dims['plate_ly'] / 2)
    col_cx = mm(-dims['mount_lx'] / 2 - dims['col_gap_x'] - dims['col_lx'] / 2)
    col_hx, col_hy = mm(dims['col_lx'] / 2), mm(dims['col_ly'] / 2)
    box_hx, box_hy = mm(dims['mount_lx'] / 2), mm(dims['mount_ly'] / 2)
    xs = [plate_x0, plate_x1] + [c[0] for cells in cells_by_side.values() for c in cells]
    ys = [plate_y] + [abs(c[1]) for cells in cells_by_side.values() for c in cells]
    x_min, x_max = min(xs) - 30, max(xs) + 30
    y_half = max(ys) + 30
    w, h = x_max - x_min, 2 * y_half
    px = lambda x: x - x_min  # noqa: E731
    py = lambda y: y_half - y  # noqa: E731
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{w:.1f}mm" height="{h:.1f}mm" '
           f'viewBox="0 0 {w:.1f} {h:.1f}">',
           '<style>.ref{fill:none;stroke:#555;stroke-width:0.2;stroke-dasharray:2 1}'
           '.reach_left{fill:#06c;fill-opacity:0.25}.reach_right{fill:#c60;fill-opacity:0.25}'
           '.lane{stroke:#333;stroke-width:0.3;stroke-dasharray:1 1}'
           '.pocket{fill:none;stroke:#d00;stroke-width:0.2}'
           '.axis{stroke:#999;stroke-width:0.2;stroke-dasharray:1 1}'
           'text{font-family:sans-serif;font-size:4px;fill:#333}</style>',
           f'<title>SOMA deck reach, fingertip {deck_mm:g} mm above the plate</title>',
           f'<rect class="ref" id="plate" x="{px(plate_x0):.1f}" y="{py(plate_y):.1f}" '
           f'width="{plate_x1 - plate_x0:.1f}" height="{2 * plate_y:.1f}"/>',
           f'<rect class="ref" id="column" x="{px(col_cx - col_hx):.1f}" y="{py(col_hy):.1f}" '
           f'width="{2 * col_hx:.1f}" height="{2 * col_hy:.1f}"/>',
           f'<rect class="ref" id="central_box" x="{px(-box_hx):.1f}" y="{py(box_hy):.1f}" '
           f'width="{2 * box_hx:.1f}" height="{2 * box_hy:.1f}"/>',
           f'<line class="axis" id="disc_axis" x1="{px(0):.1f}" y1="0" x2="{px(0):.1f}" y2="{h:.1f}"/>']
    half = cell_mm / 2
    for side in SIDES:
        for x, y in cells_by_side.get(side, []):
            out.append(f'<rect class="reach_{side}" x="{px(x - half):.1f}" y="{py(y + half):.1f}" '
                       f'width="{cell_mm:.1f}" height="{cell_mm:.1f}"/>')
        y = mm(lane_y(side, dims))
        out.append(f'<line class="lane" id="{side}_lane" x1="0" y1="{py(y):.1f}" '
                   f'x2="{w:.1f}" y2="{py(y):.1f}"/>')
        for i, c in enumerate(pockets_by_side.get(side) or []):
            out.append(f'<rect class="pocket" id="{side}_pocket_{i}" x="{px(c - pocket_mm / 2):.1f}" '
                       f'y="{py(y + pocket_mm / 2):.1f}" width="{pocket_mm:.1f}" height="{pocket_mm:.1f}"/>')
        out.append(f'<text x="2" y="{py(y) - 2:.1f}">{side} lane, y = {y:+.1f} mm</text>')
    out.append(f'<text x="2" y="{h - 2:.1f}">x forward to the right, mm. {note}</text>')
    out.append('</svg>')
    return '\n'.join(out)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--deck', type=float, nargs='+', default=[20, 40, 60, 80],
                    help='deck top heights above the plate, mm')
    ap.add_argument('--grasp', type=float, default=20.0,
                    help='fingertip height above the deck when grasping, mm')
    ap.add_argument('--margin', type=float, default=0.1, help='radians kept inside every limit')
    ap.add_argument('--lean', type=float, default=LEAN_DEG,
                    help='how far the tool may lean in its plane, deg')
    ap.add_argument('--across', type=float, default=80.0,
                    help='x of the line across the deck reported in the table, mm')
    ap.add_argument('--step', type=int, default=1, help='grid of the table, mm')
    ap.add_argument('--pockets', type=int, default=3)
    ap.add_argument('--pitch', type=float, default=70.0, help='pocket pitch, mm')
    ap.add_argument('--pocket', type=float, default=46.0, help='pocket side, mm (40 mm part + play)')
    ap.add_argument('--svg', type=Path, help='write the deck drawing here (uses the first --deck)')
    ap.add_argument('--cell', type=int, default=10, help='grid of the drawing, mm')
    args = ap.parse_args(argv)

    dims = load_dimensions()
    rows = reach_table(args.deck, args.grasp, dims, args.margin, args.across, args.step,
                       args.lean)
    print(f'Lanes at y = {lane_y("left", dims) * 1000:+.1f} mm (left) and '
          f'{lane_y("right", dims) * 1000:+.1f} mm (right); margin {args.margin} rad; '
          f'tool lean up to {args.lean:g} deg in its plane\n')
    print(markdown_table(rows))
    first = rows[0]
    pockets_by_side = {}
    print(f"\nPockets on the lanes, deck at {first['deck_mm']:g} mm "
          f"({args.pockets} x {args.pocket:g} mm at {args.pitch:g} mm pitch, longest run):")
    for side in SIDES:
        run = longest(first[side])
        centers = pockets(run, args.pitch, args.pockets, args.pocket) if run else None
        pockets_by_side[side] = centers
        shown = ', '.join(f'{c:+.0f}' for c in centers) if centers else 'do not fit'
        print(f'  {side:5s} run {run}: {shown}')
    if args.svg:
        cells = {s: reach_cells(first['z_tip_mm'], s, dims, args.cell, args.margin, args.lean)
                 for s in SIDES}
        args.svg.write_text(render_svg(dims, cells, args.cell, pockets_by_side, args.pocket,
                                       first['z_tip_mm'], f'tool lean up to {args.lean:g} deg'))
        print(f'\nwrote {args.svg}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
