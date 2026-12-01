import dataclasses
import math

import pytest

from config import Settings
from importers import (ImportFailed, fit_to_workspace, join_strokes, parse_csv,
                       parse_path_d, parse_svg)
from kinematics import check_reach, effective_r_min, fk
from paths import (PATTERNS, Workspace, clip_to_workspace, gen_lissajous, orient_path,
                   plan_path, resample, current_elbow)

CONT = Settings(theta1_continuous=True)        # θ1 can spin: every pattern should run
LIMITED = Settings(theta1_continuous=False)    # the limited-θ1 option, ±180°
SPACING = CONT.path_spacing_mm


def gaps(pts):
    return [math.dist(a, b) for a, b in zip(pts, pts[1:])]


# ---- every generator: reachable, evenly spaced, plans cleanly -----------------

@pytest.mark.parametrize("name", list(PATTERNS))
def test_pattern_defaults_plan_and_are_reachable(name):
    s = CONT
    spec = PATTERNS[name]
    ws = Workspace.from_settings(s)
    raw = spec.generate(ws)
    plan = plan_path(raw, s.home_joints(), s, clip=spec.clip_by_default)
    assert plan.ok, plan.problems
    g, t = s.geometry(), s.table()
    for p in plan.points:
        assert check_reach(*p, g, t).ok, p
    gs = gaps(plan.points)
    assert max(gs) <= SPACING * 1.01                       # never a gap wider than the spacing
    near = sum(1 for d in gs if abs(d - SPACING) < 0.05) / len(gs)
    assert near > 0.9                                      # almost all exactly the spacing
    # the arm really ends where the drawing ends
    assert math.dist(fk(plan.moves[-1][0], g), plan.points[-1]) < 1e-6


@pytest.mark.parametrize("name", list(PATTERNS))
def test_pattern_parameter_extremes_never_produce_bad_moves(name):
    """Whatever the sliders say, a plan is either refused or entirely safe."""
    s = CONT
    spec = PATTERNS[name]
    ws = Workspace.from_settings(s)
    g, t = s.geometry(), s.table()
    for pick in ("lo", "hi"):
        vals = {p.key: getattr(p, pick) for p in spec.params}
        if "r_in" in vals and "r_out" in vals and pick == "lo":
            vals["r_out"] = 1.0
        try:
            raw = spec.generate(ws, vals)
        except (ValueError, ZeroDivisionError):
            continue
        if len(raw) < 2:
            continue
        plan = plan_path(raw, s.home_joints(), s, clip=True)
        if plan.ok:
            assert all(t.contains(*fk(q, g)) and g.within_limits(q) for q, _ in plan.moves)


def test_ball_speed_is_capped():
    s = dataclasses.replace(CONT, max_ball_speed_mm_s=60.0)
    ws = Workspace.from_settings(s)
    plan = plan_path(PATTERNS["Spiral"].generate(ws), s.home_joints(), s)
    g = s.geometry()
    prev = s.home_joints()
    for q, v in plan.moves:
        d_joint = max(abs(q[0] - prev[0]), abs(q[1] - prev[1]))
        d_ball = math.dist(fk(prev, g), fk(q, g))
        t = d_joint / v
        assert d_ball / t <= 60.0 * 1.001 or d_ball < 1e-6
        prev = q
    assert plan.eta_s > plan.length_mm / 60.0               # can't beat the cap


# ---- θ1 limits ----------------------------------------------------------------

def test_multi_turn_spiral_refused_with_turn_count_under_limited_theta1():
    ws = Workspace.from_settings(LIMITED)
    plan = plan_path(PATTERNS["Spiral"].generate(ws, {"turns": 3}), LIMITED.home_joints(), LIMITED)
    assert not plan.ok and plan.moves == []
    assert "turns" in plan.problems[0] and "360°" in plan.problems[0]


def test_ring_around_base_fits_360_by_starting_at_the_seam():
    s = LIMITED
    ring = [(200 * math.cos(a), 200 * math.sin(a)) for a in [2 * math.pi * k / 720 for k in range(721)]]
    assert plan_path(ring, s.home_joints(), s, orient=True).ok
    assert not plan_path(ring, s.home_joints(), s, orient=False).ok


def test_rings_fit_with_some_slack_when_rotated():
    # Rings over r 83..288 need 418° of θ1 (the elbow offset changes with radius).
    # With ±270°, starting at 0° puts the sweep across the limit; rotated -90° it fits.
    s = dataclasses.replace(LIMITED, theta1_min_deg=-270, theta1_max_deg=270)
    ws = Workspace.from_settings(s)
    bad = plan_path(PATTERNS["Rings"].generate(ws), s.home_joints(), s)
    assert not bad.ok and "Rotation" in bad.problems[0]
    assert plan_path(PATTERNS["Rings"].generate(ws, {"rotation": -90}), s.home_joints(), s).ok


def test_open_path_runs_from_the_end_nearest_the_ball():
    s = CONT
    here = fk(s.home_joints(), s.geometry())          # (150, 150)
    line = [(100.0, -200.0), (150.0, 140.0)]
    plan = plan_path(line, s.home_joints(), s)
    assert math.dist(plan.points[0], (150.0, 140.0)) < 1e-6
    assert len(plan.travel) < 20                       # short hop, not a trip across the table


# ---- clipping -------------------------------------------------------------------

def test_clip_wraps_dead_zone_crossings_with_arcs():
    s = CONT
    g = s.geometry()
    ws = Workspace.from_settings(s)
    pts = resample(gen_lissajous({"ax": 250, "ay": 250, "a": 3, "b": 2, "phase": 90, "rotation": 0}, ws), SPACING)
    clipped, idx = clip_to_workspace(pts, s)
    r_lo = effective_r_min(g)
    assert idx
    assert all(math.hypot(*p) >= r_lo for p in clipped)
    assert max(gaps(clipped)) <= SPACING * 1.01        # arcs are continuous, no jump across the base


def test_clip_pulls_points_onto_the_table():
    s = CONT
    pts = resample([(0.0, 150.0), (400.0, 150.0)], SPACING)
    clipped, idx = clip_to_workspace(pts, s)
    t = s.table()
    assert idx and all(t.contains(*p) for p in clipped)


def test_unclipped_out_of_table_is_refused_with_hint():
    s = CONT
    plan = plan_path([(0.0, 150.0), (400.0, 150.0)], s.home_joints(), s, clip=False)
    assert not plan.ok and "Clip" in plan.problems[0]


# ---- import ---------------------------------------------------------------------

def test_csv_skips_headers_and_accepts_separators():
    pts = parse_csv("x,y\n0,0\n10;0\n10\t10\n# comment\n0 10\n")
    assert pts == [(0, 0), (10, 0), (10, 10), (0, 10)]
    with pytest.raises(ImportFailed):
        parse_csv("only one line 1,2")


def test_svg_path_commands_absolute_and_relative():
    sub = parse_path_d("M10 10 L20 10 l0 10 H10 v-10 Z")
    assert len(sub) == 1
    assert sub[0] == [(10, 10), (20, 10), (20, 20), (10, 20), (10, 10), (10, 10)]
    curve = parse_path_d("M0,0 C0,10 10,10 10,0 S20,-10 20,0 Q25,10 30,0 T40,0")
    assert curve[0][-1] == pytest.approx((40, 0))
    arc = parse_path_d("M0 0 A10 10 0 0 1 20 0")[0]
    assert arc[-1] == pytest.approx((20, 0))
    assert min(y for _, y in arc) == pytest.approx(-10, abs=0.2)   # sweep=1 bulges to -y (SVG y-down)
    assert len(parse_path_d("M0 0 L1 1 M5 5 L6 6")) == 2


def test_svg_shapes_and_transform_warning():
    svg = """<svg xmlns="http://www.w3.org/2000/svg">
      <rect x="0" y="0" width="10" height="5"/>
      <circle cx="0" cy="0" r="3"/>
      <g transform="translate(5,5)"><polyline points="0,0 1,1 2,0"/></g>
    </svg>"""
    strokes, warn = parse_svg(svg)
    assert len(strokes) == 3 and warn
    with pytest.raises(ImportFailed):
        parse_svg("<svg xmlns='http://www.w3.org/2000/svg'/>")
    with pytest.raises(ImportFailed):
        parse_svg("not xml <")


def test_fit_to_workspace_centers_scales_and_flips():
    pts = [(0, 0), (100, 0), (100, 50)]
    out = fit_to_workspace(pts, 10, 20, 200, fill=0.5, flip_y=True)
    xs, ys = [p[0] for p in out], [p[1] for p in out]
    assert (min(xs) + max(xs)) / 2 == pytest.approx(10)
    assert (min(ys) + max(ys)) / 2 == pytest.approx(20)
    assert max(math.dist(p, (10, 20)) for p in out) == pytest.approx(100)
    assert out[2][1] < out[1][1]          # SVG +y (down) becomes -y on the table


def test_imported_svg_plans_end_to_end():
    s = CONT
    ws = Workspace.from_settings(s)
    strokes, _ = parse_svg("""<svg xmlns="http://www.w3.org/2000/svg">
        <path d="M 10 80 C 40 10, 65 10, 95 80 S 150 150, 180 80"/></svg>""")
    pts = fit_to_workspace(join_strokes(strokes), ws.cx, ws.cy, ws.r_out, 0.9, flip_y=True)
    assert plan_path(pts, s.home_joints(), s, clip=True).ok


def test_continuous_theta1_never_unwinds_between_patterns():
    s = CONT
    ws = Workspace.from_settings(s)
    spiral = plan_path(PATTERNS["Spiral"].generate(ws), s.home_joints(), s)
    after = spiral.moves[-1][0]
    assert abs(math.degrees(after[0])) > 1000            # θ1 has wound up several turns
    rings = plan_path(PATTERNS["Rings"].generate(ws), after, s)
    assert rings.ok
    first_drawn = rings.solution.joints[0]
    assert abs(first_drawn[0] - after[0]) < math.pi      # starts on the nearest turn, no unwinding
    travel_t1 = [q[0] for q, _ in rings.moves[:len(rings.travel)]]
    assert max(abs(t - after[0]) for t in travel_t1) < math.pi


# ---- the MG90S arm: 70 mm links, one-sided elbow, tiny dead zone ---------------

MG90S = Settings(l1_mm=70.0, l2_mm=70.0, theta2_min_deg=0.0, theta2_max_deg=175.0,
                 table_size_mm=296.0, table_margin_mm=5.0, ball_diameter_mm=10.0)


@pytest.mark.parametrize("name", list(PATTERNS))
def test_every_pattern_plans_on_the_mg90s_arm(name):
    s = MG90S
    ws = Workspace.from_settings(s)
    spec = PATTERNS[name]
    plan = plan_path(spec.generate(ws), s.home_joints(), s, clip=spec.clip_by_default)
    assert plan.ok, plan.problems
    g, t = s.geometry(), s.table()
    prev = s.home_joints()
    for q, _ in plan.moves:
        assert t.contains(*fk(q, g)) and g.within_limits(q)
        assert max(abs(q[0] - prev[0]), abs(q[1] - prev[1])) <= s.max_joint_step() + 1e-9
        prev = q


def test_curve_through_the_centre_is_subdivided_not_refused():
    """Near the 6 mm dead zone, 2 mm of ball travel can turn θ1 by ~16°: smooth motion
    that coarse sampling would mistake for a jump. The planner subdivides it."""
    s = MG90S
    line = [(-100.0, 3.0), (100.0, 3.0)]               # passes 3 mm from the base
    plan = plan_path(line, s.home_joints(), s, clip=True)
    assert plan.ok, plan.problems
    assert len(plan.points) > 200 / s.path_spacing_mm  # extra points were inserted
