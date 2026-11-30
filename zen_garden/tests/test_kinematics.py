import math
import random

import pytest

from config import Settings, deg_to_rad, rad_to_deg
from kinematics import (ArmGeometry, Elbow, Table, check_reach, fk, ik, ik_raw,
                        ik_solutions, is_reachable, solve_path, wrap_to_pi)

D = deg_to_rad


def geom(l1=150.0, l2=150.0, t1=(-180, 180), t2=(-150, 150)):
    return ArmGeometry(l1, l2, D(t1[0]), D(t1[1]), D(t2[0]), D(t2[1]))


def close(p, q, tol=1e-6):
    return math.hypot(p[0] - q[0], p[1] - q[1]) < tol


def random_points_in_annulus(g, n, seed=0):
    rng = random.Random(seed)
    for _ in range(n):
        r = math.sqrt(rng.uniform(g.r_min ** 2, g.r_max ** 2))
        a = rng.uniform(-math.pi, math.pi)
        yield (r * math.cos(a), r * math.sin(a))


# ---- FK(IK(p)) == p ------------------------------------------------------

@pytest.mark.parametrize("l1,l2", [(150, 150), (200, 120), (120, 200), (180, 60)])
@pytest.mark.parametrize("elbow", list(Elbow))
def test_fk_ik_roundtrip_unlimited(l1, l2, elbow):
    g = geom(l1, l2, t2=(-180, 180))
    for p in random_points_in_annulus(g, 2000, seed=l1 * 7 + l2):
        q = ik_raw(*p, g, elbow)
        assert q is not None
        assert close(fk(q, g), p, 1e-6), (p, q)
        if elbow is Elbow.DOWN:
            assert q[1] >= -1e-12
        else:
            assert q[1] <= 1e-12


@pytest.mark.parametrize("elbow", list(Elbow))
def test_fk_ik_roundtrip_with_limits(elbow):
    g = geom(200, 120, t1=(-170, 170), t2=(-140, 140))
    hits = 0
    for p in random_points_in_annulus(g, 3000, seed=3):
        q = ik(*p, g, elbow)
        if q is None:
            continue
        hits += 1
        assert g.within_limits(q)
        assert close(fk(q, g), p, 1e-6)
    assert hits > 1000


def test_ik_on_a_grid_covers_both_solutions():
    g = geom(150, 150)
    for x in range(-300, 301, 15):
        for y in range(-300, 301, 15):
            sols = ik_solutions(x, y, g)
            for q in sols.values():
                assert close(fk(q, g), (x, y), 1e-6)
            if 1 < math.hypot(x, y) < g.r_max - 1 and math.hypot(x, y) > 2 * 150 * math.sin(D(15)):
                # comfortably inside: both elbows are within +-150 deg
                assert set(sols) == {Elbow.UP, Elbow.DOWN}


def test_two_solutions_are_mirror_images():
    g = geom(200, 120)
    up = ik(150, 80, g, Elbow.UP)
    dn = ik(150, 80, g, Elbow.DOWN)
    assert up[1] == pytest.approx(-dn[1])
    ang = math.atan2(80, 150)
    assert (up[0] - ang) == pytest.approx(-(dn[0] - ang))


# ---- unreachable points --------------------------------------------------

@pytest.mark.parametrize("p", [(301, 0), (0, -400), (250, 250), (1e6, 1e6)])
def test_beyond_max_reach_rejected(p):
    g = geom(150, 150)
    assert ik_raw(*p, g, Elbow.DOWN) is None
    assert ik_solutions(*p, g) == {}
    r = check_reach(*p, g)
    assert not r.ok and "max reach" in r.reason


@pytest.mark.parametrize("p", [(0, 0), (79, 0), (0, -50), (40, 40)])
def test_inside_dead_zone_rejected(p):
    g = geom(200, 120)  # r_min = 80
    assert ik_solutions(*p, g) == {}
    r = check_reach(*p, g)
    assert not r.ok and "dead zone" in r.reason


def test_outside_table_rejected():
    g = geom(200, 200)
    t = Table("circle", 600, margin=10)        # usable radius 290
    assert is_reachable(280, 0, g, t)
    assert not is_reachable(295, 0, g, t)
    assert "table" in check_reach(295, 0, g, t).reason
    sq = Table("square", 400, margin=0, center_x=50)   # x in [-150, 250]
    assert is_reachable(249, 199, g, sq)
    assert not is_reachable(-160, 0, g, sq)


def test_boundary_of_annulus_is_reachable():
    g = geom(200, 120)
    q = ik(320, 0, g, Elbow.DOWN)                 # fully stretched
    assert q == pytest.approx((0.0, 0.0), abs=1e-6)
    q = ik(0, 80, g, Elbow.DOWN)                # fully folded, needs theta2 = 180
    assert q is None                              # ...which is past the 150 deg limit
    g2 = geom(200, 120, t2=(-180, 180))
    q = ik(0, 80, g2, Elbow.DOWN)
    assert q is not None and close(fk(q, g2), (0, 80))
    assert ik_raw(320 + 1e-9, 0, g, Elbow.UP) is not None   # float noise tolerated
    assert ik_raw(320.01, 0, g, Elbow.UP) is None


def test_equal_links_at_base_uses_hint():
    g = geom(150, 150, t2=(-180, 180))
    q = ik(0, 0, g, Elbow.DOWN, hint=(0.7, 3.0))
    assert q is not None
    assert q[0] == pytest.approx(0.7)
    assert close(fk(q, g), (0, 0), 1e-6)


# ---- joint-limit edge cases ----------------------------------------------

def test_theta2_limit_exactly_at_edge_is_accepted():
    g = geom(150, 150, t2=(-150, 150))
    q_edge = (D(10), D(150))
    p = fk(q_edge, g)
    q = ik(*p, g, Elbow.DOWN)
    assert q is not None and q[1] == pytest.approx(D(150))


def test_theta2_just_past_limit_is_rejected():
    g = geom(150, 150, t2=(-150, 150))
    p = fk((D(10), D(150.5)), g)
    assert ik(*p, g, Elbow.DOWN) is None
    assert ik(*p, g, Elbow.UP) is None   # the mirror needs -150.5 too
    r = check_reach(*p, g)
    assert not r.ok and "θ2 limit" in r.reason and "150.5" in r.reason


def test_theta1_limit_rejects_only_the_branch_that_breaks_it():
    # theta1 limited to [0, 90]; a target at 45 deg.
    g = geom(150, 150, t1=(0, 90))
    p = fk((D(45 - 30), D(60)), g)        # elbow-down: theta1 = 15 deg   -> ok
    sols = ik_solutions(*p, g)            # elbow-up:   theta1 = 75 deg   -> ok
    assert set(sols) == {Elbow.UP, Elbow.DOWN}
    p = fk((D(-20), D(130)), g)           # down needs theta1 = -20 -> out
    sols = ik_solutions(*p, g)
    assert Elbow.DOWN not in sols
    assert check_reach(*p, g, elbow=Elbow.DOWN).ok is False


def test_theta1_wrap_picks_equivalent_angle_inside_limits():
    # theta1 allowed from 90 to 400 deg: a target near +x must come back as ~360
    g = geom(150, 150, t1=(90, 400))
    q = ik(200, 10, g, Elbow.DOWN)
    assert q is not None
    assert D(90) <= q[0] <= D(400)
    assert close(fk(q, g), (200, 10))
    assert rad_to_deg(q[0]) > 300


def test_theta1_wrap_follows_hint():
    # 720 deg of travel: two copies of every angle fit; the hint picks one
    g = geom(150, 150, t1=(-360, 360))
    q_lo = ik(200, 10, g, Elbow.DOWN, hint=(D(-30), 0.5))
    q_hi = ik(200, 10, g, Elbow.DOWN, hint=(D(300), 0.5))
    assert q_hi[0] - q_lo[0] == pytest.approx(2 * math.pi)


def test_wrap_to_pi():
    assert wrap_to_pi(3 * math.pi) == pytest.approx(math.pi)
    assert wrap_to_pi(-math.pi) == pytest.approx(math.pi)
    assert wrap_to_pi(0.1 + 4 * math.pi) == pytest.approx(0.1)


# ---- paths: no elbow flips, flagged problems -----------------------------

def circle(r, n=360, cx=0, cy=0):
    return [(cx + r * math.cos(2 * math.pi * i / n), cy + r * math.sin(2 * math.pi * i / n))
            for i in range(n)]


def test_path_keeps_one_elbow():
    g = geom(150, 150)
    sol = solve_path(circle(200, cx=20), g, Elbow.UP)
    assert sol.elbow is Elbow.UP and not sol.unreachable
    assert all((q[1] <= 0) for q in sol.joints)


def test_path_switches_elbow_choice_when_preferred_cannot_reach():
    # theta2 only allowed positive: elbow-up is impossible everywhere except full stretch
    g = geom(150, 150, t2=(0, 150))
    sol = solve_path(circle(200), g, Elbow.UP)
    assert sol.elbow is Elbow.DOWN
    assert not sol.unreachable


def test_path_flags_unreachable_points_and_never_fills_them():
    g = geom(150, 150)
    pts = [(100, 0), (400, 0), (0, 100)]
    sol = solve_path(pts, g)
    assert sol.unreachable == [1]
    assert sol.joints[1] is None
    assert sol.joints[0] is not None and sol.joints[2] is not None


def test_path_flags_theta1_wraparound_jump():
    # +-180 deg on theta1: a full circle around the base must cross the seam
    g = geom(150, 150, t1=(-180, 180))
    sol = solve_path(circle(250, 720), g, Elbow.DOWN, max_step=D(10))
    assert not sol.unreachable
    assert len(sol.jumps) == 1


def test_path_with_wide_theta1_has_no_jump():
    g = geom(150, 150, t1=(-360, 360))  # start is ~-34 deg, so +360 needs room past 270
    sol = solve_path(circle(250, 720), g, Elbow.DOWN, max_step=D(10))
    assert sol.ok
    t1 = [q[0] for q in sol.joints]
    assert max(abs(b - a) for a, b in zip(t1, t1[1:])) < D(2)


def test_path_respects_start_elbow():
    g = geom(150, 150)
    sol = solve_path(circle(200, cx=20), g, Elbow.DOWN, start=(0.0, D(-40)))
    assert sol.elbow is Elbow.UP


# ---- config conversion ---------------------------------------------------

def test_settings_roundtrip(tmp_path):
    s = Settings(l1_mm=180, theta2_max_deg=140)
    s.extra = {"future_key": 1}
    f = tmp_path / "c.json"
    s.save(f)
    s2 = Settings.load(f)
    assert s2.l1_mm == 180 and s2.extra == {"future_key": 1}
    g = s2.geometry()
    assert g.theta2_max == pytest.approx(D(140))
    assert s2.validate() == []


def test_settings_validation_catches_bad_values():
    assert Settings(l1_mm=0).validate()
    assert Settings(theta1_min_deg=10, theta1_max_deg=0).validate()
    assert Settings(table_shape="hexagon").validate()
