import math

import pytest

from config import Settings, deg_to_rad
from kinematics import fk, ik, Elbow
from paths import MoveRefused, plan_go_to_joints, plan_go_to_xy

D = deg_to_rad
S = Settings()            # placeholders: 150/150 mm, θ2 ±150°, 600 mm table, 10 mm margin
G = S.geometry()
HOME = S.home_joints()    # (0°, 90°) -> ball at (150, 150)


def path_xy(moves):
    return [fk(q, G) for q, _ in moves]


def dist_to_segment(p, a, b):
    ax, ay = a; bx, by = b; px, py = p
    t = max(0.0, min(1.0, ((px - ax) * (bx - ax) + (py - ay) * (by - ay)) / ((bx - ax) ** 2 + (by - ay) ** 2)))
    return math.dist(p, (ax + t * (bx - ax), ay + t * (by - ay)))


def test_go_to_xy_draws_a_straight_line():
    start_xy = fk(HOME, G)
    moves, how = plan_go_to_xy(HOME, (220, 40), S)
    assert how == "straight line"
    assert max(dist_to_segment(p, start_xy, (220, 40)) for p in path_xy(moves)) < 0.5
    assert math.dist(path_xy(moves)[-1], (220, 40)) < 1e-6
    assert all(v <= S.max_joint_speed() + 1e-12 for _, v in moves)


def test_go_to_xy_keeps_the_elbow():
    moves, _ = plan_go_to_xy(HOME, (-120, -150), S)   # elbow-down start
    assert all(q[1] >= 0 for q, _ in moves)


def test_go_to_xy_arcs_around_the_dead_zone():
    start = ik(150, 0, G, Elbow.DOWN)
    moves, how = plan_go_to_xy(start, (-150, 0), S)  # straight line passes over the base
    assert how.startswith("arc")
    assert all(S.table().contains(*p) for p in path_xy(moves))
    assert math.dist(path_xy(moves)[-1], (-150, 0)) < 1e-6


@pytest.mark.parametrize("xy,word", [((350, 0), "max reach"), ((20, 10), "dead zone"),
                                     ((0, 295), "table")])
def test_go_to_xy_refuses_with_reason(xy, word):
    with pytest.raises(MoveRefused, match=word):
        plan_go_to_xy(HOME, xy, S)


def test_go_to_xy_refuses_elbow_flip():
    # θ1 limited to [0, 180]: from an elbow-down pose, points just below the +x axis
    # need θ1 < 0 with elbow-down but are fine with elbow-up.
    s = Settings(theta1_continuous=False, theta1_min_deg=0, theta1_max_deg=180)
    g = s.geometry()
    start = ik(100, 200, g, Elbow.DOWN)
    assert start is not None
    target = (200, -20)
    assert ik(*target, g, Elbow.DOWN) is None and ik(*target, g, Elbow.UP) is not None
    with pytest.raises(MoveRefused, match="elbow flipped"):
        plan_go_to_xy(start, target, s)


def test_go_to_joints_ramps_and_lands():
    moves, _ = plan_go_to_joints(HOME, (D(60), D(40)), S)
    assert moves[-1][0] == pytest.approx((D(60), D(40)))
    assert moves[0][1] < S.max_joint_speed() / 2


def test_go_to_joints_refuses_limits():
    with pytest.raises(MoveRefused, match="joint limits"):
        plan_go_to_joints(HOME, (0.0, D(160)), S)


def test_go_to_joints_refuses_leaving_the_table():
    # straightening the arm puts the ball at 300 mm, past the usable 290 mm
    with pytest.raises(MoveRefused, match="leave the table"):
        plan_go_to_joints(HOME, (0.0, 0.0), S)


def test_go_to_joints_noop():
    assert plan_go_to_joints(HOME, HOME, S) == ([], "already there")
