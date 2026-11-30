import math

import numpy as np
import pytest

from config import Settings
from paths import PATTERNS, Workspace, plan_path
from responsive import LevelSmoother, db_to_level, level_to_shape, shape_points

S = Settings()
WS = Workspace.from_settings(S)


def sharpest_turn_deg(points):
    """Largest change of direction at any point: corners show up, long straights don't hide them."""
    P = np.asarray(points)
    d = np.diff(P, axis=0)
    a = np.arctan2(d[:, 1], d[:, 0])
    turn = np.abs((np.diff(a) + np.pi) % (2 * np.pi) - np.pi)
    return float(np.degrees(turn.max()))


@pytest.mark.parametrize("level", np.linspace(0, 1, 21).tolist())
def test_every_level_gives_a_runnable_drawing(level):
    name, params, pts, clip = shape_points(level, WS)
    assert name in PATTERNS
    plan = plan_path(pts, S.home_joints(), S, clip=clip)
    assert plan.ok, (level, name, plan.problems)


def test_calm_is_smooth_and_busy_is_angular():
    calm = level_to_shape(0.05, WS)
    busy = level_to_shape(0.95, WS)
    assert calm[0] == "Rose" and calm[1]["sharp"] >= 1.0
    assert busy[0] == "Star" and busy[1]["points"] >= 12
    # measured on the drawings themselves, after resampling to even spacing
    from paths import resample
    smooth = sharpest_turn_deg(resample(shape_points(0.05, WS)[2], 2.0))
    spiky = sharpest_turn_deg(resample(shape_points(0.95, WS)[2], 2.0))
    assert smooth < 15 and spiky > 60, (smooth, spiky)


def test_level_is_clamped():
    assert level_to_shape(-3, WS) == level_to_shape(0, WS)
    assert level_to_shape(7, WS) == level_to_shape(1, WS)


def test_smoother_follows_with_time_constant():
    sm = LevelSmoother(tau_s=2.0)
    assert sm.update(0.0, now=0.0) == 0.0
    v = sm.update(1.0, now=2.0)                       # one time constant later
    assert v == pytest.approx(1 - math.exp(-1), rel=1e-6)
    assert sm.update(1.0, now=100.0) == pytest.approx(1.0)


def test_db_mapping():
    assert db_to_level(-90) == 0.0 and db_to_level(0) == 1.0
    assert db_to_level(-37.5) == pytest.approx(0.5)
