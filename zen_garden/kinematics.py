"""Kinematics of a two-link planar (SCARA-style) arm.

Pure functions only: no GUI, no serial, no file I/O.

Frame and conventions
---------------------
* Origin at the arm base (shoulder axis). x/y in mm, viewed from above.
* theta1: angle of link 1, counterclockwise from +x, radians.
* theta2: angle of link 2 relative to link 1, counterclockwise, radians.
  theta2 = 0 means the arm is fully stretched out.
* Elbow.DOWN is the solution with theta2 >= 0, Elbow.UP the one with theta2 <= 0.
  (Seen from above, DOWN puts the elbow clockwise of the base->target line.)

Reachable set = annulus |L1-L2| <= r <= L1+L2, intersected with the joint limits
(and optionally the table, inset by its margin).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import Iterable, Optional, Sequence

TWO_PI = 2.0 * math.pi
REACH_TOL = 1e-6      # mm; points this close outside the annulus are treated as on it
ANGLE_TOL = 1e-9      # rad; slack on joint limits for float round-off

Joints = tuple[float, float]
Point = tuple[float, float]


class Elbow(str, Enum):
    DOWN = "down"   # theta2 >= 0
    UP = "up"       # theta2 <= 0

    @property
    def other(self) -> "Elbow":
        return Elbow.UP if self is Elbow.DOWN else Elbow.DOWN


@dataclass(frozen=True)
class ArmGeometry:
    l1: float
    l2: float
    theta1_min: float
    theta1_max: float
    theta2_min: float
    theta2_max: float
    theta1_continuous: bool = False   # θ1 can turn forever (no θ1 limits at all)

    @property
    def r_min(self) -> float:
        return abs(self.l1 - self.l2)

    @property
    def r_max(self) -> float:
        return self.l1 + self.l2

    def within_limits(self, q: Joints) -> bool:
        t1, t2 = q
        return ((self.theta1_continuous or self.theta1_min - ANGLE_TOL <= t1 <= self.theta1_max + ANGLE_TOL)
                and self.theta2_min - ANGLE_TOL <= t2 <= self.theta2_max + ANGLE_TOL)


@dataclass(frozen=True)
class Table:
    """Sand table, in the arm-base frame. Usable area is inset by `margin`."""
    shape: str = "circle"     # "circle" (size = diameter) or "square" (size = side)
    size: float = 600.0
    margin: float = 0.0
    center_x: float = 0.0
    center_y: float = 0.0

    @property
    def usable_half(self) -> float:
        return self.size / 2.0 - self.margin

    def contains(self, x: float, y: float) -> bool:
        dx, dy = x - self.center_x, y - self.center_y
        h = self.usable_half + REACH_TOL
        if self.shape == "circle":
            return dx * dx + dy * dy <= h * h
        return abs(dx) <= h and abs(dy) <= h


@dataclass(frozen=True)
class Reach:
    ok: bool
    reason: str = ""

    def __bool__(self) -> bool:
        return self.ok


# --------------------------------------------------------------------------
# Forward kinematics
# --------------------------------------------------------------------------

def fk(q: Joints, g: ArmGeometry) -> Point:
    t1, t2 = q
    return (g.l1 * math.cos(t1) + g.l2 * math.cos(t1 + t2),
            g.l1 * math.sin(t1) + g.l2 * math.sin(t1 + t2))


def elbow_point(q: Joints, g: ArmGeometry) -> Point:
    return (g.l1 * math.cos(q[0]), g.l1 * math.sin(q[0]))


# --------------------------------------------------------------------------
# Inverse kinematics
# --------------------------------------------------------------------------

def wrap_to_pi(a: float) -> float:
    """Map an angle to (-pi, pi]."""
    a = math.fmod(a + math.pi, TWO_PI)
    if a <= 0.0:
        a += TWO_PI
    return a - math.pi


def _fit_to_limits(a: float, lo: float, hi: float, hint: Optional[float]) -> Optional[float]:
    """Among a + 2*pi*k, pick the one inside [lo, hi] closest to `hint`
    (or to `a` itself when there is no hint). None if no copy fits."""
    ref = a if hint is None else hint
    k_lo = math.ceil((lo - ANGLE_TOL - a) / TWO_PI)
    k_hi = math.floor((hi + ANGLE_TOL - a) / TWO_PI)
    if k_lo > k_hi:
        return None
    best = None
    for k in range(k_lo, k_hi + 1):
        c = a + k * TWO_PI
        if best is None or abs(c - ref) < abs(best - ref):
            best = c
    return min(max(best, lo), hi)   # remove ANGLE_TOL overshoot


def ik_raw(x: float, y: float, g: ArmGeometry, elbow: Elbow,
           theta1_hint: Optional[float] = None) -> Optional[Joints]:
    """Analytic IK ignoring joint limits. None if (x, y) is outside the annulus.
    theta1 is returned in (-pi, pi]; theta2 in [-pi, pi]."""
    r2 = x * x + y * y
    r = math.sqrt(r2)
    if r > g.r_max + REACH_TOL or r < g.r_min - REACH_TOL:
        return None
    c2 = (r2 - g.l1 ** 2 - g.l2 ** 2) / (2.0 * g.l1 * g.l2)
    c2 = min(1.0, max(-1.0, c2))
    s2 = math.sqrt(max(0.0, 1.0 - c2 * c2))
    if elbow is Elbow.UP:
        s2 = -s2
    t2 = math.atan2(s2, c2)
    k1 = g.l1 + g.l2 * c2
    k2 = g.l2 * s2
    if r < REACH_TOL and abs(k1) < REACH_TOL and abs(k2) < REACH_TOL:
        # L1 == L2 and target at the base: any theta1 works. Keep the hint.
        t1 = 0.0 if theta1_hint is None else wrap_to_pi(theta1_hint)
    else:
        t1 = wrap_to_pi(math.atan2(y, x) - math.atan2(k2, k1))
    return (t1, t2)


def ik(x: float, y: float, g: ArmGeometry, elbow: Elbow,
       hint: Optional[Joints] = None) -> Optional[Joints]:
    """IK for one elbow branch, fitted inside the joint limits.

    With wrap-around joints there can be several equivalent angles; the one
    closest to `hint` (e.g. the previous waypoint) is returned so paths stay
    continuous. None if this branch cannot reach (x, y) within the limits."""
    raw = ik_raw(x, y, g, elbow, None if hint is None else hint[0])
    if raw is None:
        return None
    if g.theta1_continuous:
        ref = raw[0] if hint is None else hint[0]
        t1 = raw[0] + TWO_PI * round((ref - raw[0]) / TWO_PI)
    else:
        t1 = _fit_to_limits(raw[0], g.theta1_min, g.theta1_max, None if hint is None else hint[0])
    t2 = _fit_to_limits(raw[1], g.theta2_min, g.theta2_max, None if hint is None else hint[1])
    if t1 is None or t2 is None:
        return None
    return (t1, t2)


def ik_solutions(x: float, y: float, g: ArmGeometry,
                 hint: Optional[Joints] = None) -> dict[Elbow, Joints]:
    """Both elbow solutions that respect the joint limits (0, 1 or 2 entries)."""
    out = {}
    for e in Elbow:
        q = ik(x, y, g, e, hint)
        if q is not None:
            out[e] = q
    return out


# --------------------------------------------------------------------------
# Reachability
# --------------------------------------------------------------------------

def check_reach(x: float, y: float, g: ArmGeometry, table: Optional[Table] = None,
                elbow: Optional[Elbow] = None) -> Reach:
    """Can the arm put the magnet at (x, y)? Returns a Reach with a
    human-readable reason when it can't. If `elbow` is given, only that
    branch counts."""
    r = math.hypot(x, y)
    if r > g.r_max + REACH_TOL:
        return Reach(False, f"{r:.1f} mm from the base is past the max reach of {g.r_max:.1f} mm")
    if r < g.r_min - REACH_TOL:
        return Reach(False, f"{r:.1f} mm from the base is inside the dead zone (min reach {g.r_min:.1f} mm)")
    if table is not None and not table.contains(x, y):
        return Reach(False, "outside the table (or within its edge margin)")
    branches = [elbow] if elbow is not None else list(Elbow)
    if any(ik(x, y, g, e) is not None for e in branches):
        return Reach(True)
    # Explain which limit. |theta2| depends only on the distance from the base.
    c2 = (r * r - g.l1 ** 2 - g.l2 ** 2) / (2.0 * g.l1 * g.l2)
    need = math.acos(min(1.0, max(-1.0, c2)))
    signs = [1.0 if b is Elbow.DOWN else -1.0 for b in branches]
    if all(not (g.theta2_min - ANGLE_TOL <= sg * need <= g.theta2_max + ANGLE_TOL) for sg in signs):
        return Reach(False, f"too close to the base (dead zone): it needs |θ2| = "
                            f"{math.degrees(need):.1f}°, past the θ2 limit")
    which = f"elbow-{elbow.value}" if elbow is not None else "either elbow"
    return Reach(False, f"in reach, but {which} would break the θ1 limits")


def is_reachable(x: float, y: float, g: ArmGeometry, table: Optional[Table] = None,
                 elbow: Optional[Elbow] = None) -> bool:
    return check_reach(x, y, g, table, elbow).ok


# --------------------------------------------------------------------------
# Paths: one elbow for the whole path, continuous joint angles
# --------------------------------------------------------------------------

@dataclass
class PathSolution:
    elbow: Elbow
    joints: list[Optional[Joints]]          # None where unreachable
    unreachable: list[int] = field(default_factory=list)
    jumps: list[int] = field(default_factory=list)   # i where joints[i-1] -> joints[i] is too big a step
    theta1_span: float = 0.0                # how far theta1 sweeps over the path (rad)

    @property
    def ok(self) -> bool:
        return not self.unreachable and not self.jumps


def theta1_sweep(points: Sequence[Point], g: ArmGeometry, elbow: Elbow,
                 table: Optional[Table] = None) -> list[float]:
    """theta1 along the path, unwrapped (continuous, may exceed +-pi), for the
    points this elbow can reach in the annulus. Joint limits are ignored here."""
    seq: list[float] = []
    for x, y in points:
        if table is not None and not table.contains(x, y):
            continue
        r = ik_raw(x, y, g, elbow, seq[-1] if seq else None)
        if r is None:
            continue
        t1 = r[0] if not seq else seq[-1] + wrap_to_pi(r[0] - seq[-1])
        seq.append(t1)
    return seq


def _first_theta1(seq: list[float], g: ArmGeometry, start: Optional[Joints]) -> Optional[float]:
    """Pick the copy (+2*pi*k) of the whole theta1 sweep that fits inside the
    theta1 limits, closest to where the arm is now. None if it can't fit."""
    if not seq:
        return None
    if g.theta1_continuous:
        ref = start[0] if start is not None else 0.0
        return seq[0] + TWO_PI * round((ref - seq[0]) / TWO_PI)
    lo, hi = min(seq), max(seq)
    k_lo = math.ceil((g.theta1_min - ANGLE_TOL - lo) / TWO_PI)
    k_hi = math.floor((g.theta1_max + ANGLE_TOL - hi) / TWO_PI)
    if k_lo > k_hi:
        return None
    ref = start[0] if start is not None else 0.0
    k = min(range(k_lo, k_hi + 1), key=lambda k: abs(seq[0] + k * TWO_PI - ref))
    return seq[0] + k * TWO_PI


def _solve_branch(points: Sequence[Point], g: ArmGeometry, elbow: Elbow,
                  table: Optional[Table], max_step: Optional[float],
                  start: Optional[Joints]) -> PathSolution:
    seq = theta1_sweep(points, g, elbow, table)
    sol = PathSolution(elbow=elbow, joints=[], theta1_span=(max(seq) - min(seq)) if seq else 0.0)
    first = _first_theta1(seq, g, start)
    prev = start
    placed_first = False
    for i, (x, y) in enumerate(points):
        q = None
        if table is None or table.contains(x, y):
            hint = prev
            if not placed_first and first is not None:
                hint = (first, prev[1] if prev is not None else 0.0)
            q = ik(x, y, g, elbow, hint)
        if q is None:
            sol.joints.append(None)
            sol.unreachable.append(i)
            continue
        if (max_step is not None and placed_first and sol.joints[i - 1] is not None
                and max(abs(q[0] - prev[0]), abs(q[1] - prev[1])) > max_step):
            sol.jumps.append(i)
        sol.joints.append(q)
        prev = q
        placed_first = True
    return sol


def solve_path(points: Iterable[Point], g: ArmGeometry, prefer: Elbow = Elbow.DOWN,
               table: Optional[Table] = None, max_step: Optional[float] = None,
               start: Optional[Joints] = None) -> PathSolution:
    """Convert a Cartesian path to joint space without ever flipping the elbow.

    For each elbow, theta1 is placed on the copy (+-360 deg) that keeps the whole
    sweep inside the theta1 limits, nearest the arm's current theta1, so a ring
    around the base fits in 360 deg of travel. If the sweep is wider than the
    limits, the leftover wrap shows up in `jumps` and `theta1_span` says how wide.

    The branch with the fewest unreachable points, then fewest jumps, wins; ties
    go to `prefer` (or to the arm's current elbow when `start` is given).
    Unreachable points come back as None and are listed, never dropped."""
    pts = list(points)
    if start is not None and abs(start[1]) > 1e-6:
        prefer = Elbow.DOWN if start[1] > 0 else Elbow.UP
    sols = [_solve_branch(pts, g, e, table, max_step, start) for e in (prefer, prefer.other)]
    return min(sols, key=lambda s: (len(s.unreachable), len(s.jumps)))  # min is stable: prefer wins ties


def effective_r_min(g: ArmGeometry) -> float:
    """Radius of the dead zone around the base: the closest the ball can get,
    given how far theta2 is allowed to fold."""
    fold = min(math.pi, max(abs(g.theta2_min), abs(g.theta2_max)))
    return math.sqrt(max(0.0, g.l1 ** 2 + g.l2 ** 2 + 2 * g.l1 * g.l2 * math.cos(fold)))


def joint_distance(a: Joints, b: Joints) -> float:
    """Largest single-joint change between two configurations (rad)."""
    return max(abs(a[0] - b[0]), abs(a[1] - b[1]))


# --------------------------------------------------------------------------
# Vectorized reachability (for shading the workspace in the GUI)
# --------------------------------------------------------------------------

def _fits_mod_2pi(a, lo: float, hi: float):
    """True where some a + 2*pi*k lies in [lo, hi]."""
    import numpy as np
    k = np.ceil((lo - ANGLE_TOL - a) / TWO_PI)
    return a + k * TWO_PI <= hi + ANGLE_TOL


def reachable_count(x, y, g: ArmGeometry, table: Optional[Table] = None):
    """Number of elbow solutions (0, 1 or 2) inside the joint limits at each
    point of the arrays x, y. Same math as `ik`, vectorized with numpy."""
    import numpy as np
    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)
    r2 = x * x + y * y
    r = np.sqrt(r2)
    inside = (r <= g.r_max + REACH_TOL) & (r >= g.r_min - REACH_TOL)
    if table is not None:
        dx, dy = x - table.center_x, y - table.center_y
        h = table.usable_half + REACH_TOL
        inside &= (dx * dx + dy * dy <= h * h) if table.shape == "circle" else \
            (np.abs(dx) <= h) & (np.abs(dy) <= h)
    c2 = np.clip((r2 - g.l1 ** 2 - g.l2 ** 2) / (2.0 * g.l1 * g.l2), -1.0, 1.0)
    count = np.zeros(x.shape, dtype=np.int8)
    for sign in (1.0, -1.0):
        s2 = sign * np.sqrt(1.0 - c2 * c2)
        t2 = np.arctan2(s2, c2)
        t1 = np.arctan2(y, x) - np.arctan2(g.l2 * s2, g.l1 + g.l2 * c2)
        t1_ok = True if g.theta1_continuous else _fits_mod_2pi(t1, g.theta1_min, g.theta1_max)
        ok = (inside & t1_ok
              & _fits_mod_2pi(t2, g.theta2_min, g.theta2_max))
        count += ok.astype(np.int8)
    return count
