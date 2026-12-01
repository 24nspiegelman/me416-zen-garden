"""Paths: Cartesian pattern points -> checked, ramped joint-space moves.

Contents
--------
* Pattern generators (`PATTERNS`): spiral, rings, rose, Lissajous, spirograph,
  star, square spiral. Each returns a list of (x, y) points in mm, base frame.
* Path tools: resampling, clipping to the workspace, choosing where a loop starts.
* Planning: `plan_path` (pattern -> moves, or the reasons it can't run) and the
  manual-move planners `plan_go_to_xy` / `plan_go_to_joints`.

A "move" is (q, speed): joint target in radians, and the speed in rad/s of the
leading joint for the segment that ends at q (see protocol.md MOVEJ).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable, Optional, Sequence

import numpy as np

from config import Settings, rad_to_deg
from kinematics import (TWO_PI, ANGLE_TOL, Elbow, Joints, PathSolution, Point,
                        check_reach, effective_r_min, fk, ik, joint_distance,
                        solve_path, theta1_sweep)

Move = tuple[Joints, float]

JOINT_INTERP_STEP = math.radians(2.0)   # max joint change per MOVEJ when interpolating
JOINT_CHECK_STEP = math.radians(0.5)    # how finely a joint-space move is checked against the table
MIN_SPEED = math.radians(2.0)           # floor so ramps never ask for ~0 deg/s
CLIP_INSET = 1.0                        # mm inside the reachable edge when clipping


class MoveRefused(Exception):
    """A move that must not be sent. The message says why, for the UI."""


# ==========================================================================
# Workspace summary (what pattern defaults are sized from)
# ==========================================================================

@dataclass(frozen=True)
class Workspace:
    cx: float          # table center, base frame (mm)
    cy: float
    r_in: float        # pattern radius that stays clear of the dead zone (about the table center)
    r_out: float       # largest radius about the table center that is on the table and in reach

    @classmethod
    def from_settings(cls, s: Settings) -> "Workspace":
        g, t = s.geometry(), s.table()
        off = math.hypot(t.center_x, t.center_y)
        r_in = effective_r_min(g) + off + 5.0
        r_out = min(t.usable_half, g.r_max - off) - 2.0
        return cls(t.center_x, t.center_y, r_in, max(r_in + 1.0, r_out))


# ==========================================================================
# Pattern generators
# ==========================================================================

@dataclass(frozen=True)
class Param:
    key: str
    label: str
    lo: float
    hi: float
    default: float | Callable[[Workspace], float]
    step: float = 1.0
    decimals: int = 0
    unit: str = ""

    def default_for(self, ws: Workspace) -> float:
        v = self.default(ws) if callable(self.default) else self.default
        return min(self.hi, max(self.lo, v))


@dataclass(frozen=True)
class PatternSpec:
    name: str
    params: tuple[Param, ...]
    build: Callable[[dict, Workspace], list[Point]]
    clip_by_default: bool = False
    note: str = ""

    def defaults(self, ws: Workspace) -> dict:
        return {p.key: p.default_for(ws) for p in self.params}

    def generate(self, ws: Workspace, values: Optional[dict] = None) -> list[Point]:
        v = self.defaults(ws)
        v.update(values or {})
        pts = self.build(v, ws)
        return _rotate(pts, ws.cx, ws.cy, math.radians(v.get("rotation", 0.0)))


def _rotate(pts: list[Point], cx: float, cy: float, a: float) -> list[Point]:
    if abs(a) < 1e-12:
        return pts
    c, s = math.cos(a), math.sin(a)
    return [(cx + c * (x - cx) - s * (y - cy), cy + s * (x - cx) + c * (y - cy)) for x, y in pts]


def _polar(ws: Workspace, r: np.ndarray, th: np.ndarray) -> list[Point]:
    return list(zip((ws.cx + r * np.cos(th)).tolist(), (ws.cy + r * np.sin(th)).tolist()))


ROT = Param("rotation", "Rotation", -180, 180, 0, 5, 0, "°")
R_IN = lambda ws: math.ceil(ws.r_in)
R_OUT = lambda ws: math.floor(ws.r_out)


def gen_spiral(v: dict, ws: Workspace) -> list[Point]:
    turns = v["turns"]
    n = max(2, int(turns * 360))
    t = np.linspace(0.0, 1.0, n)
    r = v["r_in"] + (v["r_out"] - v["r_in"]) * t
    if v["inward"] >= 0.5:
        r = r[::-1]
    return _polar(ws, r, TWO_PI * turns * t)


def gen_rings(v: dict, ws: Workspace) -> list[Point]:
    """Concentric rings, alternating direction so theta1 never winds up.
    Consecutive rings are joined by a short radial line."""
    count = max(1, int(round(v["count"])))
    radii = np.linspace(v["r_in"], v["r_out"], count) if count > 1 else np.array([v["r_out"]])
    th = np.linspace(0.0, TWO_PI, 361)
    pts: list[Point] = []
    for i, r in enumerate(radii):
        ring = _polar(ws, np.full_like(th, r), th if i % 2 == 0 else th[::-1])
        pts.extend(ring)
    return pts


def gen_rose(v: dict, ws: Workspace) -> list[Point]:
    """Petals between r_in and r_out: r = r_in + (r_out - r_in) * ((1 + cos(k th)) / 2) ** sharp,
    k = n / d. The curve closes after d turns. sharp >= 1 is smooth everywhere (bigger =
    thinner petals); sharp < 1 gives fat petals with V-shaped cusps between them."""
    n, d = max(1, int(round(v["petals"]))), max(1, int(round(v["d"])))
    th = np.linspace(0.0, TWO_PI * d, int(720 * d) + 1)
    w = ((1.0 + np.cos(n / d * th)) / 2.0) ** v["sharp"]
    return _polar(ws, v["r_in"] + (v["r_out"] - v["r_in"]) * w, th)


def gen_lissajous(v: dict, ws: Workspace) -> list[Point]:
    t = np.linspace(0.0, TWO_PI, 2001)
    x = ws.cx + v["ax"] * np.sin(v["a"] * t + math.radians(v["phase"]))
    y = ws.cy + v["ay"] * np.sin(v["b"] * t)
    return list(zip(x.tolist(), y.tolist()))


def gen_spirograph(v: dict, ws: Workspace) -> list[Point]:
    """Hypotrochoid: a wheel of `r` teeth rolling inside a ring of `R` teeth, pen at
    `pen` of the wheel radius. Scaled so its outer edge is at `size`."""
    R, r = max(2, int(round(v["R"]))), max(1, int(round(v["r"])))
    if r >= R:
        r = R - 1
    loops = r // math.gcd(R, r)
    t = np.linspace(0.0, TWO_PI * loops, int(1440 * loops) + 1)
    d = v["pen"] * r
    x = (R - r) * np.cos(t) + d * np.cos((R - r) / r * t)
    y = (R - r) * np.sin(t) - d * np.sin((R - r) / r * t)
    scale = v["size"] / ((R - r) + d)
    return list(zip((ws.cx + scale * x).tolist(), (ws.cy + scale * y).tolist()))


def gen_star(v: dict, ws: Workspace) -> list[Point]:
    """Layers of n-pointed stars from r_out inward, each twisted a little, alternating direction."""
    n = max(3, int(round(v["points"])))
    layers = max(1, int(round(v["layers"])))
    pts: list[Point] = []
    for L in range(layers):
        f = 1.0 - L * (1.0 - v["inner"]) / max(1, layers) if layers > 1 else 1.0
        ro = v["r_out"] * f
        ri = max(ws.r_in, ro * v["inner"])
        tw = math.radians(v["twist"]) * L
        ang = [tw + math.pi * k / n for k in range(2 * n + 1)]
        if L % 2:
            ang = ang[::-1]
        pts.extend((ws.cx + (ro if k % 2 == 0 else ri) * math.cos(a),
                    ws.cy + (ro if k % 2 == 0 else ri) * math.sin(a))
                   for k, a in zip(range(2 * n + 1) if L % 2 == 0 else range(2 * n, -1, -1), ang))
    return pts


def gen_square_spiral(v: dict, ws: Workspace) -> list[Point]:
    """Square spiral from half-size `r_in` out to half-size `r_out` (corners reach r_out * √2)."""
    turns = max(1, int(round(v["turns"])))
    h0, h1 = v["r_in"], v["r_out"]
    step = (h1 - h0) / turns
    pts: list[Point] = [(ws.cx + h0, ws.cy)]
    h = h0
    for _ in range(turns):
        # one lap counterclockwise: up the right side, left, down, right, growing as it goes
        pts += [(ws.cx + h, ws.cy + h), (ws.cx - h, ws.cy + h), (ws.cx - h, ws.cy - h)]
        h += step
        pts += [(ws.cx + h, ws.cy - h + step), (ws.cx + h, ws.cy)]
    return pts


def _sq_r_out(ws: Workspace) -> float:
    return math.floor(ws.r_out / math.sqrt(2.0))


PATTERNS: dict[str, PatternSpec] = {
    "Spiral": PatternSpec("Spiral", (
        Param("r_in", "Inner radius", 0, 400, R_IN, 1, 0, "mm"),
        Param("r_out", "Outer radius", 0, 400, R_OUT, 1, 0, "mm"),
        Param("turns", "Turns", 0.25, 40, 8, 0.25, 2),
        Param("inward", "Inward (0/1)", 0, 1, 0, 1, 0),
        ROT), gen_spiral,
        note="Each turn needs another 360° of θ1 travel."),
    "Rings": PatternSpec("Rings", (
        Param("r_in", "Inner radius", 0, 400, R_IN, 1, 0, "mm"),
        Param("r_out", "Outer radius", 0, 400, R_OUT, 1, 0, "mm"),
        Param("count", "Rings", 1, 60, 8, 1, 0),
        ROT), gen_rings,
        note="Rings alternate direction, so θ1 only needs 360° of travel."),
    "Rose": PatternSpec("Rose", (
        Param("r_in", "Inner radius", 0, 400, R_IN, 1, 0, "mm"),
        Param("r_out", "Outer radius", 0, 400, R_OUT, 1, 0, "mm"),
        Param("petals", "Petals n", 1, 40, 7, 1, 0),
        Param("d", "Turns d", 1, 12, 1, 1, 0),
        Param("sharp", "Sharpness", 0.2, 8, 1, 0.1, 1),
        ROT), gen_rose),
    "Lissajous": PatternSpec("Lissajous", (
        Param("ax", "Width (x amplitude)", 0, 400, lambda ws: math.floor(0.75 * ws.r_out), 1, 0, "mm"),
        Param("ay", "Height (y amplitude)", 0, 400, lambda ws: math.floor(0.75 * ws.r_out), 1, 0, "mm"),
        Param("a", "x frequency", 1, 12, 3, 1, 0),
        Param("b", "y frequency", 1, 12, 2, 1, 0),
        Param("phase", "Phase", 0, 180, 90, 5, 0, "°"),
        ROT), gen_lissajous, clip_by_default=True,
        note="Passes over the center, so points in the dead zone are pushed to its edge."),
    "Spirograph": PatternSpec("Spirograph", (
        Param("R", "Ring teeth R", 3, 200, 96, 1, 0),
        Param("r", "Wheel teeth r", 1, 199, 60, 1, 0),
        Param("pen", "Pen (fraction of wheel)", 0.05, 1.5, 0.8, 0.05, 2),
        Param("size", "Outer radius", 10, 400, R_OUT, 1, 0, "mm"),
        ROT), gen_spirograph, clip_by_default=True,
        note="Goes around the center r / gcd(R, r) times; each time needs 360° of θ1."),
    "Star": PatternSpec("Star", (
        Param("points", "Points", 3, 24, 6, 1, 0),
        Param("r_out", "Outer radius", 0, 400, R_OUT, 1, 0, "mm"),
        Param("inner", "Inner / outer", 0.1, 0.95, 0.5, 0.05, 2),
        Param("layers", "Layers", 1, 20, 3, 1, 0),
        Param("twist", "Twist per layer", -90, 90, 0, 1, 0, "°"),
        ROT), gen_star),
    "Square spiral": PatternSpec("Square spiral", (
        Param("r_in", "Inner half-size", 0, 300, R_IN, 1, 0, "mm"),
        Param("r_out", "Outer half-size", 0, 300, _sq_r_out, 1, 0, "mm"),
        Param("turns", "Turns", 1, 30, 5, 1, 0),
        ROT), gen_square_spiral,
        note="Each turn needs another 360° of θ1 travel."),
}


# ==========================================================================
# Path tools
# ==========================================================================

def resample(points: Sequence[Point], spacing: float) -> list[Point]:
    """Evenly spaced points along the polyline (by arc length), endpoints kept."""
    pts = [tuple(p) for p in points]
    if len(pts) < 2 or spacing <= 0:
        return list(pts)
    out = [pts[0]]
    carry = 0.0                      # distance travelled since the last emitted point
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        seg = math.hypot(x1 - x0, y1 - y0)
        if seg == 0:
            continue
        d = spacing - carry
        while d <= seg + 1e-12:
            f = d / seg
            out.append((x0 + f * (x1 - x0), y0 + f * (y1 - y0)))
            d += spacing
        carry = seg - (d - spacing)
    if math.hypot(out[-1][0] - pts[-1][0], out[-1][1] - pts[-1][1]) > 1e-6:
        out.append(pts[-1])
    return out


def path_length(points: Sequence[Point]) -> float:
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def clip_to_workspace(points: Sequence[Point], s: Settings,
                      spacing: Optional[float] = None) -> tuple[list[Point], list[int]]:
    """Make a drawing reachable by bending it around what the ball can't reach.

    * Points past the table edge or past max reach are pulled in to that edge.
    * Each stretch inside the dead zone around the base is replaced by an arc
      along the dead zone's edge, the short way round, from where the drawing
      enters to where it leaves (pushing points straight out would fling a line
      through the center to opposite sides of the base).

    Returns the new points and the indices (in the new list) that were changed.
    Sectors blocked by θ1 limits can't be fixed this way; those stay unreachable
    and are flagged by the planner."""
    g, t = s.geometry(), s.table()
    spacing = spacing or s.path_spacing_mm
    r_lo = effective_r_min(g) + CLIP_INSET
    r_hi = g.r_max - CLIP_INSET
    h = t.usable_half - CLIP_INSET

    outer: list[Point] = []
    moved: set[int] = set()
    for i, (x, y) in enumerate(points):
        nx, ny = x, y
        dx, dy = nx - t.center_x, ny - t.center_y
        if t.shape == "circle":
            d = math.hypot(dx, dy)
            if d > h:
                nx, ny = t.center_x + dx * h / d, t.center_y + dy * h / d
        else:
            nx = t.center_x + max(-h, min(h, dx))
            ny = t.center_y + max(-h, min(h, dy))
        r = math.hypot(nx, ny)
        if r > r_hi:
            nx, ny = nx * r_hi / r, ny * r_hi / r
        if math.hypot(nx - x, ny - y) > 1e-9:
            moved.add(i)
        outer.append((nx, ny))

    inside = [math.hypot(x, y) < r_lo for x, y in outer]
    if not any(inside):
        return outer, sorted(moved)

    def edge(p: Point) -> Point:
        r = math.hypot(*p)
        return (r_lo, 0.0) if r < 1e-9 else (p[0] * r_lo / r, p[1] * r_lo / r)

    def arc(a: Point, b: Point) -> list[Point]:
        a0, a1 = math.atan2(a[1], a[0]), math.atan2(b[1], b[0])
        da = (a1 - a0 + math.pi) % TWO_PI - math.pi          # short way round
        n = max(1, math.ceil(abs(da) * r_lo / spacing))
        return [(r_lo * math.cos(a0 + da * k / n), r_lo * math.sin(a0 + da * k / n)) for k in range(n + 1)]

    out: list[Point] = []
    changed: list[int] = []
    i, n = 0, len(outer)
    while i < n:
        if not inside[i]:
            if i in moved:
                changed.append(len(out))
            out.append(outer[i])
            i += 1
            continue
        j = i
        while j < n and inside[j]:
            j += 1
        enter = edge(outer[i - 1] if i > 0 else outer[i])
        leave = edge(outer[j] if j < n else outer[j - 1])
        for p in arc(enter, leave):
            changed.append(len(out))
            out.append(p)
        i = j
    return out, changed


def _on_clip_edge(points: Sequence[Point], s: Settings, tol: float = 0.05) -> list[int]:
    """Indices of points lying on an edge that clipping pushes onto."""
    g, t = s.geometry(), s.table()
    r_lo, r_hi = effective_r_min(g) + CLIP_INSET, g.r_max - CLIP_INSET
    h = t.usable_half - CLIP_INSET
    out = []
    for i, (x, y) in enumerate(points):
        r = math.hypot(x, y)
        dx, dy = x - t.center_x, y - t.center_y
        edge = abs(math.hypot(dx, dy) - h) < tol if t.shape == "circle" else             (abs(abs(dx) - h) < tol or abs(abs(dy) - h) < tol)
        if abs(r - r_lo) < tol or abs(r - r_hi) < tol or edge:
            out.append(i)
    return out


def is_closed(points: Sequence[Point], tol: float = 3.0) -> bool:
    return len(points) > 2 and math.dist(points[0], points[-1]) <= tol


def orient_path(points: list[Point], start: Joints, s: Settings,
                elbow: Elbow) -> tuple[list[Point], int]:
    """Choose where the drawing starts, to (1) fit θ1's limits and (2) start near
    the ball, which keeps the travel groove short.

    Closed loops may start anywhere (the duplicate closing point is dropped, which
    leaves a gap of one spacing, narrower than the ball). Open paths may run either
    way. Returns the reordered points and the index shift applied (for remapping
    marks such as clipped points; negative = reversed)."""
    g = s.geometry()
    n = len(points)
    if n < 3:
        return points, 0
    here = fk(start, g)
    width_ok = lambda lo, hi: g.theta1_continuous or math.ceil((g.theta1_min - ANGLE_TOL - lo) / TWO_PI) <= \
        math.floor((g.theta1_max + ANGLE_TOL - hi) / TWO_PI)

    if not is_closed(points):
        fwd = theta1_sweep(points, g, elbow)
        fits = bool(fwd) and width_ok(min(fwd), max(fwd))   # reversing doesn't change the span
        if fits or not fwd:
            if math.dist(here, points[-1]) < math.dist(here, points[0]):
                return points[::-1], -1
        return points, 0

    loop = points[:-1] if math.dist(points[0], points[-1]) < 1e-6 else list(points)
    seq = theta1_sweep(loop, g, elbow)
    if len(seq) != len(loop):            # some points unreachable: don't get clever
        return points, 0
    a = np.asarray(seq)
    m = len(a)
    winding = (a[-1] + ((a[0] - a[-1] + math.pi) % TWO_PI - math.pi)) - a[0]
    # rotated sweep starting at k: a[k:], then a[:k] + winding
    suf_max = np.maximum.accumulate(a[::-1])[::-1]
    suf_min = np.minimum.accumulate(a[::-1])[::-1]
    pre_max = np.concatenate(([-np.inf], np.maximum.accumulate(a)[:-1])) + winding
    pre_min = np.concatenate(([np.inf], np.minimum.accumulate(a)[:-1])) + winding
    hi = np.maximum(suf_max, pre_max)
    lo = np.minimum(suf_min, pre_min)
    k_lo = np.ceil((g.theta1_min - ANGLE_TOL - lo) / TWO_PI)
    k_hi = np.floor((g.theta1_max + ANGLE_TOL - hi) / TWO_PI)
    fits = (k_lo <= k_hi) | g.theta1_continuous
    P = np.asarray(loop)
    dist = np.hypot(P[:, 0] - here[0], P[:, 1] - here[1])
    cand = np.where(fits, dist, np.inf) if fits.any() else dist
    k = int(np.argmin(cand))
    return loop[k:] + loop[:k], k


# ==========================================================================
# Speed planning
# ==========================================================================

def joint_line(q0: Joints, q1: Joints, max_step: float = JOINT_INTERP_STEP) -> list[Joints]:
    """Straight line in joint space from q0 (excluded) to q1 (included)."""
    n = max(1, math.ceil(joint_distance(q0, q1) / max_step))
    return [(q0[0] + (q1[0] - q0[0]) * i / n, q0[1] + (q1[1] - q0[1]) * i / n)
            for i in range(1, n + 1)]


def plan_speeds(start: Joints, targets: Sequence[Joints], vmax: float, amax: float,
                vmin: float = MIN_SPEED, s: Optional[Settings] = None) -> list[Move]:
    """Trapezoidal speed profile over a chain of joint targets.

    Starts and ends at rest, never exceeds vmax, and changes speed no faster than
    amax (in the leading-joint sense). Sharp corners in joint space are taken
    slower: node speed is capped by (1 + cos(turn angle)) / 2 * vmax. With
    settings `s`, each segment is also slowed so the ball moves no faster than
    s.max_ball_speed_mm_s through the sand."""
    nodes = [start]
    for q in targets:
        if joint_distance(nodes[-1], q) > 1e-9:
            nodes.append(q)
    n = len(nodes) - 1
    if n == 0:
        return []
    d = [joint_distance(nodes[i - 1], nodes[i]) for i in range(1, n + 1)]   # d[i-1] ends at node i
    seg_cap = [vmax] * n
    if s is not None and s.max_ball_speed_mm_s > 0:
        g = s.geometry()
        xy = [fk(q, g) for q in nodes]
        for i in range(n):
            c = math.dist(xy[i], xy[i + 1])
            if c > 1e-9:
                seg_cap[i] = min(vmax, max(vmin, s.max_ball_speed_mm_s * d[i] / c))
    cap = [vmax] * (n + 1)
    cap[0] = cap[n] = 0.0
    for i in range(1, n):
        a = (nodes[i][0] - nodes[i - 1][0], nodes[i][1] - nodes[i - 1][1])
        b = (nodes[i + 1][0] - nodes[i][0], nodes[i + 1][1] - nodes[i][1])
        na, nb = math.hypot(*a), math.hypot(*b)
        cos_t = (a[0] * b[0] + a[1] * b[1]) / (na * nb) if na > 0 and nb > 0 else 1.0
        cap[i] = min(max(vmin, vmax * (1.0 + cos_t) / 2.0), seg_cap[i - 1], seg_cap[i])
    v = cap[:]
    for i in range(1, n + 1):                                  # accelerate forward
        v[i] = min(v[i], math.sqrt(v[i - 1] ** 2 + 2 * amax * d[i - 1]))
    for i in range(n - 1, -1, -1):                             # decelerate backward
        v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2 * amax * d[i]))
    return [(nodes[i], max(vmin, min(seg_cap[i - 1], 0.5 * (v[i - 1] + v[i]))))
            for i in range(1, n + 1)]


def move_to(start: Joints, target: Joints, s: Settings) -> list[Move]:
    """Ramped, interpolated joint move between two poses."""
    return plan_speeds(start, joint_line(start, target), s.max_joint_speed(), s.max_joint_accel(), s=s)


def estimate_time(start: Joints, moves: Sequence[Move]) -> float:
    """Seconds to run the moves, at the planned segment speeds."""
    t, prev = 0.0, start
    for q, v in moves:
        t += joint_distance(prev, q) / v
        prev = q
    return t


# ==========================================================================
# Travel (getting the ball from where it is to where a drawing starts)
# ==========================================================================

def current_elbow(q: Joints, s: Settings) -> Elbow:
    if abs(q[1]) < 1e-6:
        return s.elbow()
    return Elbow.DOWN if q[1] > 0 else Elbow.UP


def _check_joint_line(start: Joints, target: Joints, s: Settings) -> None:
    g, table = s.geometry(), s.table()
    if not g.within_limits(target):
        raise MoveRefused(
            f"θ1 {rad_to_deg(target[0]):.1f}°, θ2 {rad_to_deg(target[1]):.1f}° is outside the joint limits "
            f"(θ1 {s.theta1_min_deg:g}…{s.theta1_max_deg:g}°, θ2 {s.theta2_min_deg:g}…{s.theta2_max_deg:g}°)")
    for q in [start] + joint_line(start, target, JOINT_CHECK_STEP):
        x, y = fk(q, g)
        if not table.contains(x, y):
            raise MoveRefused(f"the ball would leave the table (at x {x:.0f}, y {y:.0f} mm) on the way")


def travel_targets(start: Joints, goal: Joints, s: Settings) -> tuple[list[Joints], str]:
    """Joint targets (start excluded, goal included) that bring the ball from
    `start` to `goal`. A straight groove when possible; otherwise a joint-space
    arc. Raises MoveRefused if neither keeps the ball on the table."""
    g, table = s.geometry(), s.table()
    if joint_distance(start, goal) < 1e-9:
        return [], "already there"
    a, b = fk(start, g), fk(goal, g)
    elbow = current_elbow(start, s)
    same_elbow = current_elbow(goal, s) is elbow or abs(goal[1]) < 1e-6
    why = "it would need the other elbow"
    if same_elbow:
        line = resample([a, b], 1.0)[1:]
        qs, prev, ok = [], start, True
        for p in line:
            q = ik(p[0], p[1], g, elbow, prev) if table.contains(*p) else None
            if q is None or joint_distance(prev, q) > s.max_joint_step():
                ok = False
                why = "it would cross the dead zone" if q is None else "θ1 would have to swing around"
                break
            qs.append(q)
            prev = q
        if ok and qs and joint_distance(qs[-1], goal) < 1e-6:
            qs[-1] = goal
            return qs, "straight line"
        if ok and qs:
            why = "the straight line ends on a different θ1 turn"
    _check_joint_line(start, goal, s)
    return joint_line(start, goal), f"arc, because a straight line isn't possible ({why})"


# ==========================================================================
# Planning a drawing
# ==========================================================================

@dataclass
class Plan:
    """A path ready to send, or the reasons it can't be."""
    points: list[Point]                 # the drawing as it will run (resampled, clipped, reordered)
    solution: PathSolution
    moves: list[Move]
    eta_s: float
    problems: list[str]
    clipped: list[int] = field(default_factory=list)
    travel: list[Point] = field(default_factory=list)   # the groove from the ball to the start
    length_mm: float = 0.0

    @property
    def ok(self) -> bool:
        return not self.problems


def _densify_at(pts: list[Point], sol: PathSolution, max_step: float,
                clipped: list[int]) -> tuple[list[Point], list[int]]:
    """Insert evenly spaced points into each segment whose joint step exceeded
    max_step, enough to bring it under (with margin). Clipped marks move with
    their points; inserted points between two clipped points are clipped too."""
    jumps = set(sol.jumps)
    clip_set = set(clipped)
    out: list[Point] = []
    out_clip: list[int] = []
    for i, p in enumerate(pts):
        if i in jumps and i > 0 and sol.joints[i - 1] is not None and sol.joints[i] is not None:
            n = min(64, 2 * math.ceil(joint_distance(sol.joints[i - 1], sol.joints[i]) / max_step))
            a = pts[i - 1]
            for k in range(1, n):
                if i - 1 in clip_set and i in clip_set:
                    out_clip.append(len(out))
                out.append((a[0] + (p[0] - a[0]) * k / n, a[1] + (p[1] - a[1]) * k / n))
        if i in clip_set:
            out_clip.append(len(out))
        out.append(p)
    return out, out_clip


def plan_path(points: Sequence[Point], start: Joints, s: Settings,
              elbow: Optional[Elbow] = None, resample_mm: Optional[float] = None,
              clip: bool = False, orient: bool = True) -> Plan:
    """Cartesian drawing -> checked, ramped joint moves, including the travel from
    the arm's current pose to the start. Anything unreachable (after optional
    clipping) or any θ1 wrap makes the plan refuse, with reasons. Nothing partial
    is ever returned as sendable."""
    g, table = s.geometry(), s.table()
    pts = resample(points, resample_mm or s.path_spacing_mm)
    clipped: list[int] = []
    if clip:
        spacing = resample_mm or s.path_spacing_mm
        pts, idx = clip_to_workspace(pts, s, spacing)
        if idx:
            pts = resample(pts, spacing)            # even spacing again across the clip arcs
            clipped = _on_clip_edge(pts, s)
    want = elbow or current_elbow(start, s)
    if orient and pts:
        pts, shift = orient_path(pts, start, s, want)
        if clipped and shift:
            clipped = _on_clip_edge(pts, s)
    sol = solve_path(pts, g, want, table, s.max_joint_step(), start=start)
    # Close to the base the joints turn fast for little ball travel, so evenly spaced
    # points can be several degrees apart in joint space even though the motion is
    # smooth. Subdivide those stretches; whatever still jumps afterwards is a real
    # discontinuity (a θ1 wrap at a limit), not coarse sampling.
    for _ in range(4):
        if not sol.jumps or sol.unreachable:
            break
        pts, clipped = _densify_at(pts, sol, s.max_joint_step(), clipped)
        sol = solve_path(pts, g, want, table, s.max_joint_step(), start=start)
    problems = []
    if not pts:
        problems.append("path is empty")
    if sol.unreachable:
        problems.append(f"{len(sol.unreachable)} of {len(pts)} points are unreachable"
                        + ("" if clip else " (try 'Clip to workspace')"))
    if sol.jumps and s.theta1_continuous:
        i = sol.jumps[0]
        problems.append(f"the arm would have to jump between poses near ({pts[i][0]:.0f}, {pts[i][1]:.0f}) mm")
    elif sol.jumps:
        span = math.degrees(sol.theta1_span)
        width = s.theta1_max_deg - s.theta1_min_deg
        if span > width:
            problems.append(f"θ1 would have to sweep {span:.0f}° ({span / 360:.1f} turns), "
                            f"but its limits allow {width:.0f}°")
        else:
            problems.append(f"θ1 can't stay inside its {width:.0f}° range: the drawing circles the base "
                            f"and crosses the limit (it needs {span:.0f}°). Changing Rotation may help")
    plan = Plan(pts, sol, [], 0.0, problems, clipped, [], path_length(pts))
    if problems:
        return plan
    try:
        travel, _ = travel_targets(start, sol.joints[0], s)
    except MoveRefused as e:
        plan.problems.append(f"can't get to the start: {e}")
        return plan
    plan.travel = [fk(start, g)] + [fk(q, g) for q in travel]
    targets = travel + list(sol.joints[1:])
    plan.moves = plan_speeds(start, targets, s.max_joint_speed(), s.max_joint_accel(), s=s)
    plan.eta_s = estimate_time(start, plan.moves)
    return plan


# ==========================================================================
# Manual moves
# ==========================================================================

def plan_go_to_joints(start: Joints, target: Joints, s: Settings) -> tuple[list[Move], str]:
    """Interpolated, ramped joint move. Refused if the target breaks a joint limit or
    the ball would leave the table anywhere along the way."""
    _check_joint_line(start, target, s)
    if joint_distance(start, target) < 1e-9:
        return [], "already there"
    return move_to(start, target, s), "joint move"


def plan_go_to_xy(start: Joints, xy: Point, s: Settings) -> tuple[list[Move], str]:
    """Move the ball to (x, y) without flipping the elbow: a straight groove if
    possible, else an arc around the dead zone."""
    g, table = s.geometry(), s.table()
    x, y = xy
    reach = check_reach(x, y, g, table)
    if not reach.ok:
        raise MoveRefused(f"({x:.0f}, {y:.0f}) mm: {reach.reason}")
    elbow = current_elbow(start, s)
    target = ik(x, y, g, elbow, hint=start)
    if target is None:
        raise MoveRefused(
            f"({x:.0f}, {y:.0f}) mm is only reachable with the elbow flipped to '{elbow.other.value}'. "
            "Flipping swings the arm straight, which drags the ball to full reach, so it isn't done automatically")
    if math.dist(fk(start, g), xy) < 1e-6:
        return [], "already there"
    targets, how = travel_targets(start, target, s)
    return plan_speeds(start, targets, s.max_joint_speed(), s.max_joint_accel(), s=s), how
