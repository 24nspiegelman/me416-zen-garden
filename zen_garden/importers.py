"""Load drawings from files and fit them to the table.

* CSV: one point per line, "x,y" in mm (also ';', tab or space separated).
  Lines that aren't two numbers (headers, comments) are skipped.
* SVG: <path>, <polyline>, <polygon>, <line>, <rect>, <circle>, <ellipse>.
  Path commands M L H V C S Q T A Z (absolute and relative). `transform`
  attributes are not applied; the caller gets a warning if any are present.

A sand table has no pen-up, so separate strokes are joined in file order with
a straight groove. `fit_to_workspace` scales and centers the result.
"""

from __future__ import annotations

import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Sequence

Point = tuple[float, float]
CURVE_STEPS = 24


class ImportFailed(Exception):
    """A file that couldn't be turned into a drawing (message is for the UI)."""


# ---- CSV --------------------------------------------------------------------

def parse_csv(text: str) -> list[Point]:
    pts: list[Point] = []
    for line in text.splitlines():
        parts = [p for p in re.split(r"[,;\t ]+", line.strip()) if p]
        if len(parts) < 2:
            continue
        try:
            pts.append((float(parts[0]), float(parts[1])))
        except ValueError:
            continue
    if len(pts) < 2:
        raise ImportFailed("found fewer than two x,y points")
    return pts


def load_csv(path: str | Path) -> list[Point]:
    return parse_csv(Path(path).read_text(encoding="utf-8-sig"))


# ---- SVG path data ----------------------------------------------------------

_TOKEN = re.compile(r"[MmLlHhVvCcSsQqTtAaZz]|[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?")
_ARGC = {"M": 2, "L": 2, "H": 1, "V": 1, "C": 6, "S": 4, "Q": 4, "T": 2, "A": 7, "Z": 0}


def _cubic(p0, p1, p2, p3, n=CURVE_STEPS):
    out = []
    for k in range(1, n + 1):
        t = k / n
        u = 1 - t
        out.append((u ** 3 * p0[0] + 3 * u * u * t * p1[0] + 3 * u * t * t * p2[0] + t ** 3 * p3[0],
                    u ** 3 * p0[1] + 3 * u * u * t * p1[1] + 3 * u * t * t * p2[1] + t ** 3 * p3[1]))
    return out


def _quad(p0, p1, p2, n=CURVE_STEPS):
    out = []
    for k in range(1, n + 1):
        t = k / n
        u = 1 - t
        out.append((u * u * p0[0] + 2 * u * t * p1[0] + t * t * p2[0],
                    u * u * p0[1] + 2 * u * t * p1[1] + t * t * p2[1]))
    return out


def _arc(p0, rx, ry, phi_deg, large, sweep, p1, n=CURVE_STEPS):
    """SVG elliptical arc (endpoint form) -> points, per SVG 1.1 appendix F.6."""
    if p0 == p1:
        return []
    rx, ry = abs(rx), abs(ry)
    if rx == 0 or ry == 0:
        return [p1]
    phi = math.radians(phi_deg)
    c, s = math.cos(phi), math.sin(phi)
    dx, dy = (p0[0] - p1[0]) / 2, (p0[1] - p1[1]) / 2
    x1, y1 = c * dx + s * dy, -s * dx + c * dy
    lam = (x1 / rx) ** 2 + (y1 / ry) ** 2
    if lam > 1:
        rx, ry = rx * math.sqrt(lam), ry * math.sqrt(lam)
    num = rx * rx * ry * ry - rx * rx * y1 * y1 - ry * ry * x1 * x1
    den = rx * rx * y1 * y1 + ry * ry * x1 * x1
    f = math.sqrt(max(0.0, num / den)) if den else 0.0
    if large == sweep:
        f = -f
    cx1, cy1 = f * rx * y1 / ry, -f * ry * x1 / rx
    cx = c * cx1 - s * cy1 + (p0[0] + p1[0]) / 2
    cy = s * cx1 + c * cy1 + (p0[1] + p1[1]) / 2

    def ang(ux, uy, vx, vy):
        a = math.atan2(ux * vy - uy * vx, ux * vx + uy * vy)
        return a
    t1 = ang(1, 0, (x1 - cx1) / rx, (y1 - cy1) / ry)
    dt = ang((x1 - cx1) / rx, (y1 - cy1) / ry, (-x1 - cx1) / rx, (-y1 - cy1) / ry)
    if not sweep and dt > 0:
        dt -= 2 * math.pi
    elif sweep and dt < 0:
        dt += 2 * math.pi
    out = []
    for k in range(1, n + 1):
        t = t1 + dt * k / n
        out.append((cx + rx * math.cos(t) * c - ry * math.sin(t) * s,
                    cy + rx * math.cos(t) * s + ry * math.sin(t) * c))
    return out


def parse_path_d(d: str) -> list[list[Point]]:
    """SVG path data -> list of subpaths (lists of points)."""
    toks = _TOKEN.findall(d)
    subpaths: list[list[Point]] = []
    cur: list[Point] = []
    pos = (0.0, 0.0)
    start = (0.0, 0.0)
    last_ctrl = None
    last_cmd = ""
    cmd = None
    i = 0

    def num():
        nonlocal i
        v = float(toks[i])
        i += 1
        return v

    while i < len(toks):
        if re.fullmatch(r"[A-Za-z]", toks[i]):
            cmd = toks[i]
            i += 1
        elif cmd is None:
            raise ImportFailed("path data doesn't start with a command")
        C = cmd.upper()
        rel = cmd.islower()
        if C == "Z":
            if cur:
                cur.append(start)
            pos = start
            last_cmd, last_ctrl = "Z", None
            continue
        if i + _ARGC[C] > len(toks) or any(re.fullmatch(r"[A-Za-z]", t) for t in toks[i:i + _ARGC[C]]):
            raise ImportFailed(f"not enough numbers after '{cmd}'")
        ox, oy = pos if rel else (0.0, 0.0)
        if C == "M":
            pos = (ox + num(), oy + num())
            if len(cur) > 1:
                subpaths.append(cur)
            cur = [pos]
            start = pos
            cmd = "l" if rel else "L"          # further pairs are line-tos
            last_ctrl = None
        elif C == "L":
            pos = (ox + num(), oy + num())
            cur.append(pos)
            last_ctrl = None
        elif C == "H":
            pos = ((pos[0] if rel else 0.0) + num(), pos[1])
            cur.append(pos)
            last_ctrl = None
        elif C == "V":
            pos = (pos[0], (pos[1] if rel else 0.0) + num())
            cur.append(pos)
            last_ctrl = None
        elif C in "CS":
            if C == "C":
                c1 = (ox + num(), oy + num())
            else:
                c1 = (2 * pos[0] - last_ctrl[0], 2 * pos[1] - last_ctrl[1]) \
                    if last_ctrl and last_cmd in "CS" else pos
            c2 = (ox + num(), oy + num())
            end = (ox + num(), oy + num())
            cur.extend(_cubic(pos, c1, c2, end))
            pos, last_ctrl = end, c2
        elif C in "QT":
            if C == "Q":
                c1 = (ox + num(), oy + num())
            else:
                c1 = (2 * pos[0] - last_ctrl[0], 2 * pos[1] - last_ctrl[1]) \
                    if last_ctrl and last_cmd in "QT" else pos
            end = (ox + num(), oy + num())
            cur.extend(_quad(pos, c1, end))
            pos, last_ctrl = end, c1
        elif C == "A":
            rx, ry, rot, large, sweep = num(), num(), num(), num(), num()
            end = (ox + num(), oy + num())
            cur.extend(_arc(pos, rx, ry, rot, int(large), int(sweep), end))
            pos, last_ctrl = end, None
        last_cmd = C
        if not cur:
            cur = [pos]
    if len(cur) > 1:
        subpaths.append(cur)
    return subpaths


def _floats(s: str) -> list[float]:
    return [float(v) for v in re.findall(r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?", s or "")]


def parse_svg(text: str) -> tuple[list[list[Point]], list[str]]:
    """SVG text -> (strokes, warnings)."""
    try:
        root = ET.fromstring(text)
    except ET.ParseError as e:
        raise ImportFailed(f"not valid SVG/XML: {e}") from e
    strokes: list[list[Point]] = []
    warnings: list[str] = []
    saw_transform = False
    for el in root.iter():
        tag = el.tag.rsplit("}", 1)[-1]
        if el.get("transform"):
            saw_transform = True
        a = lambda k, d=0.0: float(el.get(k, d) or d)
        if tag == "path" and el.get("d"):
            strokes.extend(parse_path_d(el.get("d")))
        elif tag in ("polyline", "polygon"):
            v = _floats(el.get("points"))
            pts = list(zip(v[0::2], v[1::2]))
            if tag == "polygon" and pts:
                pts.append(pts[0])
            if len(pts) > 1:
                strokes.append(pts)
        elif tag == "line":
            strokes.append([(a("x1"), a("y1")), (a("x2"), a("y2"))])
        elif tag == "rect":
            x, y, w, h = a("x"), a("y"), a("width"), a("height")
            if w > 0 and h > 0:
                strokes.append([(x, y), (x + w, y), (x + w, y + h), (x, y + h), (x, y)])
        elif tag in ("circle", "ellipse"):
            cx, cy = a("cx"), a("cy")
            rx = a("r") if tag == "circle" else a("rx")
            ry = a("r") if tag == "circle" else a("ry")
            if rx > 0 and ry > 0:
                strokes.append([(cx + rx * math.cos(t), cy + ry * math.sin(t))
                                for t in [2 * math.pi * k / 72 for k in range(73)]])
    if saw_transform:
        warnings.append("this SVG uses 'transform' attributes, which are ignored; shapes may be misplaced")
    if not strokes:
        raise ImportFailed("no drawable shapes found (supported: path, polyline, polygon, line, rect, circle, ellipse)")
    return strokes, warnings


def load_svg(path: str | Path) -> tuple[list[list[Point]], list[str]]:
    return parse_svg(Path(path).read_text(encoding="utf-8-sig"))


# ---- fitting ----------------------------------------------------------------

def join_strokes(strokes: Sequence[Sequence[Point]]) -> list[Point]:
    """One continuous path; consecutive strokes are joined by a straight groove."""
    out: list[Point] = []
    for st in strokes:
        out.extend(st)
    return out


def fit_to_workspace(points: Sequence[Point], cx: float, cy: float, radius: float,
                     fill: float = 0.9, rotation_deg: float = 0.0,
                     flip_y: bool = False) -> list[Point]:
    """Center the drawing on (cx, cy) and scale it so its farthest point is at
    fill * radius. `flip_y` is for SVG, whose y axis points down."""
    if len(points) < 2:
        raise ImportFailed("need at least two points")
    xs = [p[0] for p in points]
    ys = [-p[1] if flip_y else p[1] for p in points]
    mx, my = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
    far = max(math.hypot(x - mx, y - my) for x, y in zip(xs, ys))
    if far < 1e-12:
        raise ImportFailed("the drawing has no size (all points are the same)")
    k = fill * radius / far
    a = math.radians(rotation_deg)
    c, s = math.cos(a), math.sin(a)
    out = []
    for x, y in zip(xs, ys):
        u, v = (x - mx) * k, (y - my) * k
        out.append((cx + c * u - s * v, cy + s * u + c * v))
    return out
