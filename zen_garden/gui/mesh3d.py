"""Tiny 3D toolkit for the machine view: meshes, transforms, camera. Pure numpy.

Meshes are lists of planar polygons. Every primitive is built with its polygons
wound counterclockwise seen from outside, so the face normal (right-hand rule)
points out. That lets the renderer cull back faces of solid parts and shade
with a simple light.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np


@dataclass
class Mesh:
    verts: np.ndarray                    # (n, 3) float, mm
    faces: list[tuple[int, ...]]         # each face: vertex indices, CCW from outside

    def transformed(self, M: np.ndarray) -> "Mesh":
        v = np.c_[self.verts, np.ones(len(self.verts))] @ M.T
        return Mesh(v[:, :3], self.faces)

    @staticmethod
    def merge(*meshes: "Mesh") -> "Mesh":
        verts, faces, off = [], [], 0
        for m in meshes:
            verts.append(m.verts)
            faces.extend(tuple(i + off for i in f) for f in m.faces)
            off += len(m.verts)
        return Mesh(np.vstack(verts), faces)


def face_normals(verts: np.ndarray, faces: list[tuple[int, ...]]) -> np.ndarray:
    """Unit normals from the first three vertices of each face (polygons are planar)."""
    a = verts[[f[0] for f in faces]]
    b = verts[[f[1] for f in faces]]
    c = verts[[f[2] for f in faces]]
    n = np.cross(b - a, c - a)
    return n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)


# ---------------------------------------------------------------- primitives

def box(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float) -> Mesh:
    v = np.array([(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
                  (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)], float)
    f = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (2, 3, 7, 6), (3, 0, 4, 7), (1, 2, 6, 5)]
    return Mesh(v, f)


def box_c(cx: float, cy: float, sx: float, sy: float, z0: float, z1: float) -> Mesh:
    """Box centred on (cx, cy) in plan, from z0 up to z1."""
    return box(cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2, z0, z1)


def _ring(r: float, z: float, n: int, cx: float = 0.0, cy: float = 0.0) -> np.ndarray:
    a = np.linspace(0, 2 * math.pi, n, endpoint=False)
    return np.c_[cx + r * np.cos(a), cy + r * np.sin(a), np.full(n, z)]


def cylinder(r: float, z0: float, z1: float, n: int = 32, cx: float = 0.0, cy: float = 0.0,
             cap_rings: int = 1, bands: int = 1) -> Mesh:
    """Closed cylinder. Big discs should use cap_rings > 1 and tall ones bands > 1: the
    renderer sorts whole faces by depth, so large faces must be split into tiles."""
    zs = np.linspace(z0, z1, bands + 1)
    rings = [_ring(r, z, n, cx, cy) for z in zs]
    verts = list(rings)
    f = []
    for b in range(bands):                                       # side wall
        lo, hi = b * n, (b + 1) * n
        f += [(lo + i, lo + (i + 1) % n, hi + (i + 1) % n, hi + i) for i in range(n)]
    base = len(rings) * n

    def cap(z: float, up: bool):
        nonlocal base
        radii = [r * k / cap_rings for k in range(cap_rings, 0, -1)]   # outer -> inner
        ring_idx = []
        for rr in radii:
            verts.append(_ring(rr, z, n, cx, cy))
            ring_idx.append(base)
            base += n
        verts.append(np.array([[cx, cy, z]]))
        centre = base
        base += 1
        for k in range(len(ring_idx) - 1):                       # annular quads
            o, i_ = ring_idx[k], ring_idx[k + 1]
            for a in range(n):
                b2 = (a + 1) % n
                q = (o + a, o + b2, i_ + b2, i_ + a)
                f.append(q if up else q[::-1])
        inner = ring_idx[-1]
        for a in range(n):                                       # centre fan
            t = (centre, inner + a, inner + (a + 1) % n)
            f.append(t if up else t[::-1])

    cap(z1, True)
    cap(z0, False)
    return Mesh(np.vstack(verts), f)


def tube(r_in: float, r_out: float, z0: float, z1: float, n: int = 48, bands: int = 1) -> Mesh:
    """Thick-walled ring (housing walls, the LED ring). bands splits tall walls into tiles."""
    zs = np.linspace(z0, z1, bands + 1)
    outer = [_ring(r_out, z, n) for z in zs]
    inner = [_ring(r_in, z, n) for z in zs]
    v = np.vstack(outer + inner)
    O = lambda b, i: b * n + i % n
    I = lambda b, i: (bands + 1 + b) * n + i % n
    f = []
    for i in range(n):
        j = i + 1
        for b in range(bands):
            f.append((O(b, i), O(b, j), O(b + 1, j), O(b + 1, i)))     # outer wall, normal out
            f.append((I(b, j), I(b, i), I(b + 1, i), I(b + 1, j)))     # inner wall, normal in
        f.append((O(bands, i), O(bands, j), I(bands, j), I(bands, i)))  # top annulus, up
        f.append((O(0, j), O(0, i), I(0, i), I(0, j)))                  # bottom annulus, down
    return Mesh(v, f)


def sphere(r: float, n_lat: int = 9, n_lon: int = 16) -> Mesh:
    verts = [(0.0, 0.0, r)]
    for i in range(1, n_lat):
        th = math.pi * i / n_lat
        for j in range(n_lon):
            ph = 2 * math.pi * j / n_lon
            verts.append((r * math.sin(th) * math.cos(ph), r * math.sin(th) * math.sin(ph), r * math.cos(th)))
    verts.append((0.0, 0.0, -r))
    bottom = len(verts) - 1
    ring = lambda i, j: 1 + (i - 1) * n_lon + (j % n_lon)
    f = [(0, ring(1, j), ring(1, j + 1)) for j in range(n_lon)]
    for i in range(1, n_lat - 1):
        for j in range(n_lon):
            f.append((ring(i, j), ring(i + 1, j), ring(i + 1, j + 1), ring(i, j + 1)))
    f += [(bottom, ring(n_lat - 1, j + 1), ring(n_lat - 1, j)) for j in range(n_lon)]
    return Mesh(np.array(verts), f)


# ---------------------------------------------------------------- transforms

def translate(x: float, y: float, z: float) -> np.ndarray:
    M = np.eye(4)
    M[:3, 3] = (x, y, z)
    return M


def rot_z(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    M = np.eye(4)
    M[:2, :2] = [[c, -s], [s, c]]
    return M


# ---------------------------------------------------------------- camera

@dataclass
class Camera:
    """Orbit camera around `target`. Angles in degrees; z is up."""
    target: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 60.0]))
    azimuth: float = -60.0
    elevation: float = 28.0
    distance: float = 620.0
    fov_deg: float = 35.0

    def basis(self):
        az, el = math.radians(self.azimuth), math.radians(self.elevation)
        eye = self.target + self.distance * np.array([math.cos(el) * math.cos(az),
                                                      math.cos(el) * math.sin(az), math.sin(el)])
        fwd = self.target - eye
        fwd /= np.linalg.norm(fwd)
        right = np.cross(fwd, [0.0, 0.0, 1.0])
        if np.linalg.norm(right) < 1e-9:                       # looking straight down or up
            right = np.array([math.sin(az), -math.cos(az), 0.0])
        right /= np.linalg.norm(right)
        up = np.cross(right, fwd)
        return eye, right, up, fwd

    def to_camera(self, pts: np.ndarray):
        """World points (n, 3) -> camera coords (n, 3): x right, y up, z depth."""
        eye, right, up, fwd = self.basis()
        d = pts - eye
        return np.c_[d @ right, d @ up, d @ fwd]

    def project(self, cam_pts: np.ndarray, w: int, h: int):
        """Camera coords -> screen pixels (n, 2). Depth must be > 0."""
        f = (h / 2) / math.tan(math.radians(self.fov_deg) / 2)
        z = np.maximum(cam_pts[:, 2], 1e-6)
        return np.c_[w / 2 + f * cam_pts[:, 0] / z, h / 2 - f * cam_pts[:, 1] / z]

    def pan(self, dx_px: float, dy_px: float, h: int) -> None:
        _, right, up, _ = self.basis()
        k = 2 * self.distance * math.tan(math.radians(self.fov_deg) / 2) / max(h, 1)
        self.target = self.target - right * dx_px * k + up * dy_px * k
