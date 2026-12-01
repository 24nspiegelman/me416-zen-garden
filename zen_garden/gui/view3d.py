"""3D view of the whole machine, drawn with QPainter (no OpenGL needed).

A small software renderer: parts are posed from the joint angles, back faces of
solid parts are culled, faces are flat-shaded, sorted far to near and painted.
The ball's groove is drawn on the sand surface. See-through housing, tray and
sand let you watch the arm and magnet under the table.

Mouse: left-drag orbits, right- or middle-drag pans, wheel zooms, double-click resets.
"""

from __future__ import annotations

import math
import time
from typing import Optional

import numpy as np
from PySide6.QtCore import QPointF, Qt, QTimer
from PySide6.QtGui import QBrush, QColor, QLinearGradient, QPainter, QPen, QPolygonF
from PySide6.QtWidgets import (QCheckBox, QHBoxLayout, QLabel, QPushButton,
                               QSizePolicy, QVBoxLayout, QWidget)

from config import Settings
from gui.mesh3d import Camera, face_normals
from gui.scene3d import Part, build_scene, frames, sand_top_z, separators
from kinematics import fk

LIGHT = np.array([0.35, -0.45, 0.82])
LIGHT /= np.linalg.norm(LIGHT)
NEAR_MM = 15.0
TRAIL_MAX = 30000
TRAIL_STEP_MM = 0.8
TRAIL_DRAW_MAX = 4000
FRAME_BUDGET = 0.5                          # spend at most half the GUI thread's time drawing

VIEWS = {                                   # azimuth, elevation, distance
    "3/4": (-60.0, 28.0, 620.0),
    "Top": (-90.0, 89.5, 640.0),
    "Side": (-90.0, 4.0, 620.0),
    "From below": (-60.0, -32.0, 560.0),
}


class _Prepared:
    """Per-part arrays reused every frame."""

    def __init__(self, part: Part):
        self.part = part
        self.faces = part.mesh.faces
        self.flat = np.fromiter((i for f in self.faces for i in f), int)
        self.lens = np.array([len(f) for f in self.faces])
        self.starts = np.r_[0, np.cumsum(self.lens)[:-1]]
        self.base = QColor(*part.color)
        self._cache: dict[int, QColor] = {}

    def color(self, level: int) -> QColor:
        c = self._cache.get(level)
        if c is None:
            k = level / 32.0
            b = self.base
            c = QColor(min(255, int(b.red() * k)), min(255, int(b.green() * k)),
                       min(255, int(b.blue() * k)), int(255 * self.part.alpha))
            self._cache[level] = c
        return c


class Canvas(QWidget):
    def __init__(self, view: "MachineView"):
        super().__init__(view)
        self.view = view
        self.setMinimumSize(320, 260)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self._drag: Optional[tuple[Qt.MouseButton, QPointF]] = None

    def paintEvent(self, e) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, self.view.high_quality)
        self.view.render(p, self.width(), self.height())
        p.end()

    def mousePressEvent(self, e) -> None:
        self._drag = (e.button(), e.position())

    def mouseMoveEvent(self, e) -> None:
        if not self._drag:
            return
        button, last = self._drag
        d = e.position() - last
        cam = self.view.camera
        if button == Qt.LeftButton:
            cam.azimuth -= d.x() * 0.4
            cam.elevation = max(-89.5, min(89.5, cam.elevation + d.y() * 0.4))
        else:
            cam.pan(d.x(), d.y(), self.height())
        self._drag = (button, e.position())
        self.view.moving()

    def mouseReleaseEvent(self, e) -> None:
        self._drag = None

    def wheelEvent(self, e) -> None:
        steps = e.angleDelta().y() / 120.0
        self.view.camera.distance = max(120.0, min(3000.0, self.view.camera.distance * 0.88 ** steps))
        self.view.moving()

    def mouseDoubleClickEvent(self, e) -> None:
        self.view.set_view("3/4")


class MachineView(QWidget):
    def __init__(self, settings: Settings, parent=None):
        super().__init__(parent)
        self.camera = Camera()
        self.joints = settings.home_joints()
        self.trail: list[tuple[float, float]] = []
        self.last_frame_ms = 0.0
        self._dirty = True
        # Antialiasing costs ~2/3 of a frame, so frames drawn while the arm or the camera is
        # moving skip it, and one smooth frame follows once things have been still a moment.
        self.high_quality = True
        self._settle = QTimer(self)
        self._settle.setSingleShot(True)
        self._settle.setInterval(250)
        self._settle.timeout.connect(self._settled)

        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        bar = QHBoxLayout()
        for name in VIEWS:
            b = QPushButton(name)
            b.setFocusPolicy(Qt.NoFocus)
            b.clicked.connect(lambda _=False, n=name: self.set_view(n))
            bar.addWidget(b)
        bar.addSpacing(10)
        self.show_housing = QCheckBox("Housing")
        self.show_table = QCheckBox("Sand && tray")
        self.show_electronics = QCheckBox("Electronics")
        for cb in (self.show_housing, self.show_table, self.show_electronics):
            cb.setChecked(True)
            cb.setFocusPolicy(Qt.NoFocus)
            cb.toggled.connect(self.update_canvas)
            bar.addWidget(cb)
        bar.addStretch(1)
        hint = QLabel("drag: orbit · right-drag: pan · wheel: zoom")
        hint.setStyleSheet("color:#888;")
        bar.addWidget(hint)
        lay.addLayout(bar)
        self.canvas = Canvas(self)
        lay.addWidget(self.canvas, 1)

        self._timer = QTimer(self)
        self._timer.timeout.connect(self._maybe_repaint)
        self._timer.start(33)                              # at most ~30 frames/s
        self.apply_settings(settings)

    # ---- state -------------------------------------------------------------
    def apply_settings(self, s: Settings) -> None:
        self.s = s
        self.parts = [_Prepared(p) for p in build_scene(s)]
        self.z_trail = sand_top_z(s) + 0.2
        self.update_canvas()

    def set_view(self, name: str) -> None:
        az, el, dist = VIEWS[name]
        self.camera = Camera(azimuth=az, elevation=el, distance=dist)
        self.update_canvas()

    def set_joints(self, q, record_trail: bool = True) -> None:
        prev = self.joints
        self.joints = q
        if record_trail and prev is not None:
            g = self.s.geometry()
            a, b = fk(prev, g), fk(q, g)
            n = max(1, min(200, int(math.dist(a, b) / TRAIL_STEP_MM)))
            for i in range(1, n + 1):           # follow the joint-space line, like the real arm
                f = i / n
                p = fk((prev[0] + (q[0] - prev[0]) * f, prev[1] + (q[1] - prev[1]) * f), g)
                if not self.trail or math.dist(self.trail[-1], p) >= TRAIL_STEP_MM:
                    self.trail.append(p)
            if len(self.trail) > TRAIL_MAX:
                del self.trail[: len(self.trail) - TRAIL_MAX]
        if prev is None or abs(q[0] - prev[0]) + abs(q[1] - prev[1]) > 1e-9:
            self.high_quality = False
            self._settle.start()
        self._dirty = True

    def clear_trail(self) -> None:
        self.trail = []
        self.update_canvas()

    def moving(self) -> None:
        self.high_quality = False
        self._settle.start()
        self.update_canvas()

    def _settled(self) -> None:
        self.high_quality = True
        self.update_canvas()

    def update_canvas(self, *_) -> None:
        self._dirty = True
        self.canvas.update()

    def _maybe_repaint(self) -> None:
        if self._dirty and self.isVisible():
            self._dirty = False
            self.canvas.update()
            # if frames are expensive, repaint less often so the rest of the GUI stays responsive
            self._timer.setInterval(int(max(33, self.last_frame_ms / FRAME_BUDGET)))

    def visible_groups(self) -> set[str]:
        g = {"arm"}
        if self.show_housing.isChecked():
            g |= {"housing", "led"}                 # the LED ring sits in the rim
        if self.show_table.isChecked():
            g |= {"tray", "sand"}
        if self.show_electronics.isChecked():
            g.add("electronics")
        return g

    def world_point(self, name: str, local=(0.0, 0.0, 0.0)) -> np.ndarray:
        """Where a point of a part's frame is right now (for tests)."""
        part = next(p.part for p in self.parts if p.part.name == name)
        M = frames(self.joints, self.s)[part.frame]
        return (M @ np.r_[local, 1.0])[:3]

    # ---- rendering -----------------------------------------------------------
    def render(self, p: QPainter, w: int, h: int) -> None:
        t0 = time.perf_counter()
        bg = QLinearGradient(0, 0, 0, h)
        bg.setColorAt(0, QColor("#f4f6f9"))
        bg.setColorAt(1, QColor("#c9ced6"))
        p.fillRect(0, 0, w, h, QBrush(bg))

        cam = self.camera
        eye, *_ = cam.basis()
        F = frames(self.joints, self.s)
        groups = self.visible_groups()
        items = []                         # (layer, depth, kind, payload)
        planes = separators()
        ez = eye[2]

        def layers(name: str, z: np.ndarray) -> np.ndarray:
            # how many separator planes lie between each face and the camera; a plane's own
            # faces count half, so they are drawn after the far side and before the near side
            L = np.zeros(len(z))
            for zp, owners in planes:
                L += 0.5 if name in owners else ((z - zp) * (ez - zp) < 0)
            return L

        for prep in self.parts:
            part = prep.part
            if part.group not in groups:
                continue
            M = F[part.frame]
            V = part.mesh.verts @ M[:3, :3].T + M[:3, 3]
            C = cam.to_camera(V)
            S = cam.project(C, w, h)
            N = face_normals(V, prep.faces)
            centers = np.add.reduceat(V[prep.flat], prep.starts) / prep.lens[:, None]
            depth = np.add.reduceat(C[prep.flat, 2], prep.starts) / prep.lens
            near_ok = np.minimum.reduceat(C[prep.flat, 2], prep.starts) > NEAR_MM
            to_eye = eye - centers
            facing = np.einsum("ij,ij->i", N, to_eye)
            keep = near_ok & ((facing > 0) | (not part.solid) | (part.alpha < 1))
            n_dot_l = N @ LIGHT
            n_dot_v = facing / np.maximum(np.linalg.norm(to_eye, axis=1), 1e-9)
            if not part.solid:                 # thin/see-through: light both sides
                n_dot_l, n_dot_v = np.abs(n_dot_l), np.abs(n_dot_v)
            shade = 0.38 + 0.47 * np.clip(n_dot_l, 0, 1) + 0.22 * np.clip(n_dot_v, 0, 1)
            if part.group == "led":
                shade = np.full_like(shade, 1.15)
            levels = np.minimum(np.round(shade * 32).astype(int), 40)   # cache colours by level
            layer = layers(part.name, centers[:, 2])
            opaque = part.alpha >= 1
            for i in np.nonzero(keep)[0]:
                items.append((layer[i], depth[i], 0, (S[list(prep.faces[i])], prep.color(levels[i]), opaque)))

        if self.trail:
            # the groove is part of the sand surface: just in front of the sand's own layer,
            # behind anything above it (the ball), whether or not the sand itself is shown
            layer = float(layers("sand", np.array([self.z_trail]))[0]) - 0.1
            items.append((layer, 0.0, 1, None))

        items.sort(key=lambda it: (-it[0], -it[1]))
        for _, _, kind, payload in items:
            if kind == 0:
                pts, col, opaque = payload
                poly = QPolygonF([QPointF(x, y) for x, y in pts])
                p.setBrush(col)
                p.setPen(QPen(col, 0.8) if opaque else Qt.NoPen)   # pen hides seams between faces
                p.drawPolygon(poly)
            else:
                self._draw_trail(p, w, h)

        self.last_frame_ms = (time.perf_counter() - t0) * 1000.0

    def _draw_trail(self, p: QPainter, w: int, h: int) -> None:
        pts = np.asarray(self.trail)
        if len(pts) > TRAIL_DRAW_MAX:                       # plenty for the screen; keeps frames fast
            pts = pts[np.linspace(0, len(pts) - 1, TRAIL_DRAW_MAX).astype(int)]
        T = np.c_[pts, np.full(len(pts), self.z_trail)]
        C = self.camera.to_camera(T)
        ok = C[:, 2] > NEAR_MM
        S = self.camera.project(C, w, h)
        f = (h / 2) / math.tan(math.radians(self.camera.fov_deg) / 2)
        width = max(1.0, self.s.ball_diameter_mm * 0.8 * f / max(float(np.median(C[ok, 2])) if ok.any() else 1.0, 1.0))
        pen = QPen(QColor(150, 122, 80, 230), width, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin)
        p.setPen(pen)
        p.setBrush(Qt.NoBrush)
        run: list[QPointF] = []
        for i in range(len(S)):
            if ok[i]:
                run.append(QPointF(*S[i]))
            elif len(run) > 1:
                p.drawPolyline(QPolygonF(run))
                run = []
            else:
                run = []
        if len(run) > 1:
            p.drawPolyline(QPolygonF(run))
