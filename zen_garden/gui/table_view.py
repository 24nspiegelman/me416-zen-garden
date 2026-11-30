"""Top-down drawing of the sand table, workspace, arm, trail and path preview.

Scene units are mm in the arm-base frame (base at 0,0). The view flips y so
+y points up on screen, like the plots in the README.
"""

from __future__ import annotations

import math
from typing import Optional, Sequence

import numpy as np
from PySide6.QtCore import QPointF, QRectF, Qt, Signal
from PySide6.QtGui import (QBrush, QColor, QImage, QPainter, QPainterPath, QPen,
                           QPixmap)
from PySide6.QtWidgets import (QGraphicsEllipseItem, QGraphicsLineItem,
                               QGraphicsPathItem, QGraphicsPixmapItem,
                               QGraphicsRectItem, QGraphicsScene, QGraphicsView)

from config import Settings
from kinematics import elbow_point, fk, reachable_count

SAND = QColor("#eadfc6")
RIM = QColor("#7d6748")
GROOVE = QColor("#b9a37a")
ARM = QColor(44, 62, 92, 150)
JOINT = QColor(44, 62, 92, 200)
BALL = QColor("#5f6b75")
PREVIEW_OK = QColor(37, 120, 160, 200)
PREVIEW_BAD = QColor(200, 50, 40, 230)
TARGET = QColor(200, 90, 20, 220)
CLIPPED = QColor(230, 140, 20, 230)
TRAVEL = QColor(90, 90, 90, 200)
DRAWING = QColor(120, 40, 160, 230)

TRAIL_CHUNK = 400      # points per QGraphicsPathItem, keeps redraws cheap
TRAIL_MIN_STEP = 0.5   # mm between stored trail points


def _cosmetic(color: QColor, width: float = 1.5, style=Qt.SolidLine) -> QPen:
    pen = QPen(color, width, style)
    pen.setCosmetic(True)       # width in screen pixels regardless of zoom
    return pen


class TableView(QGraphicsView):
    hovered = Signal(float, float)     # mm, base frame
    clicked = Signal(float, float)
    left = Signal()
    stroke_finished = Signal(list)     # freehand: [(x, y), ...] in mm

    def __init__(self, settings: Settings, parent=None):
        super().__init__(parent)
        self.setScene(QGraphicsScene(self))
        self.setRenderHints(QPainter.Antialiasing | QPainter.SmoothPixmapTransform)
        self.setMouseTracking(True)
        self.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.setVerticalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.setBackgroundBrush(QColor("#2b2b2b"))
        self.setMinimumSize(360, 360)
        self._trail_items: list[QGraphicsPathItem] = []
        self._trail_path: Optional[QPainterPath] = None
        self._trail_count = 0
        self._last_trail: Optional[tuple[float, float]] = None
        self._preview_items: list = []
        self.joints: Optional[tuple[float, float]] = None
        self.draw_mode = False
        self._stroke: list[tuple[float, float]] = []
        self._stroke_item: Optional[QGraphicsPathItem] = None
        self.apply_settings(settings)

    # ---- static layers -----------------------------------------------------
    def apply_settings(self, s: Settings) -> None:
        self.s = s
        self.g = s.geometry()
        self.table = s.table()
        sc = self.scene()
        sc.clear()
        self._trail_items, self._trail_path, self._trail_count = [], None, 0
        self._last_trail = None
        self._preview_items = []

        t = self.table
        half = t.size / 2
        rect = QRectF(t.center_x - half, t.center_y - half, t.size, t.size)
        shape = sc.addEllipse(rect) if t.shape == "circle" else sc.addRect(rect)
        shape.setBrush(QBrush(SAND))
        shape.setPen(_cosmetic(RIM, 4))
        shape.setZValue(0)

        uh = t.usable_half
        urect = QRectF(t.center_x - uh, t.center_y - uh, 2 * uh, 2 * uh)
        usable = sc.addEllipse(urect) if t.shape == "circle" else sc.addRect(urect)
        usable.setPen(_cosmetic(RIM, 1, Qt.DashLine))
        usable.setZValue(1.5)

        self._ws_item = self._workspace_item()
        sc.addItem(self._ws_item)

        base = sc.addRect(QRectF(-8, -8, 16, 16), _cosmetic(Qt.black, 1), QBrush(QColor("#333")))
        base.setZValue(6)

        arm_pen = QPen(ARM, 18, Qt.SolidLine, Qt.RoundCap)
        self._link1 = QGraphicsLineItem()
        self._link2 = QGraphicsLineItem()
        for it in (self._link1, self._link2):
            it.setPen(arm_pen)
            it.setZValue(5)
            sc.addItem(it)
        self._elbow = QGraphicsEllipseItem(-9, -9, 18, 18)
        self._elbow.setBrush(JOINT)
        self._elbow.setPen(QPen(Qt.NoPen))
        self._elbow.setZValue(5.5)
        sc.addItem(self._elbow)
        r = s.ball_diameter_mm / 2 + 1
        self._ball = QGraphicsEllipseItem(-r, -r, 2 * r, 2 * r)
        self._ball.setBrush(BALL)
        self._ball.setPen(_cosmetic(Qt.white, 1.5))
        self._ball.setZValue(7)
        sc.addItem(self._ball)
        for it in (self._link1, self._link2, self._elbow, self._ball):
            it.setVisible(False)

        self._target = QGraphicsEllipseItem(-6, -6, 12, 12)
        self._target.setPen(_cosmetic(TARGET, 2))
        self._target.setZValue(8)
        self._target.setVisible(False)
        sc.addItem(self._target)

        m = 20
        sc.setSceneRect(rect.adjusted(-m, -m, m, m).united(QRectF(-self.g.r_max, -self.g.r_max,
                                                                   2 * self.g.r_max, 2 * self.g.r_max)))
        self._fit()
        if self.joints is not None:
            self.set_joints(self.joints, record_trail=False)

    def _workspace_item(self) -> QGraphicsPixmapItem:
        """Shade the table: unreachable sand is greyed out, the one-elbow-only band tinted."""
        res = 2.0  # mm per pixel
        t = self.table
        half = t.size / 2
        n = int(math.ceil(t.size / res))
        xs = t.center_x - half + (np.arange(n) + 0.5) * res
        ys = t.center_y - half + (np.arange(n) + 0.5) * res
        X, Y = np.meshgrid(xs, ys)          # row 0 = lowest y; the view's flip puts it at the bottom
        count = reachable_count(X, Y, self.g, t)
        dx, dy = X - t.center_x, Y - t.center_y
        on_table = (dx * dx + dy * dy <= half * half) if t.shape == "circle" else \
            (np.abs(dx) <= half) & (np.abs(dy) <= half)
        rgba = np.zeros((n, n, 4), dtype=np.uint8)
        rgba[on_table & (count == 0)] = (60, 50, 40, 110)     # can't reach
        rgba[on_table & (count == 1)] = (230, 180, 80, 70)    # only one elbow reaches
        img = QImage(rgba.data, n, n, 4 * n, QImage.Format_RGBA8888).copy()
        item = QGraphicsPixmapItem(QPixmap.fromImage(img))
        item.setTransformationMode(Qt.SmoothTransformation)
        item.setScale(res)
        item.setPos(t.center_x - half, t.center_y - half)
        item.setZValue(1)
        return item

    # ---- live arm + trail ---------------------------------------------------
    def set_joints(self, q: tuple[float, float], record_trail: bool = True) -> None:
        prev = self.joints
        self.joints = q
        if record_trail and prev is not None:
            # Telemetry is ~50 Hz; between samples the arm moves on a straight joint-space
            # line, so fill in along that line to draw the real curve, not a polygon.
            span = math.dist(fk(prev, self.g), fk(q, self.g)) + \
                (self.g.l1 + self.g.l2) * max(abs(q[0] - prev[0]), abs(q[1] - prev[1]))
            n = min(200, int(span / 2.0))
            for i in range(1, n):
                f = i / n
                mid = (prev[0] + (q[0] - prev[0]) * f, prev[1] + (q[1] - prev[1]) * f)
                self._add_trail_point(*fk(mid, self.g))
        ex, ey = elbow_point(q, self.g)
        px, py = fk(q, self.g)
        self._link1.setLine(0, 0, ex, ey)
        self._link2.setLine(ex, ey, px, py)
        self._elbow.setPos(ex, ey)
        self._ball.setPos(px, py)
        for it in (self._link1, self._link2, self._elbow, self._ball):
            it.setVisible(True)
        if record_trail:
            self._add_trail_point(px, py)

    def _add_trail_point(self, x: float, y: float) -> None:
        if self._last_trail is not None and math.dist(self._last_trail, (x, y)) < TRAIL_MIN_STEP:
            return
        if self._trail_path is None or self._trail_count >= TRAIL_CHUNK:
            self._trail_path = QPainterPath()
            start = self._last_trail or (x, y)
            self._trail_path.moveTo(*start)
            item = QGraphicsPathItem()
            pen = QPen(GROOVE, self.s.ball_diameter_mm, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin)
            item.setPen(pen)
            item.setZValue(2)
            self.scene().addItem(item)
            self._trail_items.append(item)
            self._trail_count = 0
        self._trail_path.lineTo(x, y)
        self._trail_items[-1].setPath(self._trail_path)
        self._trail_count += 1
        self._last_trail = (x, y)

    def clear_trail(self) -> None:
        for it in self._trail_items:
            self.scene().removeItem(it)
        self._trail_items, self._trail_path, self._trail_count = [], None, 0
        self._last_trail = None

    def trail_point_count(self) -> int:
        return sum(max(0, it.path().elementCount() - 1) for it in self._trail_items)

    # ---- preview + target ---------------------------------------------------
    def set_preview(self, points: Sequence[tuple[float, float]],
                    bad: Sequence[int] = (), clipped: Sequence[int] = (),
                    travel: Sequence[tuple[float, float]] = ()) -> None:
        """Draw a planned path: unreachable points (`bad`) as red crosses, points bent
        onto the workspace edge (`clipped`) in orange, and the travel groove from
        the ball to the start as a dashed line."""
        self.clear_preview()
        if not points:
            return
        bad_set = set(bad)
        if len(travel) > 1:
            tp = QPainterPath()
            tp.moveTo(*travel[0])
            for x, y in travel[1:]:
                tp.lineTo(x, y)
            ti = QGraphicsPathItem(tp)
            ti.setPen(_cosmetic(TRAVEL, 1.4, Qt.DashLine))
            ti.setZValue(3)
            self.scene().addItem(ti)
            self._preview_items.append(ti)
        if clipped:
            cp = QPainterPath()
            for i in clipped:
                x, y = points[i]
                cp.addEllipse(QPointF(x, y), 1.2, 1.2)
            ci = QGraphicsPathItem(cp)
            ci.setPen(QPen(Qt.NoPen))
            ci.setBrush(CLIPPED)
            ci.setZValue(3.4)
            self.scene().addItem(ci)
            self._preview_items.append(ci)
        path = QPainterPath()
        pen_down = False
        for i, (x, y) in enumerate(points):
            if i in bad_set:
                pen_down = False
                continue
            if pen_down:
                path.lineTo(x, y)
            else:
                path.moveTo(x, y)
                pen_down = True
        item = QGraphicsPathItem(path)
        item.setPen(_cosmetic(PREVIEW_OK, 1.6))
        item.setZValue(3)
        self.scene().addItem(item)
        self._preview_items.append(item)
        if bad_set:
            crosses = QPainterPath()
            for i in sorted(bad_set):
                x, y = points[i]
                crosses.moveTo(x - 3, y - 3); crosses.lineTo(x + 3, y + 3)
                crosses.moveTo(x - 3, y + 3); crosses.lineTo(x + 3, y - 3)
            ci = QGraphicsPathItem(crosses)
            ci.setPen(_cosmetic(PREVIEW_BAD, 1.5))
            ci.setZValue(3.5)
            self.scene().addItem(ci)
            self._preview_items.append(ci)
        sx, sy = points[0]
        start = QGraphicsEllipseItem(sx - 4, sy - 4, 8, 8)
        start.setBrush(PREVIEW_OK)
        start.setPen(QPen(Qt.NoPen))
        start.setZValue(3.6)
        self.scene().addItem(start)
        self._preview_items.append(start)

    def clear_preview(self) -> None:
        for it in self._preview_items:
            self.scene().removeItem(it)
        self._preview_items = []

    def set_target(self, xy: Optional[tuple[float, float]]) -> None:
        if xy is None:
            self._target.setVisible(False)
        else:
            self._target.setPos(*xy)
            self._target.setVisible(True)

    # ---- view plumbing ------------------------------------------------------
    def _fit(self) -> None:
        self.resetTransform()
        self.fitInView(self.sceneRect(), Qt.KeepAspectRatio)
        self.scale(1, -1)

    def resizeEvent(self, e) -> None:
        super().resizeEvent(e)
        self._fit()

    def _scene_xy(self, e) -> tuple[float, float]:
        p: QPointF = self.mapToScene(e.position().toPoint())
        return p.x(), p.y()

    def mouseMoveEvent(self, e) -> None:
        xy = self._scene_xy(e)
        self.hovered.emit(*xy)
        if self.draw_mode and self._stroke_item is not None and                 math.dist(self._stroke[-1], xy) >= 1.0:
            self._stroke.append(xy)
            path = QPainterPath()
            path.moveTo(*self._stroke[0])
            for x, y in self._stroke[1:]:
                path.lineTo(x, y)
            self._stroke_item.setPath(path)
        super().mouseMoveEvent(e)

    def set_draw_mode(self, on: bool) -> None:
        self.draw_mode = on
        self.viewport().setCursor(Qt.CrossCursor if on else Qt.ArrowCursor)

    def mousePressEvent(self, e) -> None:
        if e.button() == Qt.LeftButton:
            if self.draw_mode:
                self._stroke = [self._scene_xy(e)]
                self._stroke_item = QGraphicsPathItem()
                self._stroke_item.setPen(_cosmetic(DRAWING, 2))
                self._stroke_item.setZValue(9)
                self.scene().addItem(self._stroke_item)
            else:
                self.clicked.emit(*self._scene_xy(e))
        super().mousePressEvent(e)

    def mouseReleaseEvent(self, e) -> None:
        if e.button() == Qt.LeftButton and self.draw_mode and self._stroke_item is not None:
            self.scene().removeItem(self._stroke_item)
            self._stroke_item = None
            stroke, self._stroke = self._stroke, []
            if len(stroke) > 1:
                self.stroke_finished.emit(stroke)
        super().mouseReleaseEvent(e)

    def leaveEvent(self, e) -> None:
        self.left.emit()
        super().leaveEvent(e)
