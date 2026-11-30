"""Manual tab: joint jog, Cartesian jog, readouts.

This widget only collects requests (in mm and degrees) and shows state. The
main window turns requests into checked, ramped moves.
"""

from __future__ import annotations

from PySide6.QtCore import Qt, Signal
from PySide6.QtGui import QFont
from PySide6.QtWidgets import (QCheckBox, QComboBox, QDoubleSpinBox, QGridLayout,
                               QGroupBox, QHBoxLayout, QLabel, QPushButton,
                               QSlider, QVBoxLayout, QWidget)

from config import Settings

SLIDER_SCALE = 10          # slider ticks per degree (0.1° resolution)
JOINT_STEPS = ["0.5", "1", "2", "5", "10", "30"]
XY_STEPS = ["1", "2", "5", "10", "20", "50"]


def _btn(text: str, tip: str = "", w: int = 0) -> QPushButton:
    b = QPushButton(text)
    b.setFocusPolicy(Qt.NoFocus)     # keep arrow keys / Space for jogging and E-STOP
    if tip:
        b.setToolTip(tip)
    if w:
        b.setFixedWidth(w)
    b.setAutoRepeat(True)            # hold a jog button to keep stepping
    b.setAutoRepeatDelay(400)
    b.setAutoRepeatInterval(150)
    return b


class ManualPanel(QWidget):
    jog_joint = Signal(int, float)        # joint index 0/1, delta in degrees
    set_joints = Signal(float, float)     # absolute θ1, θ2 in degrees
    go_xy = Signal(float, float)          # absolute x, y in mm
    nudge_xy = Signal(float, float)       # delta x, y in mm

    def __init__(self, settings: Settings, parent=None):
        super().__init__(parent)
        lay = QVBoxLayout(self)

        # ---- readouts ----
        ro = QGroupBox("Current position")
        g = QGridLayout(ro)
        mono = QFont("Consolas", 13)
        self.ro = {}
        for i, (key, unit) in enumerate([("θ1", "°"), ("θ2", "°"), ("x", "mm"), ("y", "mm")]):
            name = QLabel(key)
            val = QLabel("—")
            val.setFont(mono)
            val.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            val.setMinimumWidth(90)
            g.addWidget(name, i // 2, (i % 2) * 3)
            g.addWidget(val, i // 2, (i % 2) * 3 + 1)
            g.addWidget(QLabel(unit), i // 2, (i % 2) * 3 + 2)
            self.ro[key] = val
        self.elbow_lbl = QLabel("elbow —")
        self.elbow_lbl.setStyleSheet("color:#555;")
        g.addWidget(self.elbow_lbl, 2, 0, 1, 6)
        lay.addWidget(ro)

        # ---- joint jog ----
        jj = QGroupBox("Joint jog")
        jl = QGridLayout(jj)
        self.joint_step = QComboBox()
        self.joint_step.addItems(JOINT_STEPS)
        self.joint_step.setCurrentText("5")
        self.joint_step.setFocusPolicy(Qt.ClickFocus)
        jl.addWidget(QLabel("Step (°)"), 0, 0)
        jl.addWidget(self.joint_step, 0, 1, 1, 2)
        self.sliders: list[QSlider] = []
        self.spins: list[QDoubleSpinBox] = []
        for j, name in enumerate(("θ1", "θ2")):
            minus = _btn("−", f"{name} − step", 32)
            plus = _btn("+", f"{name} + step", 32)
            sl = QSlider(Qt.Horizontal)
            sl.setFocusPolicy(Qt.NoFocus)     # arrow keys always mean Cartesian nudge
            sp = QDoubleSpinBox()
            sp.setDecimals(1)
            sp.setSuffix("°")
            sp.setKeyboardTracking(False)
            sp.setFixedWidth(84)
            row = j + 1
            jl.addWidget(QLabel(name), row, 0)
            jl.addWidget(minus, row, 1)
            jl.addWidget(sl, row, 2)
            jl.addWidget(plus, row, 3)
            jl.addWidget(sp, row, 4)
            minus.clicked.connect(lambda _=False, j=j: self.jog_joint.emit(j, -self._jstep()))
            plus.clicked.connect(lambda _=False, j=j: self.jog_joint.emit(j, self._jstep()))
            sl.valueChanged.connect(lambda v, sp=sp: self._slider_moved(v, sp))
            sl.sliderReleased.connect(self._emit_joint_targets)
            sp.editingFinished.connect(self._emit_joint_targets)
            self.sliders.append(sl)
            self.spins.append(sp)
        jl.setColumnStretch(2, 1)
        lay.addWidget(jj)

        # ---- cartesian jog ----
        cj = QGroupBox("Cartesian jog")
        cl = QGridLayout(cj)
        self.x_spin = QDoubleSpinBox()
        self.y_spin = QDoubleSpinBox()
        for sp in (self.x_spin, self.y_spin):
            sp.setDecimals(1)
            sp.setSuffix(" mm")
            sp.setRange(-2000, 2000)
            sp.setMinimumWidth(96)
        go = QPushButton("Go")
        go.setFocusPolicy(Qt.NoFocus)
        go.clicked.connect(lambda: self.go_xy.emit(self.x_spin.value(), self.y_spin.value()))
        here = QPushButton("Use current")
        here.setFocusPolicy(Qt.NoFocus)
        here.clicked.connect(self._use_current)
        cl.addWidget(QLabel("x"), 0, 0)
        cl.addWidget(self.x_spin, 0, 1)
        cl.addWidget(QLabel("y"), 0, 2)
        cl.addWidget(self.y_spin, 0, 3)
        btns = QHBoxLayout()
        btns.addWidget(go)
        btns.addWidget(here)
        cl.addLayout(btns, 1, 0, 1, 4)

        self.xy_step = QComboBox()
        self.xy_step.addItems(XY_STEPS)
        self.xy_step.setCurrentText("10")
        self.xy_step.setFocusPolicy(Qt.ClickFocus)
        pad = QGridLayout()
        for (text, dx, dy, r, c) in [("↑", 0, 1, 0, 1), ("←", -1, 0, 1, 0), ("→", 1, 0, 1, 2), ("↓", 0, -1, 2, 1)]:
            b = _btn(text, "Nudge the ball (arrow keys work too; Shift = ×5)", 40)
            b.clicked.connect(lambda _=False, dx=dx, dy=dy: self.nudge_xy.emit(dx * self._xystep(), dy * self._xystep()))
            pad.addWidget(b, r, c)
        cl.addWidget(QLabel("Step (mm)"), 2, 0)
        cl.addWidget(self.xy_step, 2, 1)
        cl.addLayout(pad, 2, 2, 3, 2)
        self.click_to_move = QCheckBox("Click on the table moves the ball there")
        self.click_to_move.setChecked(True)
        self.click_to_move.setFocusPolicy(Qt.NoFocus)
        cl.addWidget(self.click_to_move, 5, 0, 1, 4)
        lay.addWidget(cj)
        hint = QLabel("Arrow keys nudge while this tab is open (Shift = ×5). Space = E-STOP.")
        hint.setStyleSheet("color:#777;")
        hint.setWordWrap(True)
        lay.addWidget(hint)

        self.msg = QLabel()
        self.msg.setWordWrap(True)
        lay.addWidget(self.msg)
        lay.addStretch(1)

        self._current_xy = (0.0, 0.0)
        self.apply_settings(settings)

    # ---- helpers ----
    def _jstep(self) -> float:
        return float(self.joint_step.currentText())

    def _xystep(self) -> float:
        return float(self.xy_step.currentText())

    def xy_step_mm(self) -> float:
        return self._xystep()

    @staticmethod
    def _slider_moved(v: int, sp: QDoubleSpinBox) -> None:
        sp.blockSignals(True)
        sp.setValue(v / SLIDER_SCALE)
        sp.blockSignals(False)

    def _emit_joint_targets(self) -> None:
        self.set_joints.emit(self.spins[0].value(), self.spins[1].value())

    def _use_current(self) -> None:
        self.x_spin.setValue(self._current_xy[0])
        self.y_spin.setValue(self._current_xy[1])

    def apply_settings(self, s: Settings) -> None:
        t1 = (-3600.0, 3600.0) if s.theta1_continuous else (s.theta1_min_deg, s.theta1_max_deg)
        lims = [t1, (s.theta2_min_deg, s.theta2_max_deg)]
        for (lo, hi), sl, sp in zip(lims, self.sliders, self.spins):
            sl.setRange(round(lo * SLIDER_SCALE), round(hi * SLIDER_SCALE))
            sp.setRange(lo, hi)

    def interacting(self) -> bool:
        """True while the user is dragging a slider or typing in a target box."""
        return any(sl.isSliderDown() for sl in self.sliders) or \
            any(sp.hasFocus() for sp in self.spins)

    # ---- state from the main window ----
    def show_pose(self, t1: float, t2: float, x: float, y: float, elbow: str) -> None:
        self.ro["θ1"].setText(f"{t1:8.2f}")
        self.ro["θ2"].setText(f"{t2:8.2f}")
        self.ro["x"].setText(f"{x:8.1f}")
        self.ro["y"].setText(f"{y:8.1f}")
        self.elbow_lbl.setText(f"elbow {elbow}")
        self._current_xy = (x, y)

    def show_targets(self, t1: float, t2: float) -> None:
        """Move the sliders/boxes to show a joint target, without emitting requests."""
        if self.interacting():
            return
        for v, sl, sp in zip((t1, t2), self.sliders, self.spins):
            sl.blockSignals(True)
            sp.blockSignals(True)
            sl.setValue(round(v * SLIDER_SCALE))
            sp.setValue(v)
            sl.blockSignals(False)
            sp.blockSignals(False)

    def show_msg(self, text: str, error: bool = False) -> None:
        color = "#c0392b" if error else "#2d6a4f"
        self.msg.setText(f"<span style='color:{color}'>{text}</span>")
