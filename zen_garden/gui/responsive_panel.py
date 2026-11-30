"""Responsive tab: an input level (slider or microphone) picks the next drawing.

The mapping itself lives in responsive.level_to_shape; this tab only reads the
input, smooths it, shows what it maps to, and can keep drawing automatically.
"""

from __future__ import annotations

from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtWidgets import (QButtonGroup, QCheckBox, QDoubleSpinBox, QFormLayout,
                               QHBoxLayout, QLabel, QProgressBar, QPushButton,
                               QRadioButton, QSlider, QVBoxLayout, QWidget)

from paths import Workspace
from responsive import LevelSmoother, MicLevel, level_to_shape, shape_points

SAMPLE_MS = 100


def describe(name: str, p: dict) -> str:
    if name == "Rose":
        return f"Rose · {p['petals']} petals · sharpness {p['sharp']:.2f}"
    if name == "Spirograph":
        return f"Spirograph · ring {p['R']} / wheel {p['r']} · pen {p['pen']:.2f}"
    if name == "Star":
        return f"Star · {p['points']} points · {p['layers']} layers · inner {p['inner']:.2f}"
    return name


class ResponsivePanel(QWidget):
    changed = Signal()             # the shape the level maps to has changed
    draw_requested = Signal()

    def __init__(self, ws: Workspace, parent=None):
        super().__init__(parent)
        self.ws = ws
        self.smoother = LevelSmoother(2.0)
        self.mic = MicLevel()
        self._last_key = None
        lay = QVBoxLayout(self)

        intro = QLabel("Calm input draws smooth, flowing curves; busy input draws sharper, "
                       "angular shapes. The mapping is responsive.level_to_shape().")
        intro.setWordWrap(True)
        intro.setStyleSheet("color:#555;")
        lay.addWidget(intro)

        form = QFormLayout()
        src = QHBoxLayout()
        self.use_slider = QRadioButton("Slider")
        self.use_mic = QRadioButton("Microphone")
        self.use_slider.setChecked(True)
        grp = QButtonGroup(self)
        grp.addButton(self.use_slider)
        grp.addButton(self.use_mic)
        ok, why = MicLevel.available()
        self.use_mic.setEnabled(ok)
        self.use_mic.setToolTip("" if ok else f"{why}. Install it with: pip install sounddevice")
        for b in (self.use_slider, self.use_mic):
            b.setFocusPolicy(Qt.NoFocus)
        src.addWidget(self.use_slider)
        src.addWidget(self.use_mic)
        form.addRow("Input", src)

        self.slider = QSlider(Qt.Horizontal)
        self.slider.setRange(0, 100)
        self.slider.setValue(20)
        self.slider.setFocusPolicy(Qt.NoFocus)
        form.addRow("Input level", self.slider)

        self.tau = QDoubleSpinBox()
        self.tau.setRange(0.0, 30.0)
        self.tau.setValue(2.0)
        self.tau.setSuffix(" s")
        self.tau.setToolTip("How slowly the level follows the input (0 = instantly)")
        self.tau.valueChanged.connect(lambda v: setattr(self.smoother, "tau_s", v))
        form.addRow("Smoothing", self.tau)

        self.bar = QProgressBar()
        self.bar.setRange(0, 100)
        self.bar.setFormat("%p%")
        form.addRow("Level", self.bar)
        lay.addLayout(form)

        self.mood = QLabel()
        f = self.mood.font()
        f.setPointSize(f.pointSize() + 2)
        f.setBold(True)
        self.mood.setFont(f)
        self.shape = QLabel()
        self.shape.setWordWrap(True)
        lay.addWidget(self.mood)
        lay.addWidget(self.shape)

        self.live = QCheckBox("Live preview on the table")
        self.live.setChecked(True)
        self.auto = QCheckBox("Keep drawing: start the next shape when one finishes")
        draw = QPushButton("Draw this now")
        for w in (self.live, self.auto, draw):
            w.setFocusPolicy(Qt.NoFocus)
        draw.clicked.connect(self.draw_requested.emit)
        self.live.toggled.connect(lambda on: on and self.changed.emit())
        lay.addWidget(self.live)
        lay.addWidget(self.auto)
        lay.addWidget(draw)
        self.msg = QLabel()
        self.msg.setWordWrap(True)
        self.msg.setTextFormat(Qt.RichText)
        lay.addWidget(self.msg)
        lay.addStretch(1)

        self.use_mic.toggled.connect(self._source_changed)
        self._timer = QTimer(self)
        self._timer.timeout.connect(self.sample)
        self._timer.start(SAMPLE_MS)
        self.sample()

    # ---- input ----
    def _source_changed(self, mic_on: bool) -> None:
        if mic_on:
            try:
                self.mic.start()
                self.show_msg("Listening to the microphone.")
            except RuntimeError as e:
                self.show_msg(str(e), error=True)
                self.use_slider.setChecked(True)
        else:
            self.mic.stop()
        self.slider.setEnabled(not mic_on)

    def raw_level(self) -> float:
        return self.mic.level() if self.use_mic.isChecked() else self.slider.value() / 100.0

    def level(self) -> float:
        return self.smoother.value if self.smoother.value is not None else self.raw_level()

    def sample(self) -> None:
        lv = self.smoother.update(self.raw_level())
        self.bar.setValue(round(lv * 100))
        name, params = level_to_shape(lv, self.ws)
        self.mood.setText("Calm" if lv < 0.4 else "In between" if lv < 0.7 else "Busy")
        self.shape.setText(describe(name, params))
        key = (name, tuple(sorted((k, round(v, 2)) for k, v in params.items())))
        if key != self._last_key:
            self._last_key = key
            if self.live.isChecked():
                self.changed.emit()

    def set_workspace(self, ws: Workspace) -> None:
        self.ws = ws
        self._last_key = None

    # ---- output ----
    def current(self):
        """(label, points, clip) for the shape at the current level."""
        lv = self.level()
        name, params, pts, clip = shape_points(lv, self.ws)
        return f"Responsive {lv:.2f}: {describe(name, params)}", pts, clip

    def show_msg(self, text: str, error: bool = False) -> None:
        color = "#c0392b" if error else "#2d6a4f"
        self.msg.setText(f"<span style='color:{color}'>{text}</span>")

    def stop_auto(self) -> None:
        self.auto.setChecked(False)

    def shutdown(self) -> None:
        self._timer.stop()
        self.mic.stop()
