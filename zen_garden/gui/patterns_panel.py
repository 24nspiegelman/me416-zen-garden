"""Patterns tab: pick a pattern (or freehand / imported file), tune it, see the plan.

The panel produces Cartesian points and says whether to clip; the main window
plans them from the arm's current pose and draws the preview on the table.
"""

from __future__ import annotations

from pathlib import Path
from typing import Optional

from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtWidgets import (QCheckBox, QComboBox, QDoubleSpinBox, QFileDialog,
                               QFormLayout, QHBoxLayout, QLabel, QPushButton,
                               QScrollArea, QSlider, QStackedWidget, QVBoxLayout,
                               QWidget)

from importers import ImportFailed, fit_to_workspace, join_strokes, load_csv, load_svg
from paths import PATTERNS, Param, PatternSpec, Plan, Workspace

FREEHAND = "Freehand"
IMPORTED = "Import file"
PREVIEW_DELAY_MS = 120


class ParamRow(QWidget):
    """Slider + number box for one Param, kept in sync."""
    changed = Signal()

    def __init__(self, p: Param, value: float):
        super().__init__()
        self.p = p
        self.ticks = max(1, round((p.hi - p.lo) / p.step))
        lay = QHBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        self.slider = QSlider(Qt.Horizontal)
        self.slider.setRange(0, self.ticks)
        self.slider.setFocusPolicy(Qt.NoFocus)
        self.box = QDoubleSpinBox()
        self.box.setRange(p.lo, p.hi)
        self.box.setDecimals(p.decimals)
        self.box.setSingleStep(p.step)
        self.box.setKeyboardTracking(False)
        self.box.setFixedWidth(92)
        if p.unit:
            self.box.setSuffix(f" {p.unit}")
        lay.addWidget(self.slider, 1)
        lay.addWidget(self.box)
        self.set_value(value)
        self.slider.valueChanged.connect(self._from_slider)
        self.box.valueChanged.connect(self._from_box)

    def value(self) -> float:
        return self.box.value()

    def set_value(self, v: float) -> None:
        self.box.blockSignals(True)
        self.slider.blockSignals(True)
        self.box.setValue(v)
        self.slider.setValue(round((v - self.p.lo) / self.p.step))
        self.box.blockSignals(False)
        self.slider.blockSignals(False)

    def _from_slider(self, t: int) -> None:
        self.box.blockSignals(True)
        self.box.setValue(self.p.lo + t * self.p.step)
        self.box.blockSignals(False)
        self.changed.emit()

    def _from_box(self, v: float) -> None:
        self.slider.blockSignals(True)
        self.slider.setValue(round((v - self.p.lo) / self.p.step))
        self.slider.blockSignals(False)
        self.changed.emit()


class PatternsPanel(QWidget):
    changed = Signal()                   # (debounced) the drawing or its options changed
    draw_mode_changed = Signal(bool)     # freehand selected / deselected

    def __init__(self, ws: Workspace, parent=None):
        super().__init__(parent)
        self.ws = ws
        self.freehand: list[tuple[float, float]] = []
        self.imported_raw: list[tuple[float, float]] = []
        self.imported_flip = False
        self.imported_name = ""
        self.rows: dict[str, dict[str, ParamRow]] = {}

        lay = QVBoxLayout(self)
        top = QFormLayout()
        self.kind = QComboBox()
        self.kind.addItems(list(PATTERNS) + [FREEHAND, IMPORTED])
        self.kind.setFocusPolicy(Qt.ClickFocus)
        top.addRow("Drawing", self.kind)
        lay.addLayout(top)

        self.stack = QStackedWidget()
        for name, spec in PATTERNS.items():
            self.stack.addWidget(self._build_form(spec))
        self.stack.addWidget(self._build_freehand())
        self.stack.addWidget(self._build_import())
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(self.stack)
        scroll.setFrameShape(QScrollArea.NoFrame)
        lay.addWidget(scroll, 1)

        self.clip = QCheckBox("Clip to workspace (bend unreachable parts onto the edge)")
        self.clip.setFocusPolicy(Qt.NoFocus)
        self.clip.toggled.connect(self._schedule)
        lay.addWidget(self.clip)
        reset = QPushButton("Reset to defaults")
        reset.setFocusPolicy(Qt.NoFocus)
        reset.clicked.connect(self.reset_defaults)
        lay.addWidget(reset)

        self.note = QLabel()
        self.note.setWordWrap(True)
        self.note.setStyleSheet("color:#777;")
        lay.addWidget(self.note)
        self.info = QLabel()
        self.info.setWordWrap(True)
        self.info.setTextFormat(Qt.RichText)
        lay.addWidget(self.info)

        self._timer = QTimer(self)
        self._timer.setSingleShot(True)
        self._timer.setInterval(PREVIEW_DELAY_MS)
        self._timer.timeout.connect(self.changed.emit)
        self.kind.currentIndexChanged.connect(self._kind_changed)
        self._kind_changed()

    # ---- builders ----
    def _build_form(self, spec: PatternSpec) -> QWidget:
        w = QWidget()
        f = QFormLayout(w)
        rows = {}
        for p in spec.params:
            row = ParamRow(p, p.default_for(self.ws))
            row.changed.connect(self._schedule)
            f.addRow(p.label, row)
            rows[p.key] = row
        self.rows[spec.name] = rows
        return w

    def _build_freehand(self) -> QWidget:
        w = QWidget()
        l = QVBoxLayout(w)
        lbl = QLabel("Drag on the table to draw. Each new drag continues the drawing "
                     "(the ball can't lift, so strokes are joined by a straight groove).")
        lbl.setWordWrap(True)
        clear = QPushButton("Clear drawing")
        clear.setFocusPolicy(Qt.NoFocus)
        clear.clicked.connect(self.clear_freehand)
        self.free_count = QLabel("0 points")
        l.addWidget(lbl)
        l.addWidget(clear)
        l.addWidget(self.free_count)
        l.addStretch(1)
        return w

    def _build_import(self) -> QWidget:
        w = QWidget()
        f = QFormLayout(w)
        load = QPushButton("Load CSV or SVG…")
        load.setFocusPolicy(Qt.NoFocus)
        load.clicked.connect(self._load_dialog)
        self.file_lbl = QLabel("no file loaded")
        self.file_lbl.setWordWrap(True)
        self.fill = ParamRow(Param("fill", "", 10, 100, 90, 1, 0, "%"), 90)
        self.fill.changed.connect(self._schedule)
        self.imp_rot = ParamRow(Param("rot", "", -180, 180, 0, 5, 0, "°"), 0)
        self.imp_rot.changed.connect(self._schedule)
        self.imp_warn = QLabel()
        self.imp_warn.setWordWrap(True)
        self.imp_warn.setStyleSheet("color:#b26a00;")
        hint = QLabel("CSV: one 'x,y' per line in mm. SVG: paths and basic shapes. "
                      "The drawing is centered and scaled to fit the table.")
        hint.setWordWrap(True)
        hint.setStyleSheet("color:#777;")
        f.addRow(load)
        f.addRow(self.file_lbl)
        f.addRow("Size", self.fill)
        f.addRow("Rotation", self.imp_rot)
        f.addRow(self.imp_warn)
        f.addRow(hint)
        return w

    # ---- state ----
    def current_name(self) -> str:
        return self.kind.currentText()

    def select(self, name: str) -> None:
        self.kind.setCurrentText(name)

    def values(self, name: Optional[str] = None) -> dict:
        return {k: r.value() for k, r in self.rows[name or self.current_name()].items()}

    def set_values(self, values: dict, name: Optional[str] = None) -> None:
        rows = self.rows[name or self.current_name()]
        for k, v in values.items():
            rows[k].set_value(v)
        self._schedule()

    def reset_defaults(self) -> None:
        name = self.current_name()
        if name in PATTERNS:
            for p in PATTERNS[name].params:
                self.rows[name][p.key].set_value(p.default_for(self.ws))
        elif name == IMPORTED:
            self.fill.set_value(90)
            self.imp_rot.set_value(0)
        self._schedule()

    def _kind_changed(self) -> None:
        name = self.current_name()
        self.stack.setCurrentIndex(self.kind.currentIndex())
        spec = PATTERNS.get(name)
        self.clip.blockSignals(True)
        self.clip.setChecked(spec.clip_by_default if spec else True)   # freehand / import: clip
        self.clip.blockSignals(False)
        self.note.setText(spec.note if spec else "")
        self.draw_mode_changed.emit(name == FREEHAND)
        self._schedule()

    def _schedule(self) -> None:
        self._timer.start()

    def points(self) -> list[tuple[float, float]]:
        """The drawing in table coordinates (mm, base frame). May be empty."""
        name = self.current_name()
        if name in PATTERNS:
            return PATTERNS[name].generate(self.ws, self.values())
        if name == FREEHAND:
            return list(self.freehand)
        if not self.imported_raw:
            return []
        return fit_to_workspace(self.imported_raw, self.ws.cx, self.ws.cy, self.ws.r_out,
                                self.fill.value() / 100.0, self.imp_rot.value(), self.imported_flip)

    def label(self) -> str:
        name = self.current_name()
        return f"{name}: {self.imported_name}" if name == IMPORTED and self.imported_name else name

    # ---- freehand ----
    def add_stroke(self, pts: list[tuple[float, float]]) -> None:
        if self.current_name() != FREEHAND or len(pts) < 2:
            return
        self.freehand.extend(pts)
        self.free_count.setText(f"{len(self.freehand)} points")
        self._schedule()

    def clear_freehand(self) -> None:
        self.freehand = []
        self.free_count.setText("0 points")
        self._schedule()

    # ---- import ----
    def load_file(self, path: str) -> None:
        """Load a CSV or SVG. Raises ImportFailed with a reason the UI can show."""
        ext = Path(path).suffix.lower()
        warn = []
        if ext == ".svg":
            strokes, warn = load_svg(path)
            raw, flip = join_strokes(strokes), True
        elif ext in (".csv", ".txt"):
            raw, flip = load_csv(path), False
        else:
            raise ImportFailed("use a .csv, .txt or .svg file")
        self.imported_raw, self.imported_flip = raw, flip
        self.imported_name = Path(path).name
        self.file_lbl.setText(f"{self.imported_name} ({len(raw)} points)")
        self.imp_warn.setText("; ".join(warn))
        self.select(IMPORTED)
        self._schedule()

    def _load_dialog(self) -> None:
        path, _ = QFileDialog.getOpenFileName(self, "Load drawing", "", "Drawings (*.csv *.txt *.svg)")
        if not path:
            return
        try:
            self.load_file(path)
        except (ImportFailed, OSError, UnicodeDecodeError) as e:
            self.imp_warn.setText(f"Couldn't load {Path(path).name}: {e}")

    # ---- plan display ----
    def show_plan(self, plan: Optional[Plan], error: str = "") -> None:
        if error:
            self.info.setText(f"<span style='color:#c0392b'>{error}</span>")
            return
        if plan is None or not plan.points:
            self.info.setText("<span style='color:#777'>Nothing to draw yet.</span>")
            return
        stats = (f"{len(plan.points)} points · {plan.length_mm / 1000:.2f} m of groove"
                 + (f" · {len(plan.clipped)} clipped" if plan.clipped else ""))
        if plan.ok:
            m, s = divmod(int(round(plan.eta_s)), 60)
            self.info.setText(f"{stats}<br><b>Ready</b>: about {m} min {s:02d} s, "
                              f"elbow-{plan.solution.elbow.value}")
        else:
            self.info.setText(f"{stats}<br><span style='color:#c0392b'><b>Can't run</b>: "
                              + "<br>".join(plan.problems) + "</span>")

    def show_msg(self, text: str, error: bool = False) -> None:
        color = "#c0392b" if error else "#2d6a4f"
        self.info.setText(f"<span style='color:{color}'>{text}</span>")
