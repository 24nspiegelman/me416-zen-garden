"""Settings tab: every value in config.json, with units, ranges and validation."""

from __future__ import annotations

import dataclasses
from typing import Optional

from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import (QCheckBox, QComboBox, QDoubleSpinBox, QFormLayout,
                               QGroupBox, QHBoxLayout, QLabel, QPushButton,
                               QScrollArea, QSpinBox, QVBoxLayout, QWidget)

from config import Settings

# (field, label, unit, lo, hi, step, decimals) for numbers; (field, label, "bool") for
# checkboxes; (field, label, "choice", [options]) for lists.
GROUPS = [
    ("Arm", [
        ("l1_mm", "Link 1 length", "mm", 10, 2000, 1, 1),
        ("l2_mm", "Link 2 length", "mm", 10, 2000, 1, 1),
        ("theta1_continuous", "θ1 spins freely (θ1 min/max ignored)", "bool"),
        ("theta1_min_deg", "θ1 min", "°", -3600, 3600, 5, 1),
        ("theta1_max_deg", "θ1 max", "°", -3600, 3600, 5, 1),
        ("theta2_min_deg", "θ2 min", "°", -180, 180, 5, 1),
        ("theta2_max_deg", "θ2 max", "°", -180, 180, 5, 1),
        ("elbow_preference", "Preferred elbow", "choice", ["down", "up"]),
        ("has_homing", "Homing switches (patterns wait for HOME)", "bool"),
        ("home_theta1_deg", "Home θ1", "°", -360, 360, 1, 1),
        ("home_theta2_deg", "Home θ2", "°", -180, 180, 1, 1),
    ]),
    ("Table", [
        ("table_shape", "Shape", "choice", ["circle", "square"]),
        ("table_size_mm", "Diameter / side", "mm", 50, 3000, 5, 0),
        ("table_margin_mm", "Edge margin", "mm", 0, 200, 1, 1),
        ("base_offset_x_mm", "Base offset x", "mm", -1500, 1500, 1, 1),
        ("base_offset_y_mm", "Base offset y", "mm", -1500, 1500, 1, 1),
        ("ball_diameter_mm", "Ball diameter", "mm", 1, 50, 0.5, 1),
    ]),
    ("Motion", [
        ("max_joint_speed_deg_s", "Max joint speed", "°/s", 1, 720, 5, 1),
        ("max_joint_accel_deg_s2", "Max joint accel", "°/s²", 1, 5000, 10, 0),
        ("max_ball_speed_mm_s", "Max ball speed", "mm/s", 5, 1000, 5, 0),
        ("path_spacing_mm", "Point spacing", "mm", 0.5, 20, 0.5, 1),
        ("max_joint_step_deg", "Max joint step", "°", 1, 90, 1, 1),
    ]),
    ("Link", [
        ("serial_baud", "Serial baud rate", "", 1200, 2_000_000, 0, 0),
        ("ack_timeout_s", "Ack timeout", "s", 0.2, 30, 0.1, 1),
    ]),
    ("Simulator", [
        ("sim_time_scale", "Sim speed-up", "×", 0.1, 100, 0.5, 1),
    ]),
]

# Changes to these can be applied while connected; anything else needs a disconnect.
LIVE_FIELDS = {"max_joint_speed_deg_s", "max_joint_accel_deg_s2", "max_ball_speed_mm_s",
               "path_spacing_mm", "max_joint_step_deg", "elbow_preference",
               "ball_diameter_mm", "ack_timeout_s"}


def changed_fields(a: Settings, b: Settings) -> set[str]:
    return {f.name for f in dataclasses.fields(Settings)
            if f.name != "extra" and getattr(a, f.name) != getattr(b, f.name)}


class SettingsPanel(QWidget):
    apply_requested = Signal(object)      # a Settings

    def __init__(self, settings: Settings, config_path: Optional[str], parent=None):
        super().__init__(parent)
        self.s = settings
        self.widgets: dict[str, QWidget] = {}
        outer = QVBoxLayout(self)
        body = QWidget()
        lay = QVBoxLayout(body)
        for title, fields in GROUPS:
            box = QGroupBox(title)
            form = QFormLayout(box)
            for spec in fields:
                key, label = spec[0], spec[1]
                if spec[2] == "bool":
                    w = QCheckBox(label)
                elif spec[2] == "choice":
                    w = QComboBox()
                    w.addItems(spec[3])
                elif key == "serial_baud":
                    w = QSpinBox()
                    w.setRange(spec[3], spec[4])
                else:
                    w = QDoubleSpinBox()
                    w.setRange(spec[3], spec[4])
                    w.setSingleStep(spec[5])
                    w.setDecimals(spec[6])
                    if spec[2]:
                        w.setSuffix(f" {spec[2]}")
                w.setFocusPolicy(Qt.StrongFocus)
                tip = "applies right away" if key in LIVE_FIELDS else "disconnect to change"
                w.setToolTip(tip)
                if isinstance(w, QCheckBox):
                    form.addRow(w)                       # text is on the checkbox itself
                else:
                    w.setMinimumWidth(110)
                    form.addRow(label, w)
                self.widgets[key] = w
            lay.addWidget(box)
        lay.addStretch(1)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(body)
        scroll.setFrameShape(QScrollArea.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        outer.addWidget(scroll, 1)

        self.msg = QLabel()
        self.msg.setWordWrap(True)
        outer.addWidget(self.msg)
        row = QHBoxLayout()
        self.apply_btn = QPushButton("Apply and save")
        revert = QPushButton("Revert")
        defaults = QPushButton("Reload saved")
        defaults.setToolTip("Discard unsaved edits and reload the settings file")
        for b in (self.apply_btn, revert, defaults):
            b.setFocusPolicy(Qt.NoFocus)
            row.addWidget(b)
        outer.addLayout(row)
        where = QLabel(f"Saved to {config_path}" if config_path else "Not saved to disk (no config file)")
        where.setStyleSheet("color:#777;")
        where.setWordWrap(True)
        outer.addWidget(where)

        self.apply_btn.clicked.connect(lambda: self.apply_requested.emit(self.read()))
        revert.clicked.connect(lambda: self.load(self.s))
        self._config_path = config_path
        defaults.clicked.connect(self._reload_saved)
        self.widgets["theta1_continuous"].toggled.connect(self._sync_enabled)
        self.load(settings)

    def _reload_saved(self) -> None:
        self.load(Settings.load(self._config_path) if self._config_path else self.s)

    def _sync_enabled(self) -> None:
        cont = self.widgets["theta1_continuous"].isChecked()
        self.widgets["theta1_min_deg"].setEnabled(not cont)
        self.widgets["theta1_max_deg"].setEnabled(not cont)

    def load(self, s: Settings) -> None:
        for key, w in self.widgets.items():
            v = getattr(s, key)
            if isinstance(w, QCheckBox):
                w.setChecked(bool(v))
            elif isinstance(w, QComboBox):
                w.setCurrentText(str(v))
            else:
                w.setValue(v)
        self._sync_enabled()
        self.msg.setText("")

    def read(self) -> Settings:
        vals = {}
        for key, w in self.widgets.items():
            if isinstance(w, QCheckBox):
                vals[key] = w.isChecked()
            elif isinstance(w, QComboBox):
                vals[key] = w.currentText()
            elif isinstance(w, QSpinBox):
                vals[key] = int(w.value())
            else:
                vals[key] = float(w.value())
        return dataclasses.replace(self.s, **vals)

    def accepted(self, s: Settings, note: str = "") -> None:
        self.s = s
        self.load(s)
        self.show_msg("Saved and applied." + (f" {note}" if note else ""))

    def show_msg(self, text: str, error: bool = False) -> None:
        color = "#c0392b" if error else "#2d6a4f"
        self.msg.setText(f"<span style='color:{color}'>{text}</span>")
