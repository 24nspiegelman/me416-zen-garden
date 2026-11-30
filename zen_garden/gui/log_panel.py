"""Timestamped log of every command sent and every reply."""

from __future__ import annotations

import time
from datetime import datetime

from PySide6.QtGui import QFont, QTextCharFormat, QColor
from PySide6.QtWidgets import (QCheckBox, QFileDialog, QHBoxLayout, QLabel,
                               QPlainTextEdit, QPushButton, QVBoxLayout, QWidget)

from transport import Event

MAX_RECORDS = 500_000
PREFIX = {"tx": ">", "rx": "<", "telemetry": "<", "done": "<", "homed": "<",
          "error": "!", "info": "·"}
COLORS = {"tx": "#1d5fa0", "error": "#c0392b", "info": "#777777"}


def format_event(e: Event) -> str:
    ts = datetime.fromtimestamp(e.t).strftime("%H:%M:%S.%f")[:-3]
    return f"{ts}  {PREFIX.get(e.kind, '?')} {e.text}"


class LogPanel(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.records: list[str] = []      # everything, including telemetry
        self.text = QPlainTextEdit()
        self.text.setReadOnly(True)
        self.text.setMaximumBlockCount(5000)
        f = QFont("Consolas")
        f.setStyleHint(QFont.Monospace)
        f.setPointSize(9)
        self.text.setFont(f)
        self.show_tel = QCheckBox("Show telemetry")
        self.show_tel.setToolTip("Telemetry (50 lines/s) is always saved; this only hides it on screen")
        self.count = QLabel()
        save = QPushButton("Save log…")
        clear = QPushButton("Clear")
        save.clicked.connect(self.save_dialog)
        clear.clicked.connect(self.clear)

        top = QHBoxLayout()
        top.addWidget(QLabel("<b>Log</b>"))
        top.addStretch(1)
        top.addWidget(self.count)
        top.addWidget(self.show_tel)
        top.addWidget(save)
        top.addWidget(clear)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.addLayout(top)
        lay.addWidget(self.text)
        self._fmts = {}
        for k, c in COLORS.items():
            fmt = QTextCharFormat()
            fmt.setForeground(QColor(c))
            self._fmts[k] = fmt
        self._plain = QTextCharFormat()

    def add(self, e: Event) -> None:
        line = format_event(e)
        self.records.append(line)
        if len(self.records) > MAX_RECORDS:
            del self.records[: len(self.records) - MAX_RECORDS]
        if e.kind == "telemetry" and not self.show_tel.isChecked():
            return
        self.text.setCurrentCharFormat(self._fmts.get(e.kind, self._plain))
        self.text.appendPlainText(line)

    def add_info(self, text: str, kind: str = "info") -> None:
        self.add(Event(kind, text, t=time.time()))

    def refresh_count(self) -> None:
        self.count.setText(f"{len(self.records):,} lines")

    def clear(self) -> None:
        self.records.clear()
        self.text.clear()
        self.refresh_count()

    def save(self, path: str) -> None:
        with open(path, "w", encoding="utf-8") as f:
            f.write("\n".join(self.records) + "\n")

    def save_dialog(self) -> None:
        name = datetime.now().strftime("zen_log_%Y%m%d_%H%M%S.txt")
        path, _ = QFileDialog.getSaveFileName(self, "Save log", name, "Text (*.txt *.log)")
        if path:
            self.save(path)
            self.add_info(f"log saved to {path}")
