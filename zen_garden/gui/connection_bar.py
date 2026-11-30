"""Port picker, baud rate, connect button and status light."""

from __future__ import annotations

from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import (QComboBox, QHBoxLayout, QLabel, QPushButton,
                               QWidget)

from transport import LinkState, list_serial_ports

SIM = "SIM"
BAUDS = [9600, 57600, 115200, 230400, 460800, 921600]
LIGHT = {
    LinkState.DISCONNECTED: ("#8a8a8a", "Disconnected"),
    LinkState.CONNECTING: ("#e0a800", "Connecting…"),
    LinkState.CONNECTED: ("#2e9d4b", "Connected"),
    LinkState.FAULT: ("#d0342c", "Fault"),
}


class ConnectionBar(QWidget):
    connect_requested = Signal(str, int)     # port (or SIM), baud
    disconnect_requested = Signal()

    def __init__(self, default_baud: int, parent=None):
        super().__init__(parent)
        lay = QHBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)

        self.port = QComboBox()
        self.port.setMinimumWidth(220)
        self.port.setToolTip("Serial port of the arm, or Simulated to run with no hardware")
        self.refresh_btn = QPushButton("↻")
        self.refresh_btn.setToolTip("Refresh the port list")
        self.refresh_btn.setFixedWidth(32)
        self.baud = QComboBox()
        self.baud.setEditable(True)
        for b in BAUDS:
            self.baud.addItem(str(b))
        self.baud.setCurrentText(str(default_baud))
        self.connect_btn = QPushButton("Connect")
        self.connect_btn.setMinimumWidth(100)
        self.light = QLabel()
        self.light.setFixedSize(16, 16)
        self.state_text = QLabel()
        self.state_text.setMinimumWidth(90)

        lay.addWidget(QLabel("Port"))
        lay.addWidget(self.port)
        lay.addWidget(self.refresh_btn)
        lay.addWidget(QLabel("Baud"))
        lay.addWidget(self.baud)
        lay.addWidget(self.connect_btn)
        lay.addSpacing(8)
        lay.addWidget(self.light)
        lay.addWidget(self.state_text)

        self.refresh_btn.clicked.connect(self.refresh_ports)
        self.connect_btn.clicked.connect(self._on_connect_clicked)
        self.port.currentIndexChanged.connect(self._sync_baud_enabled)
        self._state = LinkState.DISCONNECTED
        self.refresh_ports()
        self.set_state(LinkState.DISCONNECTED)

    def refresh_ports(self) -> None:
        current = self.port.currentData()
        self.port.clear()
        self.port.addItem("Simulated arm (no hardware)", SIM)
        for dev, desc in list_serial_ports():
            self.port.addItem(f"{dev} — {desc}" if desc != dev else dev, dev)
        idx = self.port.findData(current)
        self.port.setCurrentIndex(max(0, idx))

    def _sync_baud_enabled(self) -> None:
        self.baud.setEnabled(self.port.currentData() != SIM and self._state is LinkState.DISCONNECTED)

    def _on_connect_clicked(self) -> None:
        if self._state is LinkState.DISCONNECTED:
            try:
                baud = int(self.baud.currentText())
            except ValueError:
                self.baud.setCurrentText("115200")
                baud = 115200
            self.connect_requested.emit(self.port.currentData(), baud)
        else:
            self.disconnect_requested.emit()

    def set_state(self, state: LinkState) -> None:
        self._state = state
        color, text = LIGHT[state]
        self.light.setStyleSheet(f"background:{color}; border-radius:8px; border:1px solid #222;")
        self.state_text.setText(text)
        idle = state is LinkState.DISCONNECTED
        self.connect_btn.setText("Connect" if idle else "Disconnect")
        self.port.setEnabled(idle)
        self.refresh_btn.setEnabled(idle)
        self._sync_baud_enabled()

    def select_sim(self) -> None:
        self.port.setCurrentIndex(self.port.findData(SIM))
