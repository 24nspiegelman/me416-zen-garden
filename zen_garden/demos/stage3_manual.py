"""Stage 3 demo: manual control in the real GUI against the simulated arm.

Run:  python demos/stage3_manual.py      -> demos/stage3_*.png
"""
import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ.setdefault("QT_QPA_FONTDIR", os.path.join(os.environ.get("WINDIR", "C:\\Windows"), "Fonts"))

from PySide6.QtCore import QPointF, Qt
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

import dataclasses
from config import Settings
from gui.connection_bar import SIM
from gui.main_window import MainWindow

OUT = ROOT / "demos"


def spin(app, cond, timeout=60.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        app.processEvents()
        if cond():
            return True
        time.sleep(0.01)
    return False


def settle(app, win):
    spin(app, lambda: win._manual_goal is None and not win.transport.busy())
    spin(app, lambda: False, 0.15)


def shot(win, name):
    path = OUT / f"stage3_{name}.png"
    win.grab().save(str(path))
    print("saved", path)


app = QApplication(sys.argv)
win = MainWindow(dataclasses.replace(Settings.load(), sim_time_scale=3.0))
win.resize(1400, 900)
win.show()
win.conn.select_sim()
win.connect_arm(SIM, 115200)
spin(app, lambda: win.transport.snapshot().joints is not None)

# Joint jogs: swing θ1 a bit, then fold θ2
win.manual.jog_joint.emit(0, 30.0)
settle(app, win)
win.manual.jog_joint.emit(1, -30.0)
settle(app, win)

# Click on the table: a far point on the other side, which needs an arc around the dead zone
win.table._last_trail = None
QTest.mouseClick(win.table.viewport(), Qt.LeftButton, Qt.NoModifier,
                 win.table.mapFromScene(QPointF(-170.0, -60.0)))
settle(app, win)
arc_msg = win.manual.msg.text()

# Typed x/y: a straight groove
win.manual.x_spin.setValue(-60)
win.manual.y_spin.setValue(-220)
win.manual.go_xy.emit(-60.0, -220.0)
settle(app, win)

# Arrow keys: a small square spiral, drawn with 10 mm nudges
win.manual.xy_step.setCurrentText("10")
win.table.setFocus()
for key, n in [(Qt.Key_Right, 8), (Qt.Key_Up, 8), (Qt.Key_Left, 6), (Qt.Key_Down, 6),
               (Qt.Key_Right, 4), (Qt.Key_Up, 4)]:
    for _ in range(n):
        QTest.keyClick(win.table, key)
        settle(app, win)

# mid-move frame: a click target in flight
QTest.mouseClick(win.table.viewport(), Qt.LeftButton, Qt.NoModifier,
                 win.table.mapFromScene(QPointF(200.0, 120.0)))
spin(app, lambda: win.transport.snapshot().job_done > 0.4 * max(1, win.transport.snapshot().job_total))
shot(win, "1_click_moving")
settle(app, win)
shot(win, "2_after_moves")

# refusals
win.request_xy(15.0, -10.0)
spin(app, lambda: False, 0.2)
shot(win, "3_refused_dead_zone")
print("arc move message:", arc_msg)
win.close()
