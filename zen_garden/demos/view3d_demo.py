"""3D view demo: the real GUI drawing a pattern on the simulated arm, seen in 3D.

Run:  python demos/view3d_demo.py      -> demos/view3d_*.png
"""
import dataclasses
import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ.setdefault("QT_QPA_FONTDIR", os.path.join(os.environ.get("WINDIR", r"C:\Windows"), "Fonts"))

from PySide6.QtWidgets import QApplication

from config import Settings
from gui.connection_bar import SIM
from gui.main_window import MainWindow

OUT = ROOT / "demos"


def spin(app, cond, timeout=120.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        app.processEvents()
        if cond():
            return True
        time.sleep(0.005)
    return False


def shot(w, name):
    path = OUT / f"view3d_{name}.png"
    w.grab().save(str(path))
    print("saved", path.name)


app = QApplication(sys.argv)
win = MainWindow(dataclasses.replace(Settings.load(), sim_time_scale=6.0))
win.resize(1500, 950)
win.show()
win.conn.select_sim()
win.connect_arm(SIM, 115200)
spin(app, lambda: win.transport.snapshot().joints is not None)
win.view_tabs.setCurrentWidget(win.view3d)
win.tabs.setCurrentWidget(win.patterns)
v = win.view3d

# 1. mid-run, the default 3/4 view
win.patterns.select("Rose")
spin(app, lambda: False, 0.3)
win.run_current()
spin(app, lambda: win.transport.snapshot().job_done > 0.45 * max(1, win.transport.snapshot().job_total))
spin(app, lambda: False, 0.4)
shot(win, "1_running")
spin(app, lambda: not win.transport.busy(), 300)
spin(app, lambda: v.high_quality, 3)
spin(app, lambda: False, 0.2)

# 2. the mechanism: housing off, from the side and a little above
v.show_housing.setChecked(False)
v.camera.azimuth, v.camera.elevation, v.camera.distance = -35.0, 14.0, 430.0
v.update_canvas()
spin(app, lambda: False, 0.4)
shot(win, "2_mechanism")

# 3. under the tray, sand and tray hidden: the arm and magnet with the groove above
v.show_table.setChecked(False)
v.camera.azimuth, v.camera.elevation, v.camera.distance = -120.0, 40.0, 470.0
v.update_canvas()
spin(app, lambda: False, 0.4)
shot(win, "3_arm_and_groove")

# 4. everything on, from below
v.show_housing.setChecked(True)
v.show_table.setChecked(True)
v.set_view("From below")
spin(app, lambda: False, 0.4)
shot(win, "4_from_below")
print(f"last frame {v.last_frame_ms:.0f} ms")
win.close()
