"""Stage 5 demo: Settings, Responsive mode (calm vs busy, auto), homing gate.

Run:  python demos/stage5_features.py      -> demos/stage5_*.png
"""
import dataclasses
import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ.setdefault("QT_QPA_FONTDIR", os.path.join(os.environ.get("WINDIR", "C:\\Windows"), "Fonts"))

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


def window(app, settings):
    w = MainWindow(settings, None)            # None: never overwrite config.json from a demo
    w.resize(1400, 900)
    w.show()
    w.conn.select_sim()
    w.connect_arm(SIM, 115200)
    spin(app, lambda: w.transport.snapshot().joints is not None)
    return w


def shot(w, name):
    path = OUT / f"stage5_{name}.png"
    w.grab().save(str(path))
    print("saved", path.name)


def set_level(app, w, pct):
    w.responsive.tau.setValue(0.0)
    w.responsive.slider.setValue(pct)
    spin(app, lambda: w.responsive.bar.value() == pct, 2)
    spin(app, lambda: False, 0.4)
    w.refresh_preview()


app = QApplication(sys.argv)
base = dataclasses.replace(Settings.load(), sim_time_scale=10.0)
win = window(app, base)

win.tabs.setCurrentWidget(win.settings_panel)
spin(app, lambda: False, 0.2)
shot(win, "1_settings")

win.tabs.setCurrentWidget(win.responsive)
set_level(app, win, 12)
shot(win, "2_responsive_calm")
set_level(app, win, 90)
shot(win, "3_responsive_busy")

# auto mode: calm, then the "room" gets busier between drawings
win.table.clear_trail()
set_level(app, win, 8)
win.responsive.auto.setChecked(True)
win.run_responsive()
runs = lambda: sum(1 for r in win.log.records if "running 'Responsive" in r)
for level, n in ((55, 1), (95, 2)):        # the room gets busier while each one draws
    spin(app, lambda: runs() >= n, 300)
    win.responsive.slider.setValue(level)
spin(app, lambda: runs() >= 3 and not win.transport.busy(), 300)
win.responsive.stop_auto()
spin(app, lambda: False, 0.5)
win.table.clear_preview()
shot(win, "4_auto_garden")
win.close()

# homing gate
hw = window(app, dataclasses.replace(base, has_homing=True))
hw.tabs.setCurrentWidget(hw.patterns)
hw.patterns.select("Rose")
spin(app, lambda: False, 0.3)
hw.run_current()
spin(app, lambda: False, 0.2)
shot(hw, "5_not_homed_refused")
hw.close()
