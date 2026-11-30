"""Stage 4 demo: patterns, preview, import and freehand in the real GUI, simulated arm.

Run:  python demos/stage4_patterns.py      -> demos/stage4_*.png

Uses theta1_continuous=True (θ1 can spin), because with the placeholder ±180°
limits most patterns centered on the base can't run; screenshot 4 shows that.
"""
import dataclasses
import math
import os
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ.setdefault("QT_QPA_FONTDIR", os.path.join(os.environ.get("WINDIR", "C:\\Windows"), "Fonts"))

from PySide6.QtCore import QPointF, QRect, Qt
from PySide6.QtGui import QColor, QFont, QPainter, QPixmap
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

from config import Settings
from gui.connection_bar import SIM
from gui.main_window import MainWindow
from paths import PATTERNS

OUT = ROOT / "demos"
SCALE = 8.0


def spin(app, cond, timeout=120.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        app.processEvents()
        if cond():
            return True
        time.sleep(0.005)
    return False


def window(app, settings):
    w = MainWindow(settings)
    w.resize(1400, 900)
    w.show()
    w.conn.select_sim()
    w.connect_arm(SIM, 115200)
    spin(app, lambda: w.transport.snapshot().joints is not None)
    w.tabs.setCurrentWidget(w.patterns)
    return w


def shot(widget, name):
    path = OUT / f"stage4_{name}.png"
    widget.grab().save(str(path))
    print("saved", path)


app = QApplication(sys.argv)
cont = dataclasses.replace(Settings.load(), theta1_continuous=True, sim_time_scale=SCALE)
win = window(app, cont)

# 1. live preview with the travel groove
win.patterns.select("Spiral")
spin(app, lambda: False, 0.3)
win.refresh_preview()
shot(win, "1_spiral_preview")

# 2. Lissajous through the center: clipped points shown in orange
win.patterns.select("Lissajous")
spin(app, lambda: False, 0.3)
win.refresh_preview()
shot(win, "2_lissajous_clipped_preview")

# 3. gallery: run each pattern on a clean table and keep the drawn groove
tiles = []
for name in PATTERNS:
    win.patterns.select(name)
    spin(app, lambda: False, 0.3)
    win.refresh_preview()
    win.table.clear_trail()
    win.run_current()
    spin(app, lambda: not win.transport.busy(), 300)
    spin(app, lambda: False, 0.2)
    win.table.clear_preview()
    app.processEvents()
    tiles.append((name, win.table.grab()))
    print("ran", name)

# freehand stroke + imported SVG as the last two tiles
win.patterns.select("Freehand")
spin(app, lambda: False, 0.1)
vp = win.table.viewport()
pos = lambda p: win.table.mapFromScene(QPointF(*p))
wave = [(-220 + 4.4 * k, 60 * math.sin(k / 9) + (100 if k < 50 else -100)) for k in range(101)]
QTest.mousePress(vp, Qt.LeftButton, Qt.NoModifier, pos(wave[0]))
for p in wave[1:]:
    QTest.mouseMove(vp, pos(p))
QTest.mouseRelease(vp, Qt.LeftButton, Qt.NoModifier, pos(wave[-1]))
spin(app, lambda: False, 0.3)
plan = win.refresh_preview()
win.table.clear_trail()
win.run_current()
spin(app, lambda: not win.transport.busy(), 300)
win.table.clear_preview()
app.processEvents()
tiles.append(("Freehand", win.table.grab()))

svg = Path(tempfile.gettempdir()) / "zen_demo_leaf.svg"
svg.write_text('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 200 200">'
               '<path d="M100 10 C 160 60, 160 140, 100 190 C 40 140, 40 60, 100 10 Z '
               'M100 10 L100 190 M100 60 L130 40 M100 100 L140 75 M100 140 L135 120 '
               'M100 60 L70 40 M100 100 L60 75 M100 140 L65 120"/></svg>')
win.patterns.load_file(str(svg))
spin(app, lambda: False, 0.3)
win.refresh_preview()
win.table.clear_trail()
win.run_current()
spin(app, lambda: not win.transport.busy(), 300)
win.table.clear_preview()
app.processEvents()
tiles.append(("Imported SVG", win.table.grab()))

cols, tw, th = 3, 420, 330
rows = math.ceil(len(tiles) / cols)
sheet = QPixmap(cols * tw, rows * (th + 28))
sheet.fill(QColor("#1e1e1e"))
p = QPainter(sheet)
p.setRenderHint(QPainter.SmoothPixmapTransform)
f = QFont("Segoe UI", 12)
f.setBold(True)
p.setFont(f)
for i, (name, pix) in enumerate(tiles):
    r, c = divmod(i, cols)
    scaled = pix.scaled(tw, th, Qt.KeepAspectRatio, Qt.SmoothTransformation)
    x = c * tw + (tw - scaled.width()) // 2
    y = r * (th + 28) + 26
    p.drawPixmap(x, y, scaled)
    p.setPen(QColor("white"))
    p.drawText(QRect(c * tw, r * (th + 28), tw, 26), Qt.AlignCenter, name)
p.end()
sheet.save(str(OUT / "stage4_3_gallery.png"))
print("saved gallery")

# full window after the last run
shot(win, "5_after_import_run")
win.close()

# 4. placeholder θ1 ±180°: the spiral is refused with the reason
lim = window(app, dataclasses.replace(Settings.load(), sim_time_scale=SCALE))
lim.patterns.select("Spiral")
spin(app, lambda: False, 0.3)
lim.refresh_preview()
shot(lim, "4_limited_theta1_refused")
lim.close()
