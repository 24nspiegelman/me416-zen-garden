"""End-to-end: the real MainWindow driving SimTransport, rendered offscreen.

Every pattern, freehand and file import is previewed and then run to completion
on the simulated arm.
"""
import dataclasses
import math
import os
import time

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import pytest
from PySide6.QtCore import QEvent, QPointF, Qt
from PySide6.QtGui import QKeyEvent
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

from config import Settings
from gui.connection_bar import SIM
from gui.main_window import MainWindow
from gui.patterns_panel import FREEHAND, IMPORTED
from kinematics import fk
from paths import PATTERNS
from transport import LinkState

FAST = Settings(theta1_continuous=True, sim_time_scale=40.0)


@pytest.fixture(scope="module")
def app():
    return QApplication.instance() or QApplication([])


def spin(app, cond, timeout=10.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        app.processEvents()
        if cond():
            return True
        time.sleep(0.005)
    return False


def make_win(app, settings):
    w = MainWindow(settings)
    w.show()
    w.connect_arm(SIM, 115200)
    assert spin(app, lambda: w.transport.snapshot().state is LinkState.CONNECTED
                and w.transport.snapshot().joints is not None)
    w.tabs.setCurrentWidget(w.patterns)
    return w


@pytest.fixture
def win(app):
    w = make_win(app, FAST)
    yield w
    w.close()


def preview(app, win):
    """Let the debounced preview run, then return the plan it shows."""
    spin(app, lambda: False, 0.25)
    return win.refresh_preview()


def run_to_end(app, win, timeout=60):
    win.run_current()
    assert win.transport.snapshot().job_total > 0, win.patterns.info.text()
    assert spin(app, lambda: not win.transport.busy(), timeout)
    spin(app, lambda: False, 0.1)


@pytest.mark.parametrize("name", list(PATTERNS))
def test_every_pattern_previews_and_runs(app, win, name):
    win.patterns.select(name)
    plan = preview(app, win)
    assert plan is not None and plan.ok, plan.problems if plan else None
    assert win.table._preview_items, "nothing drawn on the table"
    assert "Ready" in win.patterns.info.text()
    run_to_end(app, win)
    snap = win.transport.snapshot()
    assert snap.job_done == snap.job_total == len(plan.moves)
    assert win.progress.value() == 1000
    end = fk(snap.joints, FAST.geometry())
    assert math.dist(end, plan.points[-1]) < 0.05
    assert "Finished" in win.patterns.info.text()


def test_freehand_drawn_on_the_table_runs(app, win):
    win.patterns.select(FREEHAND)
    spin(app, lambda: False, 0.05)
    assert win.table.draw_mode
    vp = win.table.viewport()
    stroke = [(-150 + 3 * k, 120 + 40 * math.sin(k / 8)) for k in range(100)]
    pos = lambda p: win.table.mapFromScene(QPointF(*p))
    QTest.mousePress(vp, Qt.LeftButton, Qt.NoModifier, pos(stroke[0]))
    for p in stroke[1:]:
        QTest.mouseMove(vp, pos(p))
    QTest.mouseRelease(vp, Qt.LeftButton, Qt.NoModifier, pos(stroke[-1]))
    assert len(win.patterns.freehand) > 50
    plan = preview(app, win)
    assert plan.ok
    run_to_end(app, win)
    assert math.dist(fk(win.transport.snapshot().joints, FAST.geometry()), plan.points[-1]) < 0.05


@pytest.mark.parametrize("ext", ["csv", "svg"])
def test_imported_file_previews_and_runs(app, win, tmp_path, ext):
    f = tmp_path / f"drawing.{ext}"
    if ext == "csv":
        f.write_text("x,y\n" + "\n".join(f"{40 * math.cos(t / 10)},{25 * math.sin(t / 5)}"
                                         for t in range(63)))
    else:
        f.write_text('<svg xmlns="http://www.w3.org/2000/svg"><path d="M 0 0 L 100 0 L 50 80 Z"/>'
                     '<circle cx="50" cy="30" r="20"/></svg>')
    win.patterns.load_file(str(f))
    assert win.patterns.current_name() == IMPORTED
    plan = preview(app, win)
    assert plan.ok, plan.problems
    run_to_end(app, win)


def test_param_change_updates_preview(app, win):
    win.patterns.select("Spiral")
    p1 = preview(app, win)
    win.patterns.set_values({"turns": 3})
    p2 = preview(app, win)
    assert len(p2.points) < len(p1.points)


def test_preview_and_run_match_trail(app):
    """At a modest speed the groove drawn from telemetry lies on the planned drawing."""
    w = make_win(app, dataclasses.replace(FAST, sim_time_scale=2.0))
    try:
        w.patterns.select("Rose")
        w.patterns.set_values({"r_in": 120, "r_out": 200, "petals": 5})
        plan = preview(app, w)
        w.table.clear_trail()
        run_to_end(app, w, 60)
        trail = [it.path().elementAt(k) for it in w.table._trail_items
                 for k in range(it.path().elementCount())]
        # skip the travel groove at the start
        drawn = [(e.x, e.y) for e in trail if min(math.dist((e.x, e.y), t) for t in plan.travel) > 3]
        worst = max(min(math.dist(p, q) for q in plan.points) for p in drawn)
        assert worst < 2.5, worst      # telemetry sampling error; the groove is 8 mm wide
    finally:
        w.close()


def test_limited_theta1_refuses_multi_turn_spiral(app):
    w = make_win(app, Settings(theta1_continuous=False, sim_time_scale=40.0))   # limited-θ1 option
    try:
        w.patterns.select("Spiral")
        plan = preview(app, w)
        assert not plan.ok
        assert "Can't run" in w.patterns.info.text() and "turns" in w.patterns.info.text()
        w.run_current()
        assert w.transport.snapshot().job_total == 0
        assert "Refused" in w.patterns.info.text()
    finally:
        w.close()


def test_run_only_from_patterns_tab(app, win):
    win.tabs.setCurrentWidget(win.manual)
    spin(app, lambda: False, 0.05)
    assert not win.run_btn.isEnabled()


def test_spacebar_is_estop_even_with_focus_in_a_widget(app, win):
    win.patterns.select("Rings")
    preview(app, win)
    win.run_current()
    spin(app, lambda: win.transport.snapshot().in_flight > 0, 2)
    win.patterns.kind.setFocus()
    QApplication.sendEvent(win.patterns.kind, QKeyEvent(QEvent.KeyPress, Qt.Key_Space, Qt.NoModifier, " "))
    snap = win.transport.snapshot()
    assert snap.estopped and snap.pending == 0
    assert spin(app, lambda: win.banner.isVisible(), 2)
    assert "E-STOP" in win.banner_text.text()
    win.run_current()
    assert win.transport.snapshot().pending == 0              # latched: nothing new sent
    win._banner_action()                                      # Reset E-STOP
    assert spin(app, lambda: not win.banner.isVisible(), 2)


def test_pause_resume_stop(app):
    w = make_win(app, dataclasses.replace(FAST, sim_time_scale=4.0))
    try:
        w.patterns.select("Rings")
        preview(app, w)
        w.run_current()
        spin(app, lambda: w.transport.snapshot().job_done > 20, 5)
        w.pause()
        spin(app, lambda: w.transport.snapshot().in_flight == 0, 3)
        done = w.transport.snapshot().job_done
        spin(app, lambda: False, 0.3)
        assert w.transport.snapshot().job_done == done
        assert "paused" in w.eta.text()
        w.resume()
        assert spin(app, lambda: w.transport.snapshot().job_done > done + 10, 5)
        w.stop_job()
        spin(app, lambda: False, 0.2)
        assert not w.transport.busy()
        assert "Stopped" in w.eta.text()
    finally:
        w.close()


def test_link_fault_shows_banner_and_blocks_runs(app, win):
    win.transport.arm.silent = True
    assert spin(app, lambda: win.transport.snapshot().state is LinkState.FAULT, 5)
    assert spin(app, lambda: win.banner.isVisible(), 2)
    assert "no data" in win.banner_text.text()
    win.patterns.select("Rings")
    win.run_current()
    assert win.transport.snapshot().job_total == 0
