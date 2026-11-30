"""Manual control, end to end through the real GUI and the simulated arm."""
import math
import os
import time

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import pytest
from PySide6.QtCore import QPointF, Qt
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

from config import Settings, deg_to_rad, rad_to_deg
from gui.connection_bar import SIM
from gui.main_window import MainWindow
from kinematics import fk
from transport import LinkState

S = Settings(sim_time_scale=4.0)


@pytest.fixture(scope="module")
def app():
    return QApplication.instance() or QApplication([])


def spin(app, cond, timeout=10.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        app.processEvents()
        if cond():
            return True
        time.sleep(0.01)
    return False


def idle(win):
    return (win._manual_goal is None and not win.transport.busy())


@pytest.fixture
def win(app):
    w = MainWindow(S)
    w.show()
    w.activateWindow()
    w.connect_arm(SIM, 115200)
    assert spin(app, lambda: w.transport.snapshot().state is LinkState.CONNECTED
                and w.transport.snapshot().joints is not None)
    assert w.tabs.currentWidget() is w.manual
    yield w
    w.close()


def joints_deg(win):
    q = win.transport.snapshot().joints
    return rad_to_deg(q[0]), rad_to_deg(q[1])


def ball(win):
    return fk(win.transport.snapshot().joints, S.geometry())


def test_jog_button_moves_one_joint(app, win):
    t1, t2 = joints_deg(win)
    win.manual.joint_step.setCurrentText("10")
    win.manual.jog_joint.emit(0, 10.0)
    assert spin(app, lambda: idle(win))
    spin(app, lambda: False, 0.1)
    n1, n2 = joints_deg(win)
    assert n1 == pytest.approx(t1 + 10, abs=1e-2) and n2 == pytest.approx(t2, abs=1e-2)
    assert win.manual.ro["θ1"].text().strip() == f"{n1:.2f}"


def test_rapid_jogs_coalesce(app, win):
    t1, _ = joints_deg(win)
    sent_before = len([l for l in win.log.records if "running 'manual" in l])
    for _ in range(6):                       # six quick clicks, no waiting
        win.manual.jog_joint.emit(1, -5.0)
    assert spin(app, lambda: idle(win))
    spin(app, lambda: False, 0.1)
    _, n2 = joints_deg(win)
    assert n2 == pytest.approx(90 - 30, abs=1e-2)
    runs = len([l for l in win.log.records if "running 'manual" in l]) - sent_before
    assert runs <= 2                         # one move, maybe two, never six


def test_slider_target_sends_absolute_joints(app, win):
    win.manual.set_joints.emit(45.0, 60.0)
    assert spin(app, lambda: idle(win))
    spin(app, lambda: False, 0.1)
    assert joints_deg(win) == pytest.approx((45.0, 60.0), abs=1e-2)


def test_go_to_xy_entry_draws_straight_line(app, win):
    win.table.clear_trail()
    win.manual.x_spin.setValue(220)
    win.manual.y_spin.setValue(30)
    start = ball(win)
    win.manual.go_xy.emit(220.0, 30.0)
    assert spin(app, lambda: idle(win))
    spin(app, lambda: False, 0.2)
    assert math.dist(ball(win), (220, 30)) < 0.05
    assert "straight line" in win.manual.msg.text()


def test_click_on_table_moves_there(app, win):
    target = (-120.0, 160.0)
    pos = win.table.mapFromScene(QPointF(*target))
    QTest.mouseClick(win.table.viewport(), Qt.LeftButton, Qt.NoModifier, pos)
    assert spin(app, lambda: idle(win), 15)
    spin(app, lambda: False, 0.2)
    assert math.dist(ball(win), target) < 2.0       # one screen pixel is ~1 mm here


def test_arrow_key_nudges_by_step(app, win):
    win.manual.xy_step.setCurrentText("20")
    x0, y0 = ball(win)
    win.table.setFocus()
    QTest.keyClick(win.table, Qt.Key_Right)
    assert spin(app, lambda: idle(win))
    spin(app, lambda: False, 0.1)
    x1, y1 = ball(win)
    assert x1 - x0 == pytest.approx(20, abs=0.05) and y1 == pytest.approx(y0, abs=0.05)
    QTest.keyClick(win.table, Qt.Key_Down, Qt.ShiftModifier)      # Shift = x5
    assert spin(app, lambda: idle(win))
    spin(app, lambda: False, 0.1)
    assert ball(win)[1] - y1 == pytest.approx(-100, abs=0.05)
    # (170, 50) + 5 x 20 mm up twice would end at (170, 250): 302 mm out, past the 300 mm reach
    QTest.keyClick(win.table, Qt.Key_Up, Qt.ShiftModifier)
    QTest.keyClick(win.table, Qt.Key_Up, Qt.ShiftModifier)
    assert "Refused" in win.manual.msg.text() and "302" in win.manual.msg.text()


def test_arrow_keys_left_alone_in_number_boxes(app, win):
    win.manual.x_spin.setFocus()
    app.processEvents()
    before = ball(win)
    v = win.manual.x_spin.value()
    QTest.keyClick(win.manual.x_spin, Qt.Key_Up)
    spin(app, lambda: False, 0.3)
    assert win._manual_goal is None and math.dist(ball(win), before) < 1e-6
    assert win.manual.x_spin.value() == pytest.approx(v + 1)


def test_click_in_dead_zone_is_refused(app, win):
    before = ball(win)
    win.request_xy(10.0, 5.0)
    assert "dead zone" in win.manual.msg.text()
    spin(app, lambda: False, 0.3)
    assert math.dist(ball(win), before) < 1e-6
    assert win._manual_goal is None


def test_joint_jog_past_limit_is_refused(app, win):
    win.manual.set_joints.emit(0.0, 150.0)
    assert spin(app, lambda: idle(win))
    win.manual.jog_joint.emit(1, 5.0)
    assert "outside the joint limits" in win.manual.msg.text()


def test_joint_move_that_drags_ball_off_table_is_refused(app, win):
    win.manual.set_joints.emit(0.0, 0.0)      # arm straight: ball at 300 mm, table usable to 290
    assert spin(app, lambda: "leave the table" in win.manual.msg.text(), 3)
    assert not win.transport.busy()


def test_manual_refused_while_pattern_runs(app, win):
    circle = [(160 + 70 * math.cos(t / 50), 40 + 70 * math.sin(t / 50)) for t in range(315)]
    assert win.start_job(circle, "circle")
    win.manual.jog_joint.emit(0, 5.0)
    assert "pattern is running" in win.manual.msg.text()
    win.stop_job()


def test_estop_drops_pending_manual_goal(app, win):
    win.manual.set_joints.emit(-120.0, 100.0)
    spin(app, lambda: win.transport.busy(), 2)
    win.manual.jog_joint.emit(0, 10.0)          # queued behind the running move
    win.estop()
    spin(app, lambda: False, 0.3)
    assert win._manual_goal is None and not win.transport.busy()
    q = win.transport.snapshot().joints
    spin(app, lambda: False, 0.3)
    assert win.transport.snapshot().joints == pytest.approx(q)   # stays stopped
