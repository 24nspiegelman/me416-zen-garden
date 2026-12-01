"""Settings tab, responsive mode and homing, through the real GUI and the simulated arm."""
import dataclasses
import json
import os
import time

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import pytest
from PySide6.QtWidgets import QApplication

from config import Settings
from gui.connection_bar import SIM
from gui.main_window import MainWindow
from transport import LinkState

FAST = Settings(sim_time_scale=40.0)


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


def make_win(app, settings, cfg=None, connect=True):
    w = MainWindow(settings, cfg)
    w.show()
    if connect:
        w.connect_arm(SIM, 115200)
        assert spin(app, lambda: w.transport.snapshot().state is LinkState.CONNECTED
                    and w.transport.snapshot().joints is not None)
    return w


# ---- settings -------------------------------------------------------------

def test_live_setting_applies_while_connected_and_saves(app, tmp_path):
    cfg = tmp_path / "config.json"
    w = make_win(app, FAST, cfg)
    try:
        w.tabs.setCurrentWidget(w.patterns)
        w.patterns.select("Rose")
        spin(app, lambda: False, 0.25)
        eta_fast = w.refresh_preview().eta_s
        w.tabs.setCurrentWidget(w.settings_panel)
        w.settings_panel.widgets["max_ball_speed_mm_s"].setValue(40)
        w.settings_panel.apply_btn.click()
        assert "Saved and applied" in w.settings_panel.msg.text()
        assert w.s.max_ball_speed_mm_s == 40 and w.transport.s.max_ball_speed_mm_s == 40
        assert json.loads(cfg.read_text())["max_ball_speed_mm_s"] == 40
        w.tabs.setCurrentWidget(w.patterns)
        assert w.refresh_preview().eta_s > 2 * eta_fast
    finally:
        w.close()


def test_geometry_change_needs_disconnect(app, tmp_path):
    cfg = tmp_path / "config.json"
    w = make_win(app, FAST, cfg)
    try:
        w.tabs.setCurrentWidget(w.settings_panel)
        w.settings_panel.widgets["l1_mm"].setValue(180)
        w.settings_panel.apply_btn.click()
        assert "disconnect first" in w.settings_panel.msg.text() and "l1_mm" in w.settings_panel.msg.text()
        assert w.s.l1_mm == FAST.l1_mm and not cfg.exists()
        w.disconnect_arm()
        w.settings_panel.widgets["l1_mm"].setValue(180)
        w.settings_panel.apply_btn.click()
        assert w.s.l1_mm == 180
        assert w.table.g.r_max == pytest.approx(180 + FAST.l2_mm)   # table view rebuilt
        assert json.loads(cfg.read_text())["l1_mm"] == 180
    finally:
        w.close()


def test_invalid_settings_are_rejected(app):
    w = make_win(app, FAST, connect=False)
    try:
        w.tabs.setCurrentWidget(w.settings_panel)
        w.settings_panel.widgets["theta2_min_deg"].setValue(100)
        w.settings_panel.widgets["theta2_max_deg"].setValue(50)
        w.settings_panel.apply_btn.click()
        assert "Not applied" in w.settings_panel.msg.text()
        assert w.s.theta2_min_deg == -150
    finally:
        w.close()


def test_theta1_limits_disabled_when_continuous(app):
    w = make_win(app, FAST, connect=False)
    try:
        sp = w.settings_panel
        assert sp.widgets["theta1_continuous"].isChecked()
        assert not sp.widgets["theta1_min_deg"].isEnabled()
        sp.widgets["theta1_continuous"].setChecked(False)
        assert sp.widgets["theta1_min_deg"].isEnabled()
    finally:
        w.close()


# ---- responsive -------------------------------------------------------------

def set_level(app, w, pct):
    w.responsive.tau.setValue(0.0)            # follow the slider instantly for the test
    w.responsive.slider.setValue(pct)
    spin(app, lambda: w.responsive.bar.value() == pct, 2)


def test_responsive_calm_and_busy_previews(app):
    w = make_win(app, FAST)
    try:
        w.tabs.setCurrentWidget(w.responsive)
        set_level(app, w, 10)
        assert w.responsive.mood.text() == "Calm" and "Rose" in w.responsive.shape.text()
        plan_calm = w.refresh_preview()
        assert plan_calm.ok and "Ready" in w.responsive.msg.text()
        set_level(app, w, 92)
        assert w.responsive.mood.text() == "Busy" and "Star" in w.responsive.shape.text()
        plan_busy = w.refresh_preview()
        assert plan_busy.ok and plan_busy.points != plan_calm.points
    finally:
        w.close()


def test_responsive_draw_now_and_auto_chain_then_stop(app):
    w = make_win(app, dataclasses.replace(FAST, sim_time_scale=80.0))
    try:
        w.tabs.setCurrentWidget(w.responsive)
        set_level(app, w, 15)
        w.responsive.auto.setChecked(True)
        assert w.run_responsive()
        runs = lambda: sum(1 for r in w.log.records if "running 'Responsive" in r)
        assert spin(app, lambda: runs() >= 3, 60)           # it keeps going by itself
        w.stop_job()
        assert not w.responsive.auto.isChecked()            # Stop ends auto mode
        n = runs()
        spin(app, lambda: False, 2.0)
        assert runs() == n and not w.transport.busy()       # and nothing restarts
    finally:
        w.close()


def test_estop_ends_auto_and_nothing_restarts_after_reset(app):
    w = make_win(app, dataclasses.replace(FAST, sim_time_scale=4.0))
    try:
        w.tabs.setCurrentWidget(w.responsive)
        w.responsive.auto.setChecked(True)
        assert w.run_responsive()
        spin(app, lambda: w.transport.snapshot().in_flight > 0, 2)
        w.estop()
        assert not w.responsive.auto.isChecked()
        w._banner_action()                                  # reset E-STOP
        spin(app, lambda: False, 1.5)
        assert not w.transport.busy()
    finally:
        w.close()


# ---- homing -------------------------------------------------------------

def test_patterns_wait_for_homing_when_the_arm_has_switches(app):
    w = make_win(app, dataclasses.replace(FAST, has_homing=True))
    try:
        spin(app, lambda: False, 0.1)
        assert "Not homed" in w.homed_lbl.text()
        w.tabs.setCurrentWidget(w.patterns)
        w.patterns.select("Rose")
        spin(app, lambda: False, 0.25)
        w.run_current()
        assert w.transport.snapshot().job_total == 0
        assert "homed" in w.patterns.info.text()
        w.home()
        assert spin(app, lambda: w.transport.snapshot().homed, 5)
        spin(app, lambda: False, 0.1)
        assert "Homed" in w.homed_lbl.text()
        w.run_current()
        assert w.transport.snapshot().job_total > 0
    finally:
        w.close()


def test_homing_label_when_not_needed(app):
    w = make_win(app, FAST)
    try:
        spin(app, lambda: False, 0.1)
        assert w.homed_lbl.text() == "Homing: not needed"
    finally:
        w.close()
