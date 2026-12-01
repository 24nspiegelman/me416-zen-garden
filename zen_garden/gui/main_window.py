"""Main window: connection bar, E-STOP, table view, control tabs, log."""

from __future__ import annotations

import bisect
import dataclasses
import math
from typing import Optional, Sequence

from PySide6.QtCore import QEvent, QObject, Qt, QTimer
from PySide6.QtGui import QFont
from PySide6.QtWidgets import (QAbstractSpinBox, QApplication, QComboBox,
                               QGroupBox, QHBoxLayout, QLabel, QLineEdit,
                               QMainWindow, QPlainTextEdit, QProgressBar,
                               QPushButton, QSplitter, QTabWidget, QVBoxLayout,
                               QWidget)

from config import Settings, deg_to_rad, rad_to_deg
from kinematics import check_reach, fk, ik, joint_distance
from paths import (Move, MoveRefused, current_elbow, plan_go_to_joints,
                   plan_go_to_xy, plan_path)
from transport import LinkError, LinkState, SerialTransport, SimTransport, Transport

from gui.connection_bar import SIM, ConnectionBar
from gui.log_panel import LogPanel
from gui.manual_panel import ManualPanel
from gui.patterns_panel import PatternsPanel
from gui.responsive_panel import ResponsivePanel
from gui.settings_panel import LIVE_FIELDS, SettingsPanel, changed_fields
from importers import ImportFailed
from paths import Workspace
from gui.table_view import TableView
from gui.view3d import MachineView

EVENTS_PER_TICK = 3000


ARROWS = {Qt.Key_Up: (0, 1), Qt.Key_Down: (0, -1), Qt.Key_Left: (-1, 0), Qt.Key_Right: (1, 0)}
TEXT_INPUTS = (QLineEdit, QAbstractSpinBox, QComboBox, QPlainTextEdit)


class KeyRouter(QObject):
    """Application-wide keys.

    * Space is always E-STOP, even when a text box or button has focus.
    * Arrow keys nudge the ball when `arrows_enabled()` is true and the focus
      isn't in something that uses arrows itself (a number box, list, text)."""

    def __init__(self, estop, nudge, arrows_enabled):
        super().__init__()
        self.estop, self.nudge, self.arrows_enabled = estop, nudge, arrows_enabled

    def eventFilter(self, obj, e) -> bool:
        t = e.type()
        if t not in (QEvent.KeyPress, QEvent.KeyRelease, QEvent.ShortcutOverride):
            return False
        key = e.key()
        if key == Qt.Key_Space:
            if t == QEvent.KeyPress and not e.isAutoRepeat():
                self.estop()
            return True
        if key in ARROWS and self.arrows_enabled() and \
                not isinstance(QApplication.focusWidget(), TEXT_INPUTS):
            if t == QEvent.KeyPress:
                mult = 5.0 if e.modifiers() & Qt.ShiftModifier else 1.0
                dx, dy = ARROWS[key]
                self.nudge(dx * mult, dy * mult)
            return True
        return False


class MainWindow(QMainWindow):
    def __init__(self, settings: Settings, config_path: Optional[str] = None):
        super().__init__()
        self.s = settings
        self.config_path = config_path
        self.transport: Optional[Transport] = None
        self._job_cum_t: list[float] = []      # cumulative seconds at the end of each move
        self._job_label = ""
        self._last_state: Optional[LinkState] = None
        self._job_is_manual = False
        self._manual_goal: Optional[tuple[str, tuple[float, float]]] = None  # ("joints", q) / ("xy", p)
        self._manual_last: Optional[tuple[float, float]] = None   # final target of the last manual move
        self._was_busy = False
        self.setWindowTitle("Zen Garden Arm — ME416")
        self.resize(1280, 860)
        self._build()
        self._timer = QTimer(self)
        self._timer.timeout.connect(self._pump)
        self._timer.start(30)
        self._space = KeyRouter(self.estop, self._arrow_nudge,
                                lambda: self.tabs.currentWidget() is self.manual)
        QApplication.instance().installEventFilter(self._space)
        self.log.add_info("ready. Pick 'Simulated arm' and Connect to try it without hardware.")

    # ---- layout -------------------------------------------------------------
    def _build(self) -> None:
        self.conn = ConnectionBar(self.s.serial_baud)
        self.conn.connect_requested.connect(self.connect_arm)
        self.conn.disconnect_requested.connect(self.disconnect_arm)

        self.estop_btn = QPushButton("E-STOP\n(Space)")
        self.estop_btn.setFocusPolicy(Qt.NoFocus)
        self.estop_btn.setMinimumSize(170, 64)
        f = QFont(); f.setPointSize(15); f.setBold(True)
        self.estop_btn.setFont(f)
        self.estop_btn.setStyleSheet(
            "QPushButton{background:#c62828;color:white;border:3px solid #7f0000;border-radius:10px;}"
            "QPushButton:pressed{background:#8e0000;}")
        self.estop_btn.clicked.connect(self.estop)

        self.home_btn = QPushButton("Home")
        self.home_btn.setToolTip("Run the homing routine (HOME)")
        self.home_btn.clicked.connect(self.home)
        clear = QPushButton("Clear trail")
        clear.setToolTip("Erase the drawn trail on screen (not the sand)")
        for b in (self.home_btn, clear):
            b.setFocusPolicy(Qt.NoFocus)

        top = QHBoxLayout()
        top.addWidget(self.conn)
        top.addSpacing(12)
        top.addWidget(self.home_btn)
        top.addWidget(clear)
        self.homed_lbl = QLabel()
        self.homed_lbl.setToolTip("Homing status reported by the arm")
        top.addWidget(self.homed_lbl)
        top.addStretch(1)
        top.addWidget(self.estop_btn)

        # alarm banner (E-STOP latched or link fault)
        self.banner = QWidget()
        self.banner.setObjectName("banner")
        self.banner.setAttribute(Qt.WA_StyledBackground, True)
        self.banner.setStyleSheet("#banner{background:#fdecea; border:1px solid #c0392b; border-radius:4px;}")
        bl = QHBoxLayout(self.banner)
        self.banner_text = QLabel()
        self.banner_text.setStyleSheet("color:#8e1b10; font-weight:bold;")
        self.banner_text.setWordWrap(True)
        self.banner_btn = QPushButton()
        self.banner_btn.setFocusPolicy(Qt.NoFocus)
        self.banner_btn.clicked.connect(self._banner_action)
        bl.addWidget(self.banner_text, 1)
        bl.addWidget(self.banner_btn)
        self.banner.hide()

        self.table = TableView(self.s)
        self.table.hovered.connect(self._on_hover)
        self.table.left.connect(lambda: self.hover_lbl.setText(""))
        self.table.clicked.connect(self._on_table_click)
        clear.clicked.connect(self.table.clear_trail)
        clear.clicked.connect(lambda: self.view3d.clear_trail())

        self.manual = ManualPanel(self.s)
        self.manual.jog_joint.connect(self.jog_joint)
        self.manual.set_joints.connect(self.request_joints_deg)
        self.manual.go_xy.connect(self.request_xy)
        self.manual.nudge_xy.connect(self.nudge_xy)

        self.tabs = QTabWidget()
        self.tabs.addTab(self.manual, "Manual")
        self.patterns = PatternsPanel(Workspace.from_settings(self.s))
        self.patterns.changed.connect(self.refresh_preview)
        self.patterns.draw_mode_changed.connect(
            lambda on: self.table.set_draw_mode(on and self.tabs.currentWidget() is self.patterns))
        self.table.stroke_finished.connect(self.patterns.add_stroke)
        self.tabs.addTab(self.patterns, "Patterns")
        self.responsive = ResponsivePanel(Workspace.from_settings(self.s))
        self.responsive.changed.connect(self.refresh_preview)
        self.responsive.draw_requested.connect(self.run_responsive)
        self.tabs.addTab(self.responsive, "Responsive")
        self.settings_panel = SettingsPanel(self.s, str(self.config_path) if self.config_path else None)
        self.settings_panel.apply_requested.connect(self.apply_settings)
        self.tabs.addTab(self.settings_panel, "Settings")
        self.tabs.setCurrentIndex(0)
        self.tabs.currentChanged.connect(self._tab_changed)
        self.tabs.setMinimumWidth(320)

        right = QWidget()
        rl = QVBoxLayout(right)
        rl.setContentsMargins(0, 0, 0, 0)
        rl.addWidget(self.tabs, 1)
        rl.addWidget(self._build_job_box())

        mid = QSplitter(Qt.Horizontal)
        self.view3d = MachineView(self.s)
        self.view_tabs = QTabWidget()
        self.view_tabs.addTab(self.table, "Table")
        self.view_tabs.addTab(self.view3d, "3D machine")
        mid.addWidget(self.view_tabs)
        mid.addWidget(right)
        mid.setStretchFactor(0, 3)
        mid.setStretchFactor(1, 1)

        self.log = LogPanel()
        vsplit = QSplitter(Qt.Vertical)
        vsplit.addWidget(mid)
        vsplit.addWidget(self.log)
        vsplit.setStretchFactor(0, 4)
        vsplit.setStretchFactor(1, 1)
        vsplit.setSizes([640, 200])

        central = QWidget()
        cl = QVBoxLayout(central)
        cl.addLayout(top)
        cl.addWidget(self.banner)
        cl.addWidget(vsplit, 1)
        self.setCentralWidget(central)

        self.pose_lbl = QLabel("θ1 —   θ2 —   x —   y —")
        self.pose_lbl.setFont(QFont("Consolas", 10))
        self.hover_lbl = QLabel()
        self.statusBar().addWidget(self.hover_lbl, 1)
        self.statusBar().addPermanentWidget(self.pose_lbl)

    def _build_job_box(self) -> QGroupBox:
        box = QGroupBox("Job")
        l = QVBoxLayout(box)
        row = QHBoxLayout()
        self.run_btn = QPushButton("Run")
        self.pause_btn = QPushButton("Pause")
        self.resume_btn = QPushButton("Resume")
        self.stop_btn = QPushButton("Stop")
        for b in (self.run_btn, self.pause_btn, self.resume_btn, self.stop_btn):
            b.setFocusPolicy(Qt.NoFocus)
            row.addWidget(b)
        self.run_btn.clicked.connect(self.run_current)
        self.pause_btn.clicked.connect(self.pause)
        self.resume_btn.clicked.connect(self.resume)
        self.stop_btn.clicked.connect(self.stop_job)
        self.progress = QProgressBar()
        self.progress.setRange(0, 1000)
        self.progress.setValue(0)
        self.eta = QLabel("—")
        l.addLayout(row)
        l.addWidget(self.progress)
        l.addWidget(self.eta)
        return box

    # ---- connection ---------------------------------------------------------
    def connect_arm(self, port: str, baud: int) -> None:
        if self.transport is not None:
            self.transport.disconnect()
        if port == SIM:
            self.transport = SimTransport(self.s)
            self.log.add_info("connecting to the simulated arm")
        else:
            s = dataclasses.replace(self.s, serial_baud=baud)
            self.transport = SerialTransport(port, s)
            self.log.add_info(f"connecting to {port} @ {baud}")
        self.transport.connect()

    def disconnect_arm(self) -> None:
        if self.transport is not None:
            self.transport.disconnect()
            self._drain()

    # ---- safety -------------------------------------------------------------
    def estop(self) -> None:
        if self.transport is not None and self.transport.snapshot().state is not LinkState.DISCONNECTED:
            self.transport.estop()
        else:
            self.log.add_info("E-STOP pressed (not connected)", "error")
        self._mark_job_stopped("E-STOP")
        self.responsive.stop_auto()
        if not self._job_is_manual:
            self._drawing_msg("Stopped by E-STOP", error=True)

    def _banner_action(self) -> None:
        if self.transport is None:
            return
        snap = self.transport.snapshot()
        if snap.state is LinkState.FAULT:
            self.transport.clear_fault()
        elif snap.estopped:
            self.transport.reset_estop()

    def _refuse(self, why: str, manual: bool = False) -> None:
        self.log.add_info(f"refused: {why}", "error")
        if manual:
            self.manual.show_msg(f"Refused: {why}", error=True)
        else:
            self._drawing_msg(f"Refused: {why}", error=True)
        self.statusBar().showMessage(f"Refused: {why}", 6000)

    # ---- jobs ---------------------------------------------------------------
    def current_pose(self):
        if self.transport is not None and self.transport.snapshot().joints is not None:
            return self.transport.snapshot().joints
        return self.s.home_joints()

    def _drawing_tab(self):
        """The Patterns or Responsive panel if one is showing, else None."""
        w = self.tabs.currentWidget()
        return w if w in (self.patterns, self.responsive) else None

    def _drawing_msg(self, text: str, error: bool = False) -> None:
        (self._drawing_tab() or self.patterns).show_msg(text, error)

    def _current_drawing(self):
        """(points, label, clip) from the tab that is showing. Raises on a bad drawing."""
        if self._drawing_tab() is self.responsive:
            label, pts, clip = self.responsive.current()
            return pts, label, clip
        return self.patterns.points(), self.patterns.label(), self.patterns.clip.isChecked()

    def _tab_changed(self) -> None:
        on_patterns = self.tabs.currentWidget() is self.patterns
        self.table.set_draw_mode(on_patterns and self.patterns.current_name() == "Freehand")
        if self._drawing_tab() is not None:
            self.refresh_preview()
        elif not (self.transport and self.transport.busy() and not self._job_is_manual):
            self.table.clear_preview()
        if self.tabs.currentWidget() is self.settings_panel:
            self.settings_panel.load(self.s)

    def refresh_preview(self) -> None:
        """Plan the current drawing from where the arm is now and show it."""
        panel = self._drawing_tab()
        if panel is None:
            return None
        if self.transport is not None and self.transport.busy() and not self._job_is_manual:
            return None                              # keep showing the job that is running
        try:
            pts, _, clip = self._current_drawing()
        except (ImportFailed, ValueError, ZeroDivisionError) as e:
            self.table.clear_preview()
            panel.show_msg(f"Can't build this drawing: {e}", error=True)
            return None
        if len(pts) < 2:
            self.table.clear_preview()
            if panel is self.patterns:
                self.patterns.show_plan(None)
            return None
        plan = plan_path(pts, self.current_pose(), self.s, clip=clip)
        self.table.set_preview(plan.points, plan.solution.unreachable, plan.clipped, plan.travel)
        if panel is self.patterns:
            self.patterns.show_plan(plan)
        elif plan.ok:
            m, sec = divmod(int(round(plan.eta_s)), 60)
            self.responsive.show_msg(f"Ready: {plan.length_mm / 1000:.1f} m of groove, about {m} min {sec:02d} s")
        else:
            self.responsive.show_msg("Can't run: " + "; ".join(plan.problems), error=True)
        return plan

    def run_current(self) -> None:
        if self._drawing_tab() is None:
            self._refuse("open the Patterns or Responsive tab and pick a drawing to run")
            return
        try:
            pts, label, clip = self._current_drawing()
        except (ImportFailed, ValueError, ZeroDivisionError) as e:
            self._refuse(f"can't build this drawing: {e}")
            return
        self.start_job(pts, label, clip)

    def run_responsive(self) -> bool:
        label, pts, clip = self.responsive.current()
        return self.start_job(pts, label, clip)

    def _auto_next(self) -> None:
        t = self.transport
        if not self.responsive.auto.isChecked() or t is None:
            return
        snap = t.snapshot()
        if snap.state is not LinkState.CONNECTED or snap.estopped or t.busy() or self._manual_goal:
            return
        if not self.run_responsive():
            self.responsive.stop_auto()

    def apply_settings(self, new: Settings) -> bool:
        """Validate, apply and save settings from the Settings tab."""
        problems = new.validate()
        if problems:
            self.settings_panel.show_msg("Not applied: " + " ".join(problems), error=True)
            return False
        changed = changed_fields(self.s, new)
        if not changed:
            self.settings_panel.show_msg("No changes.")
            return True
        connected = self.transport is not None and \
            self.transport.snapshot().state is not LinkState.DISCONNECTED
        if connected and self.transport.busy():
            self.settings_panel.show_msg("Not applied: wait for the current job to finish or Stop it.", error=True)
            return False
        locked = sorted(changed - LIVE_FIELDS)
        if connected and locked:
            self.settings_panel.show_msg("Not applied: disconnect first to change "
                                         + ", ".join(locked)
                                         + " (they change what the arm's angles mean).", error=True)
            return False
        self.s = new
        self.table.apply_settings(new)
        self.view3d.apply_settings(new)
        self.manual.apply_settings(new)
        ws = Workspace.from_settings(new)
        self.patterns.ws = ws
        self.responsive.set_workspace(ws)
        if connected:
            self.transport.s = new
        note = ""
        if self.config_path:
            try:
                new.save(self.config_path)
            except OSError as e:
                note = f"(couldn't save: {e})"
        self.log.add_info("settings applied: " + ", ".join(sorted(changed)))
        self.settings_panel.accepted(new, note)
        return True

    def start_job(self, points: Sequence[tuple[float, float]], label: str, clip: bool = False) -> bool:
        t = self.transport
        if t is None or t.snapshot().state is not LinkState.CONNECTED:
            self._refuse("not connected")
            return False
        snap = t.snapshot()
        if snap.estopped:
            self._refuse("E-STOP is latched; reset it first")
            return False
        if self.s.has_homing and not snap.homed:
            self._refuse("the arm hasn't been homed yet")
            return False
        if t.busy():
            self._refuse("a job is already running; Stop it first")
            return False
        if snap.joints is None:
            self._refuse("no telemetry from the arm yet")
            return False
        if len(points) < 2:
            self._refuse("nothing to draw")
            return False
        plan = plan_path(points, snap.joints, self.s, clip=clip)
        self.table.set_preview(plan.points, plan.solution.unreachable, plan.clipped, plan.travel)
        if not plan.ok:
            self._refuse("; ".join(plan.problems))
            return False
        return self.send_moves(plan.moves, snap.joints, label)

    def send_moves(self, moves: Sequence[Move], start, label: str, manual: bool = False) -> bool:
        g = self.s.geometry()
        for q, _ in moves:                      # last line of defense before anything leaves
            if not g.within_limits(q):
                self._refuse(f"a move breaks the joint limits ({rad_to_deg(q[0]):.1f}°, {rad_to_deg(q[1]):.1f}°)")
                return False
        try:
            self.transport.enqueue(moves)
        except LinkError as e:
            self._refuse(str(e))
            return False
        cum, prev, total = [], start, 0.0
        for q, v in moves:
            total += joint_distance(prev, q) / v
            cum.append(total)
            prev = q
        self._job_cum_t = cum
        self._job_label = label
        self._job_is_manual = manual
        self.log.add_info(f"running '{label}': {len(moves)} moves, about {total:.0f} s")
        if not manual:
            m, sec = divmod(int(round(total)), 60)
            self.patterns.show_msg(f"Running '{label}' (about {m} min {sec:02d} s)")
        return True

    def pause(self) -> None:
        if self.transport is not None:
            self.transport.pause()

    def resume(self) -> None:
        if self.transport is not None:
            self.transport.resume()

    def stop_job(self) -> None:
        self.responsive.stop_auto()
        if self.transport is not None:
            self.transport.cancel()
            self.log.add_info("job stopped")
        self._mark_job_stopped("Stop")

    # ---- manual control -----------------------------------------------------
    # Requests become a single pending goal. A goal is planned and sent only when
    # the arm is at rest, so bursts of key presses coalesce instead of piling up.

    def _manual_ready(self) -> bool:
        t = self.transport
        if t is None or t.snapshot().state is not LinkState.CONNECTED:
            self._refuse(manual=True, why="not connected")
            return False
        snap = t.snapshot()
        if snap.estopped:
            self._refuse(manual=True, why="E-STOP is latched; reset it first")
            return False
        if self.s.has_homing and not snap.homed:
            self._refuse(manual=True, why="the arm hasn't been homed yet")
            return False
        if t.busy() and not self._job_is_manual:
            self._refuse(manual=True, why="a pattern is running; Stop it first")
            return False
        if snap.joints is None:
            self._refuse(manual=True, why="no telemetry from the arm yet")
            return False
        return True

    def _manual_base_joints(self) -> tuple[float, float]:
        """Where the next jog is measured from: the pending goal, else the last
        manual target if that move is still running, else where the arm is."""
        resting = self.transport.snapshot().joints
        if self.transport.busy() and self._job_is_manual and self._manual_last is not None:
            resting = self._manual_last
        if self._manual_goal is None:
            return resting
        kind, value = self._manual_goal
        if kind == "joints":
            return value
        q = ik(*value, self.s.geometry(), current_elbow(resting, self.s), hint=resting)
        return q if q is not None else resting

    def _set_joint_goal(self, q: tuple[float, float], label: str) -> None:
        g = self.s.geometry()
        if not g.within_limits(q):
            self._refuse(manual=True, why=f"{label}: θ1 {rad_to_deg(q[0]):.1f}°, θ2 {rad_to_deg(q[1]):.1f}° is outside "
                         f"the joint limits")
            return
        self._manual_goal = ("joints", q)
        self.manual.show_targets(rad_to_deg(q[0]), rad_to_deg(q[1]))
        self.table.set_target(fk(q, g))
        self.manual.show_msg(f"{label}…")

    def _set_xy_goal(self, p: tuple[float, float], label: str) -> None:
        r = check_reach(p[0], p[1], self.s.geometry(), self.s.table())
        if not r.ok:
            self._refuse(manual=True, why=f"({p[0]:.0f}, {p[1]:.0f}) mm: {r.reason}")
            return
        self._manual_goal = ("xy", p)
        self.table.set_target(p)
        self.manual.show_msg(f"{label}…")

    def jog_joint(self, j: int, delta_deg: float) -> None:
        if not self._manual_ready():
            return
        q = list(self._manual_base_joints())
        q[j] += deg_to_rad(delta_deg)
        self._set_joint_goal((q[0], q[1]), f"jog θ{j + 1} {delta_deg:+g}°")

    def request_joints_deg(self, t1: float, t2: float) -> None:
        if not self._manual_ready():
            return
        self._set_joint_goal((deg_to_rad(t1), deg_to_rad(t2)), f"move to θ1 {t1:.1f}°, θ2 {t2:.1f}°")

    def request_xy(self, x: float, y: float) -> None:
        if not self._manual_ready():
            return
        self._set_xy_goal((x, y), f"go to ({x:.0f}, {y:.0f}) mm")

    def nudge_xy(self, dx: float, dy: float) -> None:
        if not self._manual_ready():
            return
        if self._manual_goal and self._manual_goal[0] == "xy":
            bx, by = self._manual_goal[1]
        else:
            bx, by = fk(self._manual_base_joints(), self.s.geometry())
        self._set_xy_goal((bx + dx, by + dy), f"nudge {dx:+g}, {dy:+g} mm")

    def _arrow_nudge(self, ux: float, uy: float) -> None:
        step = self.manual.xy_step_mm()
        self.nudge_xy(ux * step, uy * step)

    def _on_table_click(self, x: float, y: float) -> None:
        if self.tabs.currentWidget() is self.manual and self.manual.click_to_move.isChecked():
            self.request_xy(x, y)

    def _service_manual(self, snap) -> None:
        """Send the pending manual goal once the arm is idle."""
        if self._manual_goal is None or snap is None:
            return
        if snap.state is not LinkState.CONNECTED or snap.estopped or snap.joints is None:
            self._manual_goal = None
            self.table.set_target(None)
            return
        if snap.pending or snap.in_flight:
            return
        kind, value = self._manual_goal
        self._manual_goal = None
        start = snap.joints
        try:
            if kind == "joints":
                moves, how = plan_go_to_joints(start, value, self.s)
            else:
                moves, how = plan_go_to_xy(start, value, self.s)
        except MoveRefused as e:
            self._refuse(manual=True, why=str(e))
            self.table.set_target(None)
            return
        if not moves:
            self.manual.show_msg("Already there.")
            self.table.set_target(None)
            return
        if self.send_moves(moves, start, f"manual {kind}: {how}", manual=True):
            self._manual_last = moves[-1][0]
            self.manual.show_targets(rad_to_deg(self._manual_last[0]), rad_to_deg(self._manual_last[1]))
            self.manual.show_msg(f"Moving ({how}).")

    def _mark_job_stopped(self, why: str) -> None:
        self._manual_goal = None
        self.table.set_target(None)
        if self._job_cum_t and self.transport is not None:
            snap = self.transport.snapshot()
            self.eta.setText(f"Stopped by {why} after {snap.job_done}/{snap.job_total} moves")
        self._job_cum_t = []

    def home(self) -> None:
        if self.transport is None or self.transport.snapshot().state is not LinkState.CONNECTED:
            self._refuse("not connected")
            return
        if self.transport.snapshot().estopped:
            self._refuse("E-STOP is latched; reset it first")
            return
        self.transport.home()

    # ---- periodic UI update -------------------------------------------------
    def _drain(self) -> None:
        t = self.transport
        if t is None:
            return
        for _ in range(EVENTS_PER_TICK):
            if t.events.empty():
                break
            e = t.events.get_nowait()
            if e.kind == "telemetry":
                self.table.set_joints(e.joints)
                self.view3d.set_joints(e.joints)
            self.log.add(e)

    def _pump(self) -> None:
        self._drain()
        self.log.refresh_count()
        t = self.transport
        snap = t.snapshot() if t is not None else None
        state = snap.state if snap else LinkState.DISCONNECTED
        if state is not self._last_state:
            self.conn.set_state(state)
            self._last_state = state

        if snap and snap.joints is not None:
            q = snap.joints
            x, y = fk(q, self.s.geometry())
            self.pose_lbl.setText(f"θ1 {rad_to_deg(q[0]):7.2f}°   θ2 {rad_to_deg(q[1]):7.2f}°   "
                                  f"x {x:7.1f}   y {y:7.1f} mm")
            self.manual.show_pose(rad_to_deg(q[0]), rad_to_deg(q[1]), x, y,
                                  current_elbow(q, self.s).value)
            if self._manual_goal is None and not (snap.pending or snap.in_flight):
                self.manual.show_targets(rad_to_deg(q[0]), rad_to_deg(q[1]))
                if self._job_is_manual:
                    self.table.set_target(None)

        self._service_manual(snap)

        # banner
        if snap and state is LinkState.FAULT:
            self._show_banner(f"⚠ {snap.fault}. Nothing will be sent until you clear it.", "Clear fault")
        elif snap and snap.estopped:
            self._show_banner("■ E-STOP latched: arm stopped and queue cleared.", "Reset E-STOP")
        else:
            self.banner.hide()

        # job progress
        connected = state is LinkState.CONNECTED and snap is not None and not snap.estopped
        busy = bool(snap and (snap.pending or snap.in_flight))
        if snap and snap.job_total and self._job_cum_t:
            done = min(snap.job_done, len(self._job_cum_t))
            total_t = self._job_cum_t[-1]
            elapsed = self._job_cum_t[done - 1] if done else 0.0
            self.progress.setValue(int(1000 * done / snap.job_total))
            if busy:
                tag = " (paused)" if snap.paused else ""
                self.eta.setText(f"{done}/{snap.job_total} moves · {total_t - elapsed:.0f} s left "
                                 f"of {total_t:.0f} s{tag}")
            else:
                self.eta.setText(f"Done: {snap.job_total} moves in about {total_t:.0f} s")
        if self._was_busy and not busy and snap is not None and not snap.estopped \
                and state is LinkState.CONNECTED:
            self._job_finished()
        self._was_busy = busy
        self.run_btn.setEnabled(connected and not busy and self._drawing_tab() is not None)
        if state is LinkState.FAULT:
            self.responsive.stop_auto()
        if not self.s.has_homing:
            self.homed_lbl.setText("Homing: not needed")
            self.homed_lbl.setStyleSheet("color:#777;")
        elif snap is None or state is not LinkState.CONNECTED:
            self.homed_lbl.setText("Homing: —")
            self.homed_lbl.setStyleSheet("color:#777;")
        elif snap.homed:
            self.homed_lbl.setText("✔ Homed")
            self.homed_lbl.setStyleSheet("color:#2e7d32; font-weight:bold;")
        else:
            self.homed_lbl.setText("Not homed: press Home")
            self.homed_lbl.setStyleSheet("color:#b26a00; font-weight:bold;")
        self.pause_btn.setEnabled(connected and busy and not snap.paused)
        self.resume_btn.setEnabled(connected and busy and snap.paused)
        self.stop_btn.setEnabled(connected and busy)
        self.home_btn.setEnabled(connected and not busy)

    def _job_finished(self) -> None:
        finished_drawing = bool(self._job_cum_t) and not self._job_is_manual
        if finished_drawing:
            self.log.add_info(f"finished '{self._job_label}'")
            self._drawing_msg(f"Finished '{self._job_label}'.")
        if finished_drawing and self.responsive.auto.isChecked():
            QTimer.singleShot(1000, self._auto_next)
        elif self._drawing_tab() is self.patterns and self._manual_goal is None:
            QTimer.singleShot(400, self._refresh_after_finish)

    def _refresh_after_finish(self) -> None:
        if self._drawing_tab() is not self.patterns:
            return
        msg = self.patterns.info.text()
        plan = self.refresh_preview()
        if plan is not None and plan.ok and "Finished" in msg:
            self.patterns.info.setText(msg + "<br>" + self.patterns.info.text())

    def _show_banner(self, text: str, button: str) -> None:
        self.banner_text.setText(text)
        self.banner_btn.setText(button)
        self.banner.show()

    def _on_hover(self, x: float, y: float) -> None:
        r = check_reach(x, y, self.s.geometry(), self.s.table())
        msg = "reachable" if r.ok else r.reason
        self.hover_lbl.setText(f"cursor  x {x:6.1f}  y {y:6.1f} mm   {msg}")

    def closeEvent(self, e) -> None:
        self.responsive.shutdown()
        if self.transport is not None:
            self.transport.disconnect()
        QApplication.instance().removeEventFilter(self._space)
        super().closeEvent(e)
