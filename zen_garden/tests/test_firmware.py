"""The real firmware core (firmware/zen_arm/zen_core.cpp), built for the PC and driven
through a pipe by the GUI's own Transport, then by the full GUI.

Skipped if the `ziglang` C++ compiler isn't installed (pip install ziglang).
"""
import math
import os
import queue
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest

from config import Settings, deg_to_rad, rad_to_deg
from kinematics import fk
from paths import PATTERNS, Workspace, move_to, plan_path
from transport import Channel, LinkError, LinkState, Transport

ROOT = Path(__file__).resolve().parents[1]
FW = ROOT / "firmware"
EXE = ROOT / "build" / "fw_host.exe"
SOURCES = [FW / "zen_arm" / "zen_core.cpp", FW / "host" / "host_main.cpp"]
HEADERS = [FW / "zen_arm" / "zen_core.h", FW / "zen_arm" / "config.h"]

STEPS_PER_DEG = 200 * 16 * 1.0 / 360.0           # from config.h placeholders
STEP_DEG = 1.0 / STEPS_PER_DEG                    # one motor step: 0.1125°
T2_TOL = 2 * STEP_DEG                             # θ2 = B − A: two motors' rounding


@pytest.fixture(scope="session")
def fw_exe():
    try:
        import ziglang  # noqa: F401
    except ImportError:
        pytest.skip("needs the ziglang compiler: pip install ziglang")
    newest = max(p.stat().st_mtime for p in SOURCES + HEADERS)
    if not EXE.exists() or EXE.stat().st_mtime < newest:
        EXE.parent.mkdir(exist_ok=True)
        r = subprocess.run([sys.executable, "-m", "ziglang", "c++", "-std=c++17", "-O2", "-Wall", "-Wextra",
                            # position assumed known at power-up (the GUI protocol tests expect
                            # READY then motion); calibration is tested in firmware/host/web_test.cpp
                            "-DREQUIRE_CALIBRATION=0", "-DELBOW_DRIVE=0",   # the servo design these tests describe
                            f"-I{FW / 'zen_arm'}", *map(str, SOURCES), "-o", str(EXE)],
                           capture_output=True, text=True, timeout=600)
        assert r.returncode == 0, r.stderr
        assert "warning" not in r.stderr.lower(), r.stderr
    return EXE


class ProcessChannel(Channel):
    """Line channel to the firmware process over its stdin/stdout."""

    def __init__(self, exe, args=()):
        self.cmd = [str(exe), *args]
        self.proc = None
        self.lines: "queue.Queue[str]" = queue.Queue()

    def open(self):
        self.proc = subprocess.Popen(self.cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     text=True, bufsize=1)

        def pump(out, q):
            for line in out:
                q.put(line.rstrip("\r\n"))
            q.put(None)                          # EOF: the "cable" is gone
        threading.Thread(target=pump, args=(self.proc.stdout, self.lines), daemon=True).start()

    def close(self):
        if self.proc:
            try:
                self.proc.stdin.close()
            except OSError:
                pass
            try:
                self.proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.proc.kill()
            self.proc = None

    def write_line(self, line):
        try:
            self.proc.stdin.write(line + "\n")
            self.proc.stdin.flush()
        except (OSError, AttributeError, ValueError) as e:
            raise LinkError(f"write failed: {e}") from e

    def read_line(self, timeout):
        try:
            line = self.lines.get(timeout=timeout)
        except queue.Empty:
            return None
        if line is None:
            raise LinkError("firmware process exited")
        return line


def fw_transport(exe, settings, *args):
    return Transport(ProcessChannel(exe, args), settings)


def wait_for(cond, timeout=10.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.01)
    return False


FAST = Settings(sim_time_scale=1.0, ack_timeout_s=1.0)
# The default firmware build is the MG90S design: elbow servo, θ2 0..175°, 70 mm links.
MG90S = Settings(l1_mm=70.0, l2_mm=70.0, theta2_min_deg=0.0, theta2_max_deg=175.0,
                 table_size_mm=296.0, table_margin_mm=5.0, ball_diameter_mm=10.0, ack_timeout_s=1.0)
# The same core run as the 2-stepper belt design.
COUPLED = ("--elbow", "coupled", "--t2-min", "-150", "--t2-max", "150")


@pytest.fixture
def fw(fw_exe):
    t = fw_transport(fw_exe, FAST, "--scale", "20")
    t.connect()
    assert wait_for(lambda: t.snapshot().state is LinkState.CONNECTED and t.snapshot().joints)
    yield t
    t.disconnect()


def joints_deg(t):
    q = t.snapshot().joints
    return rad_to_deg(q[0]), rad_to_deg(q[1])


# ---- protocol, through the real Transport ------------------------------------

def test_handshake_reports_queue_and_home_pose(fw):
    snap = fw.snapshot()
    assert snap.queue_size == 16 and snap.homed
    assert joints_deg(fw) == pytest.approx((0.0, 90.0), abs=1e-3)


def test_moves_run_to_completion_with_flow_control(fw):
    moves = move_to(fw.snapshot().joints, (deg_to_rad(123), deg_to_rad(40)), FAST)
    assert len(moves) > 16
    fw.enqueue(moves)
    peak = 0

    def done():
        nonlocal peak
        s = fw.snapshot()
        peak = max(peak, s.in_flight)
        return s.job_done == len(moves)
    assert wait_for(done, 20)
    assert peak <= 16
    assert wait_for(lambda: abs(joints_deg(fw)[0] - 123) <= STEP_DEG and abs(joints_deg(fw)[1] - 40) <= T2_TOL)


def test_single_fast_move_lands_exactly_even_with_a_slow_loop(fw_exe):
    """No ramp, a big fast move, and a main loop that only ticks at 50 Hz (as if serial
    output blocked): the last tick before the end is up to 1.8° short, so the exact final
    target must still be applied when the segment ends."""
    t = fw_transport(fw_exe, FAST, "--scale", "1", "--tick-us", "20000")
    t.connect()
    try:
        assert wait_for(lambda: t.snapshot().joints is not None)
        t.enqueue([((deg_to_rad(60.0), deg_to_rad(90.0)), deg_to_rad(90.0))])
        assert wait_for(lambda: t.snapshot().job_done == 1, 5)
        time.sleep(0.2)
        assert abs(joints_deg(t)[0] - 60.0) <= STEP_DEG / 2 + 1e-9
    finally:
        t.disconnect()


def motors(t):
    """MOTORS? diagnostic: (motor A steps, motor B steps) or (motor A steps, servo degrees)."""
    t.ch.write_line("MOTORS?")
    assert wait_for(lambda: any(e.text.startswith("# MOTORS") for e in list(t.events.queue)), 3)
    line = [e.text for e in list(t.events.queue) if e.text.startswith("# MOTORS")][-1]
    with t.events.mutex:
        t.events.queue.clear()
    _, _, _, a, kind, b = line.split()
    return (int(a), float(b)) if kind == "SERVO" else (int(a), int(b))


@pytest.fixture
def fw_coupled(fw_exe):
    t = fw_transport(fw_exe, FAST, "--scale", "20", *COUPLED)
    t.connect()
    assert wait_for(lambda: t.snapshot().state is LinkState.CONNECTED and t.snapshot().joints)
    yield t
    t.disconnect()


# ---- elbow servo (MG90S design, the default build) ---------------------------

def test_servo_elbow_follows_the_command_and_motor_a_alone_turns_theta1(fw):
    assert motors(fw) == (0, 90.0)                               # power-up: θ1 0, servo at 90°
    fw.enqueue([((deg_to_rad(90), deg_to_rad(90)), deg_to_rad(90))])   # shoulder only
    assert wait_for(lambda: not fw.busy(), 10)
    assert wait_for(lambda: motors(fw) == (round(90 * STEPS_PER_DEG), 90.0))
    fw.enqueue([((deg_to_rad(90), deg_to_rad(15)), deg_to_rad(90))])    # elbow only
    assert wait_for(lambda: not fw.busy(), 10)
    assert wait_for(lambda: motors(fw) == (round(90 * STEPS_PER_DEG), 15.0))
    assert joints_deg(fw) == pytest.approx((90.0, 15.0), abs=1e-3)       # telemetry = servo command


def test_servo_elbow_limits_are_one_sided(fw):
    fw.enqueue([((0.0, deg_to_rad(-5)), deg_to_rad(30))])                # bends the wrong way
    assert wait_for(lambda: fw.snapshot().state is LinkState.FAULT)
    assert "limit" in fw.snapshot().fault


def test_stop_leaves_the_servo_where_it_was(fw):
    fw.enqueue(move_to(fw.snapshot().joints, (deg_to_rad(200), deg_to_rad(10)), FAST))
    time.sleep(0.1)
    fw.estop()
    time.sleep(0.2)
    a, servo = motors(fw)
    assert 10.0 < servo < 90.0                                   # caught mid-move, not snapped anywhere
    time.sleep(0.3)
    assert motors(fw) == (a, servo)


def test_homing_moves_the_servo_smoothly(fw):
    fw.enqueue(move_to(fw.snapshot().joints, (deg_to_rad(30), deg_to_rad(170)), FAST))
    assert wait_for(lambda: not fw.busy(), 20)
    fw.home()
    seen = set()
    end = time.monotonic() + 10
    while time.monotonic() < end and not any(e.text == "HOMED" for e in list(fw.events.queue)):
        seen.add(round(joints_deg(fw)[1]))
        time.sleep(0.005)
    assert len([v for v in seen if 95 < v < 165]) >= 5           # passed through in-between angles
    assert wait_for(lambda: joints_deg(fw) == pytest.approx((0.0, 90.0), abs=1e-3))


# ---- 2-stepper belt design (ELBOW_DRIVE 1), same core ------------------------

def test_belt_coupling_motor_b_follows_link_2_absolute_angle(fw_coupled):
    """2-stepper arm: motor B sets link 2's absolute angle (θ1 + θ2), through 1:1 belts."""
    fw = fw_coupled
    assert motors(fw) == (0, round(90 * STEPS_PER_DEG))          # θ1 0, θ2 90 at power-up
    # turn only the shoulder: both motors must turn, the elbow angle must not change
    fw.enqueue([((deg_to_rad(90), deg_to_rad(90)), deg_to_rad(90))])
    assert wait_for(lambda: not fw.busy(), 10)
    assert wait_for(lambda: motors(fw) == (round(90 * STEPS_PER_DEG), round(180 * STEPS_PER_DEG)))
    assert joints_deg(fw) == pytest.approx((90.0, 90.0), abs=1e-3)
    # bend only the elbow: only motor B turns
    fw.enqueue([((deg_to_rad(90), deg_to_rad(-30)), deg_to_rad(90))])
    assert wait_for(lambda: not fw.busy(), 10)
    assert wait_for(lambda: motors(fw) == (round(90 * STEPS_PER_DEG), round(60 * STEPS_PER_DEG)))
    assert joints_deg(fw) == pytest.approx((90.0, -30.0), abs=T2_TOL)   # 60° of B = 533.33 steps


def test_motor_b_step_rate_stretches_the_segment(fw_exe):
    """From (0°, −60°) to (120°, +60°) at 3000°/s joint speed. Motor A turns 120°
    (1067 steps) and alone would need 0.071 s at MAX_STEP_RATE. Motor B turns
    Δθ1 + Δθ2 = 240° (2133 steps) and needs 0.142 s. A firmware that only checked
    motor A would ask B for 30 000 steps/s and lose steps on real hardware."""
    t = fw_transport(fw_exe, FAST, "--scale", "1", *COUPLED)
    t.connect()
    try:
        assert wait_for(lambda: t.snapshot().joints is not None)
        t.enqueue([((0.0, deg_to_rad(-60)), deg_to_rad(120))])
        assert wait_for(lambda: not t.busy(), 10)
        with t.events.mutex:
            t.events.queue.clear()
        t.enqueue([((deg_to_rad(120), deg_to_rad(60)), deg_to_rad(3000))], new_job=False)
        assert wait_for(lambda: any(e.text.startswith("DONE") for e in list(t.events.queue)), 5)
        ev = list(t.events.queue)
        t_ok = next(e.t for e in ev if e.text.startswith("OK "))
        t_done = next(e.t for e in ev if e.text.startswith("DONE"))
        assert t_done - t_ok >= 0.12, t_done - t_ok        # motor-A-only limit would give ~0.07 s
        assert wait_for(lambda: motors(t) == (round(120 * STEPS_PER_DEG), round(180 * STEPS_PER_DEG)), 3)
    finally:
        t.disconnect()


def test_estop_halts_and_latches(fw):
    fw.enqueue(move_to(fw.snapshot().joints, (deg_to_rad(-300), deg_to_rad(150)), FAST))
    time.sleep(0.15)
    fw.estop()
    time.sleep(0.2)
    q1 = joints_deg(fw)
    time.sleep(0.3)
    assert joints_deg(fw) == pytest.approx(q1, abs=1e-6)       # really stopped
    with pytest.raises(LinkError):
        fw.enqueue([((0.0, 1.0), 0.5)])
    fw.reset_estop()
    fw.enqueue([((0.0, deg_to_rad(90)), deg_to_rad(60))])
    assert wait_for(lambda: fw.snapshot().job_done == 1, 10)


def test_theta2_limit_refusal_faults_the_gui_link(fw):
    fw.enqueue([((0.0, deg_to_rad(179)), deg_to_rad(30))])            # past the 175° fold limit
    assert wait_for(lambda: fw.snapshot().state is LinkState.FAULT)
    assert "refused move" in fw.snapshot().fault and "limit" in fw.snapshot().fault


def test_theta1_is_cumulative_and_never_wraps(fw):
    target = 3 * 360 + 45.0                                     # three and a bit turns
    fw.enqueue(move_to(fw.snapshot().joints, (deg_to_rad(target), deg_to_rad(90)), FAST))
    assert wait_for(lambda: not fw.busy(), 30)
    assert wait_for(lambda: abs(joints_deg(fw)[0] - target) <= STEP_DEG)


def test_pause_and_resume(fw_exe):
    t = fw_transport(fw_exe, FAST, "--scale", "1")
    t.connect()
    try:
        assert wait_for(lambda: t.snapshot().joints is not None)
        moves = move_to(t.snapshot().joints, (deg_to_rad(90), deg_to_rad(30)), FAST)
        t.enqueue(moves)
        time.sleep(0.3)
        t.pause()
        assert wait_for(lambda: t.snapshot().in_flight == 0, 5)
        done = t.snapshot().job_done
        time.sleep(0.4)
        assert t.snapshot().job_done == done < len(moves)
        t.resume()
        assert wait_for(lambda: t.snapshot().job_done == len(moves), 15)
    finally:
        t.disconnect()


def test_unplugged_firmware_faults(fw):
    fw.ch.proc.kill()
    assert wait_for(lambda: fw.snapshot().state is LinkState.FAULT, 5)


# ---- homing ------------------------------------------------------------------

def test_home_without_switch_takes_the_nearest_turn(fw):
    # wind θ1 up to 725°: homing must turn 5° back, not unwind two whole turns
    fw.enqueue(move_to(fw.snapshot().joints, (deg_to_rad(725), deg_to_rad(40)), FAST))
    assert wait_for(lambda: not fw.busy(), 30)
    t_start = time.monotonic()
    fw.home()
    assert wait_for(lambda: any(e.text == "HOMED" for e in list(fw.events.queue)), 10)
    assert time.monotonic() - t_start < 1.5                     # 5° + θ2 at 30°/s, 20x: quick
    assert wait_for(lambda: joints_deg(fw) == pytest.approx((0.0, 90.0), abs=1e-3))


def test_home_with_switch_finds_it_and_refuses_moves_until_homed(fw_exe):
    s = Settings(has_homing=True, ack_timeout_s=1.0)
    t = fw_transport(fw_exe, s, "--scale", "20", "--switch-at", "37", "--start-t1", "0")
    t.connect()
    try:
        assert wait_for(lambda: t.snapshot().state is LinkState.CONNECTED and t.snapshot().joints)
        assert not t.snapshot().homed
        t.enqueue([((0.0, deg_to_rad(80)), deg_to_rad(30))])
        assert wait_for(lambda: t.snapshot().state is LinkState.FAULT)
        assert "not_homed" in t.snapshot().fault
        t.clear_fault()
        t.home()
        assert wait_for(lambda: t.snapshot().homed, 20)
        # the switch sits at physical 37°, which the firmware calls θ1 = 0 (HOME_SWITCH_THETA1_DEG),
        # then it moves to home θ1 = 0: so the arm should be back at physical 37°.
        assert wait_for(lambda: joints_deg(t) == pytest.approx((0.0, 90.0), abs=STEP_DEG))
    finally:
        t.disconnect()


def test_home_switch_far_away_is_still_found(fw_exe):
    s = Settings(has_homing=True, ack_timeout_s=1.0)
    # the switch is 355° ahead in the search direction: still inside the 400° search
    t = fw_transport(fw_exe, s, "--scale", "40", "--switch-at", "-5", "--start-t1", "0")
    t.connect()
    try:
        assert wait_for(lambda: t.snapshot().state is LinkState.CONNECTED)
        t.home()
        assert wait_for(lambda: t.snapshot().homed, 30)
    finally:
        t.disconnect()


def test_dead_home_switch_gives_up_with_error(fw_exe):
    s = Settings(has_homing=True, ack_timeout_s=1.0)
    t = fw_transport(fw_exe, s, "--scale", "40", "--dead-switch", "1")
    t.connect()
    try:
        assert wait_for(lambda: t.snapshot().state is LinkState.CONNECTED)
        t.home()
        assert wait_for(lambda: any("ERR HOME no_switch" in e.text for e in list(t.events.queue)), 30)
        assert not t.snapshot().homed
        # and it stopped searching: θ1 is no longer moving
        a = joints_deg(t)[0]
        time.sleep(0.3)
        assert joints_deg(t)[0] == pytest.approx(a, abs=1e-6)
        assert a == pytest.approx(400.0, abs=1.0)              # searched the full HOME_SEARCH_MAX_DEG
    finally:
        t.disconnect()


# ---- every pattern, end to end, on the real firmware logic -----------------

@pytest.mark.parametrize("name", list(PATTERNS))
def test_every_pattern_runs_on_the_firmware(fw_exe, name):
    s = MG90S
    t = fw_transport(fw_exe, s, "--scale", "40")
    t.connect()
    try:
        assert wait_for(lambda: t.snapshot().joints is not None)
        ws = Workspace.from_settings(s)
        spec = PATTERNS[name]
        plan = plan_path(spec.generate(ws), t.snapshot().joints, s, clip=spec.clip_by_default)
        assert plan.ok
        t.enqueue(plan.moves)
        assert wait_for(lambda: t.snapshot().job_done == len(plan.moves), 60), \
            (t.snapshot().job_done, len(plan.moves), t.snapshot().fault)
        g = s.geometry()
        # θ1 lands within one motor step: ~0.3 mm of ball travel at this arm's 140 mm reach
        assert wait_for(lambda: math.dist(fk(t.snapshot().joints, g), plan.points[-1]) < 1.0)
    finally:
        t.disconnect()


# ---- the full GUI against the firmware ----------------------------------------

def test_gui_drives_the_firmware(fw_exe):
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PySide6.QtWidgets import QApplication
    from gui.main_window import MainWindow
    app = QApplication.instance() or QApplication([])
    s = MG90S
    w = MainWindow(s)
    w.show()
    w.transport = fw_transport(fw_exe, s, "--scale", "40")
    w.transport.connect()

    def spin(cond, timeout=30):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            app.processEvents()
            if cond():
                return True
            time.sleep(0.005)
        return False
    try:
        assert spin(lambda: w.transport.snapshot().joints is not None)
        w.tabs.setCurrentWidget(w.patterns)
        w.patterns.select("Rose")
        spin(lambda: False, 0.3)
        assert w.refresh_preview().ok
        w.run_current()
        assert spin(lambda: w.transport.snapshot().job_total > 0 and not w.transport.busy(), 60)
        spin(lambda: False, 0.2)
        assert "Finished" in w.patterns.info.text()
        assert w.table.trail_point_count() > 100
        w.estop()                                              # space-bar path
        assert spin(lambda: w.banner.isVisible(), 3)
    finally:
        w.close()
