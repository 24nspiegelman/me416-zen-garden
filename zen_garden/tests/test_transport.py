import math
import time

import numpy as np
import pytest

from config import Settings, deg_to_rad
from kinematics import fk, ik_solutions, reachable_count
from paths import estimate_time, joint_line, move_to, plan_path, plan_speeds, resample
from transport import FakeArm, LinkError, LinkState, SimTransport

D = deg_to_rad


def wait_for(cond, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.01)
    return False


@pytest.fixture
def fast_settings():
    return Settings(sim_time_scale=20.0, ack_timeout_s=0.5)


@pytest.fixture
def sim(fast_settings):
    t = SimTransport(fast_settings)
    t.connect()
    assert wait_for(lambda: t.snapshot().state is LinkState.CONNECTED)
    assert wait_for(lambda: t.snapshot().joints is not None)
    yield t
    t.disconnect()


def drain(t):
    out = []
    while not t.events.empty():
        out.append(t.events.get_nowait())
    return out


# ---- transport against the simulated firmware ----------------------------

def test_connect_reports_home_pose(sim, fast_settings):
    q = sim.snapshot().joints
    assert q == pytest.approx(fast_settings.home_joints(), abs=1e-4)


def test_moves_run_to_completion_with_flow_control(sim, fast_settings):
    start = sim.snapshot().joints
    moves = move_to(start, (D(40), D(60)), fast_settings)
    assert len(moves) > sim.snapshot().queue_size   # must exercise flow control
    sim.enqueue(moves)
    max_in_flight = 0
    def done():
        nonlocal max_in_flight
        snap = sim.snapshot()
        max_in_flight = max(max_in_flight, snap.in_flight)
        return snap.job_done == snap.job_total and not sim.busy()
    assert wait_for(done, 10)
    assert max_in_flight <= sim.snapshot().queue_size
    assert wait_for(lambda: sim.snapshot().joints == pytest.approx((D(40), D(60)), abs=1e-4))
    sent = [e.text for e in drain(sim) if e.kind == "tx" and e.text.startswith("MOVEJ")]
    seqs = [int(l.split()[1]) for l in sent]
    assert seqs == sorted(seqs) and len(seqs) == len(moves)


def test_estop_clears_queue_and_latches(sim, fast_settings):
    start = sim.snapshot().joints
    sim.enqueue(move_to(start, (D(-150), D(-120)), fast_settings))
    time.sleep(0.1)
    sim.estop()
    snap = sim.snapshot()
    assert snap.estopped and snap.pending == 0 and snap.in_flight == 0
    q_stop = sim.arm.q[:]
    time.sleep(0.2)
    assert sim.arm.q == pytest.approx(q_stop)            # the arm really halted
    assert sim.arm.latched
    with pytest.raises(LinkError):
        sim.enqueue([((0.0, 1.0), 0.5)])
    sim.reset_estop()
    assert wait_for(lambda: not sim.arm.latched)
    sim.enqueue([((0.0, D(80)), D(30))])
    assert wait_for(lambda: sim.snapshot().job_done == 1)


def test_pause_and_resume():
    s = Settings(sim_time_scale=1.0)          # real time, so the pause lands mid-move
    t = SimTransport(s)
    t.connect()
    try:
        assert wait_for(lambda: t.snapshot().joints is not None)
        moves = move_to(t.snapshot().joints, (D(90), D(30)), s)
        t.enqueue(moves)
        time.sleep(0.2)
        t.pause()
        time.sleep(0.5)                       # whatever was in flight finishes
        done_paused = t.snapshot().job_done
        time.sleep(0.3)
        assert t.snapshot().job_done == done_paused < len(moves)
        assert t.snapshot().in_flight == 0
        t.resume()
        assert wait_for(lambda: t.snapshot().job_done == len(moves), 10)
    finally:
        t.disconnect()


def test_missing_acks_fault_and_do_not_resume(sim, fast_settings):
    sim.arm.ignore_moves = True
    start = sim.snapshot().joints
    sim.enqueue(move_to(start, (D(30), D(30)), fast_settings))
    assert wait_for(lambda: sim.snapshot().state is LinkState.FAULT, 3)
    snap = sim.snapshot()
    assert "no ack" in snap.fault and snap.pending == 0
    assert sim.arm.latched                              # STOP was sent
    sim.arm.ignore_moves = False
    time.sleep(0.3)
    assert sim.snapshot().state is LinkState.FAULT      # stays faulted
    sim.clear_fault()
    assert sim.snapshot().state is LinkState.CONNECTED
    assert sim.snapshot().pending == 0                  # old job is gone


def test_silent_link_faults(sim):
    sim.arm.silent = True
    assert wait_for(lambda: sim.snapshot().state is LinkState.FAULT, 3)
    assert "no data" in sim.snapshot().fault


def test_firmware_refusal_faults(sim):
    sim.enqueue([((D(0), D(175)), D(30))])              # past the sim's theta2 limit
    assert wait_for(lambda: sim.snapshot().state is LinkState.FAULT, 3)
    assert "refused" in sim.snapshot().fault


def test_homing_required_when_enabled():
    s = Settings(sim_time_scale=20.0, has_homing=True, ack_timeout_s=0.5)
    t = SimTransport(s)
    t.connect()
    try:
        assert wait_for(lambda: t.snapshot().state is LinkState.CONNECTED)
        assert not t.snapshot().homed
        t.home()
        assert wait_for(lambda: t.snapshot().homed, 5)
    finally:
        t.disconnect()


def test_connect_to_missing_serial_port_faults():
    from transport import SerialTransport
    t = SerialTransport("COM_DOES_NOT_EXIST", Settings())
    t.connect()
    assert wait_for(lambda: t.snapshot().state is LinkState.FAULT, 3)
    assert "could not open" in t.snapshot().fault


def test_reconnect_after_disconnect(fast_settings):
    t = SimTransport(fast_settings)
    for _ in range(2):
        t.connect()
        assert wait_for(lambda: t.snapshot().state is LinkState.CONNECTED)
        t.disconnect()
        assert t.snapshot().state is LinkState.DISCONNECTED


# ---- planner -------------------------------------------------------------

def test_resample_spacing():
    pts = [(0, 0), (10, 0), (10, 10), (0, 10)]
    r = resample(pts, 1.0)
    gaps = [math.dist(a, b) for a, b in zip(r, r[1:])]
    assert all(abs(g - 1.0) < 1e-9 for g in gaps[:-1])
    assert gaps[-1] <= 1.0 + 1e-9
    assert r[0] == (0, 0) and r[-1] == (0, 10)


def test_plan_speeds_ramps_and_respects_limits():
    vmax, amax = D(90), D(360)
    start = (0.0, 0.0)
    moves = plan_speeds(start, joint_line(start, (D(120), 0.0)), vmax, amax)
    speeds = [v for _, v in moves]
    assert max(speeds) <= vmax + 1e-12
    assert speeds[0] < vmax / 2 and speeds[-1] < vmax / 2     # ramps up and down
    assert max(speeds) == pytest.approx(vmax)
    # speed change between consecutive segments is bounded by accel
    for (q0, v0), (q1, v1) in zip(moves, moves[1:]):
        d = abs(q1[0] - q0[0])
        assert abs(v1 ** 2 - v0 ** 2) <= 2 * amax * d * 2 + 1e-9


def test_plan_slows_for_reversal():
    start = (0.0, 0.0)
    targets = joint_line(start, (D(40), 0)) + joint_line((D(40), 0), (0.0, 0.0))
    moves = plan_speeds(start, targets, D(90), D(10000))
    turn = len(joint_line(start, (D(40), 0))) - 1
    assert moves[turn][1] < D(50)


def test_plan_path_refuses_unreachable():
    s = Settings()
    plan = plan_path([(0, 0), (500, 0)], s.home_joints(), s)
    assert not plan.ok and plan.moves == []


def test_plan_path_circle_eta():
    s = Settings()
    pts = [(150 + 60 * math.cos(t), 60 * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 200)]
    plan = plan_path(pts, s.home_joints(), s)
    assert plan.ok, plan.problems
    assert plan.eta_s == pytest.approx(estimate_time(s.home_joints(), plan.moves))
    q_end = plan.moves[-1][0]
    assert math.dist(fk(q_end, s.geometry()), plan.points[-1]) < 1e-6


# ---- vectorized mask matches scalar IK -----------------------------------

@pytest.mark.parametrize("t1", [(-180, 180), (0, 90), (90, 400)])
def test_reachable_count_matches_scalar(t1):
    s = Settings(theta1_continuous=False, theta1_min_deg=t1[0], theta1_max_deg=t1[1], l1_mm=200, l2_mm=120)
    g, table = s.geometry(), s.table()
    rng = np.random.default_rng(1)
    xs, ys = rng.uniform(-320, 320, 3000), rng.uniform(-320, 320, 3000)
    vec = reachable_count(xs, ys, g, table)
    for x, y, c in zip(xs, ys, vec):
        n = len(ik_solutions(x, y, g)) if table.contains(x, y) else 0
        assert n == c, (x, y)
