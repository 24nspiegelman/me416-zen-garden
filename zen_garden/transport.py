"""Link to the arm: the protocol in protocol.md, run on a worker thread.

Layers
------
* `Channel`: moves text lines. `SerialChannel` (pyserial) or `SimChannel` (in-process).
* `FakeArm`: a simulated firmware that implements protocol.md. `SimChannel` wraps it.
* `Transport`: everything above the bytes. It handles the handshake, the move queue with
  flow control, ack/link timeouts, E-STOP, telemetry and the event log. It never blocks
  the caller: I/O runs on its own thread.
* `SerialTransport` / `SimTransport`: a Transport wired to one channel or the other.

No Qt in this module. The GUI calls the public methods and polls `events` and
`snapshot()` from a timer, which keeps it free of cross-thread Qt issues.

Units: the public API uses radians, and the wire uses degrees (see config.py helpers).
"""

from __future__ import annotations

import queue
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from enum import Enum
from typing import Optional, Sequence

from config import Settings, deg_to_rad, rad_to_deg

PROTOCOL_VERSION = 1
READY_TIMEOUT_S = 4.0

Joints = tuple[float, float]


# ==========================================================================
# Channels
# ==========================================================================

class LinkError(Exception):
    pass


class Channel:
    def open(self) -> None: ...
    def close(self) -> None: ...
    def write_line(self, line: str) -> None: ...
    def read_line(self, timeout: float) -> Optional[str]: ...


MAX_LINE_BYTES = 256      # longer means a wrong baud rate or garbage; drop it


def open_serial(port: str, baud: int):
    """Open a COM port, or any pyserial URL (e.g. socket://192.168.4.1:3333 for a
    WiFi-to-serial bridge). Non-blocking reads; writes give up after 0.5 s."""
    import serial  # pyserial
    return serial.serial_for_url(port, baudrate=baud, timeout=0, write_timeout=0.5)


class SerialChannel(Channel):
    def __init__(self, port: str, baud: int, opener=None):
        self.port, self.baud = port, baud
        self._opener = opener or open_serial
        self._ser = None
        self._buf = bytearray()

    def open(self) -> None:
        try:
            self._ser = self._opener(self.port, self.baud)
        except Exception as e:  # noqa: BLE001 - surface any open failure
            raise LinkError(f"could not open {self.port}: {e}") from e
        self._buf.clear()

    def close(self) -> None:
        if self._ser is not None:
            try:
                self._ser.close()
            finally:
                self._ser = None

    def write_line(self, line: str) -> None:
        if self._ser is None:
            raise LinkError("port is closed")
        try:
            self._ser.write((line + "\n").encode("ascii"))
        except Exception as e:  # noqa: BLE001
            raise LinkError(f"write failed: {e}") from e

    def read_line(self, timeout: float) -> Optional[str]:
        if self._ser is None:
            raise LinkError("port is closed")
        deadline = time.monotonic() + timeout
        while True:
            nl = self._buf.find(b"\n")
            if nl >= 0:
                raw = bytes(self._buf[:nl])
                del self._buf[:nl + 1]
                text = raw.decode("ascii", errors="replace").strip()
                if text:
                    return text
                continue
            if len(self._buf) > MAX_LINE_BYTES:
                self._buf.clear()          # no newline in sight: wrong baud or boot noise
            try:
                chunk = self._ser.read(self._ser.in_waiting or 1)
            except Exception as e:  # noqa: BLE001
                raise LinkError(f"read failed: {e}") from e
            if chunk:
                self._buf.extend(chunk)
                continue
            if time.monotonic() >= deadline:
                return None
            time.sleep(0.002)


def list_serial_ports() -> list[tuple[str, str]]:
    """(device, description) for every serial port pyserial can see."""
    try:
        from serial.tools import list_ports
    except ImportError:
        return []
    return [(p.device, p.description or p.device) for p in sorted(list_ports.comports())]


# ==========================================================================
# Simulated firmware
# ==========================================================================

class FakeArm:
    """Simulated arm firmware that speaks protocol.md (degrees, like real firmware).

    Fault injection for tests: `ignore_moves` (MOVEJ lines are swallowed with no
    reply, like hung firmware that still sends telemetry), `silent` (no output
    at all, like an unplugged cable)."""

    TICK_S = 0.005
    HOMING_SPEED = 45.0  # deg/s

    def __init__(self, s: Settings, queue_size: int = 8, telemetry_hz: float = 50.0):
        self.s = s
        self.queue_size = queue_size
        self.telemetry_period = 1.0 / telemetry_hz
        self.time_scale = max(0.01, s.sim_time_scale)
        self.q = [s.home_theta1_deg, s.home_theta2_deg]
        self.homed = not s.has_homing
        self.latched = False
        self.homing = False
        self.moves: deque = deque()          # (seq, t1, t2, speed)
        self.out: "queue.Queue[str]" = queue.Queue()
        self.lock = threading.Lock()
        self.ignore_moves = False
        self.silent = False
        self._thread: Optional[threading.Thread] = None
        self._running = False

    # -- lifecycle --------------------------------------------------------
    def start(self) -> None:
        # Opening the port resets an ESP32, so a reconnect starts from a clean firmware state.
        self.moves.clear()
        self.latched = False
        self.homing = False
        self.homed = not self.s.has_homing
        while not self.out.empty():
            self.out.get_nowait()
        self._running = True
        self._thread = threading.Thread(target=self._loop, name="FakeArm", daemon=True)
        self._thread.start()
        self._emit(f"READY {PROTOCOL_VERSION} {self.queue_size}")

    def stop(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=1.0)

    def _emit(self, line: str) -> None:
        if not self.silent:
            self.out.put(line)

    # -- command handling -------------------------------------------------
    def handle(self, line: str) -> None:
        parts = line.strip().split()
        if not parts:
            return
        cmd = parts[0].upper()
        with self.lock:
            if cmd == "MOVEJ":
                if not self.ignore_moves:
                    self._movej(parts)
            elif cmd == "STOP":
                self.moves.clear()
                self.homing = False
                self.latched = True
                self._emit("STOPPED")
            elif cmd == "CLEAR":
                self.latched = False
                self._emit("OK CLEAR")
            elif cmd == "HOME":
                if self.latched:
                    self._emit("ERR HOME stopped")
                    return
                self.moves.clear()
                self.homing = True
                self._emit("OK HOME")
            elif cmd == "STATUS?":
                state = ("STOPPED" if self.latched else "HOMING" if self.homing
                         else "MOVING" if self.moves else "IDLE")
                self._emit(f"STATUS {self.q[0]:.3f} {self.q[1]:.3f} {int(self.homed)} "
                           f"{self.queue_size - len(self.moves)} {state}")
            else:
                self._emit("ERR ? unknown")

    def _movej(self, parts: list[str]) -> None:
        tag = parts[1] if len(parts) > 1 else "?"
        try:
            seq, t1, t2, spd = int(parts[1]), float(parts[2]), float(parts[3]), float(parts[4])
            if len(parts) != 5 or spd <= 0:
                raise ValueError
        except (ValueError, IndexError):
            self._emit(f"ERR {tag} parse")
            return
        s = self.s
        if self.latched:
            self._emit(f"ERR {seq} stopped")
        elif not self.homed:
            self._emit(f"ERR {seq} not_homed")
        elif not ((s.theta1_continuous or s.theta1_min_deg - 1e-6 <= t1 <= s.theta1_max_deg + 1e-6)
                  and s.theta2_min_deg - 1e-6 <= t2 <= s.theta2_max_deg + 1e-6):
            self._emit(f"ERR {seq} limit")
        elif len(self.moves) >= self.queue_size:
            self._emit(f"ERR {seq} full")
        else:
            self.moves.append((seq, t1, t2, spd))
            self._emit(f"OK {seq}")

    # -- motion -----------------------------------------------------------
    def _loop(self) -> None:
        last = time.monotonic()
        next_tel = last
        while self._running:
            time.sleep(self.TICK_S)
            now = time.monotonic()
            dt = (now - last) * self.time_scale
            last = now
            with self.lock:
                self._step(dt)
                if now >= next_tel:
                    self._emit(f"T {self.q[0]:.3f} {self.q[1]:.3f}")
                    next_tel = now + self.telemetry_period

    def _step(self, dt: float) -> None:
        while dt > 1e-12:
            if self.homing:
                target, speed, seq = (self.s.home_theta1_deg, self.s.home_theta2_deg), self.HOMING_SPEED, None
            elif self.moves:
                seq, t1, t2, speed = self.moves[0]
                target = (t1, t2)
            else:
                return
            d = (target[0] - self.q[0], target[1] - self.q[1])
            dist = max(abs(d[0]), abs(d[1]))
            step = speed * dt
            if step >= dist:
                self.q = [target[0], target[1]]
                dt -= dist / speed if speed > 0 else dt
                if self.homing:
                    self.homing = False
                    self.homed = True
                    self._emit("HOMED")
                else:
                    self.moves.popleft()
                    self._emit(f"DONE {seq}")
            else:
                f = step / dist
                self.q[0] += d[0] * f
                self.q[1] += d[1] * f
                return


class SimChannel(Channel):
    def __init__(self, arm: FakeArm):
        self.arm = arm

    def open(self) -> None:
        self.arm.start()

    def close(self) -> None:
        self.arm.stop()

    def write_line(self, line: str) -> None:
        self.arm.handle(line)

    def read_line(self, timeout: float) -> Optional[str]:
        try:
            return self.arm.out.get(timeout=timeout)
        except queue.Empty:
            return None


# ==========================================================================
# Transport
# ==========================================================================

class LinkState(str, Enum):
    DISCONNECTED = "disconnected"
    CONNECTING = "connecting"
    CONNECTED = "connected"
    FAULT = "fault"


@dataclass
class Event:
    kind: str            # tx, rx, telemetry, error, info
    text: str = ""
    joints: Optional[Joints] = None
    t: float = field(default_factory=time.time)


@dataclass
class Snapshot:
    state: LinkState
    joints: Optional[Joints]
    homed: bool
    estopped: bool
    paused: bool
    pending: int          # moves not yet sent
    in_flight: int        # sent, not DONE
    job_done: int
    job_total: int
    fault: str
    queue_size: int


class Transport:
    """Protocol client. Every public method is safe to call from the GUI thread."""

    POLL_S = 0.01

    def __init__(self, channel: Channel, settings: Settings):
        self.ch = channel
        self.s = settings
        self.events: "queue.Queue[Event]" = queue.Queue()
        self._lock = threading.RLock()
        self._wlock = threading.Lock()
        self._thread: Optional[threading.Thread] = None
        self._running = False
        self._reset_state()

    def _reset_state(self) -> None:
        self.state = LinkState.DISCONNECTED
        self.joints: Optional[Joints] = None
        self.homed = False
        self.estopped = False
        self.paused = False
        self.fault = ""
        self.queue_size = 8
        self._pending: deque = deque()        # (q_rad, speed_rad_s)
        self._unacked: dict[int, float] = {}  # seq -> time sent
        self._in_flight: set[int] = set()
        self._seq = 0
        self._job_done = 0
        self._job_total = 0
        self._last_rx = 0.0

    # ---- public API --------------------------------------------------------
    def connect(self) -> None:
        with self._lock:
            if self._running:
                return
            self._reset_state()
            self.state = LinkState.CONNECTING
            self._running = True
        self._thread = threading.Thread(target=self._run, name="Transport", daemon=True)
        self._thread.start()

    def disconnect(self) -> None:
        with self._lock:
            self._running = False
        if self._thread is not None and self._thread is not threading.current_thread():
            self._thread.join(timeout=2.0)
        self._thread = None
        with self._lock:
            self._pending.clear()
            self.state = LinkState.DISCONNECTED
        self._info("disconnected")

    def estop(self) -> None:
        """Send STOP now, drop everything queued, latch until reset_estop()."""
        with self._lock:
            self._pending.clear()
            self._in_flight.clear()
            self._unacked.clear()
            self.estopped = True
            self.paused = False
            connected = self.state in (LinkState.CONNECTED, LinkState.FAULT)
        if connected:
            self._send("STOP", quiet_fail=True)
        self.events.put(Event("error", "E-STOP pressed: queue cleared, arm stopped"))

    def reset_estop(self) -> None:
        with self._lock:
            self.estopped = False
        self._send("CLEAR", quiet_fail=True)
        self._info("E-STOP reset")

    def clear_fault(self) -> None:
        """Acknowledge a fault. Never resumes the old job; the queue stays empty."""
        with self._lock:
            if self.state is not LinkState.FAULT:
                return
            if self._thread is None or not self._thread.is_alive():
                self.state = LinkState.DISCONNECTED
                self.fault = ""
                self._info("link is closed; connect again")
                return
            self.fault = ""
            self.state = LinkState.CONNECTED
            self._last_rx = time.monotonic()
        self._send("CLEAR", quiet_fail=True)
        self._send("STATUS?", quiet_fail=True)
        self._info("fault cleared")

    def home(self) -> None:
        with self._lock:
            self._pending.clear()
        self._send("HOME")

    def request_status(self) -> None:
        self._send("STATUS?")

    def enqueue(self, moves: Sequence[tuple[Joints, float]], new_job: bool = True) -> int:
        """Queue joint moves [(q_rad, speed_rad_s), ...]. Limits must already be checked;
        this only refuses when the link isn't ready. Returns the number queued."""
        with self._lock:
            if self.state is not LinkState.CONNECTED:
                raise LinkError(f"not connected ({self.state.value})")
            if self.estopped:
                raise LinkError("E-STOP is latched; reset it first")
            if new_job:
                self._pending.clear()
                self._job_done = 0
                self._job_total = 0
            self._pending.extend(moves)
            self._job_total += len(moves)
            self.paused = False
            return len(moves)

    def pause(self) -> None:
        with self._lock:
            self.paused = True

    def resume(self) -> None:
        with self._lock:
            self.paused = False

    def cancel(self) -> None:
        """Stop the current job (not an E-STOP): halt, flush, unlatch straight away."""
        with self._lock:
            self._pending.clear()
            self._in_flight.clear()
            self._unacked.clear()
            self.paused = False
        self._send("STOP", quiet_fail=True)
        self._send("CLEAR", quiet_fail=True)

    def snapshot(self) -> Snapshot:
        with self._lock:
            return Snapshot(self.state, self.joints, self.homed, self.estopped, self.paused,
                            len(self._pending), len(self._in_flight), self._job_done,
                            self._job_total, self.fault, self.queue_size)

    def busy(self) -> bool:
        with self._lock:
            return bool(self._pending or self._in_flight)

    # ---- internals ---------------------------------------------------------
    def _info(self, text: str) -> None:
        self.events.put(Event("info", text))

    def _send(self, line: str, quiet_fail: bool = False) -> bool:
        with self._wlock:
            try:
                self.ch.write_line(line)
            except LinkError as e:
                if not quiet_fail:
                    self._fault(str(e), send_stop=False)
                return False
        self.events.put(Event("tx", line))
        return True

    def _fault(self, reason: str, send_stop: bool = True) -> None:
        with self._lock:
            if self.state is LinkState.FAULT:
                return
            self.state = LinkState.FAULT
            self.fault = reason
            self._pending.clear()
            self._in_flight.clear()
            self._unacked.clear()
        if send_stop:
            self._send("STOP", quiet_fail=True)
        self.events.put(Event("error", f"FAULT: {reason}. Sending stopped; fix it, then Clear fault."))

    def _run(self) -> None:
        try:
            self.ch.open()
        except LinkError as e:
            with self._lock:
                self._running = False
            self._fault(str(e), send_stop=False)
            return
        self._info("port open, waiting for READY")
        self._last_rx = time.monotonic()
        t_open = time.monotonic()
        sent_status = False
        try:
            while True:
                with self._lock:
                    if not self._running:
                        break
                    state = self.state
                line = self.ch.read_line(self.POLL_S)
                now = time.monotonic()
                if line:
                    self._last_rx = now
                    self._handle(line)
                if state is LinkState.CONNECTING:
                    if not sent_status and now - t_open > READY_TIMEOUT_S / 2:
                        self._send("STATUS?", quiet_fail=True)
                        sent_status = True
                    if now - t_open > READY_TIMEOUT_S:
                        self._fault("no READY or STATUS from the arm", send_stop=False)
                    continue
                if state is LinkState.CONNECTED:
                    self._check_timeouts(now)
                    self._feed()
        except LinkError as e:
            self._fault(f"link lost: {e}", send_stop=False)
        finally:
            with self._lock:
                self._running = False
            try:
                self.ch.close()
            except Exception:  # noqa: BLE001
                pass

    def _check_timeouts(self, now: float) -> None:
        to = self.s.ack_timeout_s
        if now - self._last_rx > to:
            self._fault(f"no data from the arm for {to:.1f} s")
            return
        with self._lock:
            late = [sq for sq, ts in self._unacked.items() if now - ts > to]
        if late:
            self._fault(f"no ack for move {late[0]} within {to:.1f} s")

    def _feed(self) -> None:
        while True:
            with self._lock:
                if (self.paused or self.estopped or not self._pending
                        or len(self._in_flight) >= self.queue_size
                        or self.state is not LinkState.CONNECTED):
                    return
                q, speed = self._pending.popleft()
                self._seq += 1
                seq = self._seq
                self._in_flight.add(seq)
                self._unacked[seq] = time.monotonic()
            line = (f"MOVEJ {seq} {rad_to_deg(q[0]):.3f} {rad_to_deg(q[1]):.3f} "
                    f"{max(0.01, rad_to_deg(speed)):.2f}")
            if not self._send(line):
                return

    def _handle(self, line: str) -> None:
        parts = line.split()
        kind = parts[0].upper() if parts else ""
        if kind == "T" and len(parts) == 3:
            try:
                q = (deg_to_rad(float(parts[1])), deg_to_rad(float(parts[2])))
            except ValueError:
                self.events.put(Event("rx", line))
                return
            with self._lock:
                self.joints = q
            self.events.put(Event("telemetry", line, joints=q))
            return
        self.events.put(Event("rx", line))
        try:
            if kind == "READY":
                with self._lock:
                    if len(parts) > 2:
                        self.queue_size = max(1, int(parts[2]))
                    if len(parts) > 1 and int(parts[1]) != PROTOCOL_VERSION:
                        self._info(f"warning: firmware protocol v{parts[1]}, GUI expects v{PROTOCOL_VERSION}")
                    if self.state is LinkState.CONNECTING:
                        self.state = LinkState.CONNECTED
                        self.homed = not self.s.has_homing
                self._send("STATUS?", quiet_fail=True)
            elif kind == "STATUS" and len(parts) >= 6:
                q = (deg_to_rad(float(parts[1])), deg_to_rad(float(parts[2])))
                with self._lock:
                    self.joints = q
                    self.homed = parts[3] == "1" or not self.s.has_homing
                    if self.state is LinkState.CONNECTING:
                        self.state = LinkState.CONNECTED
                        self.queue_size = max(1, int(parts[4]))
            elif kind == "OK":
                if len(parts) > 1 and parts[1].isdigit():
                    with self._lock:
                        self._unacked.pop(int(parts[1]), None)
            elif kind == "DONE" and len(parts) > 1:
                seq = int(parts[1])
                with self._lock:
                    if seq in self._in_flight:
                        self._in_flight.discard(seq)
                        self._unacked.pop(seq, None)
                        self._job_done += 1
            elif kind == "HOMED":
                with self._lock:
                    self.homed = True
            elif kind == "ERR":
                tag = parts[1] if len(parts) > 1 else "?"
                reason = " ".join(parts[2:]) or "error"
                if tag.isdigit():
                    with self._lock:
                        known = int(tag) in self._in_flight
                    if known:  # a MOVEJ was refused by the firmware: never skip it silently
                        self._fault(f"arm refused move {tag}: {reason}")
                        return
                self.events.put(Event("error", f"arm replied {line}"))
        except (ValueError, IndexError):
            self._info(f"could not parse reply: {line!r}")


class SimTransport(Transport):
    """Transport to a simulated arm; the whole GUI works with no hardware."""

    def __init__(self, settings: Settings, **arm_kwargs):
        self.arm = FakeArm(settings, **arm_kwargs)
        super().__init__(SimChannel(self.arm), settings)


class SerialTransport(Transport):
    def __init__(self, port: str, settings: Settings, opener=None):
        super().__init__(SerialChannel(port, settings.serial_baud, opener), settings)
        self.port = port
