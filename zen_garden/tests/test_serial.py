"""SerialTransport over a fake serial port that wraps the simulated firmware.

This runs the real SerialChannel byte handling: CRLF line endings, lines split
across reads, boot noise, an unplugged cable, and a wrong baud rate.
"""
import time

import pytest
import serial

from config import Settings, deg_to_rad
from paths import move_to
from transport import FakeArm, LinkState, SerialTransport

S = Settings(sim_time_scale=20.0, ack_timeout_s=0.5)


class FakeSerial:
    """Byte-level stand-in for serial.Serial, backed by FakeArm."""

    def __init__(self, arm: FakeArm, chunk: int = 7, boot_noise: bytes = b"", mute: bool = False):
        self.arm, self.chunk, self.mute = arm, chunk, mute
        self.rx = bytearray(boot_noise)
        self.tx = bytearray()
        self.unplugged = False
        self.closed = False
        arm.start()

    def _check(self):
        if self.unplugged:
            raise serial.SerialException("ClearCommError failed (device disconnected)")

    def _pull(self):
        while not self.arm.out.empty():
            line = self.arm.out.get_nowait()
            if not self.mute:
                self.rx += (line + "\r\n").encode("ascii")

    @property
    def in_waiting(self):
        self._check()
        self._pull()
        return len(self.rx)

    def read(self, n=1):
        self._check()
        self._pull()
        n = min(n, self.chunk, len(self.rx))       # deliver in small pieces, splitting lines
        out = bytes(self.rx[:n])
        del self.rx[:n]
        return out

    def write(self, data: bytes):
        self._check()
        self.tx += data
        while b"\n" in self.tx:
            line, _, rest = bytes(self.tx).partition(b"\n")
            self.tx = bytearray(rest)
            self.arm.handle(line.decode("ascii"))
        return len(data)

    def close(self):
        self.closed = True
        self.arm.stop()


def wait_for(cond, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.01)
    return False


def make(**kw):
    ports = []

    def opener(port, baud):
        ports.append(FakeSerial(FakeArm(S), **kw))
        return ports[-1]
    t = SerialTransport("COM_FAKE", S, opener=opener)
    return t, ports


def test_runs_moves_over_bytes_with_split_lines():
    t, ports = make(chunk=5)
    t.connect()
    try:
        assert wait_for(lambda: t.snapshot().state is LinkState.CONNECTED and t.snapshot().joints)
        moves = move_to(t.snapshot().joints, (deg_to_rad(40), deg_to_rad(70)), S)
        t.enqueue(moves)
        assert wait_for(lambda: t.snapshot().job_done == len(moves), 10)
        target = (deg_to_rad(40), deg_to_rad(70))
        assert wait_for(lambda: max(abs(a - b) for a, b in zip(t.snapshot().joints, target)) < 1e-4)
    finally:
        t.disconnect()
    assert ports[0].closed


def test_boot_noise_is_ignored():
    noise = b"\x00\xff\xfe ets Jun  8 2016 00:22:57\r\nrst:0x1 (POWERON),boot:0x8\r\n" + bytes(range(200, 256)) * 6
    t, _ = make(boot_noise=noise)
    t.connect()
    try:
        assert wait_for(lambda: t.snapshot().state is LinkState.CONNECTED)
        t.enqueue([((0.0, deg_to_rad(80)), deg_to_rad(30))])
        assert wait_for(lambda: t.snapshot().job_done == 1)
    finally:
        t.disconnect()


def test_debug_lines_are_logged_not_fatal():
    t, ports = make()
    t.connect()
    try:
        assert wait_for(lambda: t.snapshot().state is LinkState.CONNECTED)
        ports[0].arm.out.put("# motor driver temp 41C")
        assert wait_for(lambda: any(e.kind == "rx" and e.text.startswith("#") for e in list(t.events.queue)))
        assert t.snapshot().state is LinkState.CONNECTED
    finally:
        t.disconnect()


def test_unplugged_cable_faults_and_stays_stopped():
    t, ports = make()
    t.connect()
    try:
        assert wait_for(lambda: t.snapshot().state is LinkState.CONNECTED and t.snapshot().joints)
        t.enqueue(move_to(t.snapshot().joints, (deg_to_rad(-120), deg_to_rad(40)), S))
        assert wait_for(lambda: t.snapshot().job_done > 2)
        ports[0].unplugged = True
        assert wait_for(lambda: t.snapshot().state is LinkState.FAULT, 3)
        snap = t.snapshot()
        assert "link lost" in snap.fault and snap.pending == 0 and snap.in_flight == 0
        t.clear_fault()                                   # thread is gone: must reconnect
        assert t.snapshot().state is LinkState.DISCONNECTED
    finally:
        t.disconnect()
    # reconnecting opens a fresh port and works again
    t.connect()
    try:
        assert wait_for(lambda: t.snapshot().state is LinkState.CONNECTED)
        assert len(ports) == 2
    finally:
        t.disconnect()


def test_wrong_baud_gibberish_never_connects():
    # at the wrong baud rate everything arrives as noise with no line endings
    t, ports = make(mute=True, boot_noise=bytes(range(128, 256)) * 20)
    t.connect()
    try:
        assert wait_for(lambda: t.snapshot().state is LinkState.FAULT, 6)
        assert "no READY" in t.snapshot().fault
    finally:
        t.disconnect()


def test_port_that_wont_open_faults_with_reason():
    def opener(port, baud):
        raise serial.SerialException("could not open port 'COM9': PermissionError(13, 'Access is denied.')")
    t = SerialTransport("COM9", S, opener=opener)
    t.connect()
    assert wait_for(lambda: t.snapshot().state is LinkState.FAULT)
    assert "Access is denied" in t.snapshot().fault
