"""Responsive mode: an input level (0 = calm ... 1 = busy) chooses the next drawing.

Calm input -> smooth, flowing curves. Busy input -> sharper, angular shapes.

The whole level-to-shape mapping is `level_to_shape` below. Retune it after the
user interviews by editing that one function; nothing else depends on its insides.
Inputs: a slider in the GUI, or the microphone (optional; needs `sounddevice`).
"""

from __future__ import annotations

import math
import threading
import time
from typing import Optional

from paths import PATTERNS, Workspace


def _lerp(a: float, b: float, f: float) -> float:
    return a + (b - a) * f


def level_to_shape(level: float, ws: Workspace) -> tuple[str, dict]:
    """Map a level in [0, 1] to (pattern name, parameters).

    Bands (edit freely):
      0.00-0.40  calm:    Rose with few, smooth petals (no corners anywhere)
      0.40-0.70  middle:  Spirograph loops, getting tighter
      0.70-1.00  busy:    Star with more, sharper points and more layers

    Within a band the parameters slide smoothly with the level, so small changes
    in input give small changes in the drawing.
    """
    level = min(1.0, max(0.0, level))
    if level < 0.40:
        f = level / 0.40
        return "Rose", {
            "r_in": ws.r_in + 15, "r_out": ws.r_out,
            "petals": round(_lerp(3, 6, f)), "d": 1,
            "sharp": _lerp(1.0, 1.6, f),           # >= 1 keeps the curve smooth; < 1 makes V-shaped cusps
            "rotation": 0,
        }
    if level < 0.70:
        f = (level - 0.40) / 0.30
        return "Spirograph", {
            "R": 96, "r": (60, 40, 36)[min(2, int(f * 3))],   # 5, 12, 8 lobes
            "pen": _lerp(0.55, 1.0, f), "size": ws.r_out, "rotation": 0,
        }
    f = (level - 0.70) / 0.30
    return "Star", {
        "points": round(_lerp(6, 14, f)), "r_out": ws.r_out,
        "inner": _lerp(0.6, 0.3, f),               # deeper notches = spikier
        "layers": round(_lerp(2, 5, f)),
        "twist": _lerp(6, 24, f), "rotation": 0,
    }


def shape_points(level: float, ws: Workspace) -> tuple[str, dict, list, bool]:
    """(name, params, points, clip) for a level, ready for the planner."""
    name, params = level_to_shape(level, ws)
    spec = PATTERNS[name]
    return name, params, spec.generate(ws, params), spec.clip_by_default


class LevelSmoother:
    """Exponential smoothing with a time constant, so the drawing follows the mood
    of the input rather than every clap."""

    def __init__(self, tau_s: float = 2.0):
        self.tau_s = tau_s
        self.value: Optional[float] = None
        self._t: Optional[float] = None

    def update(self, x: float, now: Optional[float] = None) -> float:
        now = time.monotonic() if now is None else now
        x = min(1.0, max(0.0, x))
        if self.value is None or self.tau_s <= 0:
            self.value = x
        else:
            dt = max(0.0, now - self._t) if self._t is not None else 0.0
            a = 1.0 - math.exp(-dt / self.tau_s)
            self.value += a * (x - self.value)
        self._t = now
        return self.value


def db_to_level(db: float, quiet_db: float = -60.0, loud_db: float = -15.0) -> float:
    """Map a loudness in dBFS to 0..1 (quiet room -> 0, loud talking/music -> 1)."""
    return min(1.0, max(0.0, (db - quiet_db) / (loud_db - quiet_db)))


class MicLevel:
    """Microphone loudness -> level, read on an audio thread. Optional: needs the
    `sounddevice` package (pip install sounddevice). `available()` says whether it
    can work; `start()` raises RuntimeError with a reason if it can't."""

    def __init__(self):
        self._stream = None
        self._lock = threading.Lock()
        self._level = 0.0

    @staticmethod
    def available() -> tuple[bool, str]:
        try:
            import sounddevice  # noqa: F401
        except Exception as e:  # noqa: BLE001 - ImportError or a missing PortAudio DLL
            return False, f"microphone needs the 'sounddevice' package ({e.__class__.__name__})"
        return True, ""

    def start(self) -> None:
        ok, why = self.available()
        if not ok:
            raise RuntimeError(why)
        import numpy as np
        import sounddevice as sd

        def cb(indata, frames, t, status):
            rms = float(np.sqrt(np.mean(np.square(indata)))) + 1e-12
            with self._lock:
                self._level = db_to_level(20.0 * math.log10(rms))
        try:
            self._stream = sd.InputStream(channels=1, samplerate=16000, blocksize=1600, callback=cb)
            self._stream.start()
        except Exception as e:  # noqa: BLE001
            self._stream = None
            raise RuntimeError(f"couldn't open the microphone: {e}") from e

    def stop(self) -> None:
        if self._stream is not None:
            try:
                self._stream.stop()
                self._stream.close()
            finally:
                self._stream = None

    def level(self) -> float:
        with self._lock:
            return self._level
