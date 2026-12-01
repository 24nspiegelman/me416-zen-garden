"""Settings for the zen garden arm, and the one place units are converted.

The JSON file and the UI use mm and degrees, because that is what people measure
and type. Everything below the UI (kinematics, paths, transport) uses mm and
radians. Code crosses that boundary only through the helpers in this module:
`deg_to_rad`, `rad_to_deg`, `Settings.geometry()` and `Settings.table()`.

All hardware numbers live in config.json. The defaults here are PLACEHOLDERS
until the real arm is measured. See README "Hardware assumptions".
"""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, field, fields
from pathlib import Path

from kinematics import ArmGeometry, Elbow, Table

DEFAULT_CONFIG_PATH = Path(__file__).with_name("config.json")


def deg_to_rad(deg: float) -> float:
    return deg * math.pi / 180.0


def rad_to_deg(rad: float) -> float:
    return rad * 180.0 / math.pi


@dataclass
class Settings:
    """User-facing settings. Lengths in mm, angles in degrees, time in seconds."""

    # Arm (placeholders)
    l1_mm: float = 152.4                  # measured: 2-stepper CAD, shoulder to elbow (6 in)
    l2_mm: float = 152.4                  # measured: elbow to the magnet notch (6 in)
    theta1_min_deg: float = -180.0
    theta1_max_deg: float = 180.0
    theta1_continuous: bool = True        # θ1 spins freely (confirmed): theta1_min/max are ignored
    theta2_min_deg: float = -150.0
    theta2_max_deg: float = 150.0
    elbow_preference: str = Elbow.DOWN.value  # "down" (theta2 >= 0) or "up" (theta2 <= 0)

    # Motion limits (placeholders)
    max_joint_speed_deg_s: float = 90.0
    max_joint_accel_deg_s2: float = 360.0
    max_ball_speed_mm_s: float = 120.0    # how fast the ball may be dragged through sand
    path_spacing_mm: float = 2.0          # resample spacing for patterns
    max_joint_step_deg: float = 10.0      # bigger jumps between path points are flagged

    # Table (placeholders). Base offset is the arm base relative to the table center.
    table_shape: str = "circle"           # "circle" or "square"
    table_size_mm: float = 600.0          # diameter or side length
    table_margin_mm: float = 10.0         # keep the ball this far from the wall
    base_offset_x_mm: float = 0.0
    base_offset_y_mm: float = 0.0

    # Link
    serial_baud: int = 115200
    ack_timeout_s: float = 2.0
    has_homing: bool = False              # True once limit switches exist
    home_theta1_deg: float = 0.0          # pose after HOME (and sim power-up pose)
    home_theta2_deg: float = 90.0

    # Simulator / display
    sim_time_scale: float = 1.0           # >1 makes the simulated arm move faster than real time
    ball_diameter_mm: float = 8.0         # width of the trail drawn in the sand

    # Unknown keys from a newer config file are kept so saving doesn't lose them.
    extra: dict = field(default_factory=dict, repr=False)

    # ---- conversion into the radian world -------------------------------
    def geometry(self) -> ArmGeometry:
        return ArmGeometry(
            l1=self.l1_mm,
            l2=self.l2_mm,
            theta1_min=deg_to_rad(self.theta1_min_deg),
            theta1_max=deg_to_rad(self.theta1_max_deg),
            theta2_min=deg_to_rad(self.theta2_min_deg),
            theta2_max=deg_to_rad(self.theta2_max_deg),
            theta1_continuous=self.theta1_continuous,
        )

    def table(self) -> Table:
        # Kinematics works in the arm-base frame, so the table center is
        # at minus the base offset.
        return Table(
            shape=self.table_shape,
            size=self.table_size_mm,
            margin=self.table_margin_mm,
            center_x=-self.base_offset_x_mm,
            center_y=-self.base_offset_y_mm,
        )

    def elbow(self) -> Elbow:
        return Elbow(self.elbow_preference)

    def max_joint_speed(self) -> float:
        return deg_to_rad(self.max_joint_speed_deg_s)

    def max_joint_accel(self) -> float:
        return deg_to_rad(self.max_joint_accel_deg_s2)

    def max_joint_step(self) -> float:
        return deg_to_rad(self.max_joint_step_deg)

    def home_joints(self) -> tuple[float, float]:
        return (deg_to_rad(self.home_theta1_deg), deg_to_rad(self.home_theta2_deg))

    # ---- persistence ----------------------------------------------------
    def validate(self) -> list[str]:
        """Return a list of problems; empty means the settings are usable."""
        errs = []
        if self.l1_mm <= 0 or self.l2_mm <= 0:
            errs.append("Link lengths must be positive.")
        if self.theta1_min_deg >= self.theta1_max_deg:
            errs.append("theta1 min must be below theta1 max.")
        if self.theta2_min_deg >= self.theta2_max_deg:
            errs.append("theta2 min must be below theta2 max.")
        if self.table_shape not in ("circle", "square"):
            errs.append("Table shape must be 'circle' or 'square'.")
        if self.table_size_mm <= 2 * self.table_margin_mm:
            errs.append("Table is smaller than twice its margin.")
        if self.elbow_preference not in (e.value for e in Elbow):
            errs.append("Elbow preference must be 'up' or 'down'.")
        if self.max_joint_speed_deg_s <= 0 or self.max_joint_accel_deg_s2 <= 0:
            errs.append("Max speed and accel must be positive.")
        if self.path_spacing_mm <= 0:
            errs.append("Path spacing must be positive.")
        return errs

    @classmethod
    def load(cls, path: Path | str = DEFAULT_CONFIG_PATH) -> "Settings":
        path = Path(path)
        if not path.exists():
            return cls()
        raw = json.loads(path.read_text(encoding="utf-8"))
        known = {f.name for f in fields(cls)} - {"extra"}
        s = cls(**{k: v for k, v in raw.items() if k in known})
        s.extra = {k: v for k, v in raw.items() if k not in known}
        return s

    def save(self, path: Path | str = DEFAULT_CONFIG_PATH) -> None:
        data = asdict(self)
        extra = data.pop("extra")
        data.update(extra)
        Path(path).write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
