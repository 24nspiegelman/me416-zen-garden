"""The whole zen garden machine as simple solids, for the 3D view.

Sizes and positions come from the Onshape export
"Zen_Garden_Stepper_MG90S_Complete parts" (z up, mm, shoulder axis at the origin):
housing (base, shell, rim, LED ring), acrylic tray, sand, steel ball, stepper bracket,
NEMA 17, link 1 carrying the MG90S, horn, link 2, magnet holder, magnet, and the
electronics in the base. Link lengths, table size and ball size come from the
Settings, so the model follows config.json.

Each part hangs on a frame:
  "base"  fixed
  "link1" rotates with θ1 about the shoulder
  "link2" origin at the elbow, rotates with θ1 + θ2
  "ball"  the steel ball, above the magnet, on the tray
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from config import Settings
from gui.mesh3d import Mesh, box, box_c, cylinder, rot_z, sphere, translate, tube

# z levels from the CAD (mm)
Z_BASE = (-5.0, 12.0)
Z_FLOOR_TOP = -2.0
Z_SHELL_TOP = 92.4
Z_RIM = (92.4, 123.4)
Z_LED = (106.9, 116.9)
Z_TRAY = (94.2, 97.38)
SAND_DEPTH = 5.0
Z_LINK1 = (55.0, 61.0)
Z_LINK1_HUB = (55.0, 67.4)
Z_SERVO = (51.5, 74.0)
Z_SERVO_TAB = (69.5, 72.0)
Z_SERVO_BOSS = (74.0, 77.6)
Z_HORN = (77.6, 81.6)
Z_LINK2 = (80.2, 86.2)
Z_HOLDER = (80.5, 93.5)
Z_MAGNET = (90.7, 93.7)
SERVO_SPLINE_OFFSET = 5.4      # MG90S output shaft sits 5.4 mm off the body centre


@dataclass
class Part:
    name: str
    mesh: Mesh
    frame: str                  # base | link1 | link2 | ball
    color: tuple[int, int, int]
    alpha: float = 1.0
    group: str = "arm"          # housing | tray | sand | electronics | arm | led
    solid: bool = True          # closed mesh: back faces can be culled


def build_scene(s: Settings) -> list[Part]:
    L1, L2 = s.l1_mm, s.l2_mm
    sand_r = s.table_size_mm / 2
    tray_r = sand_r + 4.4                     # 152.4 for a 296 mm sand bed
    shell_out = tray_r + 8.1                  # 160.5
    shell_in = shell_out - 3.7
    rim_in, rim_out = sand_r - 1.1, shell_out + 2.6
    led_in, led_out = tray_r + 0.6, tray_r + 3.1
    z_sand_top = Z_TRAY[1] + SAND_DEPTH

    P: list[Part] = []
    add = lambda *a, **k: P.append(Part(*a, **k))

    # ---- housing
    # the base is a tub: a floor plate and a low wall, with the electronics standing inside
    add("base floor", cylinder(shell_out, Z_BASE[0], Z_FLOOR_TOP, n=48, cap_rings=4), "base", (70, 72, 78),
        group="housing")
    add("base wall", tube(shell_in, shell_out, Z_FLOOR_TOP, Z_BASE[1], n=48), "base", (70, 72, 78),
        group="housing")
    add("shell", tube(shell_in, shell_out, Z_BASE[1], Z_SHELL_TOP, n=48, bands=3), "base", (226, 222, 214),
        alpha=0.28, group="housing", solid=False)
    add("rim", tube(rim_in, rim_out, *Z_RIM, n=48), "base", (186, 150, 108), alpha=0.9, group="housing")
    add("led ring", tube(led_in, led_out, *Z_LED, n=48), "base", (90, 200, 255), group="led")

    # ---- tray, sand
    add("acrylic tray", cylinder(tray_r, *Z_TRAY, n=48, cap_rings=3), "base", (200, 228, 240), alpha=0.18,
        group="tray", solid=False)
    add("sand", cylinder(sand_r, Z_TRAY[1], z_sand_top, n=48, cap_rings=3), "base", (233, 214, 170), alpha=0.42,
        group="sand", solid=False)

    # ---- stepper and bracket (bracket: feet plate, four posts, motor plate)
    bracket = Mesh.merge(
        box_c(0, 0, 96, 96, 0, 4),
        *(cylinder(4.5, 4, 54, n=12, cx=cx, cy=cy) for cx in (-40, 40) for cy in (-40, 40)),
        box_c(0, 0, 56, 56, 53, 57),                       # motor plate
        box_c(0, 28, 96, 6, 4, 57), box_c(0, -28, 96, 6, 4, 57))
    add("stepper bracket", bracket, "base", (60, 60, 64), group="arm")
    add("NEMA 17", box_c(0, 0, 42.3, 42.3, 13, 53), "base", (40, 40, 44), group="arm")
    add("NEMA 17 face", box_c(0, 0, 42.3, 42.3, 51, 53), "base", (150, 152, 158), group="arm")
    add("motor boss", cylinder(11, 53, 55, n=24), "base", (170, 172, 178), group="arm")

    # ---- electronics in the base (positions and sizes from the CAD)
    for name, (cx, cy, cz), (sx, sy, sz), col in [
        ("breadboard", (-95, 0, 4.25), (54.6, 165.1, 8.5), (240, 240, 236)),
        ("ESP32 DevKit", (-95, 48.5, 14.5), (28, 52, 4), (30, 40, 70)),
        ("stepper driver", (-95, -60.5, 15.5), (15, 20, 6), (200, 40, 40)),
        ("buck converter 1", (-22, 112, 7), (43, 21, 14), (40, 90, 170)),
        ("buck converter 2", (-22, -112, 7), (43, 21, 14), (40, 90, 170)),
        ("power terminal", (-136, 0, 6), (20, 15, 12), (40, 140, 60)),
        ("LCD1602", (138.2, 0, 42), (20.6, 80, 36), (40, 120, 60)),
        ("mic bracket", (131.6, 76, 27), (19.9, 26.5, 26), (90, 90, 96)),
    ]:
        add(name, box_c(cx, cy, sx, sy, cz - sz / 2, cz + sz / 2), "base", col, group="electronics")

    # ---- link 1 frame: shoulder at the origin, +x toward the elbow
    add("link 1", Mesh.merge(box(-10, L1 + 14, -9, 9, *Z_LINK1),
                             cylinder(11, *Z_LINK1_HUB, n=24)), "link1", (245, 130, 40))
    sx = L1 + SERVO_SPLINE_OFFSET
    add("MG90S", box_c(sx, 0, 22.8, 12.2, *Z_SERVO), "link1", (30, 60, 140))
    add("MG90S tabs", box_c(sx, 0, 32.5, 12.2, *Z_SERVO_TAB), "link1", (30, 60, 140))
    add("MG90S boss", cylinder(5.9, *Z_SERVO_BOSS, n=20, cx=L1, cy=0), "link1", (30, 60, 140))

    # ---- link 2 frame: elbow at the origin, +x toward the magnet
    add("horn", Mesh.merge(box(-9, 9, -3.2, 3.2, *Z_HORN), cylinder(3.5, *Z_HORN, n=16)), "link2",
        (245, 245, 245))
    add("link 2", Mesh.merge(box(-8, L2 + 5, -6, 6, *Z_LINK2), cylinder(8, *Z_LINK2, n=24)), "link2",
        (245, 130, 40))
    add("magnet holder", cylinder(4.4, *Z_HOLDER, n=20, cx=L2), "link2", (245, 130, 40))
    add("magnet", cylinder(3.0, *Z_MAGNET, n=20, cx=L2), "link2", (200, 40, 50))

    # ---- the ball sits on the tray, half buried in the sand
    r = s.ball_diameter_mm / 2
    add("steel ball", sphere(r).transformed(translate(0, 0, Z_TRAY[1] + r)), "ball", (205, 210, 218))
    return P


def frames(q: tuple[float, float], s: Settings) -> dict[str, np.ndarray]:
    """4x4 transforms for each frame at joint angles q (rad)."""
    t1, t2 = q
    ex, ey = s.l1_mm * math.cos(t1), s.l1_mm * math.sin(t1)
    mx, my = ex + s.l2_mm * math.cos(t1 + t2), ey + s.l2_mm * math.sin(t1 + t2)
    return {"base": np.eye(4), "link1": rot_z(t1), "link2": translate(ex, ey, 0) @ rot_z(t1 + t2),
            "ball": translate(mx, my, 0)}


def sand_top_z(s: Settings) -> float:
    return Z_TRAY[1] + SAND_DEPTH


def separators() -> list[tuple[float, set[str]]]:
    """Horizontal planes that split the machine into layers, with the parts that lie
    in each. The renderer draws whatever is on the far side of a plane from the
    camera before the plane, and the plane before whatever is on the camera's side."""
    return [((Z_BASE[0] + Z_FLOOR_TOP) / 2, {"base floor"}),
            (Z_TRAY[1], {"acrylic tray", "sand"})]
