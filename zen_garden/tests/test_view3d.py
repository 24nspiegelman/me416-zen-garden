"""3D machine view: geometry, posing, depth ordering, and live motion in the GUI."""
import math
import os
import time

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import numpy as np
import pytest
from PySide6.QtGui import QColor, QImage, QPainter
from PySide6.QtWidgets import QApplication

from config import Settings
from gui.mesh3d import Camera, box, cylinder, face_normals, sphere, tube
from gui.scene3d import Z_TRAY, build_scene, frames
from gui.view3d import MachineView
from kinematics import fk

MG90S = Settings(l1_mm=70.0, l2_mm=70.0, theta2_min_deg=0.0, theta2_max_deg=175.0,
                 table_size_mm=296.0, table_margin_mm=5.0, ball_diameter_mm=10.0)
W, H = 900, 600


@pytest.fixture(scope="module")
def app():
    return QApplication.instance() or QApplication([])


def centres(mesh):
    return np.array([mesh.verts[list(f)].mean(axis=0) for f in mesh.faces])


# ---- primitives: normals must point out, or back-face culling eats visible faces ----

@pytest.mark.parametrize("mesh", [
    box(-3, 5, -2, 7, 1, 4),
    cylinder(20, 0, 30, n=24),
    cylinder(50, -5, 10, n=24, cap_rings=4, bands=3),
    sphere(6),
], ids=["box", "cylinder", "tiled cylinder", "sphere"])
def test_convex_primitives_face_outward(mesh):
    N = face_normals(mesh.verts, mesh.faces)
    out = centres(mesh) - mesh.verts.mean(axis=0)
    assert (np.einsum("ij,ij->i", N, out) > 0).all()


def test_tube_faces_point_the_right_way():
    m = tube(40, 50, 0, 30, n=24, bands=2)
    N = face_normals(m.verts, m.faces)
    C = centres(m)
    radial = C[:, :2] / np.linalg.norm(C[:, :2], axis=1, keepdims=True)
    r = np.linalg.norm(C[:, :2], axis=1)
    side = np.abs(N[:, 2]) < 0.5
    outer = side & (r > 45)
    inner = side & (r < 45)
    assert (np.einsum("ij,ij->i", N[outer, :2], radial[outer]) > 0.99).all()   # outer wall: out
    assert (np.einsum("ij,ij->i", N[inner, :2], radial[inner]) < -0.99).all()  # inner wall: in
    assert (N[~side & (C[:, 2] > 15), 2] > 0.99).all()                         # top: up
    assert (N[~side & (C[:, 2] < 15), 2] < -0.99).all()                        # bottom: down


# ---- the posed machine matches the kinematics ----------------------------------

@pytest.mark.parametrize("q_deg", [(0, 90), (-30, 60), (137, 5), (725, 170), (-400, 33)])
def test_magnet_ball_and_joints_follow_the_kinematics(app, q_deg):
    v = MachineView(MG90S)
    q = tuple(math.radians(a) for a in q_deg)
    v.set_joints(q, record_trail=False)
    g = MG90S.geometry()
    mx, my = fk(q, g)
    magnet = v.world_point("magnet", (MG90S.l2_mm, 0, 0))
    assert magnet[:2] == pytest.approx((mx, my), abs=1e-9)
    ball = v.world_point("steel ball", (0, 0, 0))
    assert ball[:2] == pytest.approx((mx, my), abs=1e-9)          # the ball rides above the magnet
    assert ball[2] == pytest.approx(0.0)                          # (its mesh already sits on the tray)
    elbow = v.world_point("MG90S boss", (MG90S.l1_mm, 0, 0))
    assert elbow[:2] == pytest.approx((g.l1 * math.cos(q[0]), g.l1 * math.sin(q[0])), abs=1e-9)
    assert v.world_point("link 2", (0, 0, 0))[:2] == pytest.approx(elbow[:2], abs=1e-9)


def test_model_follows_settings():
    s = Settings(l1_mm=120, l2_mm=90, table_size_mm=500, ball_diameter_mm=12)
    parts = {p.name: p for p in build_scene(s)}
    sand = parts["sand"].mesh.verts
    assert np.linalg.norm(sand[:, :2], axis=1).max() == pytest.approx(250, abs=1e-6)
    ball = parts["steel ball"].mesh.verts
    assert ball[:, 2].max() - ball[:, 2].min() == pytest.approx(12, abs=1e-6)
    assert ball[:, 2].min() == pytest.approx(Z_TRAY[1], abs=1e-6)      # resting on the tray
    holder = parts["magnet holder"].mesh.verts
    assert holder[:, 0].mean() == pytest.approx(90, abs=0.5)           # at the end of link 2


# ---- rendering ----------------------------------------------------------------

def render(v):
    img = QImage(W, H, QImage.Format_ARGB32)
    p = QPainter(img)
    v.render(p, W, H)
    p.end()
    return img


def pixel_at(v, img, world):
    C = v.camera.to_camera(np.array([world], float))
    x, y = v.camera.project(C, W, H)[0]
    return QColor(img.pixel(int(round(x)), int(round(y))))


def test_camera_puts_the_target_in_the_middle():
    cam = Camera()
    C = cam.to_camera(np.array([cam.target]))
    assert cam.project(C, W, H)[0] == pytest.approx((W / 2, H / 2), abs=1e-6)


def test_from_below_the_floor_hides_the_electronics(app):
    """The breadboard sits on the base floor. Seen from below, every pixel over it must be
    the floor (dark grey), not the breadboard (near white). This is the depth-ordering
    case that a plain face-depth sort gets wrong."""
    v = MachineView(MG90S)
    v.set_view("From below")
    img = render(v)
    for pt in [(-95, 0, 4), (-95, 60, 4), (-95, -60, 4), (-22, 112, 7)]:
        c = pixel_at(v, img, pt)
        assert max(c.red(), c.green(), c.blue()) < 110, (pt, c.name())


def test_from_above_the_arm_shows_when_the_sand_is_hidden(app):
    v = MachineView(MG90S)
    v.set_joints((math.radians(20), math.radians(90)), record_trail=False)
    v.set_view("Top")
    v.show_table.setChecked(False)
    v.show_housing.setChecked(False)
    img = render(v)
    mid_link2 = v.world_point("link 2", (MG90S.l2_mm / 2, 0, 86.2))
    c = pixel_at(v, img, mid_link2)
    assert c.red() > 180 and 80 < c.green() < 170 and c.blue() < 80, c.name()    # orange link 2
    ball_top = v.world_point("steel ball", (0, 0, Z_TRAY[1] + MG90S.ball_diameter_mm))
    cb = pixel_at(v, img, ball_top)                                    # straight above the magnet,
    assert abs(cb.red() - cb.blue()) < 40 and cb.red() > 150, cb.name()  # the steel ball covers it
    v.show_table.setChecked(True)
    c2 = pixel_at(v, render(v), mid_link2)                             # sand covers link 2 again
    assert c2.name() != c.name()


def test_toggles_hide_their_parts(app):
    v = MachineView(MG90S)
    v.show_housing.setChecked(False)
    v.show_electronics.setChecked(False)
    assert v.visible_groups() == {"arm", "tray", "sand"}        # the LED ring goes with the housing


# ---- live: the GUI drives the 3D view from telemetry ------------------------------

def test_gui_3d_view_follows_a_running_pattern(app):
    from gui.connection_bar import SIM
    from gui.main_window import MainWindow
    from transport import LinkState
    import dataclasses
    w = MainWindow(dataclasses.replace(MG90S, sim_time_scale=4.0))
    w.resize(1300, 850)
    w.show()

    def spin(cond, timeout=30):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            app.processEvents()
            if cond():
                return True
            time.sleep(0.005)
        return False
    try:
        w.connect_arm(SIM, 115200)
        assert spin(lambda: w.transport.snapshot().state is LinkState.CONNECTED
                    and w.transport.snapshot().joints is not None)
        w.view_tabs.setCurrentWidget(w.view3d)
        w.tabs.setCurrentWidget(w.patterns)
        w.patterns.select("Rose")
        spin(lambda: False, 0.3)
        w.run_current()
        assert spin(lambda: w.transport.busy(), 3)
        # while it moves: fast frames, and the GUI's own timer keeps running
        assert spin(lambda: not w.view3d.high_quality and w.view3d.last_frame_ms > 0, 5)
        ticks = []
        w._timer.timeout.connect(lambda: ticks.append(time.monotonic()))
        spin(lambda: False, 1.5)
        assert len(ticks) >= 10                         # >= ~7 Hz while drawing 3D every frame
        assert spin(lambda: not w.transport.busy(), 90)
        assert len(w.view3d.trail) > 200
        # once still, one smooth (antialiased) frame
        assert spin(lambda: w.view3d.high_quality, 3)
        q = w.transport.snapshot().joints
        assert w.view3d.joints == pytest.approx(q)
    finally:
        w.close()


def test_ball_stays_on_top_of_the_groove_with_the_sand_hidden(app):
    v = MachineView(MG90S)
    q = (math.radians(30), math.radians(80))
    v.set_joints((0.0, math.radians(80)), record_trail=False)
    v.set_joints(q)                                   # leaves a groove ending under the ball
    v.set_view("Top")
    v.show_table.setChecked(False)
    ball_top = v.world_point("steel ball", (0, 0, Z_TRAY[1] + MG90S.ball_diameter_mm))
    c = pixel_at(v, render(v), ball_top)
    assert abs(c.red() - c.blue()) < 40 and c.red() > 150, c.name()  # steel, not groove brown


def test_led_ring_hides_with_the_housing(app):
    v = MachineView(MG90S)
    v.show_housing.setChecked(False)
    assert "led" not in v.visible_groups()
