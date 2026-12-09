# Zen garden arm controller (ME416)

Desktop GUI for a two-link SCARA arm under a sand table. The arm moves a magnet, and the magnet
drags a steel ball through the sand to draw patterns. Everything works with **no hardware**
against a simulated arm that speaks the same serial protocol as the real firmware.

## Setup (Windows)

PySide6 needs a short install path on Windows. A deep folder gives
`DLL load failed ... filename or extension is too long`, so keep the virtual env in your home folder:

```powershell
py -3.13 -m venv $HOME\.venvs\zen416
& $HOME\.venvs\zen416\Scripts\python.exe -m pip install -r requirements.txt
```

Optional, for microphone input in Responsive mode: `pip install sounddevice`.

## Run

```powershell
& $HOME\.venvs\zen416\Scripts\python.exe run.py --sim            # simulated arm, no hardware
& $HOME\.venvs\zen416\Scripts\python.exe run.py --port COM5      # the real arm
& $HOME\.venvs\zen416\Scripts\python.exe -m pytest               # all tests (1–3 min)
```

You can also start with plain `run.py`, pick **Simulated arm** or a COM port in the top bar, and press
**Connect**. `--port` also takes pyserial URLs, e.g. `socket://192.168.4.1:3333` for a serial-over-WiFi bridge.

## Using the GUI

**Always available:** **E-STOP** (big red button, or **Space** from anywhere, even inside a text box).
It sends `STOP` at once and clears the queue, and the arm stays latched until you press **Reset E-STOP**.
A lost link, a missing ack, or a move the firmware refuses stops sending and shows a red banner.
Nothing resumes on its own; you press **Clear fault** and start again.

**Top bar:** port, baud, Connect, status light (grey = off, amber = connecting, green = connected,
red = fault), **Home**, **Clear trail** (on screen only), and the homing status.

**Table view:** the table seen from above, with the reachable workspace shaded (the grey disc around
the base is the dead zone the ball can't reach). The arm is drawn live from telemetry, and the ball's
trail is drawn as a groove. Hover to see coordinates and whether the ball can reach that spot.

**3D machine tab** (next to Table, above the table view): the whole machine in 3D, moving live from
telemetry, sim or real arm. Shown: housing, acrylic tray, sand with the ball's groove, stepper and bracket,
link 1 with the MG90S, link 2 and the magnet, and the electronics in the base.
* Left-drag orbits, right-drag pans, wheel zooms, double-click resets. Preset views: 3/4, Top, Side, From below.
* Untick **Housing**, **Sand & tray** or **Electronics** to see the mechanism.
* It's a simplified model (boxes and cylinders) placed and sized from the MG90S CAD export, and it follows
  the link lengths, table size and ball size in Settings.
* Drawn in software (no OpenGL needed). While things move it skips antialiasing to keep up, then draws one
  smooth frame once still.

**Manual tab**
* Joint jog: ± buttons step by the chosen angle (hold to repeat). Or drag a slider, or type a target and press Enter.
* Cartesian jog: type x/y and press Go, click on the table, or use the arrow keys (Shift = 5× step).
* Moves draw a straight groove when they can, and arc around the dead zone when they can't (the panel says which).
* Anything impossible is refused with the reason, and nothing is sent. Fast repeated requests merge into one move.

**Patterns tab**
* Spiral, Rings, Rose, Lissajous, Spirograph, Star, Square spiral, Freehand (drag on the table),
  or Import file (CSV `x,y` in mm, or SVG paths and shapes; centered and scaled to fit).
* Every slider updates a live preview:
  * blue: the drawing,
  * dashed: the travel groove from where the ball is now,
  * orange: points bent onto the workspace edge,
  * red ×: unreachable points.
* The panel shows the groove length, the ETA, and **Ready** or **Can't run** with the reasons.
* **Clip to workspace** bends unreachable parts onto the edge; a stretch through the dead zone becomes an arc around it.
* **Run / Pause / Resume / Stop** in the Job box, with progress and time left.

**Responsive tab**
* The input level (a slider, or the microphone's loudness) is smoothed and mapped to a drawing.
  Calm gives a smooth rose, the middle gives spirograph loops, busy gives a spiky star.
* **Draw this now** runs it. **Keep drawing** starts the next shape whenever one finishes, until
  Stop, E-STOP or a fault.
* **The whole mapping is one function, `level_to_shape()` in `responsive.py`.** Retune it after the
  user interviews. `tests/test_responsive.py` checks that every level still gives a drawing that can run.

**Settings tab:** every value in `config.json`, with units and ranges. **Apply and save** validates,
applies and writes the file.
* Speeds, spacing, timeouts and elbow preference apply while connected.
* Geometry, table, homing and link settings require **Disconnect** first, because they change what
  the arm's angles mean.

**Log:** every line sent (`>`) and received (`<`), with millisecond timestamps. Telemetry is hidden
unless you tick *Show telemetry*, but it is always included when you press **Save log…**.

## Bringing up the real arm

1. Flash the firmware in **`firmware/`** (ESP32, θ1 stepper with continuous rotation, MG90S servo elbow),
   after filling in `firmware/zen_arm/config.h`. See `firmware/README.md` for wiring, flashing and a
   Serial Monitor check. It implements `protocol.md`; if you write your own firmware instead, the
   simulated firmware `FakeArm` in `transport.py` (~150 lines) is a reference. Checklist:
   * `READY 1 <queue_size>` at boot; `T θ1 θ2` telemetry at 50 Hz, always.
   * `MOVEJ seq θ1 θ2 speed` → `OK seq` when queued, `DONE seq` on arrival. Both joints move in a
     straight line in joint space and arrive together.
   * `STOP` halts immediately, empties the queue and latches; `CLEAR` unlatches.
   * **θ1 is cumulative.** Never wrap it, in motion or in telemetry (see protocol.md).
   * Check θ2 limits in firmware too, as a second line of defense.
2. Check it in the Arduino Serial Monitor at 115200: you should see `READY`, then a stream of `T …`.
   Type `STATUS?` and expect a `STATUS …` reply.
3. **Measure the arm and table, and enter them in the Settings tab** (disconnected): link lengths,
   θ2 limits, table size and margin, base offset, home pose. Start with a low max ball speed, e.g. 40 mm/s.
4. Connect with the motors **unpowered** (or the magnet off). Move the arm by hand, if your firmware
   reports measured angles, and check that the arm on screen follows it.
5. Power up. On the Manual tab, jog θ1 +5° and check that the arm turns **counterclockwise seen from
   above**. Jog θ2 the same way. If either turns the wrong way, or the zero is off, fix it in firmware
   so the wire always uses the convention in protocol.md.
6. Press **Space** during a jog and confirm that the arm stops and the banner appears.
7. Click a few points on the table and confirm that the ball lands where you clicked.
8. Run a small Rose at low speed, then raise the speeds in Settings.

## Safety design

* Every move is checked before sending: joint limits, reach, dead zone, table edge (including along
  the way), and no elbow flips. Impossible moves are refused with the reason, never sent partially.
* Motion is planned in joint space with speed ramps (trapezoidal, accel-limited), slows at sharp
  corners, and is capped by the max ball speed in the sand.
* No more moves are in flight than the firmware queue holds. Each move must be acked within the timeout.
* Serial I/O runs on its own thread; the GUI never waits on the arm.

## Hardware assumptions (placeholders unless marked; all in `config.json`)

> **Team spec hardware (current):** ESP32-S3 Super Mini, two NEMA 17 on DRV8825 drivers at 1/16
> step (belt drive, both motors in the base), 6 in links, 5–15 RPM motor limits, LED strip, 16×2
> I2C LCD, INMP441 mic, no home switch (calibrate by jogging after each power-up). The firmware
> and the Still web page are set up for it; see `firmware/README.md` for the pin map and limits.
> The table below and `config.json` still describe the earlier MG90S arm that the desktop GUI
> was built around: update them in the Settings tab before driving the new arm from the GUI.


| Item | Value |
|---|---|
| Design | **MG90S arm (confirmed)**: NEMA 17 at the table centre driving link 1 directly; MG90S servo on link 1 for the elbow; a 3-wire slip ring at the shoulder. (The 2-stepper belt design is still supported in firmware: `ELBOW_DRIVE 1`.) |
| L1, L2 | **70 mm, 70 mm (measured from CAD)**: reach 140 mm |
| Table | **circle, 296 mm sand bed (measured)** on a 12 in acrylic tray, base at center, 5 mm edge margin; **10 mm steel ball** |
| θ1 | **continuous rotation (confirmed)**; θ1 min/max ignored |
| θ2 limits | **0° to 175°**: servo mounted one-sided (0° = straight). Dead zone ~6 mm radius. Check link 2 clears the servo when folded (CAD: ~0.15 mm) |
| Max joint speed / accel | 90 °/s, 360 °/s² |
| Max ball speed in sand | 120 mm/s |
| Controller / link | ESP32 DevKit (the CAD's 28 × 52 mm board; an S3 also works), USB serial 115200 |
| Actuators | **one stepper on a STEP/DIR driver + MG90S servo (confirmed)**; steps/rev, microstepping, servo calibration, pins and direction are placeholders in `firmware/zen_arm/config.h` |
| Homing | none (power-up pose = home: θ1 0°, θ2 90°) |
| Ball under the magnet | no lag or offset modelled |

## Conventions

* Base frame: origin at the shoulder axis, x/y in mm, seen from above.
* θ1 is counterclockwise from +x. θ2 is link 2 relative to link 1 (0 = arm straight).
* Elbow **down** means θ2 ≥ 0; elbow **up** means θ2 ≤ 0.
* UI, `config.json` and the wire use mm and degrees. All code below the UI uses radians.
  Conversion happens only in `config.py`.

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| `DLL load failed ... too long` | venv in a deep folder; use `$HOME\.venvs\zen416` |
| Fault "no READY or STATUS from the arm" | wrong baud rate, wrong port, or firmware not running |
| Fault "no data from the arm for 2.0 s" | telemetry stopped: firmware hung, cable pulled, board reset |
| Fault "arm refused move N: limit" | firmware limits stricter than `config.json`; make them match |
| Fault "could not open COM5 … Access is denied" | another program (Serial Monitor) has the port open |
| Pattern says "Can't run" | the panel lists why; try Clip to workspace, a smaller radius, or Rotation |

## Testing

`pytest` runs 215 tests in 1–3 minutes (the GUI tests run the simulated arm in real time), all
without hardware. `pytest tests/test_kinematics.py tests/test_patterns.py` is the quick subset (~5 s).

| File | Covers |
|---|---|
| `test_kinematics.py` | FK(IK(p)) ≈ p across the workspace for both elbows; unreachable points; joint-limit edges; θ1 wrap |
| `test_manual.py` | straight vs. arc moves; refusals |
| `test_patterns.py` | every pattern reachable with even spacing; clipping; θ1 turns; ball speed cap; CSV/SVG import |
| `test_transport.py` | flow control, E-STOP latch, pause, ack and link timeouts, homing |
| `test_serial.py` | the real serial byte path over a fake port: split lines, boot noise, unplug, wrong baud |
| `test_firmware.py` | **the real firmware core** (`zen_core.cpp`, built for the PC) driven through a pipe by the transport and the GUI: both elbow drives (servo and belt-coupled stepper), protocol, step-rate limits, STOP latch, cumulative θ1, homing with and without a switch, every pattern (needs `pip install ziglang`) |
| `test_responsive.py` | every level maps to a drawing that can run; calm is smooth, busy is angular |
| `test_view3d.py` | 3D view: faces point outward, the model follows the kinematics, depth ordering checked by pixel (floor hides the electronics from below; ball stays on top of the groove), live motion in the GUI |
| `test_gui_*.py` | the real window, offscreen: every pattern, freehand and import previewed and run end to end; manual control; settings; responsive auto mode; homing gate |

Demos (each saves PNGs to `demos\`): `stage1_kinematics.py`, `stage3_manual.py`,
`stage4_patterns.py`, `stage5_features.py`.

## Files

* `kinematics.py`: FK, analytic IK (both elbows), reachability with reasons, `solve_path`.
* `paths.py`: pattern generators, clipping, choosing where loops start, speed planning, `plan_path`,
  and the manual-move planners.
* `importers.py`: CSV and SVG loading, fit to workspace.
* `responsive.py`: `level_to_shape()` (the mapping to retune), smoothing, microphone input.
* `transport.py`: `Transport` (worker thread, flow control, timeouts, E-STOP), `SerialTransport`,
  `SimTransport`, and `FakeArm` (the reference firmware).
* `config.py`: settings, JSON load/save, unit conversion. `config.json`: your values.
* `protocol.md`: the wire protocol.
* `firmware/`: the ESP32 firmware (`zen_arm/`, MG90S design by default, 2-stepper as an option) and its README.
* `gui/`: `main_window.py` plus one file per panel; `view3d.py`, `scene3d.py`, `mesh3d.py` for the 3D view. `run.py`: entry point.
