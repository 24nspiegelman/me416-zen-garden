# Zen garden arm firmware (ESP32-S3, "2 stepper" arm)

Implements `../protocol.md` v1 for the **2 stepper** design (Onshape "Arm Mechanism 2 stepper"):

* Two NEMA 17 steppers on the base plate, each on a STEP/DIR driver (A4988, DRV8825, or TMC2209 in STEP/DIR mode).
* **Motor A** → 1:1 belt → link 1 (θ1).
* **Motor B** → 1:1 belt → shoulder shaft → 1:1 belt along link 1 → link 2. Motor B therefore sets
  link 2's **absolute** angle, and the elbow angle is **θ2 = B − A**. The firmware converts between
  them: `A = θ1`, `B = θ1 + θ2` (`ELBOW_COUPLED 1`).
* No wires ride on the arm, so θ1 turns forever. It is cumulative and never wrapped.

Measured from the CAD: L1 = L2 = **152.4 mm** (6 in, shoulder → elbow → magnet notch). The motor
shafts are 35.85 mm either side of the shoulder pivot.

| File | What's in it |
|---|---|
| `zen_arm/config.h` | **Every hardware number**: pins, steps, microstepping, belt ratios, directions, limits, home pose. Edit this. |
| `zen_arm/zen_core.cpp/.h` | Protocol, 16-segment queue, coordinated joint-space motion, belt coupling, STOP latch, homing, telemetry. Plain C++, no Arduino calls. |
| `zen_arm/zen_arm.ino` | ESP32-S3 glue: one 40 kHz hardware-timer ISR stepping both motors, and serial. |
| `host/host_main.cpp` | Runs the same core on a PC, for the tests (see below). |

## Wiring (defaults in `config.h`, all PLACEHOLDERS)

| Signal | GPIO | Notes |
|---|---|---|
| Motor A STEP / DIR | 4 / 5 | link 1 (θ1). Must be GPIO 0–31 (fast register writes in the ISR) |
| Motor B STEP / DIR | 15 / 16 | link 2. Must be GPIO 0–31 |
| EN (both drivers) | 6 | driven LOW at boot = enabled; holding torque keeps the ball in place |
| Home switch | none | set `PIN_HOME_SWITCH` to a GPIO (switch to GND) to enable switch homing |

Motor supply (12–24 V) goes to the drivers' VMOT with a bulk capacitor. **Common ground with the ESP32.**
Set each driver's current limit before connecting its motor, and set the microstep pins to match `MICROSTEPS`.

## What to fill in `config.h` before powering up

1. `STEPS_PER_REV`, `MICROSTEPS`, `BELT_RATIO_A/B` (joint pulley teeth ÷ motor pulley teeth; 1.0 if
   the pulleys match, as the CAD shows).
2. `DIR_INVERT_A/B`: set after the direction check below.
3. **`THETA2_MIN_DEG` / `THETA2_MAX_DEG`**: how far the elbow can fold each way before link 2 hits the
   shoulder pulleys. The placeholder is ±150°. Measure it, and set the **same values in the GUI's
   Settings tab**, otherwise the firmware answers `ERR <seq> limit` and the GUI stops with a fault.
4. `HOME_THETA1_DEG`, `HOME_THETA2_DEG`, matching the GUI's Home θ1/θ2. With no switch, the arm is
   assumed to be in this pose at power-up (default: link 1 along +x, elbow bent 90°), so put it
   there by hand before switching on.

## Flash it

Arduino IDE: install the "esp32 by Espressif" boards package (core 3.x; built against 3.3.12), and
choose **ESP32S3 Dev Module**. If you plug into the S3's native USB port, set **USB CDC On Boot: Enabled**.
Then open `zen_arm/zen_arm.ino` and upload.

```powershell
& "$env:LOCALAPPDATA\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe" compile --fqbn esp32:esp32:esp32s3 zen_arm
```

## First power-up

1. **Motor power off.** Open the Serial Monitor at 115200. You should see `READY 1 16`, then
   `T 0.000 90.000` lines at 50 Hz. `STATUS?` should give `STATUS 0.000 90.000 1 16 IDLE`.
2. Type `MOTORS?`. You should get `# MOTORS A 0 B 800`: motor B already reads 90°, because it
   holds link 2's absolute angle.
3. **Motor power on**, belts on, arm in the home pose. Type `MOVEJ 1 10 90 20` and expect `OK 1`,
   then `DONE 1`. **Both** motors turn 10°, and **link 1 should turn counterclockwise seen from above
   while the elbow angle stays at 90°.** If link 1 turns the wrong way, flip `DIR_INVERT_A`. If the
   elbow bends, motor B turned the wrong way, so flip `DIR_INVERT_B`.
4. `MOVEJ 2 10 60 20`: only motor B turns, and the elbow closes by 30°.
5. `STOP` (expect `STOPPED`), then `MOVEJ 3 0 90 20` (expect `ERR 3 stopped`), then `CLEAR`.
6. Close the Serial Monitor (only one program can hold the port), and follow "Bringing up the real
   arm" in the main README from step 3.

## How it moves

* Each `MOVEJ` segment is a straight line in joint space: θ1 and θ2 start and arrive together, and
  the joint that moves farther goes at `speed`. The next queued segment starts the instant the
  previous one ends. Speed ramps come from the GUI's planner.
* No motor is ever asked for more than `MAX_STEP_RATE` steps/s; a segment that would need more is
  stretched in time. That matters for motor B, which turns by Δθ1 + Δθ2, up to twice the joint speed.
* Telemetry reports θ1 = A and θ2 = B − A, from the step counts the ISR has actually issued.
  `MOTORS?` (a debug line, see protocol.md) reports the raw counts.
* `STOP` freezes both motors where they are, empties the queue and latches until `CLEAR`.
* `HOME` without a switch: the elbow goes to its home angle, then θ1 turns to the nearest copy of
  home θ1 (never unwinding whole turns), and θ1's count is reset to the home angle. Motor B's count
  shifts by the same amount, so θ2 is unchanged. With a switch: θ1 searches positive until the
  switch closes (up to `HOME_SEARCH_MAX_DEG`), sets its angle there, then goes home; if the switch
  isn't found, the reply is `ERR HOME no_switch`.

## Testing it on a PC

`host/host_main.cpp` builds the real `zen_core.cpp` as a PC program. Serial is stdin/stdout, and two
step-rate-limited motors and an optional home switch are modelled. The GUI's own `Transport` drives
it through a pipe in `tests/test_firmware.py`, which builds it automatically (needs `pip install ziglang`).
By hand:

```powershell
& $HOME\.venvs\zen416\Scripts\python.exe -m ziglang c++ -std=c++17 -O2 -Izen_arm zen_arm/zen_core.cpp host/host_main.cpp -o ..\build\fw_host.exe
..\build\fw_host.exe           # then type: STATUS?   MOTORS?   MOVEJ 1 10 90 20   STOP   CLEAR
```

Options: `--scale X` (faster than real time), `--switch-at DEG`, `--dead-switch 1`,
`--start-t1 DEG` (where link 1 really is at power-up), `--tick-us N` (a slow main loop).

## What has and hasn't been verified

* **Compiles:** with no warnings for `esp32:esp32:esp32s3` on core 3.3.12 (318 KB flash, 23 KB RAM),
  and with `-Wall -Wextra` on the PC.
* **The logic runs and passes 22 tests through the GUI's transport:**
  * the handshake, flow control, every error reply, the STOP latch, pause/resume, and the link dying,
  * **the belt coupling:** turning only θ1 turns both motors and keeps the elbow angle; bending
    only the elbow turns only motor B,
  * motor B's step rate is respected even when it must turn twice as far as either joint,
  * θ1 winding past 1,000° without wrapping,
  * homing without a switch, with a switch, and with a dead switch,
  * every pattern run to completion, and the full GUI drawing a rose.
* **The tests catch real bugs:** two bugs put back in on purpose (the final target not applied,
  and the step-rate limit checking motor A only) each made a test fail.
* **Not verified:** anything that needs the real board. That covers the step ISR timing and the GPIO
  register writes, motor directions, belt ratios, USB-serial throughput, and the drivers' DIR setup
  time. Use "First power-up" above.

## Resolution note

With the placeholders (200 steps × 16 microsteps, 1:1 belts), one step is 0.1125° on each joint,
about 0.6 mm of ball travel at the 290 mm rim. That's fine under an 8 mm ball. A 20T → 60T reduction
(`BELT_RATIO 3.0`) would make it 0.2 mm and triple the torque.
