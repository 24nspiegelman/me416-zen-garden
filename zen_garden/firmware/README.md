# Zen garden arm firmware (ESP32-S3)

Implements `../protocol.md` v1 for:

* **θ1**: a stepper on a STEP/DIR driver (A4988, DRV8825, or TMC2209 in STEP/DIR mode), with
  **continuous rotation**. θ1 is cumulative and never wrapped.
* **θ2**: a hobby servo on LEDC PWM, driven the same way as your crane sketches.

| File | What's in it |
|---|---|
| `zen_arm/config.h` | **Every hardware number** (pins, steps, gearing, servo mapping, limits, home pose). Edit this. |
| `zen_arm/zen_core.cpp/.h` | Protocol parsing, 16-segment queue, coordinated joint-space motion, STOP latch, homing, telemetry. Plain C++, no Arduino calls. |
| `zen_arm/zen_arm.ino` | ESP32-S3 glue: a 40 kHz hardware-timer step ISR, the servo PWM, and serial. |

## Wiring (defaults in `config.h`, all PLACEHOLDERS)

| Signal | GPIO | Notes |
|---|---|---|
| STEP | 4 | must be GPIO 0–31 (fast register writes in the ISR) |
| DIR | 5 | must be GPIO 0–31 |
| EN | 6 | driven LOW at boot = driver enabled (holding torque keeps the ball in place) |
| θ2 servo signal | 9 | servo powered from its own 5–6 V supply; **common ground with the ESP32** |
| Home switch | none | set `PIN_HOME_SWITCH` to a GPIO (switch to GND) to enable switch homing |

Set the driver's current limit before connecting the motor, and set its microstep pins to match `MICROSTEPS`.

## What to fill in `config.h` before powering up

1. `STEPS_PER_REV`, `MICROSTEPS`, `THETA1_GEAR_RATIO`. These set `STEPS_PER_DEG`; a wrong value
   makes every θ1 move the wrong size.
2. Servo: `SERVO2_RANGE_DEG` (180 or 300?), `SERVO2_DEG_AT_ZERO` (the servo angle with the arm
   straight), `SERVO2_SIGN`, and the pulse range.
3. **`THETA2_MIN_DEG` / `THETA2_MAX_DEG` must match the GUI's Settings tab.** The default ±150° needs
   a 300° servo centered at 150°. With a 180° servo, use ±90° in both places. If the GUI allows more
   than the firmware, the firmware answers `ERR <seq> limit` and the GUI stops with a fault, which is
   safe but annoying.
4. `HOME_THETA1_DEG`, `HOME_THETA2_DEG`, matching the GUI's Home θ1/θ2. Without a switch, the arm is
   assumed to be in this pose at power-up, so put it there by hand before switching on.

## Flash it

Arduino IDE: install the "esp32 by Espressif" boards package (core 3.x; this was built against
3.3.12), and choose **ESP32S3 Dev Module**. If you plug into the S3's native USB port, set
**USB CDC On Boot: Enabled**. Then open `zen_arm/zen_arm.ino` and upload.

From a terminal:

```powershell
& "$env:LOCALAPPDATA\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe" compile --fqbn esp32:esp32:esp32s3 zen_arm
```

## First power-up (motors unpowered first)

1. Open the Serial Monitor at 115200. You should see `READY 1 16`, then `T 0.000 90.000` lines at 50 Hz.
2. Type `STATUS?` and expect `STATUS 0.000 90.000 1 16 IDLE`.
3. Type `MOVEJ 1 10 90 20`. Expect `OK 1`, then `DONE 1` about half a second later, with telemetry θ1 reaching 10.000.
4. Type `STOP` (expect `STOPPED`), then `MOVEJ 2 0 90 20` (expect `ERR 2 stopped`), then `CLEAR`.
5. Close the Serial Monitor (only one program can hold the port), and follow "Bringing up the real
   arm" in the main README from step 3.

## How it moves

* Each `MOVEJ` segment is a straight line in joint space: θ1 and θ2 start and arrive together, and
  the joint that moves farther goes at `speed`. The next queued segment starts the instant the
  previous one ends, so a pattern's short segments run without stopping. Speed ramps come from the
  GUI's planner.
* θ1 never asks for more than `MAX_STEP_RATE` steps/s; a segment that would is stretched in time.
* Telemetry reports θ1 from the step count the ISR has actually issued, and θ2 as the commanded
  servo angle (a hobby servo gives no feedback).
* `STOP` freezes the step target where the motor is, empties the queue and latches until `CLEAR`.
  The driver stays enabled, so the ball stays put.
* `HOME` without a switch: θ2 goes to its home angle, then θ1 turns to the *nearest* copy of home θ1
  (never unwinding whole turns), and the cumulative count is reset to home θ1. With a switch: θ1
  searches positive until the switch closes (up to `HOME_SEARCH_MAX_DEG`), sets its angle there,
  then goes home. If the switch isn't found, the reply is `ERR HOME no_switch`.

## Testing it on a PC

`host/host_main.cpp` builds the real `zen_core.cpp` as a PC program. Serial is stdin/stdout,
and the hardware is modelled: a stepper limited to `MAX_STEP_RATE`, the servo, and an optional
home switch. The GUI's own `Transport` drives it through a pipe in `tests/test_firmware.py`
(the test builds it automatically; needs `pip install ziglang`). You can also poke it by hand:

```powershell
& $HOME\.venvs\zen416\Scripts\python.exe -m ziglang c++ -std=c++17 -O2 -Izen_arm zen_arm/zen_core.cpp host/host_main.cpp -o ..\build\fw_host.exe
..\build\fw_host.exe           # then type: STATUS?   MOVEJ 1 10 90 20   STOP   CLEAR
```

Options: `--scale X` (faster than real time), `--switch-at DEG` (fit a home switch),
`--dead-switch 1` (a switch that never closes), `--start-t1 DEG` (where θ1 really is at power-up),
`--tick-us N` (a slow main loop).

## What has and hasn't been verified

* **Compiles:** with no warnings for `esp32:esp32:esp32s3` on core 3.3.12 (325 KB flash, 23 KB RAM),
  and with `-Wall -Wextra` on the PC.
* **The logic runs and passes 20 tests through the GUI's transport:**
  * the handshake, flow control with a 16-deep queue, every error reply,
  * the STOP latch, pause/resume, and the link dying,
  * θ1 winding past 1,000° without wrapping,
  * homing without a switch (takes the nearest turn), with a switch, and with a dead switch
    (`ERR HOME no_switch` after a 400° search),
  * every pattern run to completion and landing within one motor step,
  * the full GUI drawing a rose on it.
* **The tests catch real bugs:** with the "final target never applied" bug put back in on purpose,
  the slow-loop test fails (the arm stops 0.6° short); with the fix, it passes.
* **Not verified:** anything that needs the real board. That covers the step ISR timing and the
  GPIO register writes, the LEDC servo pulse and its direction and scaling, USB-serial throughput,
  and the driver's DIR setup time. The PC stand-in models the stepper as ideal apart from its rate
  limit. Use "First power-up" above.

## Resolution note

With the placeholders (200 steps × 16 microsteps, no gearing), one step is 0.1125° of θ1, which is
about 0.6 mm of ball travel at the 290 mm rim. That's fine under an 8 mm ball, but a 3:1 belt
reduction (`THETA1_GEAR_RATIO 3.0`) would make it 0.2 mm and also triple the torque.
