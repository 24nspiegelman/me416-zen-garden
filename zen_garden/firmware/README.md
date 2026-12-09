# Zen garden arm firmware (ESP32)

Implements `../protocol.md` v1. The default build is the **MG90S design** (Onshape
"Zen_Garden_Stepper_MG90S_Complete parts"):

* **θ1:** a NEMA 17 at the table centre with link 1 straight on its shaft (direct drive), on one
  STEP/DIR driver (A4988, DRV8825, or TMC2209 in STEP/DIR mode). A **3-wire slip ring** at the
  shoulder carries the servo wires, so θ1 turns forever. It is cumulative and never wrapped.
* **θ2:** an **MG90S** micro servo on link 1, mounted **one-sided**: 0° = arm straight, 175° = folded.
* Measured from the CAD: **L1 = L2 = 70.0 mm**, reach 140 mm. Sand bed radius 148 mm, 10 mm steel
  ball, 6 × 3 mm magnet 0.5 mm under the 3.2 mm acrylic tray.

The same firmware also runs the **2 stepper** belt design: set `ELBOW_DRIVE 1` in `config.h`
(motor B on the base, belts through the shoulder, B = θ1 + θ2).

| File | What's in it |
|---|---|
| `zen_arm/config.h` | **Every hardware number**: elbow drive, pins, steps, servo calibration, limits, home pose. Edit this. |
| `zen_arm/zen_core.cpp/.h` | Protocol, 16-segment queue, coordinated joint-space motion, the joint-to-actuator mapping, STOP latch, homing, telemetry. Plain C++, no Arduino calls. |
| `zen_arm/zen_arm.ino` | ESP32 glue: a 40 kHz hardware-timer step ISR, the servo PWM (LEDC, 50 Hz), and serial. |
| `host/host_main.cpp` | Runs the same core on a PC, for the tests (see below). |

## Board

The CAD's board is 28 × 52 mm, which matches a **classic ESP32 DevKit (WROOM)**. An ESP32-S3
DevKitC also works. The default pins were chosen to be valid on both:

| Signal | GPIO | Notes |
|---|---|---|
| Motor A STEP / DIR | 13 / 14 | must be GPIO 0–31 (fast register writes in the ISR) |
| Driver EN | 4 | driven LOW at boot = enabled; holding torque keeps the ball in place |
| MG90S signal | 18 | through the slip ring. Power the servo from a **5 V buck converter**, not the ESP32's 5 V pin |
| Motor B STEP / DIR | 16 / 17 | `ELBOW_DRIVE 1` or `2` only |
| Home switch | none | set `PIN_HOME_SWITCH` to a GPIO (switch to GND) to enable switch homing |

Avoid GPIO 6–11 (the classic ESP32's flash), 34–39 (input only), 19/20 (the S3's USB), and the
strapping pins 0, 2, 12, 15 for outputs. **Common ground** between the ESP32, the stepper driver
and the servo supply.

## What to fill in `config.h` before powering up

1. `STEPS_PER_REV`, `MICROSTEPS` (match the driver's MS pins). `BELT_RATIO_A` stays 1.0, because
   link 1 sits straight on the motor shaft.
2. **Servo calibration:**
   * `SERVO_MIN_US` / `SERVO_MAX_US`: the pulse widths for the servo's 0° and 180° ends.
   * `SERVO_DEG_AT_ZERO`: the servo angle with the arm **straight**. One-sided mounting puts this
     at the servo's 0° end; adjust if the horn didn't land exactly there.
   * `SERVO_SIGN`: −1 if a bigger servo angle bends the elbow the other way.
3. **`THETA2_MAX_DEG`** (175°). The CAD shows only ~0.15 mm between link 2 and the servo body when
   folded. Check it on the real arm, and lower the limit if link 2 rubs. Set the **same θ2 limits in
   the GUI's Settings tab**, or the firmware answers `ERR <seq> limit` and the GUI stops with a fault.
4. `HOME_THETA1_DEG`, `HOME_THETA2_DEG`, matching the GUI's Home θ1/θ2. **The servo jumps to home θ2
   (90°) the moment the board powers up** (a hobby servo can't be eased into position), and with no
   switch, link 1 is assumed to be at home θ1. Put the arm there by hand before switching on.

## Flash it

Arduino IDE: install the "esp32 by Espressif" boards package (core 3.x; built against 3.3.12).
Choose **ESP32 Dev Module** (classic DevKit) or **ESP32S3 Dev Module** (on the S3's native USB port,
set **USB CDC On Boot: Enabled**). Then open `zen_arm/zen_arm.ino` and upload.

```powershell
& "$env:LOCALAPPDATA\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe" compile --fqbn esp32:esp32:esp32 zen_arm
```

## WiFi and the web page (optional)

With a `zen_arm/wifi_secrets.h` (copy `wifi_secrets.example.h`; git ignores it), the board also
joins WiFi (or makes its own network) and answers the Still web page's requests on port 80. USB
and the desktop GUI keep working exactly as before. Without the file, none of this is built.

* **Network:** `WIFI_SSID`/`WIFI_PASSWORD` to join one (it prints `# WIFI <address>` on USB), or
  `WIFI_AP_SSID`/`WIFI_AP_PASSWORD` to make its own (always `192.168.4.1`). Guest networks such
  as BU Guest often block devices from reaching each other; if the page can't connect, use the
  board's own network or a phone hotspot.
* **Endpoints** (`zen_web.cpp`): `POST /api/draw`, `/api/pause`, `/api/smooth`, `/api/home`,
  `/api/move`, `/api/led`, `/api/sound`, `/api/stop`; `GET /api/status`, `/api/mic`. The board
  generates the same 8 patterns as the page, turns each point into joint angles, and feeds the
  core ordinary `MOVEJ` segments. Their replies are kept off USB, so the GUI never sees them.
* **E-STOP wins:** if the GUI latched a STOP, every request that would move the arm gets
  `409` until the GUI clears it. The web side never clears a latch it didn't set.
* **Don't drive it from the GUI and the page at the same time:** each would stop the other's moves.
* **LED ring:** WS2812B data on `PIN_LED` (GPIO 25), `LED_COUNT` LEDs, `LED_ANGLE0_DEG`/`LED_CCW`
  so "Follow ball" lights the right spot. Brightness is capped by `LED_MAX_LEVEL`; power the strip
  from the 5 V buck, not the ESP32.
* **Microphone:** `MIC_TYPE` 1 = analog module on `PIN_MIC_ADC` (an ADC1 pin: ADC2 doesn't work
  with WiFi on), 2 = I2S INMP441 on `PIN_MIC_SCK/WS/SD`. Set `MIC_DB_QUIET`/`MIC_DB_LOUD` so a
  quiet room reads near 0 and talking near 1 (watch the level on the page's Sound tab).
* **Speaker:** not driven yet. `/api/sound` is stored, reported in `/api/status`, and printed on
  USB as `# SOUND …`, ready for whichever output the JBL ends up on.
* **Motion:** segments have no speed ramps (the GUI's planner adds those; this doesn't), and
  pausing stops the motors at once. Keep `WEB_MAX_JOINT_DEG_S` modest if a motor skips steps.
  Pattern corners past the arm's 140 mm reach are drawn along the edge of the reach.

Test it on a PC, against the real core with simulated motors (every pattern at three detail
levels, pause/resume, loop with smoothing, moves, homing, E-STOP, LEDs, mic, sound):

```powershell
& $HOME\.venvs\zen416\Scripts\python.exe -m ziglang c++ -std=c++17 -O2 -Izen_arm zen_arm/zen_core.cpp zen_arm/zen_web.cpp host/web_test.cpp -o ..\build\web_test.exe
..\build\web_test.exe
```

## First power-up

1. **Motor and servo power off.** Open the Serial Monitor at 115200. You should see `READY 1 16`,
   then `T 0.000 90.000` at 50 Hz. `STATUS?` should give `STATUS 0.000 90.000 1 16 IDLE`, and
   `MOTORS?` should give `# MOTORS A 0 SERVO 90.00`.
2. **Servo power on** (stepper still off). The servo jumps to 90°: the elbow should be bent at a
   right angle. Type `MOVEJ 1 0 0 20`. The arm should slowly straighten, and be **exactly straight**
   at the end. If not, adjust `SERVO_DEG_AT_ZERO` (or `SERVO_SIGN` if it bent the other way). Then
   `MOVEJ 2 0 90 20` to go back.
3. **Stepper power on.** `MOVEJ 3 10 90 20` should turn link 1 **counterclockwise seen from above**
   by 10°, with the elbow unchanged. If it turns the wrong way, flip `DIR_INVERT_A`.
4. Turn θ1 a full revolution (`MOVEJ 4 370 90 60`) and check the slip ring passes the servo signal
   the whole way round, with no twitching.
5. `STOP` (expect `STOPPED`), then `MOVEJ 5 0 90 20` (expect `ERR 5 stopped`), then `CLEAR`.
6. Close the Serial Monitor (only one program can hold the port), and follow "Bringing up the real
   arm" in the main README from step 3.

## How it moves

* Each `MOVEJ` segment is a straight line in joint space: θ1 and θ2 start and arrive together, and
  the joint that moves farther goes at `speed`. The next queued segment starts the instant the
  previous one ends. Speed ramps come from the GUI's planner.
* The servo is updated at the loop rate along the same straight line, so it never jumps (except at
  power-up). An MG90S moves about 600°/s, far faster than the planner's joint speed limit.
* No stepper is ever asked for more than `MAX_STEP_RATE` steps/s; a segment that would need more is
  stretched in time.
* Telemetry reports θ1 from the steps actually issued, and θ2 as the servo command (a hobby servo
  can't report its position). `MOTORS?` (a debug line) gives `# MOTORS A <steps> SERVO <deg>`.
* `STOP` freezes motor A where it is and leaves the servo at its last command. It empties the queue
  and latches until `CLEAR`.
* `HOME` without a switch: the elbow moves to its home angle, θ1 turns to the nearest copy of home θ1
  (never unwinding whole turns), and the count is reset to the home angle. With a switch: θ1
  searches positive until it closes (up to `HOME_SEARCH_MAX_DEG`); if the switch isn't found, the
  reply is `ERR HOME no_switch`.

## Testing it on a PC

`host/host_main.cpp` builds the real `zen_core.cpp` as a PC program. Serial is stdin/stdout, and the
stepper(s), the servo and an optional home switch are modelled. The GUI's own `Transport` drives it
through a pipe in `tests/test_firmware.py`, which builds it automatically (needs `pip install ziglang`).
By hand:

```powershell
& $HOME\.venvs\zen416\Scripts\python.exe -m ziglang c++ -std=c++17 -O2 -Izen_arm zen_arm/zen_core.cpp host/host_main.cpp -o ..\build\fw_host.exe
..\build\fw_host.exe           # then type: STATUS?   MOTORS?   MOVEJ 1 10 90 20   STOP   CLEAR
```

Options: `--scale X` (faster than real time), `--elbow servo|coupled|direct`, `--t2-min/--t2-max DEG`,
`--switch-at DEG`, `--dead-switch 1`, `--start-t1 DEG`, `--tick-us N` (a slow main loop).

## What has and hasn't been verified

* **Compiles:** with no warnings for the classic ESP32 (`esp32:esp32:esp32`, servo build, 297 KB)
  and the ESP32-S3 (servo build 326 KB; 2-stepper build 318 KB) on core 3.3.12, and with
  `-Wall -Wextra` on the PC.
* **The logic runs and passes 26 tests through the GUI's transport.**
  * Servo mode:
    * motor A alone turns θ1, and the servo follows θ2 exactly,
    * one-sided limits refuse negative elbow angles,
    * STOP leaves the servo where it was,
    * homing eases the servo through in-between angles,
    * every pattern runs to completion on the 70 mm geometry,
    * the full GUI draws on it.
  * Shared with the 2-stepper mode: the belt coupling, motor B's step rate, the protocol, the STOP
    latch, cumulative θ1, and homing with and without a switch.
* **Not verified:** anything that needs the real board. That covers servo calibration and the
  pulse range, the slip ring, step timing, the motor direction, and the folded-elbow clearance.
  Use "First power-up" above.

## Resolution note

With 200 steps × 16 microsteps on a direct drive, one step is 0.1125° of θ1, about 0.27 mm of ball
travel at the 140 mm reach. That's well under the 10 mm ball. The MG90S's own resolution
(roughly 1 µs of pulse ≈ 0.1°) is similar.
