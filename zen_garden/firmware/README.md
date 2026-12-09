# Zen garden arm firmware (ESP32-S3)

Implements `../protocol.md` v1 and the Still web page's `/api`, for the hardware in the team spec
("Robotic Zen Garden: Hardware and Software Integration"):

* **ESP32-S3 Super Mini.**
* **Two NEMA 17 steppers on DRV8825 drivers at 1/16 step:** 3200 steps/rev, 0.1125° per step.
  Both sit in the base and drive the two links through belts. Motor 1 turns link 1 (θ1, continuous,
  cumulative, never wrapped). Motor 2 turns the elbow pulley, so it follows θ1 + θ2 (`ELBOW_DRIVE 1`).
* **Links:** nominally 6 in (152.4 mm) each.
* **Peripherals:** an addressable RGBW LED strip (NeoPixel `NEO_GRBW + NEO_KHZ800`), a 16×2 I2C LCD
  and an INMP441 I2S microphone.
* **Power:** 12 V to the drivers. A buck converter supplies 5 V to the ESP32, the LEDs and the LCD.
  Everything shares one ground.

The firmware can still build the older designs: `ELBOW_DRIVE 0` for the MG90S servo elbow, and
`ELBOW_DRIVE 2` for a stepper driving the elbow directly.

| File | What's in it |
|---|---|
| `zen_arm/config.h` | **Every hardware number**: pins, steps, speeds, limits, calibration, LED, LCD, mic. Edit this. |
| `zen_arm/zen_core.cpp/.h` | Serial protocol, 16-segment queue, coordinated joint-space motion, the joint-to-motor mapping, STOP latch, homing, `JOG`/`CAL` calibration, telemetry. Plain C++. |
| `zen_arm/zen_web.cpp/.h` | The web page's commands. Patterns and custom paths, IK, the RPM speed plan with ramps, link-loss handling, LED frames, LCD text, mic level. Plain C++. |
| `zen_arm/zen_arm.ino` | ESP32 glue: the step ISR, HTTP server, LED (RMT), LCD (I2C), mic (I2S), WiFi. |
| `host/host_main.cpp`, `host/web_test.cpp` | The same code on a PC, for the tests. |

## Wiring (tested together on the hardware: don't change these)

| GPIO | Signal |
|---|---|
| 4 / 5 | Motor 1 (base) STEP / DIR |
| 6 / 7 | Motor 2 (elbow) STEP / DIR |
| 8 | RGBW LED strip data, through a 470 Ω resistor (GRBW, 800 kHz) |
| 9 / 10 | LCD SDA / SCL (PCF8574 backpack at 0x27) |
| 11 / 12 / 13 | Mic SD / SCK / WS (INMP441, L/R to GND = left channel) |

* **DRV8825:** M0 and M1 to GND, M2 to 3.3 V (1/16 step). SLEEP and RESET go to 3.3 V, and
  ENABLE goes to GND, so the drivers are always on and the motors always hold. The software stop
  halts STEP pulses but can't remove that holding current: **fit a switch in the 12 V motor
  supply** for emergencies. (`PIN_ENABLE -1`; wire EN to a GPIO and set it here to get a
  software disable: LOW = enabled.)
* **Level shifting:** the S3's pins are 3.3 V and not 5 V tolerant. A 3.3→5 V shifter on the LED
  data line makes the strip reliable; use a bidirectional I2C shifter if the LCD backpack pulls
  SDA/SCL up to 5 V.
* **No home switch.** The position is unknown at power-up (see "Calibration" below).

## Speeds

* Motor speed is limited to **5–15 RPM** until the assembled arm has been tested:
  `MOTOR_MIN_RPM`, `MOTOR_DEFAULT_RPM` (10) and `MOTOR_MAX_RPM` in `config.h`.
* **15 RPM = 800 steps/s = one step every 1250 µs.** The step ISR enforces this per motor as a
  minimum step interval. A late loop or a jump in a target can't make a motor step faster.
* **The page sets the faster motor's cruise RPM.** `zen_web` plans every drawing in motor steps:
  * It starts and ends at 5 RPM.
  * It ramps at `MOTOR_ACCEL_RPM_S`.
  * It slows for sharp corners, but never below 5 RPM while moving.
  * Both motors run in step, so each segment's two moves begin and end together.
* **Jogs and homing** run at `HOMING_SPEED_DEG_S` (36 °/s = 6 RPM at 1:1 belts).
* **STEP pulses** come from a 40 kHz hardware timer interrupt. They're never generated in `loop()`,
  so WiFi, the LCD and the mic can't disturb step timing. Each STEP pulse is high for 25 µs;
  the DRV8825 needs at least 1.9 µs.

## Calibration (every power-up)

No switch means the arm's position is unknown at boot. With `REQUIRE_CALIBRATION 1`:

1. The firmware reports `homed=0`. It refuses `MOVEJ`, `HOME` and every web command that moves
   the arm (HTTP 409). The LCD shows `NOT CALIBRATED`.
2. Jog the arm until **both links form one straight line pointing at the 0° mark (+x)**. Use the
   page's Studio tab (Base/Elbow ±1°, ±10°), or type `JOG <dθ1> <dθ2>` in the Serial Monitor.
3. Press **Set calibration pose**, or send `CAL`. The joints become θ1 = 0°, θ2 = 0°
   (`CAL_THETA1_DEG`/`CAL_THETA2_DEG`), and everything is allowed.

## What to fill in `config.h` before powering the motors

Values marked PLACEHOLDER are guesses:

* **`BELT_RATIO_A`, `BELT_RATIO_B`:** driven pulley teeth ÷ motor pulley teeth, for each belt chain.
* **`ELBOW_DRIVE`:** turn motor 1 alone. If link 2 keeps its direction in space, the elbow belt is
  coupled (1). If link 2 swings with link 1, the elbow is driven directly (2).
* **`DIR_INVERT_A/B`:** +θ must turn **counterclockwise seen from above**.
* **`THETA2_MAX_DEG`:** how far the elbow folds before link 2 hits link 1.
* **`LINK1_MM`/`LINK2_MM`:** if the measured links differ from 6 in.
* **`WORKSPACE_R_MM`:** the sand radius minus the ball radius and a margin. Nothing (pattern,
  custom path, manual move) is sent beyond it. `PATTERN_R_MM` is the size of a 100% pattern.
* **`LED_COUNT`** (300 is an upper estimate), **`LED_ANGLE0_DEG`** and **`LED_CCW`**, so that
  "Follow ball" lights the right spot.
* **`MIC_RMS_QUIET`, `MIC_RMS_LOUD`, `MIC_RMS_MOTORS`:** watch `mic_rms` in `/api/status` to set
  them. Record it once in a quiet room, once while talking, and once with only the motors running.
  While the motors move, the quiet floor rises to `MIC_RMS_MOTORS`, so the garden doesn't react to
  its own noise.
* **`MOTOR_ACCEL_RPM_S`:** lower it if a motor skips steps when starting.

## Flash it

1. In the Arduino IDE, install the "esp32 by Espressif" boards package (core 3.x or later).
2. Choose **ESP32S3 Dev Module** and set **USB CDC On Boot: Enabled**. The Super Mini's USB-C
   connects to the S3's native USB, and without CDC the Serial Monitor stays silent.
3. Open `zen_arm/zen_arm.ino` and upload. No extra libraries are needed. The firmware sends the
   same RGBW waveform as Adafruit_NeoPixel (`NEO_GRBW + NEO_KHZ800`) through the S3's RMT
   peripheral, and drives the LCD's PCF8574 backpack the way LiquidCrystal_I2C does. Both are built
   in, so they don't need installing and they never block the step timing. Steps come from a hardware
   timer interrupt, the equivalent of the test firmware's `esp_timer`.

```powershell
& "$env:LOCALAPPDATA\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe" compile --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc zen_arm
```

## WiFi and the web page

Create `zen_arm/wifi_secrets.h` by copying `wifi_secrets.example.h` (git ignores it). The board
then joins WiFi, or makes its own network, and answers the Still page on port 80. Without the file
it runs on USB only; the LEDs, LCD and mic still work.

**Network:**
* `WIFI_SSID`/`WIFI_PASSWORD` joins a network. The board prints `# WIFI <address>` on USB and shows
  the address on the LCD.
* `WIFI_AP_SSID`/`WIFI_AP_PASSWORD` makes its own network, always at `192.168.4.1`.
* Guest networks often stop devices from reaching each other. If the page can't connect, use the
  board's own network or a phone hotspot.

**Endpoints** (`zen_web.cpp`):

| Request | What it does |
|---|---|
| `POST /api/draw` | `{pattern, rpm, size_pct, detail, rotation_deg, loop, smooth_after, led}`, or `path_mm` for a custom path |
| `POST /api/path` | `{path_mm:[[x,y],…]}`: up to 1000 points, all inside `WORKSPACE_R_MM` |
| `POST /api/speed` | `{rpm, react}`: re-plans what hasn't been sent yet; `react` = speed follows sound |
| `POST /api/pause` | `{paused}` |
| `POST /api/stop` | Stop now. Unlike the GUI's E-STOP, it doesn't latch. |
| `POST /api/smooth`, `/api/home` | Smooth the sand; go to the home pose |
| `POST /api/move` | `{x_mm, y_mm}`: a manual move |
| `POST /api/jog`, `/api/calibrate` | Calibration (see above) |
| `POST /api/led` | `{mode: off/solid/rainbow/sound/breathe/follow, color, brightness, cycle_s}` |
| `POST /api/sound` | Speaker settings (see below) |
| `GET /api/status`, `/api/mic` | State and readouts |

Bad values get HTTP 400 with the reason. Commands that can't run now (E-stopped, not calibrated,
busy) get 409.

**Behaviour:**
* **Connection loss:** the page polls `/api/status` every second. If nothing arrives for
  `WEB_LINK_TIMEOUT_MS` (5 s), manual moves and jogs stop and drawings pause. Resume from the page.
  `WEB_DRAW_WHEN_OFFLINE 1` lets drawings carry on instead.
* **E-STOP wins:** if the GUI latched a STOP, everything that moves the arm gets 409 until the GUI
  clears it.
* **Don't drive it from the GUI and the page at the same time.**
* **LEDs** (RGBW, 32 bits per LED):
  * `rainbow` is the default, like the team's test firmware. The whole strip turns through the
    colour wheel together, with gamma correction, one turn every `cycle_s` (16 s; the page sets 4–60 s).
  * `solid` shows the page's colour. Pure white goes on the W channel.
  * `sound` goes from calm blue in a quiet room to energetic red when loud, and gets brighter.
  * `off` turns the strip off and leaves everything else running.
  * `breathe` and `follow` (lights the ball's side) are extras.
  * Nothing is ever brighter than `LED_MAX_LEVEL` (25/255, the spec's `setBrightness(25)`). The
    page's brightness is a percentage of that cap.
  * Power the strip from the 5 V buck, not the ESP32.
* **Sound-responsive:** the LEDs follow the mic level averaged over about 1.5 s. With speed
  following sound, drawings run at 5 RPM in a quiet room, rising to 15 RPM in a loud one. The motors
  follow a level averaged over about 4 s, re-planned at most every 2 s, and only for a change of at
  least 1 RPM; the usual ramps apply. While the motors run, their own noise counts as quiet.
* **LCD:** updated every 250 ms, without blocking: one changed character per loop pass.
  * Row 1 shows the state and progress.
  * Row 2 alternates every 4 s between RPM plus mic level, and the IP address (or the last error).
* **Mic:** 16 kHz, 32-bit, mono left. The firmware takes the RMS of each 512 samples after removing
  the DC offset, then smooths it as `level = 0.7·level + 0.3·rms`. Values are relative, not dB.
* **Speaker:** not driven yet. `/api/sound` is stored, reported in `/api/status`, and printed on
  USB as `# SOUND …`.

## First power-up

1. **Motor power (12 V) off.** Open the Serial Monitor at 115200. You should see `READY 1 16`,
   `# NOT CALIBRATED …`, then `T …` lines at 50 Hz. `STATUS?` should reply with `homed` = 0, and
   the LCD should read `NOT CALIBRATED`.
2. **Motor power on.** `JOG 10 0` should turn link 1 **counterclockwise seen from above** by 10°. If
   it turns the wrong way, flip `DIR_INVERT_A`.
3. `JOG 0 10` should bend the elbow by 10° and leave link 1 still. If link 1 moves or the elbow goes
   the wrong way, check `ELBOW_DRIVE`, `DIR_INVERT_B` and `BELT_RATIO_B`.
4. Jog to the calibration pose, then send `CAL`. Expect `CALIBRATED`.
5. `MOVEJ 1 0 90 30` should bend the elbow to a right angle. Then try `STOP`: expect `STOPPED`,
   `MOVEJ 2 0 0 30` should then give `ERR 2 stopped`, then send `CLEAR`.
6. From the page: connect, run a small Rose at 5 RPM, and raise the speed step by step.

## Testing it on a PC

Run both from `firmware/`. The web test covers:
* calibration;
* RPM limits and ramps;
* the 15 RPM cap during every pattern at three detail levels;
* connection loss;
* custom paths;
* stop;
* pause/resume;
* loop with smoothing;
* moves and homing;
* E-STOP;
* RGBW output, the LED modes, rainbow speed and the cap;
* speed and light following sound, gradually;
* mic motor-noise masking;
* the LCD text.

```powershell
& $HOME\.venvs\zen416\Scripts\python.exe -m ziglang c++ -std=c++17 -O2 -Izen_arm zen_arm/zen_core.cpp zen_arm/zen_web.cpp host/web_test.cpp -o ..\build\web_test.exe
..\build\web_test.exe
```

`tests/test_firmware.py` (in `pytest`) builds `zen_core.cpp` with `host/host_main.cpp` and drives it
through the desktop GUI's transport. It builds with `-DREQUIRE_CALIBRATION=0 -DELBOW_DRIVE=0`, the
design those tests describe.

## Resolution

One motor step is 0.1125°. At 1:1 belts on a 152 mm link that's about 0.3 mm at the elbow, well
under the 10 mm ball. Belt reductions make it finer.
