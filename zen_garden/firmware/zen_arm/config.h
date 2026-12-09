// config.h: every hardware number for the zen garden arm firmware.
//
// Hardware (team spec "Robotic Zen Garden: Hardware and Software Integration"):
//   ESP32-S3 Super Mini; two NEMA 17 on DRV8825 drivers at 1/16 step (M0, M1 = GND, M2 = 3V3;
//   RESET, SLEEP = 3V3; ENABLE = GND, so the motors always hold); a belt-driven two-link arm,
//   links nominally 6 in; 5 V addressable RGBW LED strip (NeoPixel, NEO_GRBW + NEO_KHZ800); 16×2 I2C LCD (PCF8574 backpack, 0x27); INMP441 I2S microphone (L/R = GND).
//   12 V to the drivers, a buck to 5 V for the ESP32, LEDs and LCD, one common ground.
//
// The GPIO assignments below were tested together on the real hardware: keep them.
//
// Values marked PLACEHOLDER are guesses. Measure the hardware and fix them before
// powering the motors. Keep THETA2 limits and the poses equal to the GUI's Settings tab
// (config.json).
//
// Arduino IDE: board "ESP32S3 Dev Module", USB CDC On Boot: Enabled.
#pragma once

// ---------------------------------------------------------------- elbow drive
// 0 = servo (old MG90S design), 1 = stepper on the base through belts (B = θ1 + θ2),
// 2 = stepper driving the elbow joint directly (B = θ2).
// The belt arm in the CAD has both motors in the base, so turning link 1 also carries the
// elbow belt round: motor 2 must follow θ1 + θ2. PLACEHOLDER: check on the real arm by turning
// motor 1 alone: if link 2 keeps its direction in space, it's 1; if it swings with link 1, it's 2.
#ifndef ELBOW_DRIVE                 // (can also be set from the compiler command line)
#define ELBOW_DRIVE         1
#endif

// ---------------------------------------------------------------- pins (tested, do not change)
#define PIN_STEP_A          4    // motor 1 (base, θ1) STEP
#define PIN_DIR_A           5    // motor 1 DIR
#define PIN_STEP_B          6    // motor 2 (elbow) STEP
#define PIN_DIR_B           7    // motor 2 DIR
#define PIN_LED             8    // RGBW LED strip data (through 470 Ω)
#define PIN_LCD_SDA         9    // LCD I2C data
#define PIN_LCD_SCL        10    // LCD I2C clock
#define PIN_MIC_SD         11    // INMP441 SD (data, mic -> S3)
#define PIN_MIC_SCK        12    // INMP441 SCK (bit clock)
#define PIN_MIC_WS         13    // INMP441 WS (word select)
#define PIN_ENABLE         -1    // driver EN is tied to GND (always on; STOP halts STEP pulses but the
                                 //   motors keep holding). A GPIO here = EN, active LOW.
#define PIN_HOME_SWITCH    -1    // -1 = no θ1 home switch (manual calibration instead)
#define PIN_SERVO          -1    // ELBOW_DRIVE 0 only

// ---------------------------------------------------------------- motors
#define STEPS_PER_REV       200     // 1.8° NEMA 17
#define MICROSTEPS          16      // DRV8825: M0, M1 low, M2 high = 1/16 -> 3200 steps/rev
#define BELT_RATIO_A        1.0     // PLACEHOLDER: link 1 pulley teeth / motor 1 pulley teeth
#define BELT_RATIO_B        1.0     // PLACEHOLDER: elbow pulley teeth / motor 2 pulley teeth (whole chain)
#define DIR_INVERT_A        0       // 1 if a +θ1 command turns link 1 clockwise seen from above
#define DIR_INVERT_B        0       // 1 if a +θ2 command closes the elbow the wrong way

// Speed of the faster motor, in motor shaft RPM (team spec: 5–15 RPM for now).
// Below 5 RPM the motors are noisy, so nothing moves slower than that except to stop.
// 15 RPM = 800 steps/s = a STEP every 1250 µs; do not raise it until the assembled arm is tested.
#define MOTOR_MIN_RPM        5.0
#define MOTOR_DEFAULT_RPM   10.0
#define MOTOR_MAX_RPM       15.0
#define MOTOR_ACCEL_RPM_S   10.0    // PLACEHOLDER: ramp rate (5 -> 15 RPM in 1 s)

#define STEP_ISR_PERIOD_US  25      // 40 kHz step ISR; a STEP pulse is high for one tick (25 µs)
#define STEPS_PER_MOTOR_REV (STEPS_PER_REV * MICROSTEPS)
#define MAX_STEP_RATE       (MOTOR_MAX_RPM * STEPS_PER_MOTOR_REV / 60.0)   // steps/s, hard cap in the ISR too
#define STEPS_PER_DEG_A (STEPS_PER_MOTOR_REV * BELT_RATIO_A / 360.0)
#define STEPS_PER_DEG_B (STEPS_PER_MOTOR_REV * BELT_RATIO_B / 360.0)

// ---------------------------------------------------------------- elbow servo (ELBOW_DRIVE 0 only)
#define SERVO_RANGE_DEG     180.0
#define SERVO_DEG_AT_ZERO   0.0
#define SERVO_SIGN          1.0
#define SERVO_MIN_US        500.0
#define SERVO_MAX_US        2400.0

// ---------------------------------------------------------------- limits, calibration, poses (degrees)
#define THETA2_MIN_DEG        0.0   // 0 = arm straight
#define THETA2_MAX_DEG      175.0   // PLACEHOLDER: folded as far as link 2 clears link 1

// The arm's position is unknown at power-up. Until it's calibrated, only JOG moves are allowed:
// jog the arm to the calibration pose (from the web page, or JOG in the Serial Monitor), then
// send CAL. The pose: both links in one straight line, pointing at the 0° mark (+x).
#ifndef REQUIRE_CALIBRATION         // (the PC tests build with 0: position assumed known)
#define REQUIRE_CALIBRATION   1
#endif
#define CAL_THETA1_DEG        0.0
#define CAL_THETA2_DEG        0.0
#define JOG_MAX_DEG          90.0   // largest single jog

#define HOME_THETA1_DEG       0.0   // pose after HOME (and the assumed power-up pose if
#define HOME_THETA2_DEG      90.0   //   REQUIRE_CALIBRATION is 0) (GUI: Home θ1 / Home θ2)
#define HOME_SWITCH_THETA1_DEG 0.0  // θ1 at the moment the home switch triggers (switch builds only)
#define HOMING_SPEED_DEG_S   36.0   // jogs and homing: 6 RPM at 1:1 belts (keep above MOTOR_MIN_RPM)
#define HOME_SEARCH_MAX_DEG 400.0

// ---------------------------------------------------------------- serial link
#define SERIAL_BAUD     115200
#define QUEUE_SIZE      16          // MOVEJ segments buffered (protocol: at least 8)
#define TELEMETRY_HZ    50
#define CMD_LINE_MAX    96          // longest accepted command line

// ---------------------------------------------------------------- web control (WiFi builds)
// Used only when wifi_secrets.h exists. The page sends high-level commands; this firmware does
// the IK, motion planning and checks.
#define LINK1_MM           152.4    // 6 in, nominal (spec). Must match the GUI's Settings.
#define LINK2_MM           152.4
#define PATTERN_R_MM       136.0    // PLACEHOLDER: pattern radius 1.0 in mm
#define WORKSPACE_R_MM     140.0    // PLACEHOLDER: no target (pattern, custom path, manual move) beyond this
                                    //   radius. Set it to the sand radius minus the ball radius and a margin.
#define SMOOTH_PITCH_MM      7.0    // spacing of the sand-smoothing spiral (ball is 10 mm)
#define WEB_LINK_TIMEOUT_MS 5000    // no request from the page for this long = connection lost
#define WEB_DRAW_WHEN_OFFLINE 0     // 0: a lost connection pauses drawings too; 1: drawings carry on
                                    //   (manual moves and jogs always stop)

// RGBW LED strip around the inside edge of the sand (32 bits per LED, G R B W).
#define LED_COUNT          300      // PLACEHOLDER: upper estimate, real count unknown
#define LED_MAX_LEVEL     (25.0 / 255.0)   // brightness cap (strip.setBrightness(25), ~10%): the page can't exceed it
#define LED_ANGLE0_DEG       0.0    // angle of LED 0, counterclockwise from +x seen from above (PLACEHOLDER)
#define LED_CCW              1      // 1 if LED numbers go counterclockwise seen from above, 0 if clockwise

// LCD: 16×2 HD44780 behind a PCF8574 I2C backpack (the LiquidCrystal_I2C wiring).
#define LCD_ADDR          0x27
#define LCD_UPDATE_MS      250

// Microphone: 0 = none, 1 = analog module on an ADC1 pin, 2 = I2S (INMP441).
// 16 kHz, 32-bit, mono left. RMS of 512 samples after removing the DC offset, then
// level = 0.7 * level + 0.3 * rms. Units: relative (24-bit sample counts), not dB.
#define MIC_TYPE             2
#define PIN_MIC_ADC          1      // MIC_TYPE 1 only
#define MIC_SAMPLES        512
#define MIC_RMS_QUIET      200.0    // PLACEHOLDER: smoothed RMS of a quiet room, motors still (reads as 0)
#define MIC_RMS_LOUD     20000.0    // PLACEHOLDER: RMS that reads as 1 (full)
#define MIC_RMS_MOTORS    1500.0    // PLACEHOLDER: RMS of the motors alone while they move; the quiet
                                    //   floor rises to this while moving, so the arm doesn't hear itself
