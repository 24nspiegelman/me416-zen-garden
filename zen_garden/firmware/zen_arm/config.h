// config.h: every hardware number for the zen garden arm firmware.
//
// Default hardware: the MG90S design (Onshape "Zen_Garden_Stepper_MG90S_Complete parts"):
//   θ1: NEMA 17 at the table centre, link 1 straight on its shaft (direct drive),
//       one STEP/DIR driver (A4988 / DRV8825 / TMC2209 in STEP/DIR mode).
//       A 3-wire slip ring at the shoulder carries the servo wires, so θ1 turns
//       forever (cumulative, never wrapped).
//   θ2: MG90S micro servo on link 1, mounted one-sided: 0° = arm straight,
//       175° = folded. L1 = L2 = 70 mm.
//
// The "2 stepper" belt design is still supported: set ELBOW_DRIVE to 1 and fill in
// the motor B section.
//
// Values marked PLACEHOLDER are guesses. Measure the hardware and fix them before
// powering the motors. Keep THETA2 limits and the HOME pose equal to the GUI's
// Settings tab (config.json).
//
// Pins below are for the ESP32-S3 Super Mini (ESP32-S3FH4R2). Its side headers carry 5V, GND, 3V3,
// TX 43, RX 44 and GPIO 1–13; everything here uses those. Avoid GPIO 3 (strapping) and 48 (onboard
// LED, back pad). Arduino IDE: board "ESP32S3 Dev Module", USB CDC On Boot: Enabled.
#pragma once

// ---------------------------------------------------------------- elbow drive
// 0 = servo (MG90S design), 1 = stepper on the base through belts (2-stepper design,
// B = θ1 + θ2), 2 = stepper driving the elbow joint directly (B = θ2).
#ifndef ELBOW_DRIVE                 // (can also be set from the compiler command line)
#define ELBOW_DRIVE         1
#endif

// ---------------------------------------------------------------- pins
// Super Mini wiring sheet (firmware/wiring_supermini.html; 2× DRV8825 at 1/16 step).
// One header: TX, RX, 1–7 (motors). Other header: 5V, GND, 3V3, 13–8 (mic, LED, LCD).
#define PIN_STEP_A          2    // driver A STEP (base arm, θ1)
#define PIN_DIR_A           1    // driver A DIR
#define PIN_ENABLE          6    // EN on both drivers (active LOW), 10 kΩ pull-up to 3V3
#define PIN_SERVO           7    // MG90S signal (ELBOW_DRIVE 0 only; not wired in the 2-stepper build)
#define PIN_STEP_B          5    // driver B STEP (second link)
#define PIN_DIR_B           4    // driver B DIR
#define PIN_HOME_SWITCH    -1    // -1 = no θ1 home switch. Else a GPIO (spare: 7), switch to GND, INPUT_PULLUP.

// ---------------------------------------------------------------- motor A (θ1)
#define STEPS_PER_REV       200     // PLACEHOLDER 1.8° motor
#define MICROSTEPS          16      // PLACEHOLDER, match the driver's MS pins
#define BELT_RATIO_A        1.0     // MG90S design: link 1 sits on the shaft, so 1.0
#define DIR_INVERT_A        0       // 1 if a +θ1 command turns link 1 clockwise seen from above

// ---------------------------------------------------------------- elbow servo (ELBOW_DRIVE 0)
// servo_angle = SERVO_DEG_AT_ZERO + SERVO_SIGN * θ2, kept within 0..SERVO_RANGE_DEG.
// One-sided mount: the servo's 0° end is the arm straight, so θ2 runs 0..175°.
#define SERVO_RANGE_DEG     180.0   // MG90S
#define SERVO_DEG_AT_ZERO   0.0     // servo angle with the arm straight (PLACEHOLDER: calibrate)
#define SERVO_SIGN          1.0     // -1.0 if a bigger servo angle opens the elbow the other way
#define SERVO_MIN_US        500.0   // PLACEHOLDER: MG90S is roughly 500–2400 µs for 0–180°
#define SERVO_MAX_US        2400.0

// ---------------------------------------------------------------- motor B (ELBOW_DRIVE 1 or 2)
#define BELT_RATIO_B        1.0     // joint pulley teeth / motor pulley teeth
#define DIR_INVERT_B        0

#define STEP_ISR_PERIOD_US  25      // 40 kHz ISR -> up to 20 000 steps/s per motor
#define MAX_STEP_RATE       15000.0 // steps/s a motor can actually do (PLACEHOLDER; lower if it stalls)

#define STEPS_PER_DEG_A (STEPS_PER_REV * MICROSTEPS * BELT_RATIO_A / 360.0)
#define STEPS_PER_DEG_B (STEPS_PER_REV * MICROSTEPS * BELT_RATIO_B / 360.0)

// ---------------------------------------------------------------- limits and poses (degrees)
#define THETA2_MIN_DEG        0.0   // one-sided servo: 0 = straight
#define THETA2_MAX_DEG      175.0   // folded; check link 2 clears the servo body (CAD: ~0.15 mm)
#define HOME_THETA1_DEG       0.0   // pose after HOME, and the assumed power-up pose
#define HOME_THETA2_DEG      90.0   //   without a switch (GUI: Home θ1 / Home θ2)
#define HOME_SWITCH_THETA1_DEG 0.0  // θ1 at the moment the home switch triggers (PLACEHOLDER)
#define HOMING_SPEED_DEG_S   30.0
#define HOME_SEARCH_MAX_DEG 400.0   // give up if the switch isn't found within this much rotation

// ---------------------------------------------------------------- link
#define SERIAL_BAUD     115200
#define QUEUE_SIZE      16          // MOVEJ segments buffered (protocol: at least 8)
#define TELEMETRY_HZ    50
#define CMD_LINE_MAX    96          // longest accepted command line

// ---------------------------------------------------------------- web control (WiFi builds)
// Used only when wifi_secrets.h exists. The web page's commands become MOVEJ segments here.
#define LINK1_MM            70.0    // must match the GUI's Settings and the CAD
#define LINK2_MM            70.0
#define PATTERN_R_MM       136.0    // pattern radius 1.0 in mm (the web page's RMM: just inside the 140 mm reach)
#define WEB_MAX_JOINT_DEG_S 90.0    // no segment faster than this (GUI: max joint speed)
#define WEB_TRAVEL_DEG_S    45.0    // moves that don't draw: to a pattern's start, manual moves
#define SMOOTH_PITCH_MM      7.0    // spacing of the sand-smoothing spiral (ball is 10 mm)

// LED ring: WS2812B strip around the inside edge of the sand.
#define PIN_LED             10      // strip data in (use a 330 Ω resistor; -1 = no strip)
#define LED_COUNT           60      // PLACEHOLDER, LEDs on the strip
#define LED_ANGLE0_DEG       0.0    // angle of LED 0, counterclockwise from +x seen from above (PLACEHOLDER)
#define LED_CCW              1      // 1 if LED numbers go counterclockwise seen from above, 0 if clockwise
#define LED_MAX_LEVEL      0.5      // cap on brightness: 60 LEDs at full white draw ~3.6 A

// Microphone: 0 = none, 1 = analog module (MAX4466 / MAX9814) on an ADC1 pin, 2 = I2S (INMP441).
#define MIC_TYPE             2      // INMP441, L/R tied to GND (left channel)
#define PIN_MIC_ADC         10      // analog (MIC_TYPE 1 only): ADC1 only (GPIO 1–10 on the S3), ADC2 stops working with WiFi
#define PIN_MIC_SCK         13      // I2S bit clock
#define PIN_MIC_WS          12      // I2S word select
#define PIN_MIC_SD          11      // I2S data, mic -> S3
#define MIC_DB_QUIET     -55.0      // dB (of full scale) that reads as level 0 (PLACEHOLDER: calibrate)
#define MIC_DB_LOUD      -15.0      // dB that reads as level 1
