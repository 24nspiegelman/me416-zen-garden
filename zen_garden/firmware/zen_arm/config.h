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
// Pins below work on both a classic ESP32 DevKit (the CAD's 28 × 52 mm board) and an
// ESP32-S3 DevKitC. Avoid GPIO 6–11 (flash on a classic ESP32), 34–39 (input only),
// 19/20 (USB on the S3), and the strapping pins 0, 2, 12, 15 for outputs.
#pragma once

// ---------------------------------------------------------------- elbow drive
// 0 = servo (MG90S design), 1 = stepper on the base through belts (2-stepper design,
// B = θ1 + θ2), 2 = stepper driving the elbow joint directly (B = θ2).
#ifndef ELBOW_DRIVE                 // (can also be set from the compiler command line)
#define ELBOW_DRIVE         0
#endif

// ---------------------------------------------------------------- pins
// STEP/DIR pins must be GPIO 0..31 (the step ISR writes the low GPIO registers).
#define PIN_STEP_A          13   // PLACEHOLDER, motor A (θ1)
#define PIN_DIR_A           14   // PLACEHOLDER
#define PIN_ENABLE          4    // PLACEHOLDER, driver EN (active LOW)
#define PIN_SERVO           18   // PLACEHOLDER, MG90S signal (ELBOW_DRIVE 0)
#define PIN_STEP_B          16   // PLACEHOLDER, motor B (ELBOW_DRIVE 1 or 2)
#define PIN_DIR_B           17   // PLACEHOLDER
#define PIN_HOME_SWITCH    -1    // -1 = no θ1 home switch. Else a GPIO, switch to GND, INPUT_PULLUP.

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
