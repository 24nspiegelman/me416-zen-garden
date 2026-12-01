// config.h: every hardware number for the zen garden arm firmware.
//
// Hardware: the "2 stepper" arm (Onshape "Arm Mechanism 2 stepper"). Two NEMA 17
// steppers on the base plate, each on a STEP/DIR driver (A4988 / DRV8825 / TMC2209 in
// STEP/DIR mode), driving the arm through 1:1 GT2 belts:
//   motor A -> belt -> link 1                                    (θ1)
//   motor B -> belt -> shoulder shaft -> belt along link 1 -> link 2
// so motor B sets link 2's absolute angle, and the elbow angle is θ2 = B − A.
// Nothing on the arm has wires, so θ1 turns forever (cumulative, never wrapped).
//
// Values marked PLACEHOLDER are guesses. Measure the hardware and fix them before
// powering the motors. Keep THETA2 limits and the HOME pose equal to the GUI's
// Settings tab (config.json).
#pragma once

// ---------------------------------------------------------------- pins
// STEP/DIR pins must be GPIO 0..31 (the step ISR writes the low GPIO registers).
#define PIN_STEP_A          4    // PLACEHOLDER, motor A (θ1)
#define PIN_DIR_A           5    // PLACEHOLDER
#define PIN_STEP_B          15   // PLACEHOLDER, motor B (link 2)
#define PIN_DIR_B           16   // PLACEHOLDER
#define PIN_ENABLE          6    // PLACEHOLDER, EN of both drivers (active LOW)
#define PIN_HOME_SWITCH    -1    // -1 = no θ1 home switch. Else a GPIO, switch to GND, INPUT_PULLUP.

// ---------------------------------------------------------------- motors and belts
#define STEPS_PER_REV       200     // PLACEHOLDER 1.8° motors
#define MICROSTEPS          16      // PLACEHOLDER, match the drivers' MS pins
// Belt ratio = joint pulley teeth / motor pulley teeth. The CAD shows identical 16 mm
// pulleys everywhere (GT2 20T), so 1.0. A 20T -> 60T reduction would be 3.0.
#define BELT_RATIO_A        1.0     // motor A -> link 1
#define BELT_RATIO_B        1.0     // motor B -> link 2 (through both belts)
#define DIR_INVERT_A        0       // 1 if a +θ1 command turns link 1 clockwise seen from above
#define DIR_INVERT_B        0       // 1 if +B turns link 2 clockwise seen from above
// 1 = motor B sets link 2's absolute angle (this arm's belt layout): B = θ1 + θ2.
// 0 = motor B drives the elbow joint directly: B = θ2.
#define ELBOW_COUPLED       1

#define STEP_ISR_PERIOD_US  25      // 40 kHz ISR -> up to 20 000 steps/s per motor
#define MAX_STEP_RATE       15000.0 // steps/s a motor can actually do (PLACEHOLDER; lower if it stalls)

#define STEPS_PER_DEG_A (STEPS_PER_REV * MICROSTEPS * BELT_RATIO_A / 360.0)
#define STEPS_PER_DEG_B (STEPS_PER_REV * MICROSTEPS * BELT_RATIO_B / 360.0)

// ---------------------------------------------------------------- limits and poses (degrees)
#define THETA2_MIN_DEG     -150.0   // PLACEHOLDER: how far the elbow folds before link 2 hits
#define THETA2_MAX_DEG      150.0   //   the shoulder pulleys. Keep equal to the GUI's θ2 min/max.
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
