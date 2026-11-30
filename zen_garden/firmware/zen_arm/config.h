// config.h: every hardware number for the zen garden arm firmware.
//
// Values marked PLACEHOLDER are guesses. Measure the real hardware and fix them
// before powering the motors. Keep THETA2 limits and HOME pose in sync with the
// GUI's config.json (Settings tab).
//
// Hardware: ESP32-S3; θ1 = stepper on a STEP/DIR driver (A4988 / DRV8825 /
// TMC2209 in STEP/DIR mode), continuous rotation; θ2 = hobby servo on LEDC PWM.
#pragma once

// ---------------------------------------------------------------- pins
// STEP/DIR/EN must be GPIO 0..31 (the step ISR writes the low GPIO registers).
#define PIN_STEP            4    // PLACEHOLDER
#define PIN_DIR             5    // PLACEHOLDER
#define PIN_ENABLE          6    // PLACEHOLDER, driver EN (active LOW on A4988/DRV8825/TMC2209)
#define PIN_SERVO2          9    // PLACEHOLDER, θ2 servo signal (same pin family as your crane sketches)
#define PIN_HOME_SWITCH    -1    // -1 = no θ1 home switch. Else a GPIO, switch to GND, INPUT_PULLUP.

// ---------------------------------------------------------------- θ1 stepper
#define STEPS_PER_REV       200     // PLACEHOLDER 1.8° motor
#define MICROSTEPS          16      // PLACEHOLDER, match the driver's MS pins
#define THETA1_GEAR_RATIO   1.0     // PLACEHOLDER, motor turns per arm turn (e.g. 20T->60T belt = 3.0)
#define THETA1_DIR_INVERT   0       // 1 if +θ1 turns the arm clockwise seen from above
#define STEP_ISR_PERIOD_US  25      // 40 kHz ISR -> up to 20 000 steps/s
#define MAX_STEP_RATE       15000.0 // steps/s the motor can actually do (PLACEHOLDER; lower if it stalls)

#define STEPS_PER_DEG (STEPS_PER_REV * MICROSTEPS * THETA1_GEAR_RATIO / 360.0)

// ---------------------------------------------------------------- θ2 servo
// servo_angle = SERVO2_DEG_AT_ZERO + SERVO2_SIGN * θ2, and must stay within 0..SERVO2_RANGE_DEG.
// The GUI placeholder θ2 range is ±150°, which needs a 300° servo centered at 150°.
// With a 180° servo, set THETA2 limits to ±90° here AND in the GUI's Settings tab.
#define SERVO2_RANGE_DEG    300.0   // PLACEHOLDER (your crane base servo was a 300° servo)
#define SERVO2_DEG_AT_ZERO  150.0   // PLACEHOLDER: servo angle when the arm is straight
#define SERVO2_SIGN         1.0     // -1.0 if +θ2 turns link 2 clockwise
#define SERVO2_MIN_US       500.0   // PLACEHOLDER, check the servo datasheet
#define SERVO2_MAX_US       2500.0

// ---------------------------------------------------------------- limits and poses (degrees)
#define THETA2_MIN_DEG     -150.0   // keep equal to the GUI's θ2 min
#define THETA2_MAX_DEG      150.0   // keep equal to the GUI's θ2 max
#define HOME_THETA1_DEG       0.0   // pose after HOME (GUI: Home θ1)
#define HOME_THETA2_DEG      90.0   // GUI: Home θ2
#define HOME_SWITCH_THETA1_DEG 0.0  // θ1 at the moment the home switch triggers (PLACEHOLDER)
#define HOMING_SPEED_DEG_S   30.0
#define HOME_SEARCH_MAX_DEG 400.0   // give up if the switch isn't found within this much rotation

// ---------------------------------------------------------------- link
#define SERIAL_BAUD     115200
#define QUEUE_SIZE      16          // MOVEJ segments buffered (protocol: at least 8)
#define TELEMETRY_HZ    50
#define CMD_LINE_MAX    96          // longest accepted command line
