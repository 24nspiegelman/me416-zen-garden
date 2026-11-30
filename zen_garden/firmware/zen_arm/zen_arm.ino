// zen_arm.ino: ESP32-S3 firmware for the ME416 zen garden arm.
//
//   θ1: stepper on a STEP/DIR driver, continuous rotation, cumulative angle
//   θ2: hobby servo on LEDC PWM
//   Link: USB serial, protocol.md v1 (MOVEJ / STOP / CLEAR / HOME / STATUS?, 50 Hz telemetry)
//
// Board setup (Arduino IDE): esp32 by Espressif, core 3.x (built against 3.3.12),
// board "ESP32S3 Dev Module". If you use the native USB port, set
// "USB CDC On Boot: Enabled" so Serial is the USB port.
//
// All hardware numbers live in config.h. The protocol, queue and motion logic
// live in zen_core.cpp, which has no Arduino dependencies.

#include <Arduino.h>
#include "soc/gpio_reg.h"
#include "soc/soc.h"

#include "config.h"
#include "zen_core.h"

static_assert(PIN_STEP >= 0 && PIN_STEP < 32, "PIN_STEP must be GPIO 0..31");
static_assert(PIN_DIR >= 0 && PIN_DIR < 32, "PIN_DIR must be GPIO 0..31");
static_assert(QUEUE_SIZE == ZenCore::kQueue, "QUEUE_SIZE must match ZenCore::kQueue");
static_assert(CMD_LINE_MAX == ZenCore::kLineMax, "CMD_LINE_MAX must match ZenCore::kLineMax");
static_assert(1e6 / STEP_ISR_PERIOD_US / 2 >= MAX_STEP_RATE,
              "MAX_STEP_RATE is faster than the step ISR can pulse");

// ---------------------------------------------------------------- step generator
// A hardware timer fires every STEP_ISR_PERIOD_US. Each tick either ends the
// current STEP pulse, or (if the position is behind the target) sets DIR and
// starts the next pulse. A direction change costs one tick, which gives the
// driver its DIR setup time (A4988 200 ns, DRV8825 650 ns, TMC2209 20 ns).

static volatile int32_t g_pos = 0;      // steps actually issued (cumulative)
static volatile int32_t g_target = 0;   // steps wanted
static volatile int8_t g_dir = 0;       // last DIR level written: +1 / -1
static volatile bool g_step_high = false;
static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
static hw_timer_t* g_timer = nullptr;

static inline void IRAM_ATTR pinHigh(int pin) { REG_WRITE(GPIO_OUT_W1TS_REG, 1UL << pin); }
static inline void IRAM_ATTR pinLow(int pin) { REG_WRITE(GPIO_OUT_W1TC_REG, 1UL << pin); }

static void IRAM_ATTR onStepTimer() {
  portENTER_CRITICAL_ISR(&g_mux);
  if (g_step_high) {
    pinLow(PIN_STEP);
    g_step_high = false;
  } else {
    int32_t d = g_target - g_pos;
    if (d != 0) {
      int8_t want = d > 0 ? 1 : -1;
      if (want != g_dir) {
        bool level = (want > 0) != (THETA1_DIR_INVERT != 0);
        if (level) pinHigh(PIN_DIR); else pinLow(PIN_DIR);
        g_dir = want;                       // step on the next tick (DIR setup time)
      } else {
        pinHigh(PIN_STEP);
        g_step_high = true;
        g_pos += want;
      }
    }
  }
  portEXIT_CRITICAL_ISR(&g_mux);
}

// ---------------------------------------------------------------- servo
static const int kServoFreq = 50;
static const int kServoBits = 14;

static void servoWriteDeg(float servo_deg) {
  if (servo_deg < 0) servo_deg = 0;
  if (servo_deg > SERVO2_RANGE_DEG) servo_deg = SERVO2_RANGE_DEG;
  float us = SERVO2_MIN_US + servo_deg / SERVO2_RANGE_DEG * (SERVO2_MAX_US - SERVO2_MIN_US);
  uint32_t duty = (uint32_t)(us / (1e6f / kServoFreq) * ((1u << kServoBits) - 1) + 0.5f);
  ledcWrite(PIN_SERVO2, duty);
}

// ---------------------------------------------------------------- hardware for the core
struct EspHal : Hal {
  int32_t stepperPosition() override {
    portENTER_CRITICAL(&g_mux);
    int32_t p = g_pos;
    portEXIT_CRITICAL(&g_mux);
    return p;
  }
  void stepperTarget(int32_t steps) override {
    portENTER_CRITICAL(&g_mux);
    g_target = steps;
    portEXIT_CRITICAL(&g_mux);
  }
  void stepperHold() override {
    portENTER_CRITICAL(&g_mux);
    g_target = g_pos;
    portEXIT_CRITICAL(&g_mux);
  }
  void stepperShift(int32_t delta) override {
    portENTER_CRITICAL(&g_mux);
    g_pos += delta;
    g_target += delta;
    portEXIT_CRITICAL(&g_mux);
  }
  void servoWrite(float theta2_deg) override {
    servoWriteDeg(SERVO2_DEG_AT_ZERO + SERVO2_SIGN * theta2_deg);
  }
  bool homeSwitch() override {
#if PIN_HOME_SWITCH >= 0
    return digitalRead(PIN_HOME_SWITCH) == LOW;
#else
    return false;
#endif
  }
  void writeLine(const char* line) override {
    Serial.print(line);
    Serial.print('\n');
  }
};

static EspHal g_hal;
static ZenCore g_core(g_hal, defaultCoreConfig());

void setup() {
  Serial.setTxBufferSize(4096);           // telemetry + replies never block the motion loop
  Serial.begin(SERIAL_BAUD);

  pinMode(PIN_STEP, OUTPUT);
  pinMode(PIN_DIR, OUTPUT);
  pinMode(PIN_ENABLE, OUTPUT);
  digitalWrite(PIN_STEP, LOW);
  digitalWrite(PIN_DIR, LOW);
  digitalWrite(PIN_ENABLE, LOW);          // enable the driver (holding torque keeps the ball)
#if PIN_HOME_SWITCH >= 0
  pinMode(PIN_HOME_SWITCH, INPUT_PULLUP);
#endif

  ledcAttach(PIN_SERVO2, kServoFreq, kServoBits);

  g_timer = timerBegin(1000000);          // 1 MHz timer clock (core 3.x API)
  timerAttachInterrupt(g_timer, &onStepTimer);
  timerAlarm(g_timer, STEP_ISR_PERIOD_US, true, 0);

  delay(50);
  g_core.begin(micros());
}

void loop() {
  // Read everything waiting, so STOP is handled the moment it arrives.
  while (Serial.available() > 0) {
    g_core.feedChar((char)Serial.read());
  }
  g_core.tick(micros());
}
