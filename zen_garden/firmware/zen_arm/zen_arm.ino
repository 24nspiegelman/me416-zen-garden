// zen_arm.ino: ESP32 firmware for the ME416 zen garden arm.
//
//   Motor A: stepper -> link 1 (θ1, continuous, cumulative)
//   Elbow:   MG90S servo on LEDC PWM (ELBOW_DRIVE 0, default), or motor B stepper
//            (ELBOW_DRIVE 1 = 2-stepper belt design, 2 = direct)
//   Link: USB serial, protocol.md v1 (MOVEJ / STOP / CLEAR / HOME / STATUS?, 50 Hz telemetry)
//
// Board setup (Arduino IDE): esp32 by Espressif, core 3.x (built against 3.3.12).
// Board "ESP32 Dev Module" for a classic ESP32 DevKit, or "ESP32S3 Dev Module" (on the
// S3's native USB port set "USB CDC On Boot: Enabled"). The default pins suit both.
//
// All hardware numbers live in config.h. The protocol, queue, motion and the
// joint-to-actuator mapping live in zen_core.cpp, which has no Arduino dependencies.

#include <Arduino.h>
#include "soc/gpio_reg.h"
#include "soc/soc.h"

#include "config.h"
#include "zen_core.h"

static_assert(PIN_STEP_A >= 0 && PIN_STEP_A < 32 && PIN_DIR_A >= 0 && PIN_DIR_A < 32,
              "motor A STEP/DIR must be GPIO 0..31");
static_assert(ELBOW_DRIVE == 0 || (PIN_STEP_B >= 0 && PIN_STEP_B < 32 && PIN_DIR_B >= 0 && PIN_DIR_B < 32),
              "motor B STEP/DIR must be GPIO 0..31");
static_assert(ELBOW_DRIVE >= 0 && ELBOW_DRIVE <= 2, "ELBOW_DRIVE must be 0, 1 or 2");
static const int kMotors = ELBOW_DRIVE == 0 ? 1 : 2;     // the servo design has no motor B
static_assert(QUEUE_SIZE == ZenCore::kQueue, "QUEUE_SIZE must match ZenCore::kQueue");
static_assert(CMD_LINE_MAX == ZenCore::kLineMax, "CMD_LINE_MAX must match ZenCore::kLineMax");
static_assert(1e6 / STEP_ISR_PERIOD_US / 2 >= MAX_STEP_RATE,
              "MAX_STEP_RATE is faster than the step ISR can pulse");

// ---------------------------------------------------------------- step generator
// A hardware timer fires every STEP_ISR_PERIOD_US. For each motor, each tick either
// ends the current STEP pulse, or (if the position is behind the target) sets DIR and
// starts the next pulse. A direction change costs one tick, which gives the driver its
// DIR setup time (A4988 200 ns, DRV8825 650 ns, TMC2209 20 ns).

struct Channel {
  int step_pin, dir_pin;
  bool invert;
  volatile int32_t pos;      // steps actually issued (cumulative)
  volatile int32_t target;   // steps wanted
  volatile int8_t dir;       // last DIR written: +1 / -1 (0 = not yet)
  volatile bool step_high;
};

static Channel g_ch[2] = {
  {PIN_STEP_A, PIN_DIR_A, DIR_INVERT_A != 0, 0, 0, 0, false},
  {PIN_STEP_B, PIN_DIR_B, DIR_INVERT_B != 0, 0, 0, 0, false},
};
static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
static hw_timer_t* g_timer = nullptr;

static inline void IRAM_ATTR pinHigh(int pin) { REG_WRITE(GPIO_OUT_W1TS_REG, 1UL << pin); }
static inline void IRAM_ATTR pinLow(int pin) { REG_WRITE(GPIO_OUT_W1TC_REG, 1UL << pin); }

static inline void IRAM_ATTR serviceChannel(Channel& c) {
  if (c.step_high) {
    pinLow(c.step_pin);
    c.step_high = false;
    return;
  }
  int32_t d = c.target - c.pos;
  if (d == 0) return;
  int8_t want = d > 0 ? 1 : -1;
  if (want != c.dir) {
    if ((want > 0) != c.invert) pinHigh(c.dir_pin); else pinLow(c.dir_pin);
    c.dir = want;                     // step on the next tick (DIR setup time)
    return;
  }
  pinHigh(c.step_pin);
  c.step_high = true;
  c.pos += want;
}

static void IRAM_ATTR onStepTimer() {
  portENTER_CRITICAL_ISR(&g_mux);
  serviceChannel(g_ch[0]);
  if (kMotors > 1) serviceChannel(g_ch[1]);
  portEXIT_CRITICAL_ISR(&g_mux);
}

// ---------------------------------------------------------------- elbow servo
static const int kServoFreq = 50;
static const int kServoBits = 14;

static void servoWriteTheta2(float theta2_deg) {
#if ELBOW_DRIVE == 0
  float a = SERVO_DEG_AT_ZERO + SERVO_SIGN * theta2_deg;
  if (a < 0) a = 0;
  if (a > SERVO_RANGE_DEG) a = SERVO_RANGE_DEG;
  float us = SERVO_MIN_US + a / SERVO_RANGE_DEG * (SERVO_MAX_US - SERVO_MIN_US);
  uint32_t duty = (uint32_t)(us / (1e6f / kServoFreq) * ((1u << kServoBits) - 1) + 0.5f);
  ledcWrite(PIN_SERVO, duty);
#else
  (void)theta2_deg;
#endif
}

// ---------------------------------------------------------------- hardware for the core
struct EspHal : Hal {
  int32_t stepperPosition(int m) override {
    portENTER_CRITICAL(&g_mux);
    int32_t p = g_ch[m].pos;
    portEXIT_CRITICAL(&g_mux);
    return p;
  }
  void stepperTarget(int m, int32_t steps) override {
    portENTER_CRITICAL(&g_mux);
    g_ch[m].target = steps;
    portEXIT_CRITICAL(&g_mux);
  }
  void stepperHold() override {
    portENTER_CRITICAL(&g_mux);
    g_ch[0].target = g_ch[0].pos;
    g_ch[1].target = g_ch[1].pos;
    portEXIT_CRITICAL(&g_mux);
  }
  void stepperShift(int m, int32_t delta) override {
    portENTER_CRITICAL(&g_mux);
    g_ch[m].pos += delta;
    g_ch[m].target += delta;
    portEXIT_CRITICAL(&g_mux);
  }
  void servoWrite(float theta2_deg) override { servoWriteTheta2(theta2_deg); }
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

  for (int i = 0; i < kMotors; ++i) {
    pinMode(g_ch[i].step_pin, OUTPUT);
    pinMode(g_ch[i].dir_pin, OUTPUT);
    digitalWrite(g_ch[i].step_pin, LOW);
    digitalWrite(g_ch[i].dir_pin, LOW);
  }
  pinMode(PIN_ENABLE, OUTPUT);
  digitalWrite(PIN_ENABLE, LOW);          // enable the driver(s) (holding torque keeps the ball)
#if ELBOW_DRIVE == 0
  ledcAttach(PIN_SERVO, kServoFreq, kServoBits);
#endif
#if PIN_HOME_SWITCH >= 0
  pinMode(PIN_HOME_SWITCH, INPUT_PULLUP);
#endif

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
