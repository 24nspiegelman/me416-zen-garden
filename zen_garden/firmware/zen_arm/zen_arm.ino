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

// WiFi is optional: set it up in wifi_secrets.h (copy wifi_secrets.example.h; it is git-ignored
// so the password never lands on GitHub). Without that file the arm runs on USB serial only.
// WIFI_AP_SSID defined: the ESP32 makes its own network (it is always 192.168.4.1 on it).
// Otherwise WIFI_SSID: it joins an existing network and prints the address it got.
#if __has_include("wifi_secrets.h")
#include <WiFi.h>
#include <WebServer.h>
#include "wifi_secrets.h"
#include "zen_web.h"
#define HAVE_WIFI 1
#if MIC_TYPE == 2
#include <ESP_I2S.h>
#endif
#else
#define HAVE_WIFI 0
#endif

static_assert(PIN_STEP_A >= 0 && PIN_STEP_A < SOC_GPIO_PIN_COUNT && PIN_DIR_A >= 0 && PIN_DIR_A < SOC_GPIO_PIN_COUNT,
              "motor A STEP/DIR must be a GPIO on this chip");
static_assert(ELBOW_DRIVE == 0 || (PIN_STEP_B >= 0 && PIN_STEP_B < SOC_GPIO_PIN_COUNT &&
                                   PIN_DIR_B >= 0 && PIN_DIR_B < SOC_GPIO_PIN_COUNT),
              "motor B STEP/DIR must be a GPIO on this chip");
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

// GPIO 0..31 live in the first output register, 32 and up (e.g. 39–47 on the S3) in the second.
static inline void IRAM_ATTR pinHigh(int pin) {
  if (pin < 32) REG_WRITE(GPIO_OUT_W1TS_REG, 1UL << pin);
  else REG_WRITE(GPIO_OUT1_W1TS_REG, 1UL << (pin - 32));
}
static inline void IRAM_ATTR pinLow(int pin) {
  if (pin < 32) REG_WRITE(GPIO_OUT_W1TC_REG, 1UL << pin);
  else REG_WRITE(GPIO_OUT1_W1TC_REG, 1UL << (pin - 32));
}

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
#if HAVE_WIFI
static ZenWeb* g_web = nullptr;   // set in setup(); sees every line the core sends
#endif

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
#if HAVE_WIFI
    if (g_web && g_web->onCoreLine(line)) return;   // replies to the web's own moves stay off USB
#endif
    Serial.print(line);
    Serial.print('\n');
  }
};

static EspHal g_hal;
static ZenCore g_core(g_hal, defaultCoreConfig());

#if HAVE_WIFI
// ---------------------------------------------------------------- web control: HTTP
// Every /api/... request goes to zen_web.cpp. The page posts JSON as text/plain (no CORS
// preflight); OPTIONS is answered anyway, with the private-network header Chrome asks for.
static ZenWeb g_web_ctl(g_core, defaultWebConfig());
static WebServer g_server(80);
static char g_reply[1024];

static const char kLanding[] =
    "<!doctype html><meta name=viewport content='width=device-width'><title>Zen garden</title>"
    "<body style='font:16px system-ui;margin:40px;max-width:520px'>"
    "<h2>The zen garden is here.</h2><p>Open the Still page, go to <b>Connect</b>, and enter this "
    "address. Status: <a href='/api/status'>/api/status</a></p>";

static void onRequest() {
  g_server.sendHeader("Access-Control-Allow-Origin", "*");
  g_server.sendHeader("Access-Control-Allow-Private-Network", "true");
  g_server.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
  g_server.sendHeader("Access-Control-Allow-Headers", "Content-Type");
  HTTPMethod m = g_server.method();
  if (m == HTTP_OPTIONS) { g_server.send(204); return; }
  String uri = g_server.uri();
  if (uri == "/") { g_server.send(200, "text/html", kLanding); return; }
  String body = g_server.hasArg("plain") ? g_server.arg("plain") : String();
  int code = g_web_ctl.handle(m == HTTP_GET ? "GET" : "POST", uri.c_str(), body.c_str(), g_reply, sizeof g_reply);
  g_server.send(code, "application/json", g_reply);
}

// ---------------------------------------------------------------- web control: LED ring
// WS2812B through the RMT peripheral at 10 MHz (0.1 µs ticks): 0 = 0.4 µs high + 0.8 µs low,
// 1 = 0.8 + 0.4. Sent without waiting, about 30 frames a second.
#if PIN_LED >= 0
static rmt_data_t g_led_bits[LED_COUNT * 24];
static bool g_led_ok = false;

static void ledInit() { g_led_ok = rmtInit(PIN_LED, RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, 10000000); }

static void ledPoll() {
  static uint32_t last = 0;
  if (!g_led_ok || millis() - last < 33 || !rmtTransmitCompleted(PIN_LED)) return;
  last = millis();
  uint8_t rgb[LED_COUNT * 3];
  g_web_ctl.ledFrame(millis(), rgb);
  int k = 0;
  for (int i = 0; i < LED_COUNT; ++i) {
    const uint8_t grb[3] = {rgb[i * 3 + 1], rgb[i * 3], rgb[i * 3 + 2]};   // WS2812B wants G R B
    for (int c = 0; c < 3; ++c)
      for (int b = 7; b >= 0; --b) {
        bool one = (grb[c] >> b) & 1;
        g_led_bits[k].level0 = 1;
        g_led_bits[k].duration0 = one ? 8 : 4;
        g_led_bits[k].level1 = 0;
        g_led_bits[k].duration1 = one ? 4 : 8;
        ++k;
      }
  }
  rmtWriteAsync(PIN_LED, g_led_bits, LED_COUNT * 24);
}
#endif

// ---------------------------------------------------------------- web control: microphone
// Loudness in 50 ms windows -> dB of full scale -> 0..1 between MIC_DB_QUIET and MIC_DB_LOUD,
// lightly smoothed. The page polls it at GET /api/mic.
#if MIC_TYPE == 2
static I2SClass g_i2s;
#endif

static void micInit() {
#if MIC_TYPE == 2
  g_i2s.setPins(PIN_MIC_SCK, PIN_MIC_WS, -1, PIN_MIC_SD);
  g_i2s.setTimeout(0);   // never block the motion loop
  if (!g_i2s.begin(I2S_MODE_STD, 16000, I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO, I2S_STD_SLOT_LEFT))
    Serial.print("# MIC I2S start failed\n");
#endif
}

static void micPoll() {
#if MIC_TYPE == 1 || MIC_TYPE == 2
  static double dc = 0, sumsq = 0;
  static long n = 0;
  static uint32_t window = 0;
  static float level = 0;
#if MIC_TYPE == 1
  static uint32_t last_us = 0;
  uint32_t now = micros();
  if (now - last_us >= 125) {                       // about 8 kHz
    last_us = now;
    double s = analogRead(PIN_MIC_ADC) / 2048.0;    // 12-bit, mid-scale bias
    dc += (s - dc) * 0.001;
    sumsq += (s - dc) * (s - dc);
    ++n;
  }
#else
  int32_t buf[64];
  size_t got = g_i2s.readBytes((char*)buf, sizeof buf) / sizeof buf[0];
  for (size_t i = 0; i < got; ++i) {
    double s = (buf[i] >> 8) / 8388608.0;           // INMP441: 24 bits, left-aligned in 32
    dc += (s - dc) * 0.001;
    sumsq += (s - dc) * (s - dc);
    ++n;
  }
#endif
  if (millis() - window >= 50 && n > 0) {
    double db = 10 * log10(sumsq / n + 1e-12);
    double t = (db - MIC_DB_QUIET) / (MIC_DB_LOUD - MIC_DB_QUIET);
    t = t < 0 ? 0 : t > 1 ? 1 : t;
    level += ((float)t - level) * 0.3f;
    g_web_ctl.setMicLevel(level);
    sumsq = 0;
    n = 0;
    window = millis();
  }
#endif
}

// The speaker isn't driven yet: report what the page asked for, for whoever adds the output.
static void soundPoll() {
  if (!g_web_ctl.takeSoundChange()) return;
  Serial.printf("# SOUND playing=%d volume=%.2f layers=%s\n", g_web_ctl.soundPlaying() ? 1 : 0,
                g_web_ctl.soundVolume(), g_web_ctl.soundLayers());
}
#endif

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

#if HAVE_WIFI
#ifdef WIFI_AP_SSID
  // Own network. WPA2 needs a password of 8+ characters; an empty one makes the network open.
  WiFi.mode(WIFI_AP);
  WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASSWORD);
#else
  // Connects in the background: the arm starts at once and never waits on the network.
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
#endif
  g_web = &g_web_ctl;
  g_server.onNotFound(onRequest);   // every path goes to onRequest
  g_server.begin();
#if PIN_LED >= 0
  ledInit();
#endif
  micInit();
#endif

  delay(50);
  g_core.begin(micros());
}

#if HAVE_WIFI
// Report the IP once it connects (and again after a reconnect). Lines starting with "# " are
// debug text in the serial protocol, so the GUI logs them and ignores them.
static void wifiPoll() {
  static uint32_t last_check = 0;
  if (millis() - last_check < 500) return;
  last_check = millis();
#ifdef WIFI_AP_SSID
  // Own network: say its name and address once, then whenever the number of joined devices changes.
  static int last_clients = -1;
  int clients = WiFi.softAPgetStationNum();
  if (clients != last_clients) {
    Serial.print("# WIFI network \"" WIFI_AP_SSID "\" at ");
    Serial.print(WiFi.softAPIP());
    Serial.print(", devices joined: ");
    Serial.print(clients);
    Serial.print('\n');
    last_clients = clients;
  }
#else
  static bool was_connected = false;
  bool connected = WiFi.status() == WL_CONNECTED;
  if (connected && !was_connected) {
    Serial.print("# WIFI ");
    Serial.print(WiFi.localIP());
    Serial.print('\n');
  } else if (!connected && was_connected) {
    Serial.print("# WIFI lost, reconnecting\n");
  }
  was_connected = connected;
#endif
}
#endif

void loop() {
  // Read everything waiting, so STOP is handled the moment it arrives.
  while (Serial.available() > 0) {
    g_core.feedChar((char)Serial.read());
  }
  g_core.tick(micros());
#if HAVE_WIFI
  wifiPoll();
  g_server.handleClient();
  g_web_ctl.tick(millis());
#if PIN_LED >= 0
  ledPoll();
#endif
  micPoll();
  soundPoll();
#endif
}
