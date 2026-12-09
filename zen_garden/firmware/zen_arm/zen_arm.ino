// zen_arm.ino: ESP32-S3 firmware for the ME416 zen garden arm.
//
//   Motor 1 (A): stepper -> link 1 (θ1, continuous, cumulative)
//   Motor 2 (B): stepper on the base driving the elbow through belts (ELBOW_DRIVE 1)
//   Link: USB serial, protocol.md v1 (MOVEJ / STOP / CLEAR / HOME / JOG / CAL / STATUS?, 50 Hz telemetry)
//   WiFi (optional): the web page's /api commands, LED strip, 16x2 I2C LCD, INMP441 microphone
//
// Board setup (Arduino IDE): esp32 by Espressif, core 3.x. Board "ESP32S3 Dev Module",
// "USB CDC On Boot: Enabled" (the Super Mini's USB-C is the S3's native USB).
//
// Timing: STEP pulses come from a hardware-timer interrupt, never from loop(), so WiFi, the
// LCD and the mic can't disturb them. The ISR also enforces MAX_STEP_RATE (15 RPM) per motor.
//
// All hardware numbers live in config.h. The protocol, queue, motion and the
// joint-to-actuator mapping live in zen_core.cpp, which has no Arduino dependencies.

#include <Arduino.h>
#include "soc/gpio_reg.h"
#include "soc/soc.h"

#include "config.h"
#include "zen_core.h"

#include <Wire.h>
#include "zen_web.h"              // patterns, IK, speed planning, LED / LCD / mic state (pure C++)
#if MIC_TYPE == 2
#include <ESP_I2S.h>
#endif

// WiFi is optional: set it up in wifi_secrets.h (copy wifi_secrets.example.h; it is git-ignored
// so the password never lands on GitHub). Without that file the arm runs on USB serial only
// (LEDs, LCD and mic still work; calibrate with JOG and CAL in the Serial Monitor).
// WIFI_AP_SSID defined: the ESP32 makes its own network (it is always 192.168.4.1 on it).
// Otherwise WIFI_SSID: it joins an existing network and prints the address it got.
#if __has_include("wifi_secrets.h")
#include <WiFi.h>
#include <WebServer.h>
#include "wifi_secrets.h"
#define HAVE_WIFI 1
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
  volatile uint16_t since;   // ticks since the last STEP rising edge
};

static Channel g_ch[2] = {
  {PIN_STEP_A, PIN_DIR_A, DIR_INVERT_A != 0, 0, 0, 0, false, 0xffff},
  {PIN_STEP_B, PIN_DIR_B, DIR_INVERT_B != 0, 0, 0, 0, false, 0xffff},
};
// Fewest ticks between STEP edges: 1250 µs at 15 RPM. Even if loop() stalls and a target jumps,
// the motor never steps faster than MAX_STEP_RATE.
static const uint16_t kMinStepTicks = (uint16_t)(1e6 / MAX_STEP_RATE / STEP_ISR_PERIOD_US + 0.999);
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
  if (c.since < 0xffff) c.since = c.since + 1;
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
  if (c.since < kMinStepTicks) return;   // speed cap
  pinHigh(c.step_pin);
  c.since = 0;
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
static ZenWeb* g_web = nullptr;   // set in setup(); sees every line the core sends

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
    if (g_web && g_web->onCoreLine(line)) return;   // replies to the web's own moves stay off USB
    Serial.print(line);
    Serial.print('\n');
  }
};

static EspHal g_hal;
static ZenCore g_core(g_hal, defaultCoreConfig());
static ZenWeb g_web_ctl(g_core, defaultWebConfig());
static char g_ip[16] = "";

#if HAVE_WIFI
// ---------------------------------------------------------------- web control: HTTP
// Every /api/... request goes to zen_web.cpp. The page posts JSON as text/plain (no CORS
// preflight); OPTIONS is answered anyway, with the private-network header Chrome asks for.
static WebServer g_server(80);
static char g_reply[1536];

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
#endif

// ---------------------------------------------------------------- LED strip
// RGBW NeoPixel strip (NEO_GRBW + NEO_KHZ800: 32 bits per LED, sent G R B W) through the RMT
// peripheral at 10 MHz (0.1 µs ticks): 0 = 0.4 µs high + 0.8 µs low, 1 = 0.8 + 0.4. The same
// waveform as Adafruit_NeoPixel, without the library. Sent without waiting, every 30 ms.
// (Sending 24-bit GRB to this strip gives the wrong, repeating three-colour pattern.)
// The brightness cap (LED_MAX_LEVEL = setBrightness(25)) is applied inside ledFrame().
#if PIN_LED >= 0
static rmt_data_t g_led_bits[LED_COUNT * 32];
static uint8_t g_led_rgbw[LED_COUNT * 4];
static bool g_led_ok = false;

static void ledInit() { g_led_ok = rmtInit(PIN_LED, RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, 10000000); }

static void ledPoll() {
  static uint32_t last = 0;
  if (!g_led_ok || millis() - last < 30 || !rmtTransmitCompleted(PIN_LED)) return;
  last = millis();
  g_web_ctl.ledFrame(millis(), g_led_rgbw);
  int k = 0;
  for (int i = 0; i < LED_COUNT; ++i) {
    const uint8_t* p = g_led_rgbw + i * 4;
    const uint8_t grbw[4] = {p[1], p[0], p[2], p[3]};   // the strip wants G R B W
    for (int c = 0; c < 4; ++c)
      for (int b = 7; b >= 0; --b) {
        bool one = (grbw[c] >> b) & 1;
        g_led_bits[k].level0 = 1;
        g_led_bits[k].duration0 = one ? 8 : 4;
        g_led_bits[k].level1 = 0;
        g_led_bits[k].duration1 = one ? 4 : 8;
        ++k;
      }
  }
  rmtWriteAsync(PIN_LED, g_led_bits, LED_COUNT * 32);
}
#endif

// ---------------------------------------------------------------- 16x2 LCD (I2C)
// HD44780 behind a PCF8574 backpack, the LiquidCrystal_I2C wiring: P0 RS, P1 RW, P2 EN,
// P3 backlight, P4..P7 = D4..D7. Built in so there's no library to install. It never blocks
// for long: every LCD_UPDATE_MS the two rows are rebuilt, then each loop() pass sends at most
// one changed character (about 0.5 ms of I2C at 100 kHz).
static const uint8_t kLcdRs = 0x01, kLcdEn = 0x04, kLcdLight = 0x08;
static bool g_lcd_ok = false;
static char g_lcd_want[2][17], g_lcd_shown[2][17];
static int g_lcd_cursor = -1;              // where the LCD's cursor is (row * 16 + col), -1 unknown

static void lcdNibble(uint8_t nib, uint8_t rs, uint8_t* buf, int* n) {
  uint8_t v = (uint8_t)((nib << 4) | rs | kLcdLight);
  buf[(*n)++] = v | kLcdEn;
  buf[(*n)++] = v;
}
static void lcdSend(uint8_t byte, uint8_t rs) {
  uint8_t buf[4];
  int n = 0;
  lcdNibble(byte >> 4, rs, buf, &n);
  lcdNibble(byte & 0x0f, rs, buf, &n);
  Wire.beginTransmission(LCD_ADDR);
  Wire.write(buf, n);
  Wire.endTransmission();
}

static void lcdInit() {
  Wire.begin(PIN_LCD_SDA, PIN_LCD_SCL, 100000);   // the PCF8574 is a 100 kHz part
  Wire.setTimeOut(5);
  Wire.beginTransmission(LCD_ADDR);
  if (Wire.endTransmission() != 0) {
    Serial.print("# LCD not found at 0x27 (check SDA 9, SCL 10, 5 V)\n");
    return;
  }
  delay(50);
  for (uint8_t nib : {0x3, 0x3, 0x3, 0x2}) {     // into 4-bit mode
    uint8_t buf[2];
    int n = 0;
    lcdNibble(nib, 0, buf, &n);
    Wire.beginTransmission(LCD_ADDR);
    Wire.write(buf, n);
    Wire.endTransmission();
    delay(5);
  }
  lcdSend(0x28, 0);   // 4-bit, 2 lines, 5x8
  lcdSend(0x0c, 0);   // display on, no cursor
  lcdSend(0x06, 0);   // left to right
  lcdSend(0x01, 0);   // clear
  delay(3);
  memset(g_lcd_shown, ' ', sizeof g_lcd_shown);
  g_lcd_shown[0][16] = g_lcd_shown[1][16] = 0;
  memcpy(g_lcd_want, g_lcd_shown, sizeof g_lcd_want);
  g_lcd_cursor = 0;
  g_lcd_ok = true;
}

static void lcdPoll() {
  if (!g_lcd_ok) return;
  static uint32_t last = 0;
  if (millis() - last >= LCD_UPDATE_MS) {
    last = millis();
    g_web_ctl.lcdLines(millis(), g_ip, g_lcd_want[0], g_lcd_want[1]);
  }
  for (int i = 0; i < 32; ++i) {
    int r = i / 16, c = i % 16;
    if (g_lcd_want[r][c] == g_lcd_shown[r][c]) continue;
    if (g_lcd_cursor != i) {
      lcdSend((uint8_t)(0x80 | (r ? 0x40 : 0) | c), 0);   // set the address; next pass writes
      g_lcd_cursor = i;
      return;
    }
    lcdSend((uint8_t)g_lcd_want[r][c], kLcdRs);
    g_lcd_shown[r][c] = g_lcd_want[r][c];
    g_lcd_cursor = c == 15 ? -1 : i + 1;
    return;
  }
}

// ---------------------------------------------------------------- microphone
// INMP441 over I2S: 16 kHz, 32-bit, mono left. Every 512 samples: remove the DC offset, take
// the RMS (24-bit sample units), smooth it (level = 0.7 * level + 0.3 * rms) and hand it to
// ZenWeb, which maps it to 0..1 and raises its quiet floor while the motors run.
#if MIC_TYPE == 2
static I2SClass g_i2s;
#endif
static int32_t g_mic_buf[MIC_SAMPLES];
static int g_mic_n = 0;
static float g_sound_level = 0;

static void micInit() {
#if MIC_TYPE == 2
  g_i2s.setPins(PIN_MIC_SCK, PIN_MIC_WS, -1, PIN_MIC_SD);
  g_i2s.setTimeout(0);   // never block the loop
  if (!g_i2s.begin(I2S_MODE_STD, 16000, I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO, I2S_STD_SLOT_LEFT))
    Serial.print("# MIC I2S start failed\n");
#endif
}

static void micPoll() {
#if MIC_TYPE == 1
  static uint32_t last_us = 0;
  if (micros() - last_us < 62) return;      // about 16 kHz
  last_us = micros();
  g_mic_buf[g_mic_n++] = (analogRead(PIN_MIC_ADC) - 2048) * 4096;   // 12-bit, scaled like 24-bit
#elif MIC_TYPE == 2
  size_t want = (size_t)(MIC_SAMPLES - g_mic_n) * sizeof(int32_t);
  size_t got = g_i2s.readBytes((char*)(g_mic_buf + g_mic_n), want);
  g_mic_n += (int)(got / sizeof(int32_t));
#else
  return;
#endif
  if (g_mic_n < MIC_SAMPLES) return;
  g_mic_n = 0;
  double mean = 0;
  for (int i = 0; i < MIC_SAMPLES; ++i) mean += (g_mic_buf[i] >> 8);   // 24 bits, left-aligned in 32
  mean /= MIC_SAMPLES;
  double sq = 0;
  for (int i = 0; i < MIC_SAMPLES; ++i) {
    double d = (g_mic_buf[i] >> 8) - mean;
    sq += d * d;
  }
  float rms = (float)sqrt(sq / MIC_SAMPLES);
  g_sound_level = 0.7f * g_sound_level + 0.3f * rms;
  g_web_ctl.setMicRms(g_sound_level);
}

// The speaker isn't driven yet: report what the page asked for, for whoever adds the output.
static void soundPoll() {
  if (!g_web_ctl.takeSoundChange()) return;
  Serial.printf("# SOUND playing=%d volume=%.2f layers=%s\n", g_web_ctl.soundPlaying() ? 1 : 0,
                g_web_ctl.soundVolume(), g_web_ctl.soundLayers());
}

void setup() {
  Serial.setTxBufferSize(4096);           // telemetry + replies never block the motion loop
  Serial.begin(SERIAL_BAUD);

  for (int i = 0; i < kMotors; ++i) {
    pinMode(g_ch[i].step_pin, OUTPUT);
    pinMode(g_ch[i].dir_pin, OUTPUT);
    digitalWrite(g_ch[i].step_pin, LOW);
    digitalWrite(g_ch[i].dir_pin, LOW);
  }
#if PIN_ENABLE >= 0
  pinMode(PIN_ENABLE, OUTPUT);
  digitalWrite(PIN_ENABLE, LOW);          // enable the driver(s) (holding torque keeps the ball)
#endif
#if ELBOW_DRIVE == 0
  ledcAttach(PIN_SERVO, kServoFreq, kServoBits);
#endif
#if PIN_HOME_SWITCH >= 0
  pinMode(PIN_HOME_SWITCH, INPUT_PULLUP);
#endif

  g_timer = timerBegin(1000000);          // 1 MHz timer clock (core 3.x API)
  timerAttachInterrupt(g_timer, &onStepTimer);
  timerAlarm(g_timer, STEP_ISR_PERIOD_US, true, 0);

  g_web = &g_web_ctl;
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
  g_server.onNotFound(onRequest);   // every path goes to onRequest
  g_server.begin();
#endif
#if PIN_LED >= 0
  ledInit();
#endif
  lcdInit();
  micInit();

  delay(50);
  g_core.begin(micros());
#if REQUIRE_CALIBRATION && PIN_HOME_SWITCH < 0
  Serial.print("# NOT CALIBRATED: jog the arm straight out to the 0 deg mark (JOG d1 d2), then send CAL\n");
#endif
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
  snprintf(g_ip, sizeof g_ip, "%s", WiFi.softAPIP().toString().c_str());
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
    snprintf(g_ip, sizeof g_ip, "%s", WiFi.localIP().toString().c_str());
    Serial.print("# WIFI ");
    Serial.print(WiFi.localIP());
    Serial.print('\n');
  } else if (!connected && was_connected) {
    g_ip[0] = 0;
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
#endif
  g_web_ctl.tick(millis());
#if PIN_LED >= 0
  ledPoll();
#endif
  lcdPoll();
  micPoll();
  soundPoll();
}
