// web_test.cpp: runs the web control (zen_web.cpp) against the real core (zen_core.cpp) on a PC,
// with simulated steppers, and checks what the web page's requests make the arm do.
//
// Build and run (from firmware/):
//   python -m ziglang c++ -std=c++17 -O2 -Izen_arm zen_arm/zen_core.cpp zen_arm/zen_web.cpp host/web_test.cpp -o ../build/web_test.exe
//   ..\build\web_test.exe

#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

#include "config.h"
#include "zen_core.h"
#include "zen_web.h"

static int g_fail = 0, g_pass = 0;
#define CHECK(cond, ...)                                  \
  do {                                                    \
    if (cond) ++g_pass;                                   \
    else { ++g_fail; printf("FAIL %s:%d  ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } \
  } while (0)

struct Sim : Hal {
  int32_t pos[2] = {0, 0}, tgt[2] = {0, 0};
  double carry[2] = {0, 0};
  float servo = 0;
  ZenWeb* web = nullptr;
  std::vector<std::string> usb;   // what reaches the USB link
  int swallowed = 0;

  int32_t stepperPosition(int m) override { return pos[m]; }
  void stepperTarget(int m, int32_t s) override { tgt[m] = s; }
  void stepperHold() override { tgt[0] = pos[0]; tgt[1] = pos[1]; }
  void stepperShift(int m, int32_t d) override { pos[m] += d; tgt[m] += d; }
  void servoWrite(float t2) override { servo = t2; }
  bool homeSwitch() override { return false; }
  void writeLine(const char* line) override {
    if (web && web->onCoreLine(line)) { ++swallowed; return; }
    if (line[0] != 'T') usb.push_back(line);   // telemetry is noise here
  }
  void advance(double dt) {
    for (int m = 0; m < 2; ++m) {
      carry[m] += MAX_STEP_RATE * dt;
      int32_t budget = (int32_t)carry[m];
      carry[m] -= budget;
      int32_t d = tgt[m] - pos[m];
      if (d == 0) { carry[m] = 0; continue; }
      int32_t n = std::abs(d) < budget ? std::abs(d) : budget;
      pos[m] += d > 0 ? n : -n;
    }
  }
};

struct Rig {
  Sim hal;
  ZenCore core{hal, defaultCoreConfig()};
  ZenWeb web{core, defaultWebConfig()};
  uint64_t us = 0;
  char out[2048];
  bool page = true;            // the page polls /api/status once a second
  double max_rate[2] = {0, 0}; // fastest motor speed seen (steps/s, over 50 ms)
  int32_t last50[2] = {0, 0};

  // calibrate: jog nowhere, declare the calibration pose (as the page's buttons do)
  explicit Rig(bool calibrate = true) {
    core.begin(0);
    hal.web = &web;
    if (calibrate) post("/api/calibrate", "{}");
  }
  void run(double seconds, const std::function<void()>& each_ms = nullptr) {
    for (long i = 0, n = (long)(seconds * 1000); i < n; ++i) {
      hal.advance(0.001);
      us += 1000;
      core.tick((uint32_t)us);
      web.tick((uint32_t)(us / 1000));
      if ((us / 1000) % 50 == 0) {
        for (int m = 0; m < 2; ++m) {
          max_rate[m] = std::fmax(max_rate[m], std::abs(hal.pos[m] - last50[m]) / 0.05);
          last50[m] = hal.pos[m];
        }
      }
      if (page && (us / 1000) % 1000 == 0) get("/api/status");
      if (each_ms) each_ms();
    }
  }
  int post(const char* path, const char* body) { return web.handle("POST", path, body, out, sizeof out); }
  int get(const char* path) { return web.handle("GET", path, nullptr, out, sizeof out); }
  std::string field(const char* key) {
    get("/api/status");
    std::string k = std::string("\"") + key + "\":";
    const char* p = strstr(out, k.c_str());
    if (!p) return "?";
    p += k.size();
    if (*p == '"') { ++p; return std::string(p, strchr(p, '"')); }
    const char* e = p;
    while (*e && *e != ',' && *e != '}') ++e;
    return std::string(p, e);
  }
  std::string state() { return field("state"); }
  bool leaked() const {   // any of the web's own replies reaching USB
    for (auto& l : hal.usb)
      if (l.find("200000") != std::string::npos || l == "STOPPED" || l == "OK CLEAR" || l == "HOMED" ||
          l == "CALIBRATED" || l == "JOGGED" || l == "OK JOG") return true;
    return false;
  }
  bool errors() const {
    for (auto& l : hal.usb) if (l.rfind("ERR", 0) == 0) return true;
    return false;
  }
};

// distance from p to the pattern's polyline, with points past the arm's reach pulled in to it
// (where the arm has to go instead)
static void reachable(const float* p, double* x, double* y) {
  const double rmax = WORKSPACE_R_MM - 1.0;   // as ZenWeb::ik
  double r = std::hypot(p[0], p[1]), k = r > rmax ? rmax / r : 1;
  *x = p[0] * k;
  *y = p[1] * k;
}
static double offPath(const ZenWeb& w, double x, double y) {
  double best = 1e9;
  for (int i = 1; i < w.points(); ++i) {
    double ax, ay, bx, by;
    reachable(w.point(i - 1), &ax, &ay);
    reachable(w.point(i), &bx, &by);
    const double a[2] = {ax, ay}, b[2] = {bx, by};
    double dx = b[0] - a[0], dy = b[1] - a[1], L2 = dx * dx + dy * dy;
    double t = L2 > 0 ? ((x - a[0]) * dx + (y - a[1]) * dy) / L2 : 0;
    t = t < 0 ? 0 : t > 1 ? 1 : t;
    best = std::fmin(best, std::hypot(x - (a[0] + t * dx), y - (a[1] + t * dy)));
  }
  return best;
}

static void testEveryPattern() {
  const char* pats[] = {"spiro", "spiral", "rings", "liss", "star", "square", "rose", "ripple"};
  for (const char* p : pats)
    for (int detail : {1, 5, 10}) {
      Rig r;
      char body[256];
      snprintf(body, sizeof body,
               "{\"cmd\":\"draw\",\"pattern\":\"%s\",\"rpm\":15,\"size_pct\":100,\"detail\":%d,"
               "\"rotation_deg\":30,\"loop\":false,\"smooth_after\":false,"
               "\"led\":{\"mode\":\"breathe\",\"color\":\"#e9b86b\",\"brightness\":80}}", p, detail);
      CHECK(r.post("/api/draw", body) == 200, "%s draw refused: %s", p, r.out);
      double worst = 0, maxr = 0;
      bool started = false;
      long ms = 0, finished_ms = 0, samples = 0;
      r.run(1500, [&] {
        if (++ms % 50) return;
        std::string s = r.state();
        if (s == "idle" && !finished_ms) finished_ms = ms;
        if (s == "drawing") {
          ++samples;
          double x, y;
          r.web.ballXY(&x, &y);
          double rr = std::hypot(x, y);
          // skip the travel to the start (from the straight-out calibration pose, outside the
          // workspace) and the few mm round the centre where IK clamps
          if (!started && !strstr(r.out, "\"progress\":0.000")) started = true;
          if (started) maxr = std::fmax(maxr, rr);
          if (started && rr > 16) worst = std::fmax(worst, offPath(r.web, x, y));
        }
      });
      if (detail == 5)
        printf("  %-7s detail 5: %4d points, drawn in %5.1f s (sim), %5ld samples, worst %.2f mm off, max r %.1f mm\n",
               p, r.web.points(), finished_ms / 1000.0, samples, worst, maxr);
      CHECK(r.state() == "idle", "%s/%d didn't finish: %s", p, detail, r.out);
      CHECK(strstr(r.out, "\"progress\":1.000"), "%s/%d progress not 1: %s", p, detail, r.out);
      CHECK(worst < 1.0, "%s/%d ball strays %.2f mm off the pattern", p, detail, worst);
      CHECK(maxr < WORKSPACE_R_MM + 0.5, "%s/%d ball out to r=%.1f mm", p, detail, maxr);
      CHECK(!r.errors() && !r.leaked(), "%s/%d: ERR or leaked reply on USB", p, detail);
      CHECK(r.max_rate[0] <= MAX_STEP_RATE * 1.02 && r.max_rate[1] <= MAX_STEP_RATE * 1.02,
            "%s/%d motor over 15 RPM: %.0f %.0f steps/s", p, detail, r.max_rate[0], r.max_rate[1]);
    }
}

static void testPauseResume() {
  Rig r;
  r.post("/api/draw", "{\"pattern\":\"rose\",\"rpm\":5,\"detail\":5,\"loop\":false}");
  r.run(4);
  CHECK(r.state() == "drawing", "not drawing: %s", r.out);
  r.post("/api/pause", "{\"paused\":true}");
  CHECK(r.state() == "paused", "not paused: %s", r.out);
  double x0, y0, x1, y1;
  r.web.ballXY(&x0, &y0);
  r.run(2);
  r.web.ballXY(&x1, &y1);
  CHECK(std::hypot(x1 - x0, y1 - y0) < 1e-6, "ball moved while paused");
  CHECK(r.core.queued() == 0 && !r.core.latched(), "core not idle and unlatched after pause");
  r.post("/api/pause", "{\"paused\":false}");
  r.run(900);
  CHECK(r.state() == "idle" && strstr(r.out, "\"progress\":1.000"), "didn't finish after resume: %s", r.out);
  CHECK(!r.errors() && !r.leaked(), "ERR or leaked reply on USB");
}

static void testLoopSmoothDraw() {
  Rig r;
  r.post("/api/draw", "{\"pattern\":\"spiral\",\"rpm\":15,\"detail\":1,\"loop\":true,\"smooth_after\":true}");
  bool smoothed = false, drew_again = false;
  std::string last;
  r.run(2500, [&] {
    std::string s = r.state();
    if (s == "smoothing") smoothed = true;
    if (smoothed && s == "drawing") drew_again = true;
  });
  CHECK(smoothed && drew_again, "loop didn't smooth then draw again (smoothed=%d drew=%d)", smoothed, drew_again);
  CHECK(!r.errors() && !r.leaked(), "ERR or leaked reply on USB");
}

static void testMoveHomeSmooth() {
  Rig r;
  r.post("/api/move", "{\"theta1_deg\":0,\"theta2_deg\":0,\"x_mm\":50,\"y_mm\":-60}");
  r.run(15);
  double x, y;
  r.web.ballXY(&x, &y);
  CHECK(std::hypot(x - 50, y + 60) < 0.3, "move went to (%.1f, %.1f)", x, y);
  // a stream of targets, as the page sends while dragging: it ends at the last one
  for (int i = 0; i <= 10; ++i) {
    char b[80];
    snprintf(b, sizeof b, "{\"x_mm\":%d,\"y_mm\":%d}", -10 * i, 8 * i);
    r.post("/api/move", b);
    r.run(0.25);
  }
  r.run(15);
  r.web.ballXY(&x, &y);
  CHECK(std::hypot(x + 100, y - 80) < 0.3, "drag ended at (%.1f, %.1f)", x, y);
  CHECK(r.post("/api/home", "{}") == 200, "home refused");
  r.run(30);
  CHECK(r.state() == "idle", "home didn't finish: %s", r.out);
  CHECK(r.post("/api/smooth", "{}") == 200 && r.state() == "smoothing", "smooth didn't start: %s", r.out);
  r.run(2500);
  CHECK(r.state() == "idle", "smooth didn't finish: %s", r.out);
  CHECK(!r.errors() && !r.leaked(), "ERR or leaked reply on USB");
}

static void testEstopRespected() {
  Rig r;
  char stop[] = "STOP";
  r.core.handleLine(stop);   // the desktop GUI's E-STOP
  CHECK(r.post("/api/draw", "{\"pattern\":\"rose\"}") == 409, "draw allowed while E-stopped");
  CHECK(r.post("/api/move", "{\"x_mm\":10,\"y_mm\":10}") == 409, "move allowed while E-stopped");
  r.run(1);
  CHECK(r.core.latched(), "the web module cleared someone else's E-STOP");
  bool saw = false;
  for (auto& l : r.hal.usb) if (l == "STOPPED") saw = true;
  CHECK(saw, "the GUI's own STOPPED reply was hidden from USB");
}

static void testLedMicSoundStatus() {
  Rig r;
  std::vector<uint8_t> px(LED_COUNT * 4);   // R G B W per LED
  const int capb = (int)lround(255 * LED_MAX_LEVEL);
  auto top = [&] { int t = 0; for (auto v : px) t = v > t ? v : t; return t; };
  auto same = [&] {   // every LED shows the same colour
    for (int i = 1; i < LED_COUNT; ++i)
      if (memcmp(&px[0], &px[i * 4], 4)) return false;
    return true;
  };
  // default: the team firmware's rainbow, the whole strip one colour, a turn every 16 s
  CHECK(!strcmp(r.web.ledMode(), "rainbow"), "default LED mode %s", r.web.ledMode());
  r.web.ledFrame(0, px.data());
  CHECK(same() && top() <= capb && top() > 0, "rainbow frame: same=%d top=%d", same(), top());
  std::vector<uint8_t> a(4), b(4);
  r.web.ledFrame(0, px.data()); memcpy(a.data(), px.data(), 4);
  r.web.ledFrame(16000, px.data()); memcpy(b.data(), px.data(), 4);
  CHECK(a == b, "rainbow doesn't repeat after 16 s");
  r.web.ledFrame(8000, px.data());
  CHECK(memcmp(a.data(), px.data(), 4) != 0, "rainbow doesn't change in 8 s");
  r.post("/api/led", "{\"cycle_s\":4}");
  r.web.ledFrame(4000, px.data());
  CHECK(!memcmp(a.data(), px.data(), 4), "rainbow speed not applied");
  // solid colours; pure white goes on the W channel
  r.post("/api/led", "{\"mode\":\"solid\",\"color\":\"#ff0000\",\"brightness\":100}");
  r.web.ledFrame(0, px.data());
  CHECK(px[0] == capb && px[1] == 0 && px[2] == 0 && px[3] == 0, "solid red wrong: %d %d %d %d", px[0], px[1], px[2], px[3]);
  r.post("/api/led", "{\"color\":\"#ffffff\",\"brightness\":1000}");   // also: over the top
  r.web.ledFrame(0, px.data());
  CHECK(px[0] == 0 && px[1] == 0 && px[2] == 0 && px[3] == capb, "white not on W: %d %d %d %d", px[0], px[1], px[2], px[3]);
  CHECK(top() <= 25, "LED cap broken: brightest byte %d", top());
  // off: everything dark, nothing else affected
  r.post("/api/led", "{\"mode\":\"off\"}");
  r.web.ledFrame(1234, px.data());
  CHECK(top() == 0, "off isn't dark");
  // follow ball
  r.post("/api/led", "{\"mode\":\"follow\",\"color\":\"#ff0000\"}");
  r.post("/api/move", "{\"x_mm\":100,\"y_mm\":0}");   // ball at angle 0
  r.run(6);
  r.web.ledFrame(0, px.data());
  int bright = 0;
  for (int i = 1; i < LED_COUNT; ++i) if (px[i * 4] > px[bright * 4]) bright = i;
  double ang = std::fmod(LED_ANGLE0_DEG + (LED_CCW ? 1 : -1) * 360.0 * bright / LED_COUNT + 360, 360);
  CHECK(ang < 7 || ang > 353, "follow: brightest LED at %.0f deg, ball at 0", ang);
  CHECK(px[(bright + LED_COUNT / 2) % LED_COUNT * 4] == 0, "follow: LED opposite the ball is lit");
  // mic: quiet room reads 0, loud reads 1, the motors' own noise reads 0 while they move
  r.web.setMicRms((float)MIC_RMS_QUIET);
  CHECK(r.web.micLevel() == 0, "quiet room reads %.2f", r.web.micLevel());
  r.web.setMicRms((float)MIC_RMS_LOUD);
  CHECK(r.web.micLevel() > 0.99, "loud room reads %.2f", r.web.micLevel());
  r.post("/api/move", "{\"x_mm\":-80,\"y_mm\":40}");
  r.run(0.3);
  r.web.setMicRms((float)MIC_RMS_MOTORS);
  CHECK(r.core.moving() && r.web.micLevel() == 0, "motor noise heard as sound: %.2f", r.web.micLevel());
  r.run(15);
  r.web.setMicRms((float)MIC_RMS_MOTORS);
  CHECK(r.web.micLevel() > 0.1, "same noise with the motors still reads %.2f", r.web.micLevel());
  // light follows sound: calm and dim when quiet, energetic and brighter when loud, changing gradually
  r.post("/api/led", "{\"mode\":\"solid\",\"brightness\":100,\"react\":true}");
  CHECK(!strcmp(r.web.ledMode(), "sound"), "react didn't pick the sound mode: %s", r.web.ledMode());
  r.web.setMicRms((float)MIC_RMS_QUIET);
  r.run(10);
  r.web.ledFrame(0, px.data());
  std::vector<uint8_t> quiet(px.begin(), px.begin() + 4);
  CHECK(quiet[2] > quiet[0], "quiet isn't calm blue: %d %d %d", quiet[0], quiet[1], quiet[2]);
  r.web.setMicRms((float)MIC_RMS_LOUD);
  r.run(0.1);
  CHECK(r.web.lightLevel() < 0.2, "LEDs jump with one loud reading: %.2f", r.web.lightLevel());
  r.run(10);
  r.web.ledFrame(0, px.data());
  CHECK(px[0] > px[2] && px[0] > quiet[2] && top() <= capb, "loud isn't red and brighter: %d %d %d", px[0], px[1], px[2]);
  r.post("/api/led", "{\"react\":false}");
  CHECK(!strcmp(r.web.ledMode(), "solid"), "react off didn't restore the mode: %s", r.web.ledMode());
  CHECK(r.get("/api/mic") == 200 && strstr(r.out, "\"level\":1.000"), "mic: %s", r.out);
  r.post("/api/sound", "{\"playing\":true,\"volume\":0.6,\"layers\":{\"rain\":0.7,\"ocean\":0.4},\"sleep_min\":30}");
  CHECK(r.web.takeSoundChange() && r.web.soundPlaying(), "sound change not seen");
  r.get("/api/status");
  CHECK(strstr(r.out, "\"layers\":{\"rain\":0.7,\"ocean\":0.4}"), "status: %s", r.out);
  CHECK(r.post("/api/nope", "{}") == 404, "unknown endpoint not 404");
  CHECK(r.post("/api/draw", "{\"pattern\":\"<script>\"}") == 400, "bad pattern accepted");
}

// Speed follows sound: quiet = slow, loud = fast, inside 5-15 RPM, changing gradually; off = the
// page's setting.
static void testSpeedFollowsSound() {
  Rig r;
  CHECK(r.post("/api/speed", "{\"rpm\":10,\"react\":true}") == 200 && r.field("speed_react") == "true", "react on: %s", r.out);
  r.web.setMicRms((float)MIC_RMS_QUIET);
  r.run(10);
  CHECK(r.web.targetRpm() == MOTOR_MIN_RPM, "quiet room: %.1f RPM", r.web.targetRpm());
  r.post("/api/draw", "{\"pattern\":\"rings\",\"detail\":5,\"loop\":true,\"smooth_after\":false}");
  r.run(4);
  double quiet_hi = 0;
  for (int i = 0; i < r.web.nodes(); ++i) quiet_hi = std::fmax(quiet_hi, r.web.nodeRpm(i));
  CHECK(quiet_hi <= MOTOR_MIN_RPM + 1e-3, "quiet plan cruises at %.2f RPM", quiet_hi);
  // a loud room: the plan speeds up, but over seconds, never past 15 RPM
  bool fast = false;
  double worst = 0;
  r.run(30, [&] {
    if (r.web.micLevel() < 1) {
      // the arm is moving, so keep the room clearly louder than the motors
      r.web.setMicRms((float)MIC_RMS_LOUD);
    }
    if (r.web.targetRpm() > 14) fast = true;
    worst = std::fmax(worst, std::fmax(r.max_rate[0], r.max_rate[1]));
  });
  CHECK(fast, "loud room never sped up: target %.1f", r.web.targetRpm());
  CHECK(worst <= MAX_STEP_RATE * 1.02, "over 15 RPM: %.0f steps/s", worst);
  CHECK(r.state() == "drawing", "drawing interrupted: %s", r.out);
  // off: back to the page's 10 RPM
  r.post("/api/speed", "{\"react\":false}");
  CHECK(r.web.targetRpm() == 10, "react off: %.1f RPM", r.web.targetRpm());
  CHECK(r.post("/api/speed", "{}") == 400, "empty speed accepted");
  CHECK(!r.errors() && !r.leaked(), "ERR or leaked reply on USB");
}

// Nothing moves before calibration; jogs and CAL get it there.
static void testCalibration() {
  Rig r(false);
  CHECK(r.state() == "not_calibrated", "starts as %s", r.out);
  CHECK(r.post("/api/draw", "{\"pattern\":\"rose\"}") == 409, "draw allowed before calibration");
  CHECK(r.post("/api/move", "{\"x_mm\":10,\"y_mm\":10}") == 409, "move allowed before calibration");
  CHECK(r.post("/api/home", "{}") == 409, "home allowed before calibration");
  int32_t a0 = r.hal.pos[0], b0 = r.hal.pos[1];
  CHECK(r.post("/api/jog", "{\"joint\":1,\"deg\":-10}") == 200, "jog refused: %s", r.out);
  CHECK(r.post("/api/jog", "{\"joint\":2,\"deg\":5}") == 409, "second jog accepted while the first runs");
  r.run(2);
  CHECK(r.hal.pos[0] - a0 == (int32_t)lround(-10 * STEPS_PER_DEG_A), "jog moved motor 1 by %d", r.hal.pos[0] - a0);
  CHECK(r.hal.pos[1] - b0 == (int32_t)lround(-10 * STEPS_PER_DEG_B), "coupled belt: motor 2 moved %d", r.hal.pos[1] - b0);
  CHECK(r.post("/api/jog", "{\"joint\":2,\"deg\":-400}") == 400, "huge jog accepted");
  CHECK(r.post("/api/calibrate", "{}") == 200 && r.field("calibrated") == "true", "calibrate failed: %s", r.out);
  CHECK(std::fabs(r.core.theta1() - CAL_THETA1_DEG) < 1e-6 && std::fabs(r.core.theta2() - CAL_THETA2_DEG) < 1e-6,
        "calibrated pose %.2f %.2f", r.core.theta1(), r.core.theta2());
  CHECK(r.post("/api/draw", "{\"pattern\":\"rose\",\"loop\":false}") == 200, "draw refused after calibration: %s", r.out);
  CHECK(!r.errors() && !r.leaked(), "ERR or leaked reply on USB");
}

// Speeds: 5–15 RPM only, ramps at the ends, the chosen RPM is the cruise speed.
static void testRpmAndRamps() {
  Rig r;
  CHECK(r.post("/api/draw", "{\"pattern\":\"spiral\",\"rpm\":3}") == 400, "3 RPM accepted");
  CHECK(r.post("/api/draw", "{\"pattern\":\"spiral\",\"rpm\":16}") == 400, "16 RPM accepted");
  CHECK(r.post("/api/speed", "{\"rpm\":20}") == 400, "speed 20 RPM accepted");
  CHECK(r.post("/api/draw", "{\"pattern\":\"spiral\",\"rpm\":12,\"detail\":3,\"loop\":false,\"smooth_after\":false}") == 200,
        "draw refused: %s", r.out);
  double lo = 1e9, hi = 0;
  for (int i = 0; i < r.web.nodes(); ++i) {
    lo = std::fmin(lo, r.web.nodeRpm(i));
    hi = std::fmax(hi, r.web.nodeRpm(i));
  }
  CHECK(lo >= MOTOR_MIN_RPM - 1e-3 && hi <= 12 + 1e-3, "planned RPM %.2f..%.2f, want 5..12", lo, hi);
  CHECK(hi > 11.5, "never reaches cruise: %.2f", hi);
  CHECK(r.web.nodeRpm(0) < 6 && r.web.nodeRpm(r.web.nodes() - 1) < 6, "no ramp at the ends: %.2f .. %.2f",
        r.web.nodeRpm(0), r.web.nodeRpm(r.web.nodes() - 1));
  // the ramp: neighbouring segments differ by what MOTOR_ACCEL_RPM_S allows
  // (a segment of s steps lasts at most s / 5 RPM, so the speed may change by accel * that)
  double worst = 0;
  int32_t pa = 0, pb = 0, qa, qb;
  double prev_steps = 0;
  r.core.motorTargets(r.core.theta1(), r.core.theta2(), &pa, &pb);
  const double k = STEPS_PER_MOTOR_REV / 60.0;
  for (int i = 0; i < r.web.nodes(); ++i) {
    r.core.motorTargets(r.web.node(i)[0], r.web.node(i)[1], &qa, &qb);
    double steps = std::fmax(std::abs(qa - pa), std::abs(qb - pb));
    if (i > 0) {
      double allowed = MOTOR_ACCEL_RPM_S * std::fmax(steps, prev_steps) / (MOTOR_MIN_RPM * k) + 0.05;
      worst = std::fmax(worst, std::fabs(r.web.nodeRpm(i) - r.web.nodeRpm(i - 1)) / allowed);
    }
    prev_steps = steps;
    pa = qa;
    pb = qb;
  }
  CHECK(worst <= 1.0, "speed changes %.2fx faster than MOTOR_ACCEL_RPM_S allows", worst);
  CHECK(r.post("/api/speed", "{\"rpm\":6}") == 200 && r.field("rpm") == "6.0", "speed change: %s", r.out);
  r.run(1500);
  CHECK(r.state() == "idle", "didn't finish: %s", r.out);
  CHECK(r.max_rate[0] <= MAX_STEP_RATE * 1.02 && r.max_rate[1] <= MAX_STEP_RATE * 1.02, "over 15 RPM");
}

// The page goes away: moves stop, drawings pause.
static void testLinkLoss() {
  Rig r;
  r.post("/api/move", "{\"x_mm\":-100,\"y_mm\":-60}");
  r.page = false;
  r.run(0.5);
  CHECK(r.core.moving(), "move didn't start");
  r.run(WEB_LINK_TIMEOUT_MS / 1000.0 + 0.5);
  CHECK(r.web.linkLost() && !r.core.moving(), "move kept going with no page");
  r.page = true;
  r.post("/api/draw", "{\"pattern\":\"rose\",\"loop\":false}");
  r.page = false;
  r.run(WEB_LINK_TIMEOUT_MS / 1000.0 + 1);
  CHECK(r.state() == "paused" && !r.core.moving(), "drawing not paused with no page: %s", r.out);
  r.page = true;
  CHECK(r.post("/api/pause", "{\"paused\":false}") == 200 && r.state() == "drawing", "resume: %s", r.out);
  CHECK(!r.errors() && !r.leaked(), "ERR or leaked reply on USB");
}

// A path drawn on the page: validated, then drawn through the same planner.
static void testCustomPath() {
  Rig r;
  CHECK(r.post("/api/path", "{\"path_mm\":[[0,0],[500,0]]}") == 400, "path outside the workspace accepted");
  CHECK(r.post("/api/path", "{\"path_mm\":[[0,0]]}") == 400, "one-point path accepted");
  CHECK(r.post("/api/path", "{\"path_mm\":[[0,\"x\"]]}") == 400, "bad path accepted");
  CHECK(r.post("/api/path", "{\"path_mm\":[[-100,-50],[100,-50],[100,50],[-100,50]],\"loop\":false,\"rpm\":10}") == 200,
        "square path refused: %s", r.out);
  CHECK(r.field("pattern") == "custom", "pattern is %s", r.out);
  double worst = 0;
  r.run(300, [&] {
    if (r.state() != "drawing" || r.field("progress") == "0.000") return;
    double x, y;
    r.web.ballXY(&x, &y);
    worst = std::fmax(worst, offPath(r.web, x, y));
  });
  CHECK(r.state() == "idle", "path didn't finish: %s", r.out);
  CHECK(worst < 1.0, "custom path strays %.2f mm", worst);
  double x, y;
  r.web.ballXY(&x, &y);
  CHECK(std::hypot(x + 100, y - 50) < 0.5, "path ended at (%.1f, %.1f)", x, y);
}

static void testStop() {
  Rig r;
  r.post("/api/draw", "{\"pattern\":\"spiro\"}");
  r.run(3);
  CHECK(r.post("/api/stop", "{}") == 200, "stop refused");
  r.run(0.1);
  double x0, y0, x1, y1;
  r.web.ballXY(&x0, &y0);
  r.run(2);
  r.web.ballXY(&x1, &y1);
  CHECK(r.state() == "idle" && std::hypot(x1 - x0, y1 - y0) < 1e-6, "still moving after stop: %s", r.out);
  CHECK(!r.core.latched(), "web stop latched the E-STOP");
  char a[17], b[17];
  r.web.lcdLines(0, "10.0.0.7", a, b);
  CHECK(strlen(a) == 16 && strlen(b) == 16 && !strncmp(a, "READY", 5), "LCD rows: [%s] [%s]", a, b);
}

int main() {
  testCalibration();
  testRpmAndRamps();
  testLinkLoss();
  testCustomPath();
  testStop();
  testEveryPattern();
  testPauseResume();
  testLoopSmoothDraw();
  testMoveHomeSmooth();
  testEstopRespected();
  testLedMicSoundStatus();
  testSpeedFollowsSound();
  printf("%d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
