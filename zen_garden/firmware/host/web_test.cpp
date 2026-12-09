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
  char out[1024];

  Rig() { core.begin(0); hal.web = &web; }
  void run(double seconds, const std::function<void()>& each_ms = nullptr) {
    for (long i = 0, n = (long)(seconds * 1000); i < n; ++i) {
      hal.advance(0.001);
      us += 1000;
      core.tick((uint32_t)us);
      web.tick((uint32_t)(us / 1000));
      if (each_ms) each_ms();
    }
  }
  int post(const char* path, const char* body) { return web.handle("POST", path, body, out, sizeof out); }
  int get(const char* path) { return web.handle("GET", path, nullptr, out, sizeof out); }
  std::string state() {
    get("/api/status");
    const char* p = strstr(out, "\"state\":\"");
    if (!p) return "?";
    p += 9;
    return std::string(p, strchr(p, '"'));
  }
  bool leaked() const {   // any of the web's own replies reaching USB
    for (auto& l : hal.usb)
      if (l.find("200000") != std::string::npos || l == "STOPPED" || l == "OK CLEAR" || l == "HOMED") return true;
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
  const double rmax = LINK1_MM + LINK2_MM - 0.05;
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
               "{\"cmd\":\"draw\",\"pattern\":\"%s\",\"speed_mm_s\":400,\"size_pct\":100,\"detail\":%d,"
               "\"rotation_deg\":30,\"loop\":false,\"smooth_after\":false,"
               "\"led\":{\"mode\":\"breathe\",\"color\":\"#e9b86b\",\"brightness\":80}}", p, detail);
      CHECK(r.post("/api/draw", body) == 200, "%s draw refused: %s", p, r.out);
      double worst = 0, maxr = 0;
      bool started = false;
      long ms = 0, finished_ms = 0, samples = 0;
      r.run(600, [&] {
        if (++ms % 50) return;
        std::string s = r.state();
        if (s == "idle" && !finished_ms) finished_ms = ms;
        if (s == "drawing") {
          ++samples;
          double x, y;
          r.web.ballXY(&x, &y);
          double rr = std::hypot(x, y);
          maxr = std::fmax(maxr, rr);
          // skip the travel to the start (point 0) and the few mm round the centre where IK clamps
          if (!started && !strstr(r.out, "\"progress\":0.000")) started = true;
          if (started && rr > 12) worst = std::fmax(worst, offPath(r.web, x, y));
        }
      });
      if (detail == 5)
        printf("  %-7s detail 5: %4d points, drawn in %5.1f s (sim), %5ld samples, worst %.2f mm off, max r %.1f mm\n",
               p, r.web.points(), finished_ms / 1000.0, samples, worst, maxr);
      CHECK(r.state() == "idle", "%s/%d didn't finish: %s", p, detail, r.out);
      CHECK(strstr(r.out, "\"progress\":1.000"), "%s/%d progress not 1: %s", p, detail, r.out);
      CHECK(worst < 1.0, "%s/%d ball strays %.2f mm off the pattern", p, detail, worst);
      CHECK(maxr < 141, "%s/%d ball out to r=%.1f mm", p, detail, maxr);
      CHECK(!r.errors() && !r.leaked(), "%s/%d: ERR or leaked reply on USB", p, detail);
    }
}

static void testPauseResume() {
  Rig r;
  r.post("/api/draw", "{\"pattern\":\"rose\",\"speed_mm_s\":60,\"detail\":5,\"loop\":false}");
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
  r.run(300);
  CHECK(r.state() == "idle" && strstr(r.out, "\"progress\":1.000"), "didn't finish after resume: %s", r.out);
  CHECK(!r.errors() && !r.leaked(), "ERR or leaked reply on USB");
}

static void testLoopSmoothDraw() {
  Rig r;
  r.post("/api/draw", "{\"pattern\":\"spiral\",\"speed_mm_s\":400,\"detail\":1,\"loop\":true,\"smooth_after\":true}");
  bool smoothed = false, drew_again = false;
  std::string last;
  r.run(900, [&] {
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
  r.run(8);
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
  r.run(8);
  r.web.ballXY(&x, &y);
  CHECK(std::hypot(x + 100, y - 80) < 0.3, "drag ended at (%.1f, %.1f)", x, y);
  CHECK(r.post("/api/home", "{}") == 200, "home refused");
  r.run(20);
  CHECK(r.state() == "idle", "home didn't finish: %s", r.out);
  CHECK(r.post("/api/smooth", "{}") == 200 && r.state() == "smoothing", "smooth didn't start: %s", r.out);
  r.run(400);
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
  r.post("/api/led", "{\"mode\":\"solid\",\"color\":\"#ff0000\",\"brightness\":100}");
  std::vector<uint8_t> px(LED_COUNT * 3);
  r.web.ledFrame(0, px.data());
  CHECK(px[0] == (uint8_t)lround(255 * LED_MAX_LEVEL) && px[1] == 0 && px[2] == 0, "solid red wrong: %d %d %d", px[0], px[1], px[2]);
  r.post("/api/led", "{\"mode\":\"follow\"}");
  r.post("/api/move", "{\"x_mm\":100,\"y_mm\":0}");   // ball at angle 0
  r.run(6);
  r.web.ledFrame(0, px.data());
  int bright = 0;
  for (int i = 1; i < LED_COUNT; ++i) if (px[i * 3] > px[bright * 3]) bright = i;
  double ang = std::fmod(LED_ANGLE0_DEG + (LED_CCW ? 1 : -1) * 360.0 * bright / LED_COUNT + 360, 360);
  CHECK(ang < 7 || ang > 353, "follow: brightest LED at %.0f deg, ball at 0", ang);
  CHECK(px[(bright + LED_COUNT / 2) % LED_COUNT * 3] == 0, "follow: LED opposite the ball is lit");
  r.web.setMicLevel(0.42f);
  CHECK(r.get("/api/mic") == 200 && !strcmp(r.out, "{\"level\":0.420}"), "mic: %s", r.out);
  r.post("/api/sound", "{\"playing\":true,\"volume\":0.6,\"layers\":{\"rain\":0.7,\"ocean\":0.4},\"sleep_min\":30}");
  CHECK(r.web.takeSoundChange() && r.web.soundPlaying(), "sound change not seen");
  r.get("/api/status");
  CHECK(strstr(r.out, "\"layers\":{\"rain\":0.7,\"ocean\":0.4}"), "status: %s", r.out);
  CHECK(r.post("/api/nope", "{}") == 404, "unknown endpoint not 404");
  CHECK(r.post("/api/draw", "{\"pattern\":\"<script>\"}") == 400, "bad pattern accepted");
}

int main() {
  testEveryPattern();
  testPauseResume();
  testLoopSmoothDraw();
  testMoveHomeSmooth();
  testEstopRespected();
  testLedMicSoundStatus();
  printf("%d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
