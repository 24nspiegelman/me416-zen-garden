// zen_web.cpp: see zen_web.h.
#include "zen_web.h"
#include "config.h"

#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const double kPi = 3.14159265358979323846;
static const double kTau = 2 * kPi;
static const double kD2R = kPi / 180.0;
static const int kFill = 12;              // keep this many segments queued in the core (of 16)
static const double kSmoothSpeed = 120;   // mm/s for the smoothing spiral

WebConfig defaultWebConfig() {
  WebConfig c;
  c.l1 = LINK1_MM;
  c.l2 = LINK2_MM;
  c.t2_min = THETA2_MIN_DEG;
  c.t2_max = THETA2_MAX_DEG;
  c.pattern_r = PATTERN_R_MM;
  c.max_joint_speed = WEB_MAX_JOINT_DEG_S;
  c.travel_speed = WEB_TRAVEL_DEG_S;
  c.smooth_pitch = SMOOTH_PITCH_MM;
  c.led_count = LED_COUNT;
  c.led_angle0 = LED_ANGLE0_DEG;
  c.led_dir = LED_CCW ? 1.0 : -1.0;
  return c;
}

static double clampd(double v, double a, double b) { return v < a ? a : v > b ? b : v; }

// ---------------------------------------------------------------- tiny JSON reading
// The page sends small flat objects (the LED settings may sit inside "led"); keys are unique.

static const char* jkey(const char* body, const char* key) {
  if (!body) return nullptr;
  size_t kl = strlen(key);
  for (const char* p = strchr(body, '"'); p; p = strchr(p + 1, '"')) {
    if (strncmp(p + 1, key, kl) != 0 || p[1 + kl] != '"') continue;
    const char* q = p + 2 + kl;
    while (isspace((unsigned char)*q)) ++q;
    if (*q != ':') continue;
    ++q;
    while (isspace((unsigned char)*q)) ++q;
    return q;
  }
  return nullptr;
}
static bool jnum(const char* body, const char* key, double* v) {
  const char* p = jkey(body, key);
  if (!p) return false;
  char* e;
  double x = strtod(p, &e);
  if (e == p) return false;
  *v = x;
  return true;
}
static bool jbool(const char* body, const char* key, bool* v) {
  const char* p = jkey(body, key);
  if (!p) return false;
  if (!strncmp(p, "true", 4)) { *v = true; return true; }
  if (!strncmp(p, "false", 5)) { *v = false; return true; }
  return false;
}
static bool jstr(const char* body, const char* key, char* out, size_t cap) {
  const char* p = jkey(body, key);
  if (!p || *p != '"') return false;
  ++p;
  size_t n = 0;
  while (*p && *p != '"' && n + 1 < cap) out[n++] = *p++;
  out[n] = 0;
  return true;
}
// Copy a JSON object value ({...}) as it is, if it fits.
static bool jobj(const char* body, const char* key, char* out, size_t cap) {
  const char* p = jkey(body, key);
  if (!p || *p != '{') return false;
  int depth = 0;
  size_t n = 0;
  for (; *p; ++p) {
    if (n + 1 >= cap) return false;
    out[n++] = *p;
    if (*p == '{') ++depth;
    else if (*p == '}' && --depth == 0) break;
  }
  out[n] = 0;
  return depth == 0;
}
// Keep only [a-z0-9_]: values echoed back in JSON never need escaping.
static void sanitize(char* s) {
  char* w = s;
  for (char* r = s; *r; ++r)
    if (isalnum((unsigned char)*r) || *r == '_') *w++ = (char)tolower((unsigned char)*r);
  *w = 0;
}

// ---------------------------------------------------------------- patterns (same maths as the web page)
// Unit coordinates, x right and y DOWN (the page's canvas). The table frame flips y.

enum PatType { T_SPIRO, T_SPIRAL, T_RINGS, T_LISS, T_STAR, T_SQUARE, T_ROSE, T_RIPPLE, T_SMOOTH };

struct Gen {
  int type = T_SPIRO;
  int k = 5;
  int nv = 0;                 // polyline patterns (star, square)
  double v[64][2];
  double cum[64];
  double L = 0;
  double rmax = 1, turns = 1; // smoothing spiral
};

static int gcdi(int a, int b) { return b ? gcdi(b, a % b) : a; }

static void polyFinish(Gen& g) {
  g.cum[0] = 0;
  for (int i = 1; i < g.nv; ++i)
    g.cum[i] = g.cum[i - 1] + hypot(g.v[i][0] - g.v[i - 1][0], g.v[i][1] - g.v[i - 1][1]);
  g.L = g.cum[g.nv - 1];
}

static void genSetup(Gen& g, int type, int k) {
  g.type = type;
  g.k = k;
  if (type == T_STAR) {
    int p = k + 4, q = p >> 1;
    while (gcdi(p, q) > 1) --q;
    g.nv = p + 1;
    for (int i = 0; i <= p; ++i) {
      double a = i * q * kTau / p - kPi / 2;
      g.v[i][0] = .96 * cos(a);
      g.v[i][1] = .96 * sin(a);
    }
    polyFinish(g);
  } else if (type == T_SQUARE) {
    int T = k + 3;
    static const int D[4][2] = {{1, 0}, {0, -1}, {-1, 0}, {0, 1}};
    double x = 0, y = 0;
    g.nv = 0;
    g.v[g.nv][0] = 0; g.v[g.nv][1] = 0; ++g.nv;
    for (int i = 0; i < 4 * T && g.nv < 64; ++i) {
      int l = i / 2 + 1;
      x += D[i % 4][0] * l;
      y += D[i % 4][1] * l;
      g.v[g.nv][0] = x; g.v[g.nv][1] = y; ++g.nv;
    }
    double xmin = 1e9, xmax = -1e9, ymin = 1e9, ymax = -1e9;
    for (int i = 0; i < g.nv; ++i) {
      xmin = fmin(xmin, g.v[i][0]); xmax = fmax(xmax, g.v[i][0]);
      ymin = fmin(ymin, g.v[i][1]); ymax = fmax(ymax, g.v[i][1]);
    }
    double cx = (xmax + xmin) / 2, cy = (ymax + ymin) / 2;
    double m = fmax(fmax(xmax - cx, cx - xmin), fmax(ymax - cy, cy - ymin));
    for (int i = 0; i < g.nv; ++i) {
      g.v[i][0] = (g.v[i][0] - cx) / m * .95;
      g.v[i][1] = (g.v[i][1] - cy) / m * .95;
    }
    polyFinish(g);
  }
}

static void genEval(const Gen& g, double t, double* x, double* y) {
  const int k = g.k;
  switch (g.type) {
    case T_SPIRO: {
      double a = kTau * t, m = k + 2, s = .34;
      *x = (1 - s) * cos(a) + s * cos(m * a);
      *y = (1 - s) * sin(a) - s * sin(m * a);
      return;
    }
    case T_SPIRAL: {
      double a = kTau * t * (1.5 + k * .7), r = .06 + .94 * t;
      *x = r * cos(a); *y = r * sin(a);
      return;
    }
    case T_RINGS: {
      int n = k + 2;
      double u = t * n;
      int i = (int)floor(u);
      if (i > n - 1) i = n - 1;
      double f = u - i;
      auto R = [n](int j) { return .14 + .84 * (j < n - 1 ? j : n - 1) / (double)(n - 1); };
      double r = R(i) + (R(i + 1) - R(i)) * fmax(0.0, (f - .85) / .15), a = kTau * f;
      *x = r * cos(a); *y = r * sin(a);
      return;
    }
    case T_LISS: {
      static const int Q[5][2] = {{3, 2}, {3, 4}, {5, 4}, {5, 6}, {7, 6}};
      int qi = (k - 1) >> 1;
      if (qi > 4) qi = 4;
      if (qi < 0) qi = 0;
      double a = kTau * t;
      *x = .95 * sin(Q[qi][0] * a + 1.57);
      *y = .95 * sin(Q[qi][1] * a);
      return;
    }
    case T_STAR:
    case T_SQUARE: {
      double s = t * g.L;
      int i = 1;
      while (i < g.nv - 1 && g.cum[i] < s) ++i;
      double seg = g.cum[i] - g.cum[i - 1];
      double f = (s - g.cum[i - 1]) / (seg != 0 ? seg : 1);
      *x = g.v[i - 1][0] + (g.v[i][0] - g.v[i - 1][0]) * f;
      *y = g.v[i - 1][1] + (g.v[i][1] - g.v[i - 1][1]) * f;
      return;
    }
    case T_ROSE: {
      int m = (int)floor(k / 2.0 + 0.5) + 1;     // JavaScript Math.round
      double a = kPi * t * (m % 2 ? 1 : 2), r = .95 * cos(m * a);
      *x = r * cos(a); *y = r * sin(a);
      return;
    }
    case T_RIPPLE: {
      double a = kTau * t * 3, r = .25 + .7 * t + .07 * sin(a * (k + 2));
      *x = r * cos(a); *y = r * sin(a);
      return;
    }
    default: {   // T_SMOOTH: an even spiral from the centre to the edge
      double r = g.rmax * t, a = kTau * g.turns * t;
      *x = r * cos(a); *y = r * sin(a);
      return;
    }
  }
}

// Dense samples, rotated and scaled, then resampled evenly by arc length into M + 1 points in
// table mm (the page's build()). Two passes, so nothing dense is stored.
static int resample(const Gen& g, double rot_deg, double size, double R, int max_m,
                    float (*out)[2], int cap) {
  const int N = 2400;
  const double c = cos(rot_deg * kD2R), s = sin(rot_deg * kD2R);
  auto dense = [&](int i, double* X, double* Y) {
    double x, y;
    genEval(g, (double)i / N, &x, &y);
    *X = (x * c - y * s) * size;
    *Y = (x * s + y * c) * size;
  };
  double L = 0, px, py;
  dense(0, &px, &py);
  for (int i = 1; i <= N; ++i) {
    double x, y;
    dense(i, &x, &y);
    L += hypot(x - px, y - py);
    px = x; py = y;
  }
  int M = (int)lround(L * R / 3);
  if (M < 2) M = 2;
  if (M > max_m) M = max_m;
  if (M + 1 > cap) M = cap - 1;
  double ax, ay, bx, by, ca = 0, cb;
  dense(0, &ax, &ay);
  dense(1, &bx, &by);
  cb = hypot(bx - ax, by - ay);
  int j = 1;
  for (int i = 0; i <= M; ++i) {
    double target = L * i / M;
    while (j < N && cb < target) {
      ax = bx; ay = by; ca = cb;
      ++j;
      dense(j, &bx, &by);
      cb = ca + hypot(bx - ax, by - ay);
    }
    double f = (target - ca) / ((cb - ca) != 0 ? (cb - ca) : 1);
    if (f < 0) f = 0;
    if (f > 1) f = 1;
    double X = ax + (bx - ax) * f, Y = ay + (by - ay) * f;
    out[i][0] = (float)(X * R);
    out[i][1] = (float)(-Y * R);   // screen y down -> table y up
  }
  return M + 1;
}

static int patType(const char* name) {
  static const char* kNames[] = {"spiro", "spiral", "rings", "liss", "star", "square", "rose", "ripple"};
  for (int i = 0; i < 8; ++i)
    if (!strcmp(name, kNames[i])) return i;
  return -1;
}

int ZenWeb::build(const Draw& d) {
  Gen g;
  genSetup(g, patType(d.pat), d.detail);
  return resample(g, d.rot, d.size / 100.0, cfg_.pattern_r, 900, pts_, kMaxPoints);
}

int ZenWeb::buildSmooth() {
  Gen g;
  g.type = T_SMOOTH;
  g.rmax = .97;
  g.turns = g.rmax * cfg_.pattern_r / cfg_.smooth_pitch;
  return resample(g, 0, 1, cfg_.pattern_r, kMaxPoints - 1, pts_, kMaxPoints);
}

// ---------------------------------------------------------------- kinematics

void ZenWeb::ik(double x, double y, double prev_t1, double* t1, double* t2) const {
  const double l1 = cfg_.l1, l2 = cfg_.l2;
  double rmin = sqrt(l1 * l1 + l2 * l2 + 2 * l1 * l2 * cos(cfg_.t2_max * kD2R)) + .05;
  double rmax = sqrt(l1 * l1 + l2 * l2 + 2 * l1 * l2 * cos(cfg_.t2_min * kD2R)) - .05;
  double r = hypot(x, y);
  if (r < 1e-6) { x = rmin; y = 0; r = rmin; }
  double rc = clampd(r, rmin, rmax);
  x *= rc / r; y *= rc / r; r = rc;
  double b = acos(clampd((r * r - l1 * l1 - l2 * l2) / (2 * l1 * l2), -1, 1));
  double a = (atan2(y, x) - atan2(l2 * sin(b), l1 + l2 * cos(b))) / kD2R;
  a += 360.0 * round((prev_t1 - a) / 360.0);    // θ1 is cumulative: take the nearest copy
  *t1 = a;
  *t2 = clampd(b / kD2R, cfg_.t2_min, cfg_.t2_max);
}

void ZenWeb::fk(double t1, double t2, double* x, double* y) const {
  *x = cfg_.l1 * cos(t1 * kD2R) + cfg_.l2 * cos((t1 + t2) * kD2R);
  *y = cfg_.l1 * sin(t1 * kD2R) + cfg_.l2 * sin((t1 + t2) * kD2R);
}

void ZenWeb::ballXY(double* x, double* y) const { fk(core_.theta1(), core_.theta2(), x, y); }

// ---------------------------------------------------------------- jobs

ZenWeb::ZenWeb(ZenCore& core, const WebConfig& cfg) : core_(core), cfg_(cfg) {
  strcpy(draw_.pat, "spiro");
  draw_.detail = 5;
  draw_.speed = 90;
  draw_.size = 90;
  draw_.rot = 0;
  draw_.loop = true;
  draw_.smooth_after = true;
}

void ZenWeb::sendLine(const char* fmt, ...) {
  char buf[ZenCore::kLineMax + 1];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  core_.handleLine(buf);
}

// Halt what we started. Never touches an E-STOP someone else latched.
void ZenWeb::stopCore() {
  if (core_.latched()) return;
  ++expect_stop_;
  sendLine("STOP");
  ++expect_clear_;
  sendLine("CLEAR");
}

void ZenWeb::cancel() {
  bool busy = (phase_ == P_RUN && sent_ > done_) || man_seq_ != 0 || phase_ == P_HOMING;
  if (busy) stopCore();
  phase_ = P_IDLE;
  man_seq_ = 0;
  man_pending_ = false;
  expect_home_ = false;
}

void ZenWeb::startJob(uint32_t now_ms) {
  (void)now_ms;
  sent_ = done_ = 0;
  first_seq_ = seq_;
  seq_ += (uint32_t)n_ + 1;
  last_t1_ = core_.theta1();
  last_t2_ = core_.theta2();
  fk(last_t1_, last_t2_, &last_x_, &last_y_);
  error_[0] = 0;
  phase_ = n_ > 0 ? P_RUN : P_IDLE;
}

void ZenWeb::startDraw() {
  smoothing_ = false;
  n_ = build(draw_);
  job_speed_ = draw_.speed;
  startJob(now_ms_);
}

void ZenWeb::startSmooth(bool then_draw) {
  smoothing_ = true;
  then_draw_ = then_draw;
  n_ = buildSmooth();
  job_speed_ = kSmoothSpeed;
  startJob(now_ms_);
}

// Point i of the job as one MOVEJ. Joint speed is set so the ball moves at the job's speed
// along the segment; point 0 is the travel from wherever the arm is.
void ZenWeb::sendPoint(int i) {
  double x = pts_[i][0], y = pts_[i][1], t1, t2;
  ik(x, y, last_t1_, &t1, &t2);
  double dj = fmax(fabs(t1 - last_t1_), fabs(t2 - last_t2_));
  double spd;
  if (i == 0) {
    spd = cfg_.travel_speed;
  } else {
    double d = hypot(x - last_x_, y - last_y_);
    spd = d > 1e-6 ? dj * job_speed_ / d : cfg_.max_joint_speed;
  }
  spd = clampd(spd, 0.5, cfg_.max_joint_speed);
  last_t1_ = t1; last_t2_ = t2; last_x_ = x; last_y_ = y;
  sendLine("MOVEJ %lu %.4f %.4f %.3f", (unsigned long)(first_seq_ + (uint32_t)i), t1, t2, spd);
}

void ZenWeb::tick(uint32_t now_ms) {
  now_ms_ = now_ms;
  if (phase_ == P_RUN) {
    while (phase_ == P_RUN && sent_ < n_ && core_.queued() < kFill) sendPoint(sent_++);
    if (phase_ == P_RUN && done_ >= n_) {
      if (smoothing_ && then_draw_) startDraw();
      else if (!smoothing_ && draw_.loop) { phase_ = P_HOLD; hold_until_ = now_ms + 1500; }
      else phase_ = P_IDLE;
    }
  } else if (phase_ == P_HOLD && (int32_t)(now_ms - hold_until_) >= 0) {
    if (draw_.smooth_after) startSmooth(true);
    else startDraw();
  }
  // Manual moves: always head for the newest target, one segment at a time.
  if (man_pending_ && man_seq_ == 0 && phase_ == P_IDLE && core_.queued() == 0) {
    double t1, t2;
    ik(man_x_, man_y_, core_.theta1(), &t1, &t2);
    man_pending_ = false;
    man_seq_ = seq_++;
    sendLine("MOVEJ %lu %.4f %.4f %.3f", (unsigned long)man_seq_, t1, t2, cfg_.max_joint_speed);
  }
}

bool ZenWeb::onCoreLine(const char* line) {
  char word[8] = "";
  unsigned long seq = 0;
  int n = sscanf(line, "%7s %lu", word, &seq);
  if (n == 2 && seq >= kSeqBase && (!strcmp(word, "OK") || !strcmp(word, "DONE") || !strcmp(word, "ERR"))) {
    bool in_job = seq >= first_seq_ && seq < first_seq_ + (unsigned long)n_;
    if (!strcmp(word, "DONE")) {
      if (seq == man_seq_) man_seq_ = 0;
      else if (in_job && phase_ == P_RUN) {
        int d = (int)(seq - first_seq_) + 1;
        if (d > done_) done_ = d;
      }
    } else if (!strcmp(word, "ERR")) {
      const char* reason = strchr(line + 4, ' ');
      snprintf(error_, sizeof error_, "arm refused a move:%s", reason ? reason : "");
      if (seq == man_seq_) man_seq_ = 0;
      if (in_job) phase_ = P_IDLE;
    }
    return true;   // ours: keep it off the USB link
  }
  if (!strcmp(line, "STOPPED") && expect_stop_ > 0) { --expect_stop_; return true; }
  if (!strcmp(line, "OK CLEAR") && expect_clear_ > 0) { --expect_clear_; return true; }
  if (expect_home_) {
    if (!strcmp(line, "OK HOME")) return true;
    if (!strcmp(line, "HOMED")) { expect_home_ = false; phase_ = P_IDLE; return true; }
    if (!strncmp(line, "ERR HOME", 8)) {
      expect_home_ = false;
      phase_ = P_IDLE;
      snprintf(error_, sizeof error_, "homing failed:%s", line + 8);
      return true;
    }
  }
  return false;
}

// ---------------------------------------------------------------- HTTP

static int fail(char* out, size_t cap, int code, const char* msg) {
  snprintf(out, cap, "{\"ok\":false,\"error\":\"%s\"}", msg);
  return code;
}

void ZenWeb::parseLed(const char* body) {
  char s[12];
  if (jstr(body, "mode", s, sizeof s)) {
    sanitize(s);
    if (!strcmp(s, "solid") || !strcmp(s, "breathe") || !strcmp(s, "rainbow") || !strcmp(s, "follow"))
      strcpy(led_mode_, s);
  }
  if (jstr(body, "color", s, sizeof s) && s[0] == '#' && strlen(s) == 7) {
    unsigned long v = strtoul(s + 1, nullptr, 16);
    led_r_ = (uint8_t)(v >> 16); led_g_ = (uint8_t)(v >> 8); led_b_ = (uint8_t)v;
  }
  double b;
  if (jnum(body, "brightness", &b)) led_bright_ = (int)clampd(b, 0, 100);
}

const char* ZenWeb::phaseName() const {
  if (core_.latched()) return "stopped";
  switch (phase_) {
    case P_RUN: return smoothing_ ? "smoothing" : "drawing";
    case P_HOLD: return "between_drawings";
    case P_PAUSED: return "paused";
    case P_HOMING: return "homing";
    default: return man_seq_ || man_pending_ ? "moving" : "idle";
  }
}

int ZenWeb::status(char* out, size_t cap) const {
  double x, y;
  ballXY(&x, &y);
  double prog = n_ > 0 ? (double)done_ / n_ : 0;
  snprintf(out, cap,
           "{\"ok\":true,\"state\":\"%s\",\"pattern\":\"%s\",\"progress\":%.3f,\"error\":\"%s\","
           "\"theta1\":%.2f,\"theta2\":%.2f,\"x_mm\":%.1f,\"y_mm\":%.1f,\"homed\":%s,\"latched\":%s,"
           "\"led\":{\"mode\":\"%s\",\"color\":\"#%02x%02x%02x\",\"brightness\":%d},"
           "\"sound\":{\"playing\":%s,\"volume\":%.2f,\"sleep_min\":%d,\"layers\":%s},\"mic\":%.3f}",
           phaseName(), smoothing_ ? "smooth" : (have_draw_ ? draw_.pat : ""), prog, error_,
           core_.theta1(), core_.theta2(), x, y, core_.homed() ? "true" : "false",
           core_.latched() ? "true" : "false", led_mode_, led_r_, led_g_, led_b_, led_bright_,
           sound_playing_ ? "true" : "false", sound_volume_, sound_sleep_min_, sound_layers_, mic_);
  return 200;
}

int ZenWeb::handle(const char* method, const char* path, const char* body, char* out, size_t cap) {
  bool get = !strcmp(method, "GET");
  if (!strcmp(path, "/api/status")) return status(out, cap);
  if (!strcmp(path, "/api/mic")) { snprintf(out, cap, "{\"level\":%.3f}", mic_); return 200; }
  if (get) return fail(out, cap, 405, "use POST");

  if (!strcmp(path, "/api/led")) { parseLed(body); return status(out, cap); }
  if (!strcmp(path, "/api/sound")) {
    bool b;
    double v;
    char layers[sizeof sound_layers_];
    if (jbool(body, "playing", &b)) sound_playing_ = b;
    if (jnum(body, "volume", &v)) sound_volume_ = (float)clampd(v, 0, 2);
    if (jnum(body, "sleep_min", &v)) sound_sleep_min_ = (int)clampd(v, 0, 600);
    if (jobj(body, "layers", layers, sizeof layers)) {
      // keep it only if it's plain names and numbers (it is echoed into the status JSON)
      bool clean = true;
      for (const char* p = layers; *p; ++p)
        if (!(isalnum((unsigned char)*p) || strchr("{}\":,._- ", *p))) clean = false;
      if (clean) strcpy(sound_layers_, layers);
    }
    sound_changed_ = true;
    return status(out, cap);
  }
  if (!strcmp(path, "/api/pause")) {
    bool paused = true;
    jbool(body, "paused", &paused);
    if (paused && phase_ == P_RUN) {
      stopCore();
      sent_ = done_;
      phase_ = P_PAUSED;
    } else if (!paused && phase_ == P_PAUSED) {
      if (core_.latched()) return fail(out, cap, 409, "the arm is E-stopped; clear it in the desktop app");
      sent_ = done_;
      last_t1_ = core_.theta1();
      last_t2_ = core_.theta2();
      fk(last_t1_, last_t2_, &last_x_, &last_y_);
      phase_ = P_RUN;
    }
    return status(out, cap);
  }
  if (!strcmp(path, "/api/stop")) { cancel(); return status(out, cap); }

  // Everything below moves the arm.
  if (core_.latched()) return fail(out, cap, 409, "the arm is E-stopped; clear it in the desktop app");
  if (!strcmp(path, "/api/draw")) {
    char pat[12];
    double v;
    bool b;
    if (jstr(body, "pattern", pat, sizeof pat)) {
      sanitize(pat);
      if (patType(pat) < 0) return fail(out, cap, 400, "unknown pattern");
      strcpy(draw_.pat, pat);
    }
    if (jnum(body, "detail", &v)) draw_.detail = (int)clampd(v, 1, 10);
    if (jnum(body, "speed_mm_s", &v)) draw_.speed = clampd(v, 5, 400);
    if (jnum(body, "size_pct", &v)) draw_.size = clampd(v, 10, 100);
    if (jnum(body, "rotation_deg", &v)) draw_.rot = v;
    if (jbool(body, "loop", &b)) draw_.loop = b;
    if (jbool(body, "smooth_after", &b)) draw_.smooth_after = b;
    if (jkey(body, "led")) parseLed(body);
    have_draw_ = true;
    cancel();
    startDraw();
    return status(out, cap);
  }
  if (!strcmp(path, "/api/smooth")) { cancel(); startSmooth(false); return status(out, cap); }
  if (!strcmp(path, "/api/home")) {
    cancel();
    expect_home_ = true;
    phase_ = P_HOMING;
    sendLine("HOME");
    return status(out, cap);
  }
  if (!strcmp(path, "/api/move")) {
    double x, y, t1, t2;
    if (jnum(body, "x_mm", &x) && jnum(body, "y_mm", &y)) {
      // use the point, not the page's θ1: the page's θ1 count can differ from the arm's by turns
    } else if (jnum(body, "theta1_deg", &t1) && jnum(body, "theta2_deg", &t2)) {
      fk(t1, t2, &x, &y);
    } else {
      return fail(out, cap, 400, "send x_mm and y_mm");
    }
    if (phase_ != P_IDLE) cancel();
    man_x_ = x;
    man_y_ = y;
    man_pending_ = true;
    return status(out, cap);
  }
  return fail(out, cap, 404, "unknown endpoint");
}

// ---------------------------------------------------------------- LED ring

static void hsv(double h, double s, double v, double* r, double* g, double* b) {
  h = fmod(h, 360.0);
  if (h < 0) h += 360;
  double c = v * s, x = c * (1 - fabs(fmod(h / 60.0, 2) - 1)), m = v - c;
  double rr = 0, gg = 0, bb = 0;
  if (h < 60) { rr = c; gg = x; } else if (h < 120) { rr = x; gg = c; } else if (h < 180) { gg = c; bb = x; }
  else if (h < 240) { gg = x; bb = c; } else if (h < 300) { rr = x; bb = c; } else { rr = c; bb = x; }
  *r = rr + m; *g = gg + m; *b = bb + m;
}

void ZenWeb::ledFrame(uint32_t now_ms, uint8_t* rgb) const {
  const int n = cfg_.led_count;
  const double t = now_ms / 1000.0;
  double level = led_bright_ / 100.0 * LED_MAX_LEVEL;
  if (!strcmp(led_mode_, "breathe")) level *= .35 + .65 * pow(sin(t * 1.6), 2);
  double bx, by;
  ballXY(&bx, &by);
  const double ball = atan2(by, bx) / kD2R;
  for (int i = 0; i < n; ++i) {
    double r = led_r_ / 255.0, g = led_g_ / 255.0, b = led_b_ / 255.0, k = level;
    double ang = cfg_.led_angle0 + cfg_.led_dir * 360.0 * i / n;   // this LED, deg from +x
    if (!strcmp(led_mode_, "rainbow")) {
      hsv(ang + t * 45, .85, 1, &r, &g, &b);
    } else if (!strcmp(led_mode_, "follow")) {
      double d = fabs(fmod(ang - ball + 540.0, 360.0) - 180.0);   // 0..180 from the ball
      k *= fmax(0.0, 1 - d / 40.0);
    }
    rgb[i * 3 + 0] = (uint8_t)lround(clampd(r * k, 0, 1) * 255);
    rgb[i * 3 + 1] = (uint8_t)lround(clampd(g * k, 0, 1) * 255);
    rgb[i * 3 + 2] = (uint8_t)lround(clampd(b * k, 0, 1) * 255);
  }
}
