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
static const double kTravelStepDeg = 2.0; // travel is split into joint moves of at most this

WebConfig defaultWebConfig() {
  WebConfig c;
  c.l1 = LINK1_MM;
  c.l2 = LINK2_MM;
  c.t2_min = THETA2_MIN_DEG;
  c.t2_max = THETA2_MAX_DEG;
  c.pattern_r = PATTERN_R_MM;
  c.workspace_r = WORKSPACE_R_MM;
  c.smooth_pitch = SMOOTH_PITCH_MM;
  c.rpm_min = MOTOR_MIN_RPM;
  c.rpm_default = MOTOR_DEFAULT_RPM;
  c.rpm_max = MOTOR_MAX_RPM;
  c.accel_rpm_s = MOTOR_ACCEL_RPM_S;
  c.steps_per_motor_rev = STEPS_PER_MOTOR_REV;
  c.jog_max = JOG_MAX_DEG;
  c.link_timeout_ms = WEB_LINK_TIMEOUT_MS;
  c.draw_offline = WEB_DRAW_WHEN_OFFLINE != 0;
  c.led_count = LED_COUNT;
  c.led_angle0 = LED_ANGLE0_DEG;
  c.led_dir = LED_CCW ? 1.0 : -1.0;
  c.led_max_level = LED_MAX_LEVEL;
  c.mic_quiet = MIC_RMS_QUIET;
  c.mic_loud = MIC_RMS_LOUD;
  c.mic_motors = MIC_RMS_MOTORS;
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
  if (d.custom) {
    // The page's points, evenly every ~3 mm, so long straight strokes stay straight in the sand
    // (one long joint-space move would bow).
    double L = 0;
    for (int i = 1; i < n_custom_; ++i) L += hypot(custom_[i][0] - custom_[i - 1][0], custom_[i][1] - custom_[i - 1][1]);
    int M = (int)lround(L / 3);
    if (M < 1) M = 1;
    if (M > kMaxPoints - 1) M = kMaxPoints - 1;
    int j = 1;
    double ca = 0, cb = hypot(custom_[1][0] - custom_[0][0], custom_[1][1] - custom_[0][1]);
    for (int i = 0; i <= M; ++i) {
      double target = L * i / M;
      while (j < n_custom_ - 1 && cb < target) {
        ++j;
        ca = cb;
        cb += hypot(custom_[j][0] - custom_[j - 1][0], custom_[j][1] - custom_[j - 1][1]);
      }
      double f = clampd((target - ca) / (cb - ca > 0 ? cb - ca : 1), 0, 1);
      pts_[i][0] = (float)(custom_[j - 1][0] + (custom_[j][0] - custom_[j - 1][0]) * f);
      pts_[i][1] = (float)(custom_[j - 1][1] + (custom_[j][1] - custom_[j - 1][1]) * f);
    }
    return M + 1;
  }
  Gen g;
  genSetup(g, patType(d.pat), d.detail);
  return resample(g, d.rot, d.size / 100.0, cfg_.pattern_r, 900, pts_, kMaxPoints);
}

int ZenWeb::buildSmooth() {
  Gen g;
  g.type = T_SMOOTH;
  g.rmax = .97 * fmin(1.0, cfg_.workspace_r / cfg_.pattern_r);
  g.turns = g.rmax * cfg_.pattern_r / cfg_.smooth_pitch;
  return resample(g, 0, 1, cfg_.pattern_r, kMaxPoints - 1, pts_, kMaxPoints);
}

// ---------------------------------------------------------------- kinematics

// Joint angles for the ball at (x, y) mm. Targets beyond the workspace radius (or the arm's
// reach) are pulled in to it along their own direction; θ1 takes the turn nearest prev_t1.
void ZenWeb::ik(double x, double y, double prev_t1, double* t1, double* t2) const {
  const double l1 = cfg_.l1, l2 = cfg_.l2;
  double rmin = sqrt(l1 * l1 + l2 * l2 + 2 * l1 * l2 * cos(cfg_.t2_max * kD2R)) + .05;
  double reach = sqrt(l1 * l1 + l2 * l2 + 2 * l1 * l2 * cos(cfg_.t2_min * kD2R)) - .05;
  double rmax = fmin(reach, cfg_.workspace_r - 1.0);   // 1 mm margin: the joint-space line between
                                                       // two edge points bulges out slightly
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

// ---------------------------------------------------------------- planning

ZenWeb::ZenWeb(ZenCore& core, const WebConfig& cfg) : core_(core), cfg_(cfg) {
  strcpy(draw_.pat, "spiro");
  draw_.detail = 5;
  draw_.rpm = cfg_.rpm_default;
  draw_.size = 90;
  draw_.rot = 0;
  draw_.loop = true;
  draw_.smooth_after = true;
  draw_.custom = false;
}

// Joint-space straight line from (c1, c2) to (t1, t2), in pieces of at most kTravelStepDeg, so
// the speed profile can ramp along it. Returns the node count after appending at `at`.
int ZenWeb::addTravel(double c1, double c2, double t1, double t2, int at) {
  double d = fmax(fabs(t1 - c1), fabs(t2 - c2));
  if (d < 1e-4) return at;
  int k = (int)ceil(d / kTravelStepDeg);
  if (k < 1) k = 1;
  if (k > kMaxTravel) k = kMaxTravel;
  for (int i = 1; i <= k; ++i) {
    jt_[at][0] = (float)(c1 + (t1 - c1) * i / k);
    jt_[at][1] = (float)(c2 + (t2 - c2) * i / k);
    ++at;
  }
  return at;
}

// A drawing job from pts_[from]: travel there from wherever the arm is, then every point after.
void ZenWeb::planFrom(int from) {
  start_t1_ = core_.theta1();
  start_t2_ = core_.theta2();
  double t1, t2;
  ik(pts_[from][0], pts_[from][1], start_t1_, &t1, &t2);
  int m = addTravel(start_t1_, start_t2_, t1, t2, 0);
  travel_n_ = m;
  base_pt_ = from;
  double p1 = t1;
  for (int i = from + 1; i < n_ && m < kMaxNodes; ++i) {
    ik(pts_[i][0], pts_[i][1], p1, &t1, &t2);
    jt_[m][0] = (float)t1;
    jt_[m][1] = (float)t2;
    p1 = t1;
    ++m;
  }
  m_ = m;
  profile(0, targetRpm());
}

// A manual move: only the travel.
void ZenWeb::planMove(double x, double y) {
  start_t1_ = core_.theta1();
  start_t2_ = core_.theta2();
  double t1, t2;
  ik(x, y, start_t1_, &t1, &t2);
  m_ = addTravel(start_t1_, start_t2_, t1, t2, 0);
  travel_n_ = m_;
  base_pt_ = 0;
  profile(0, targetRpm());
}

// Speeds for nodes from..m_-1, worked out in the faster motor's steps/s:
//   * cruise at rpm, never below rpm_min (the motors' quietest useful speed) or above rpm_max;
//   * start (at node `from`) at the speed already running there, or rpm_min; end at rpm_min;
//   * at each node, at most (1 + cos turn) / 2 of cruise, the turn measured between motor moves;
//   * speed changes no faster than accel_rpm_s (a forward and a backward pass).
// Each segment then gets the MOVEJ joint speed that makes its faster motor run at that rate.
// spd_[i] ends up as that joint speed (deg/s), vel_[i] as the motor's RPM over segment i.
void ZenWeb::profile(int from, double rpm) {
  if (from >= m_) return;
  const double k = cfg_.steps_per_motor_rev / 60.0;          // steps/s per RPM
  const double vmin = cfg_.rpm_min * k;
  plan_rpm_ = clampd(rpm, cfg_.rpm_min, cfg_.rpm_max);
  const double vmax = fmax(vmin, plan_rpm_ * k);
  const double acc = cfg_.accel_rpm_s * k;
  double p1 = from > 0 ? jt_[from - 1][0] : start_t1_, p2 = from > 0 ? jt_[from - 1][1] : start_t2_;
  const double v0 = from > 0 ? clampd(vel_[from - 1] * k, vmin, vmax) : vmin;
  int32_t pa, pb;
  core_.motorTargets(p1, p2, &pa, &pb);
  double ua = 0, ub = 0;
  // pass 1: motor steps per segment (in spd_) and a corner cap per node (in vel_)
  for (int i = from; i < m_; ++i) {
    int32_t a, b;
    core_.motorTargets(jt_[i][0], jt_[i][1], &a, &b);
    double da = (double)a - pa, db = (double)b - pb;
    spd_[i] = (float)fmax(fabs(da), fabs(db));
    vel_[i] = (float)vmax;
    if (i > from) {
      double na = hypot(ua, ub), nb = hypot(da, db);
      double c = na > 0 && nb > 0 ? (ua * da + ub * db) / (na * nb) : 1;
      vel_[i - 1] = (float)fmax(vmin, vmax * (1 + c) / 2);
    }
    if (da != 0 || db != 0) { ua = da; ub = db; }
    pa = a;
    pb = b;
  }
  vel_[m_ - 1] = (float)vmin;
  // pass 2: accelerate forward, decelerate backward
  double v = v0;
  for (int i = from; i < m_; ++i) {
    v = fmin(vel_[i], sqrt(v * v + 2 * acc * spd_[i]));
    vel_[i] = (float)v;
  }
  for (int i = m_ - 2; i >= from; --i)
    vel_[i] = (float)fmin(vel_[i], sqrt((double)vel_[i + 1] * vel_[i + 1] + 2 * acc * spd_[i + 1]));
  // pass 3: segment rate -> MOVEJ joint speed
  double prev = v0;
  for (int i = from; i < m_; ++i) {
    double rate = clampd((prev + vel_[i]) / 2, vmin, vmax);
    double steps = spd_[i];
    double dj = fmax(fabs(jt_[i][0] - p1), fabs(jt_[i][1] - p2));
    double s = steps > 0.5 ? dj * rate / steps : 1.0;
    prev = vel_[i];
    spd_[i] = (float)fmax(s, 0.01);
    vel_[i] = (float)(rate / k);
    p1 = jt_[i][0];
    p2 = jt_[i][1];
  }
}

// ---------------------------------------------------------------- jobs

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

bool ZenWeb::busy() const {
  return phase_ == P_RUN || phase_ == P_MOVE || phase_ == P_HOMING || man_pending_ || core_.moving();
}

void ZenWeb::cancel() {
  finished_ = false;
  bool moving = ((phase_ == P_RUN || phase_ == P_MOVE) && sent_ > done_) || phase_ == P_HOMING ||
                (expect_jog_ && core_.jogging());
  if (moving) stopCore();
  phase_ = P_IDLE;
  man_pending_ = false;
  expect_home_ = false;
  expect_jog_ = false;
  resume_pt_ = -1;
}

void ZenWeb::beginJob(Phase ph) {
  sent_ = done_ = 0;
  first_seq_ = seq_;
  seq_ += (uint32_t)m_ + 1;
  error_[0] = 0;
  finished_ = false;
  phase_ = ph;
}

void ZenWeb::startDraw() {
  smoothing_ = false;
  n_ = build(draw_);
  planFrom(0);
  beginJob(P_RUN);
}

void ZenWeb::startSmooth(bool then_draw) {
  smoothing_ = true;
  then_draw_ = then_draw;
  n_ = buildSmooth();
  planFrom(0);
  beginJob(P_RUN);
}

// The last pattern point the arm has reached in the running job.
int ZenWeb::pointReached() const {
  int p = done_ >= travel_n_ ? base_pt_ + done_ - travel_n_ : base_pt_;
  return p < n_ ? p : n_ - 1;
}

void ZenWeb::pause() {
  if (phase_ == P_RUN) {
    resume_pt_ = pointReached();
    stopCore();
    phase_ = P_PAUSED;
  } else if (phase_ == P_HOLD) {
    resume_pt_ = -1;            // resume starts the next cycle
    phase_ = P_PAUSED;
  }
}

void ZenWeb::sendNode(int k) {
  sendLine("MOVEJ %lu %.4f %.4f %.3f", (unsigned long)(first_seq_ + (uint32_t)k), jt_[k][0], jt_[k][1], spd_[k]);
}

double ZenWeb::targetRpm() const {
  if (!react_speed_) return draw_.rpm;
  double r = cfg_.rpm_min + speed_lvl_ * (cfg_.rpm_max - cfg_.rpm_min);
  return clampd(round(r * 2) / 2, cfg_.rpm_min, cfg_.rpm_max);   // half-RPM steps
}

void ZenWeb::tick(uint32_t now_ms) {
  now_ms_ = now_ms;

  // Slow copies of the mic level, so the LEDs and the motors follow the room's mood rather than
  // every clap: the LEDs over ~1.5 s, the motors over ~4 s.
  uint32_t dt = ticked_ ? now_ms - last_tick_ms_ : 0;
  ticked_ = true;
  last_tick_ms_ = now_ms;
  light_lvl_ += (float)((mic_ - light_lvl_) * fmin(1.0, dt / 1500.0));
  speed_lvl_ += (float)((mic_ - speed_lvl_) * fmin(1.0, dt / 4000.0));
  // Speed follows sound: re-plan what hasn't been sent yet, at most every 2 s and only for a
  // change of at least 1 RPM. The plan ramps from the speed already running, so it's gradual.
  if (react_speed_ && phase_ == P_RUN && sent_ < m_ && now_ms - last_react_ms_ >= 2000) {
    last_react_ms_ = now_ms;
    double want = targetRpm();
    if (fabs(want - plan_rpm_) >= 1.0) profile(sent_, want);
  }

  // The page polls /api/status about once a second. Silence = the connection is gone.
  if (seen_req_ && !link_lost_ && now_ms - last_req_ms_ > cfg_.link_timeout_ms) {
    link_lost_ = true;
    if (phase_ == P_MOVE || man_pending_ || (expect_jog_ && core_.jogging())) {
      cancel();
      snprintf(error_, sizeof error_, "connection to the page lost: move stopped");
    } else if (!cfg_.draw_offline && (phase_ == P_RUN || phase_ == P_HOLD)) {
      pause();
      snprintf(error_, sizeof error_, "connection to the page lost: drawing paused");
    }
  }

  if (phase_ == P_RUN || phase_ == P_MOVE) {
    while ((phase_ == P_RUN || phase_ == P_MOVE) && sent_ < m_ && core_.queued() < kFill) sendNode(sent_++);
    if (phase_ == P_MOVE && done_ >= m_) {
      phase_ = P_IDLE;
    } else if (phase_ == P_RUN && done_ >= m_) {
      if (smoothing_ && then_draw_) startDraw();
      else if (!smoothing_ && draw_.loop) { phase_ = P_HOLD; hold_until_ = now_ms + 1500; }
      else { phase_ = P_IDLE; finished_ = true; }
    }
  } else if (phase_ == P_HOLD && (int32_t)(now_ms - hold_until_) >= 0) {
    if (draw_.smooth_after) startSmooth(true);
    else startDraw();
  }
  // Manual moves: always head for the newest target, one move at a time.
  if (man_pending_ && phase_ == P_IDLE && !core_.moving() && !core_.latched() && core_.homed()) {
    man_pending_ = false;
    planMove(man_x_, man_y_);
    beginJob(P_MOVE);
  }
}

bool ZenWeb::onCoreLine(const char* line) {
  char word[8] = "";
  unsigned long seq = 0;
  int n = sscanf(line, "%7s %lu", word, &seq);
  if (n == 2 && seq >= kSeqBase && (!strcmp(word, "OK") || !strcmp(word, "DONE") || !strcmp(word, "ERR"))) {
    bool in_job = seq >= first_seq_ && seq < first_seq_ + (unsigned long)m_;
    if (!strcmp(word, "DONE")) {
      if (in_job && (phase_ == P_RUN || phase_ == P_MOVE)) {
        int d = (int)(seq - first_seq_) + 1;
        if (d > done_) done_ = d;
      }
    } else if (!strcmp(word, "ERR")) {
      const char* reason = strchr(line + 4, ' ');
      snprintf(error_, sizeof error_, "arm refused a move:%s", reason ? reason : "");
      if (in_job && (phase_ == P_RUN || phase_ == P_MOVE)) phase_ = P_IDLE;
    }
    return true;   // ours: keep it off the USB link
  }
  if (!strcmp(line, "STOPPED") && expect_stop_ > 0) { --expect_stop_; return true; }
  if (!strcmp(line, "OK CLEAR") && expect_clear_ > 0) { --expect_clear_; return true; }
  if (expect_jog_) {
    if (!strcmp(line, "OK JOG")) return true;
    if (!strcmp(line, "JOGGED")) { expect_jog_ = false; return true; }
    if (!strncmp(line, "ERR JOG", 7)) {
      expect_jog_ = false;
      snprintf(error_, sizeof error_, "jog refused:%s", line + 7);
      return true;
    }
  }
  if (expect_cal_) {
    if (!strcmp(line, "CALIBRATED")) { expect_cal_ = false; return true; }
    if (!strncmp(line, "ERR CAL", 7)) {
      expect_cal_ = false;
      snprintf(error_, sizeof error_, "calibration refused:%s", line + 7);
      return true;
    }
  }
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

// ---------------------------------------------------------------- microphone

void ZenWeb::setMicRms(float rms) {
  mic_rms_ = rms;
  // While the motors run, their own noise is the floor, so the arm doesn't react to itself.
  double floor = core_.moving() ? fmax(cfg_.mic_quiet, cfg_.mic_motors) : cfg_.mic_quiet;
  if (floor < 1) floor = 1;
  double loud = fmax(cfg_.mic_loud, floor * 1.01);
  mic_ = rms <= floor ? 0.0f : (float)clampd(log(rms / floor) / log(loud / floor), 0, 1);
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
    if (!strcmp(s, "off") || !strcmp(s, "solid") || !strcmp(s, "rainbow") || !strcmp(s, "sound") ||
        !strcmp(s, "breathe") || !strcmp(s, "follow"))
      strcpy(led_mode_, s);
  }
  if (jstr(body, "color", s, sizeof s) && s[0] == '#' && strlen(s) == 7) {
    bool hex = true;
    for (int i = 1; i < 7; ++i) hex = hex && isxdigit((unsigned char)s[i]);
    if (hex) {
      unsigned long v = strtoul(s + 1, nullptr, 16);
      led_r_ = (uint8_t)(v >> 16); led_g_ = (uint8_t)(v >> 8); led_b_ = (uint8_t)v;
    }
  }
  double b;
  if (jnum(body, "brightness", &b) && isfinite(b)) led_bright_ = (int)clampd(b, 0, 100);   // % of the cap
  if (jnum(body, "cycle_s", &b) && isfinite(b)) led_cycle_ms_ = (uint32_t)(clampd(b, 2, 120) * 1000);
  // "react" is the page's "light follows sound" switch: the sound mode, and back again.
  bool r;
  if (jbool(body, "react", &r)) {
    if (r && strcmp(led_mode_, "sound")) { strcpy(led_prev_, led_mode_); strcpy(led_mode_, "sound"); }
    else if (!r && !strcmp(led_mode_, "sound")) strcpy(led_mode_, strcmp(led_prev_, "sound") ? led_prev_ : "solid");
  }
}

// "path_mm": [[x, y], ...] in table mm. Returns the count, or a negative error.
int ZenWeb::parsePath(const char* body) {
  const char* p = jkey(body, "path_mm");
  if (!p || *p != '[') return -1;
  ++p;
  int n = 0;
  for (;;) {
    while (isspace((unsigned char)*p) || *p == ',') ++p;
    if (*p == ']') break;
    if (*p != '[') return -1;
    ++p;
    char* e;
    double x = strtod(p, &e);
    if (e == p) return -1;
    p = e;
    while (isspace((unsigned char)*p)) ++p;
    if (*p != ',') return -1;
    ++p;
    double y = strtod(p, &e);
    if (e == p) return -1;
    p = e;
    while (isspace((unsigned char)*p)) ++p;
    if (*p != ']') return -1;
    ++p;
    if (!isfinite(x) || !isfinite(y)) return -1;
    if (hypot(x, y) > cfg_.workspace_r + 0.5) return -3;
    if (n >= kMaxCustom) return -2;
    custom_[n][0] = (float)x;
    custom_[n][1] = (float)y;
    ++n;
  }
  return n < 2 ? -4 : n;
}

const char* ZenWeb::phaseName() const {
  if (core_.latched()) return "stopped";
  if (!core_.homed()) return core_.jogging() ? "jogging" : "not_calibrated";
  switch (phase_) {
    case P_RUN: return smoothing_ ? "smoothing" : "drawing";
    case P_HOLD: return "between_drawings";
    case P_PAUSED: return "paused";
    case P_HOMING: return "homing";
    case P_MOVE: return "moving";
    default: return core_.jogging() ? "jogging" : man_pending_ ? "moving" : "idle";
  }
}

int ZenWeb::status(char* out, size_t cap) const {
  double x, y;
  ballXY(&x, &y);
  bool running = phase_ == P_RUN || phase_ == P_PAUSED;
  double prog = running && n_ > 1 ? (double)(phase_ == P_PAUSED && resume_pt_ >= 0 ? resume_pt_ : pointReached()) / (n_ - 1)
                : finished_ && phase_ == P_IDLE ? 1 : 0;
  double motor_rpm = (phase_ == P_RUN || phase_ == P_MOVE) && done_ < m_ ? vel_[done_] : 0;
  snprintf(out, cap,
           "{\"ok\":true,\"state\":\"%s\",\"pattern\":\"%s\",\"progress\":%.3f,\"error\":\"%s\","
           "\"calibrated\":%s,\"homed\":%s,\"latched\":%s,\"link_lost\":%s,"
           "\"rpm\":%.1f,\"rpm_target\":%.1f,\"speed_react\":%s,\"rpm_min\":%.1f,\"rpm_max\":%.1f,\"motor_rpm\":%.1f,"
           "\"theta1\":%.2f,\"theta2\":%.2f,\"x_mm\":%.1f,\"y_mm\":%.1f,\"workspace_r_mm\":%.1f,"
           "\"led\":{\"mode\":\"%s\",\"color\":\"#%02x%02x%02x\",\"brightness\":%d,\"react\":%s,\"cycle_s\":%.1f,\"cap_pct\":%.1f},"
           "\"sound\":{\"playing\":%s,\"volume\":%.2f,\"sleep_min\":%d,\"layers\":%s},"
           "\"mic\":%.3f,\"mic_rms\":%.0f}",
           phaseName(), smoothing_ ? "smooth" : (have_draw_ ? draw_.pat : ""), prog, error_,
           core_.homed() ? "true" : "false", core_.homed() ? "true" : "false",
           core_.latched() ? "true" : "false", link_lost_ ? "true" : "false",
           draw_.rpm, targetRpm(), react_speed_ ? "true" : "false", cfg_.rpm_min, cfg_.rpm_max, motor_rpm,
           core_.theta1(), core_.theta2(), x, y, cfg_.workspace_r,
           led_mode_, led_r_, led_g_, led_b_, led_bright_, strcmp(led_mode_, "sound") ? "false" : "true", led_cycle_ms_ / 1000.0, cfg_.led_max_level * 100,
           sound_playing_ ? "true" : "false", sound_volume_, sound_sleep_min_, sound_layers_, mic_, mic_rms_);
  return 200;
}

static bool num(const char* body, const char* key, double* v) { return jnum(body, key, v) && isfinite(*v); }

int ZenWeb::handle(const char* method, const char* path, const char* body, char* out, size_t cap) {
  seen_req_ = true;
  last_req_ms_ = now_ms_;
  link_lost_ = false;
  bool get = !strcmp(method, "GET");
  if (!strcmp(path, "/api/status")) return status(out, cap);
  if (!strcmp(path, "/api/mic")) { snprintf(out, cap, "{\"level\":%.3f,\"rms\":%.0f}", mic_, mic_rms_); return 200; }
  if (get) return fail(out, cap, 405, "use POST");

  if (!strcmp(path, "/api/led")) { parseLed(body); return status(out, cap); }
  if (!strcmp(path, "/api/sound")) {
    bool b;
    double v;
    char layers[sizeof sound_layers_];
    if (jbool(body, "playing", &b)) sound_playing_ = b;
    if (num(body, "volume", &v)) sound_volume_ = (float)clampd(v, 0, 2);
    if (num(body, "sleep_min", &v)) sound_sleep_min_ = (int)clampd(v, 0, 600);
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
  if (!strcmp(path, "/api/stop")) { cancel(); return status(out, cap); }
  if (!strcmp(path, "/api/speed")) {
    double v;
    bool r;
    bool has_rpm = num(body, "rpm", &v), has_react = jbool(body, "react", &r);
    if (!has_rpm && !has_react) return fail(out, cap, 400, "send rpm and/or react");
    if (has_rpm && (v < cfg_.rpm_min || v > cfg_.rpm_max)) return fail(out, cap, 400, "rpm is outside the allowed range");
    if (has_rpm) draw_.rpm = v;
    if (has_react) react_speed_ = r;
    // Re-plan what hasn't been sent yet, ramping from the speed already queued.
    if ((phase_ == P_RUN || phase_ == P_MOVE) && sent_ < m_) profile(sent_, targetRpm());
    return status(out, cap);
  }
  if (!strcmp(path, "/api/pause")) {
    bool paused = true;
    jbool(body, "paused", &paused);
    if (paused) {
      pause();
    } else if (phase_ == P_PAUSED) {
      if (core_.latched()) return fail(out, cap, 409, "the arm is E-stopped; clear it in the desktop app");
      if (!core_.homed()) return fail(out, cap, 409, "not calibrated");
      if (resume_pt_ < 0) {
        if (draw_.smooth_after) startSmooth(true);
        else startDraw();
      } else {
        planFrom(resume_pt_);
        beginJob(P_RUN);
      }
      resume_pt_ = -1;
    }
    return status(out, cap);
  }

  // Everything below moves the arm.
  if (core_.latched()) return fail(out, cap, 409, "the arm is E-stopped; clear it in the desktop app");
  if (!strcmp(path, "/api/jog")) {
    double j, d;
    if (!num(body, "joint", &j) || !num(body, "deg", &d) || (j != 1 && j != 2))
      return fail(out, cap, 400, "send joint (1 or 2) and deg");
    if (fabs(d) > cfg_.jog_max) return fail(out, cap, 400, "jog is too far");
    if (busy()) return fail(out, cap, 409, "busy: wait for the arm to stop");
    expect_jog_ = true;
    error_[0] = 0;
    sendLine("JOG %.3f %.3f", j == 1 ? d : 0.0, j == 2 ? d : 0.0);
    if (!expect_jog_ && !core_.jogging()) return fail(out, cap, 409, error_);
    return status(out, cap);
  }
  if (!strcmp(path, "/api/calibrate")) {
    if (busy()) return fail(out, cap, 409, "busy: wait for the arm to stop");
    expect_cal_ = true;
    sendLine("CAL");
    if (!core_.homed()) return fail(out, cap, 409, error_);
    error_[0] = 0;
    return status(out, cap);
  }
  if (!core_.homed())
    return fail(out, cap, 409, "not calibrated: jog the arm to the calibration pose, then calibrate");
  if (!strcmp(path, "/api/draw") || !strcmp(path, "/api/path")) {
    char pat[12];
    double v;
    bool b;
    bool has_path = jkey(body, "path_mm") != nullptr;
    if (!strcmp(path, "/api/path") && !has_path) return fail(out, cap, 400, "send path_mm: [[x, y], ...] in mm");
    if (num(body, "rpm", &v)) {
      if (v < cfg_.rpm_min || v > cfg_.rpm_max) return fail(out, cap, 400, "rpm is outside the allowed range");
    }
    int np = 0;
    if (has_path) {
      np = parsePath(body);
      if (np == -2) return fail(out, cap, 400, "too many path points (1000 at most)");
      if (np == -3) return fail(out, cap, 400, "a path point is outside the workspace");
      if (np == -4) return fail(out, cap, 400, "a path needs at least 2 points");
      if (np < 0) return fail(out, cap, 400, "path_mm must be [[x, y], ...] numbers in mm");
    } else if (jstr(body, "pattern", pat, sizeof pat)) {
      sanitize(pat);
      if (patType(pat) < 0) return fail(out, cap, 400, "unknown pattern");
    }
    // all checked: apply
    if (num(body, "rpm", &v)) draw_.rpm = v;
    if (has_path) {
      n_custom_ = np;
      draw_.custom = true;
      strcpy(draw_.pat, "custom");
    } else if (jstr(body, "pattern", pat, sizeof pat)) {
      sanitize(pat);
      draw_.custom = false;
      strcpy(draw_.pat, pat);
    } else if (draw_.custom && n_custom_ < 2) {
      draw_.custom = false;
      strcpy(draw_.pat, "spiro");
    }
    if (num(body, "detail", &v)) draw_.detail = (int)clampd(v, 1, 10);
    if (num(body, "size_pct", &v)) draw_.size = clampd(v, 10, 100);
    if (num(body, "rotation_deg", &v)) draw_.rot = fmod(v, 360.0);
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
    if (num(body, "x_mm", &x) && num(body, "y_mm", &y)) {
      // use the point, not the page's θ1: the page's θ1 count can differ from the arm's by turns
    } else if (num(body, "theta1_deg", &t1) && num(body, "theta2_deg", &t2)) {
      fk(t1, t2, &x, &y);
    } else {
      return fail(out, cap, 400, "send x_mm and y_mm");
    }
    if (phase_ != P_IDLE && phase_ != P_MOVE) cancel();
    man_x_ = x;            // pulled inside the workspace by ik()
    man_y_ = y;
    man_pending_ = true;
    return status(out, cap);
  }
  return fail(out, cap, 404, "unknown endpoint");
}

// ---------------------------------------------------------------- LED strip and LCD

static void hsv(double h, double s, double v, double* r, double* g, double* b) {
  h = fmod(h, 360.0);
  if (h < 0) h += 360;
  double c = v * s, x = c * (1 - fabs(fmod(h / 60.0, 2) - 1)), m = v - c;
  double rr = 0, gg = 0, bb = 0;
  if (h < 60) { rr = c; gg = x; } else if (h < 120) { rr = x; gg = c; } else if (h < 180) { gg = c; bb = x; }
  else if (h < 240) { gg = x; bb = c; } else if (h < 300) { rr = x; bb = c; } else { rr = c; bb = x; }
  *r = rr + m; *g = gg + m; *b = bb + m;
}

// Modes (team spec): off, solid (the page's colour), rainbow (the whole strip turns through the
// colour wheel together, one turn every cycle_s), sound (calm blue in a quiet room through purple
// to energetic red when loud, and brighter), plus breathe and follow (lights the ball's side).
// Rainbow and sound use the NeoPixel gamma (2.6) like the team's test firmware. Whatever the mode,
// no channel ever exceeds led_max_level (25/255, the spec's setBrightness(25)).
void ZenWeb::ledFrame(uint32_t now_ms, uint8_t* rgbw) const {
  const int n = cfg_.led_count;
  const double cap = clampd(cfg_.led_max_level, 0, 1);   // nothing the page sends gets past this
  if (!strcmp(led_mode_, "off")) {
    memset(rgbw, 0, (size_t)n * 4);
    return;
  }
  double level = led_bright_ / 100.0 * cap;
  double r = led_r_ / 255.0, g = led_g_ / 255.0, b = led_b_ / 255.0;
  bool gamma = false;
  if (!strcmp(led_mode_, "rainbow")) {
    uint32_t cyc = led_cycle_ms_ ? led_cycle_ms_ : 16000;
    hsv(360.0 * (now_ms % cyc) / cyc, 1, 1, &r, &g, &b);
    gamma = true;
  } else if (!strcmp(led_mode_, "sound")) {
    double L = clampd(light_lvl_, 0, 1);
    hsv(200 + 160 * L, .85, 1, &r, &g, &b);
    level *= .35 + .65 * L;
    gamma = true;
  } else if (!strcmp(led_mode_, "breathe")) {
    level *= .35 + .65 * pow(sin(now_ms / 1000.0 * 1.6), 2);
  }
  if (gamma) { r = pow(r, 2.6); g = pow(g, 2.6); b = pow(b, 2.6); }
  double w = fmin(r, fmin(g, b));   // the white part goes on the W LED
  r -= w; g -= w; b -= w;
  double bx = 0, by = 0;
  const bool follow = !strcmp(led_mode_, "follow");
  if (follow) ballXY(&bx, &by);
  const double ball = atan2(by, bx) / kD2R;
  for (int i = 0; i < n; ++i) {
    double k = level;
    if (follow) {
      double ang = cfg_.led_angle0 + cfg_.led_dir * 360.0 * i / n;   // this LED, deg from +x
      double d = fabs(fmod(ang - ball + 540.0, 360.0) - 180.0);       // 0..180 from the ball
      k *= fmax(0.0, 1 - d / 40.0);
    }
    rgbw[i * 4 + 0] = (uint8_t)lround(clampd(r * k, 0, cap) * 255);
    rgbw[i * 4 + 1] = (uint8_t)lround(clampd(g * k, 0, cap) * 255);
    rgbw[i * 4 + 2] = (uint8_t)lround(clampd(b * k, 0, cap) * 255);
    rgbw[i * 4 + 3] = (uint8_t)lround(clampd(w * k, 0, cap) * 255);
  }
}

static void pad16(char* row) {
  size_t n = strlen(row);
  while (n < 16) row[n++] = ' ';
  row[16] = 0;
}

void ZenWeb::lcdLines(uint32_t now_ms, const char* ip, char* row0, char* row1) const {
  char buf[40];
  int pct = 0;
  if (n_ > 1 && (phase_ == P_RUN || phase_ == P_PAUSED))
    pct = (int)lround(100.0 * (phase_ == P_PAUSED && resume_pt_ >= 0 ? resume_pt_ : pointReached()) / (n_ - 1));
  if (core_.latched()) snprintf(buf, sizeof buf, "E-STOP");
  else if (!core_.homed()) snprintf(buf, sizeof buf, core_.jogging() ? "CALIBRATE: JOG" : "NOT CALIBRATED");
  else if (phase_ == P_RUN && smoothing_) snprintf(buf, sizeof buf, "SMOOTHING  %3d%%", pct);
  else if (phase_ == P_RUN) snprintf(buf, sizeof buf, "%-11.11s%3d%%", draw_.pat, pct);
  else if (phase_ == P_PAUSED) snprintf(buf, sizeof buf, "PAUSED     %3d%%", pct);
  else if (phase_ == P_HOLD) snprintf(buf, sizeof buf, "NEXT DRAWING...");
  else if (phase_ == P_HOMING) snprintf(buf, sizeof buf, "HOMING");
  else if (phase_ == P_MOVE || man_pending_) snprintf(buf, sizeof buf, "MOVING");
  else if (core_.jogging()) snprintf(buf, sizeof buf, "JOGGING");
  else snprintf(buf, sizeof buf, link_lost_ ? "READY (NO PAGE)" : "READY");
  for (char* c = buf; *c; ++c) *c = (char)toupper((unsigned char)*c);
  buf[16] = 0;
  strcpy(row0, buf);
  pad16(row0);

  // Row 2 alternates every 4 s: speed and sound, then the address (or the last error).
  if ((now_ms / 4000) % 2 == 0) {
    snprintf(buf, sizeof buf, "%4.1frpm%c mic%3d%%", targetRpm(), react_speed_ ? '~' : ' ', (int)lround(mic_ * 100));
  } else if (error_[0]) {
    snprintf(buf, sizeof buf, "%.16s", error_);
  } else {
    snprintf(buf, sizeof buf, "%s", ip && ip[0] ? ip : "no WiFi");
  }
  for (char* c = buf; *c; ++c) if ((unsigned char)*c < 32 || (unsigned char)*c > 126) *c = '?';
  buf[16] = 0;
  strcpy(row1, buf);
  pad16(row1);
}
