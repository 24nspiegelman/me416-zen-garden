// zen_core.cpp: see zen_core.h and protocol.md.
#include "zen_core.h"
#include "config.h"

#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const int kProtocolVersion = 1;

CoreConfig defaultCoreConfig() {
  CoreConfig c;
  c.steps_per_deg_a = STEPS_PER_DEG_A;
  c.steps_per_deg_b = STEPS_PER_DEG_B;
  c.elbow_drive = ELBOW_DRIVE;
  c.max_step_rate = MAX_STEP_RATE;
  c.theta2_min = THETA2_MIN_DEG;
  c.theta2_max = THETA2_MAX_DEG;
  c.home_t1 = HOME_THETA1_DEG;
  c.home_t2 = HOME_THETA2_DEG;
  c.has_home_switch = PIN_HOME_SWITCH >= 0;
  c.home_switch_t1 = HOME_SWITCH_THETA1_DEG;
  c.homing_speed = HOMING_SPEED_DEG_S;
  c.home_search_max = HOME_SEARCH_MAX_DEG;
  c.telemetry_hz = TELEMETRY_HZ;
  c.require_calibration = REQUIRE_CALIBRATION != 0;
  c.cal_t1 = CAL_THETA1_DEG;
  c.cal_t2 = CAL_THETA2_DEG;
  c.jog_max = JOG_MAX_DEG;
  return c;
}

// ---------------------------------------------------------------- helpers

static bool ieq(const char* a, const char* b) {
  for (; *a && *b; ++a, ++b)
    if (toupper((unsigned char)*a) != toupper((unsigned char)*b)) return false;
  return *a == *b;
}

// Next space-separated token, or nullptr. Advances *p.
static char* nextTok(char** p) {
  char* s = *p;
  while (*s == ' ' || *s == '\t') ++s;
  if (!*s) { *p = s; return nullptr; }
  char* start = s;
  while (*s && *s != ' ' && *s != '\t') ++s;
  if (*s) *s++ = 0;
  *p = s;
  return start;
}

static bool parseDouble(const char* t, double* out) {
  if (!t) return false;
  char* end;
  double v = strtod(t, &end);
  if (end == t || *end || !isfinite(v)) return false;
  *out = v;
  return true;
}

static bool parseU32(const char* t, uint32_t* out) {
  if (!t || !isdigit((unsigned char)*t)) return false;
  char* end;
  unsigned long v = strtoul(t, &end, 10);
  if (*end) return false;
  *out = (uint32_t)v;
  return true;
}

// ---------------------------------------------------------------- kinematics of the drive

void ZenCore::motorTargets(double t1, double t2, int32_t* a, int32_t* b) const {
  *a = (int32_t)llround(t1 * cfg_.steps_per_deg_a);
  if (cfg_.elbow_drive == ELBOW_SERVO) { *b = 0; return; }     // no motor B
  // coupled: B sets link 2's absolute angle, through belts that pass the shoulder
  double motor_b_deg = cfg_.elbow_drive == ELBOW_STEPPER_COUPLED ? t1 + t2 : t2;
  *b = (int32_t)llround(motor_b_deg * cfg_.steps_per_deg_b);
}

double ZenCore::theta1() const {
  return hal_.stepperPosition(0) / cfg_.steps_per_deg_a;
}

double ZenCore::theta2() const {
  if (cfg_.elbow_drive == ELBOW_SERVO) return cmd_t2_;          // a hobby servo can't report back
  double b = hal_.stepperPosition(1) / cfg_.steps_per_deg_b;
  return cfg_.elbow_drive == ELBOW_STEPPER_COUPLED ? b - theta1() : b;
}

// ---------------------------------------------------------------- core

ZenCore::ZenCore(Hal& hal, const CoreConfig& cfg) : hal_(hal), cfg_(cfg) {
  // A switch finds the position by homing; without one it's assumed known only when
  // calibration isn't required.
  homed_ = !cfg_.has_home_switch && !cfg_.require_calibration;
}

void ZenCore::reply(const char* fmt, ...) {
  char buf[128];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  hal_.writeLine(buf);
}

void ZenCore::applyCommand() {
  int32_t a, b;
  motorTargets(cmd_t1_, cmd_t2_, &a, &b);
  hal_.stepperTarget(0, a);
  if (elbowIsServo()) hal_.servoWrite((float)cmd_t2_);
  else hal_.stepperTarget(1, b);
}

// After a hold: make the commanded angles match where the motors really are.
void ZenCore::commandFromMotors() {
  cmd_t1_ = theta1();
  if (!elbowIsServo()) cmd_t2_ = theta2();    // a servo is wherever it was last commanded
}

// Re-zero θ1 to new_t1 without moving anything. With the coupled belt, motor B's angle
// includes θ1, so its count moves by the same number of degrees to keep θ2 unchanged.
// Shifts are computed from the commanded targets, not positions: a motor that is still a
// few steps behind its target must finish those steps.
void ZenCore::rezeroTheta1(double new_t1) {
  int32_t a0, b0, a1, b1;
  motorTargets(cmd_t1_, cmd_t2_, &a0, &b0);
  motorTargets(new_t1, cmd_t2_, &a1, &b1);
  hal_.stepperShift(0, a1 - a0);
  if (!elbowIsServo()) hal_.stepperShift(1, b1 - b0);
  cmd_t1_ = new_t1;
}

void ZenCore::begin(uint32_t now_us) {
  now_us_ = now_us;
  // Power-up pose: without a switch, the arm is assumed to be at the home pose.
  int32_t a, b;
  motorTargets(cfg_.home_t1, cfg_.home_t2, &a, &b);
  hal_.stepperShift(0, a - hal_.stepperPosition(0));
  if (!elbowIsServo()) hal_.stepperShift(1, b - hal_.stepperPosition(1));
  hal_.stepperHold();
  cmd_t1_ = cfg_.home_t1;
  cmd_t2_ = cfg_.home_t2;
  if (elbowIsServo()) hal_.servoWrite((float)cmd_t2_);    // the servo jumps here at power-up
  next_tel_us_ = now_us;
  reply("READY %d %d", kProtocolVersion, kQueue);
}

void ZenCore::feedChar(char c) {
  if (c == '\r') return;
  if (c == '\n') {
    if (line_overflow_) {
      reply("ERR ? too_long");
    } else {
      line_[line_len_] = 0;
      handleLine(line_);
    }
    line_len_ = 0;
    line_overflow_ = false;
    return;
  }
  if (line_len_ < kLineMax) line_[line_len_++] = c;
  else line_overflow_ = true;
}

void ZenCore::handleLine(char* line) {
  char* p = line;
  char* cmd = nextTok(&p);
  if (!cmd) return;                                  // empty line
  if (ieq(cmd, "MOVEJ")) cmdMoveJ(p);
  else if (ieq(cmd, "STOP")) cmdStop();
  else if (ieq(cmd, "CLEAR")) { latched_ = false; reply("OK CLEAR"); }
  else if (ieq(cmd, "HOME")) cmdHome();
  else if (ieq(cmd, "STATUS?")) cmdStatus();
  else if (ieq(cmd, "JOG")) cmdJog(p);
  else if (ieq(cmd, "CAL")) cmdCal();
  else if (ieq(cmd, "MOTORS?")) {                    // bring-up diagnostic (debug line)
    if (elbowIsServo())
      reply("# MOTORS A %ld SERVO %.2f", (long)hal_.stepperPosition(0), cmd_t2_);
    else
      reply("# MOTORS A %ld B %ld", (long)hal_.stepperPosition(0), (long)hal_.stepperPosition(1));
  }
  else reply("ERR ? unknown");
}

void ZenCore::cmdMoveJ(char* args) {
  char* ts = nextTok(&args);
  uint32_t seq;
  double t1, t2, spd;
  bool ok = parseU32(ts, &seq);
  ok = ok && parseDouble(nextTok(&args), &t1);
  ok = ok && parseDouble(nextTok(&args), &t2);
  ok = ok && parseDouble(nextTok(&args), &spd);
  ok = ok && nextTok(&args) == nullptr && spd > 0;
  if (!ok) { reply("ERR %s parse", ts ? ts : "?"); return; }
  if (latched_) { reply("ERR %lu stopped", (unsigned long)seq); return; }
  if (!homed_) { reply("ERR %lu not_homed", (unsigned long)seq); return; }
  if (t2 < cfg_.theta2_min - 1e-6 || t2 > cfg_.theta2_max + 1e-6) {
    reply("ERR %lu limit", (unsigned long)seq);       // θ1 has no limit: it turns freely
    return;
  }
  if (mode_ == HOMING) { reply("ERR %lu homing", (unsigned long)seq); return; }
  if (count_ >= kQueue) { reply("ERR %lu full", (unsigned long)seq); return; }
  Seg& s = q_[(head_ + count_) % kQueue];
  s.seq = seq; s.t1 = t1; s.t2 = t2; s.speed = (float)spd;
  ++count_;
  reply("OK %lu", (unsigned long)seq);
}

void ZenCore::cmdStop() {
  count_ = 0;
  active_ = false;
  mode_ = IDLE;
  home_stage_ = H_NONE;
  jogging_ = false;
  hal_.stepperHold();
  commandFromMotors();           // continue from where the motors really are
  latched_ = true;
  reply("STOPPED");
}

void ZenCore::cmdStatus() {
  const char* st = latched_ ? "STOPPED" : mode_ == HOMING ? "HOMING" : (active_ || count_) ? "MOVING" : "IDLE";
  reply("STATUS %.3f %.3f %d %d %s", theta1(), theta2(), homed_ ? 1 : 0, kQueue - count_, st);
}

void ZenCore::cmdHome() {
  if (latched_) { reply("ERR HOME stopped"); return; }
  if (!homed_ && !cfg_.has_home_switch) { reply("ERR HOME not_calibrated"); return; }
  count_ = 0;
  active_ = false;
  mode_ = HOMING;
  reply("OK HOME");
  // 1) set the elbow to its home angle, θ1 still
  home_stage_ = H_ELBOW;
  beginSegment(cmd_t1_, cfg_.home_t2, cfg_.homing_speed, now_us_);
}

// JOG <dθ1> <dθ2>: a relative move in joint degrees at homing speed. Allowed before the
// position is known (that's what it's for), so θ2's limits are checked only once it is.
void ZenCore::cmdJog(char* args) {
  double d1, d2;
  bool ok = parseDouble(nextTok(&args), &d1) && parseDouble(nextTok(&args), &d2) && nextTok(&args) == nullptr;
  if (!ok) { reply("ERR JOG parse"); return; }
  if (latched_) { reply("ERR JOG stopped"); return; }
  if (mode_ != IDLE || active_ || count_) { reply("ERR JOG busy"); return; }
  if (fabs(d1) > cfg_.jog_max || fabs(d2) > cfg_.jog_max) { reply("ERR JOG too_far"); return; }
  double t2 = cmd_t2_ + d2;
  if (homed_ && (t2 < cfg_.theta2_min - 1e-6 || t2 > cfg_.theta2_max + 1e-6)) { reply("ERR JOG limit"); return; }
  reply("OK JOG");
  mode_ = MOVING;
  jogging_ = true;
  active_is_move_ = false;
  beginSegment(cmd_t1_ + d1, t2, cfg_.homing_speed, now_us_);
}

// CAL: the arm is now at the calibration pose. Re-zeroes both joints without moving.
void ZenCore::cmdCal() {
  if (latched_) { reply("ERR CAL stopped"); return; }
  if (mode_ != IDLE || active_ || count_) { reply("ERR CAL busy"); return; }
  int32_t a0, b0, a1, b1;
  motorTargets(cmd_t1_, cmd_t2_, &a0, &b0);
  motorTargets(cfg_.cal_t1, cfg_.cal_t2, &a1, &b1);
  hal_.stepperShift(0, a1 - a0);
  if (!elbowIsServo()) hal_.stepperShift(1, b1 - b0);
  cmd_t1_ = cfg_.cal_t1;
  cmd_t2_ = cfg_.cal_t2;
  homed_ = true;
  reply("CALIBRATED");
}

void ZenCore::finishHoming() {
  rezeroTheta1(cfg_.home_t1);    // θ1 restarts from the home angle (protocol.md)
  homed_ = true;
  mode_ = IDLE;
  home_stage_ = H_NONE;
  reply("HOMED");
}

void ZenCore::beginSegment(double t1, double t2, float speed, uint32_t start_us) {
  s_t1_ = cmd_t1_; s_t2_ = cmd_t2_;
  e_t1_ = t1; e_t2_ = t2;
  double d1 = fabs(e_t1_ - s_t1_), d2 = fabs(e_t2_ - s_t2_);
  double dist = d1 > d2 ? d1 : d2;
  double dur_s = dist / speed;
  // Never ask a motor for more steps/s than it can do. With the coupled belt, motor B
  // turns by Δθ1 + Δθ2, which can be up to twice the joint speed.
  int32_t a0, b0, a1, b1;
  motorTargets(s_t1_, s_t2_, &a0, &b0);
  motorTargets(e_t1_, e_t2_, &a1, &b1);
  double steps = fabs((double)a1 - a0) > fabs((double)b1 - b0) ? fabs((double)a1 - a0) : fabs((double)b1 - b0);
  double min_s = steps / cfg_.max_step_rate;
  if (dur_s < min_s) dur_s = min_s;
  seg_dur_us_ = (uint32_t)(dur_s * 1e6);
  seg_start_us_ = start_us;
  active_ = true;
}

bool ZenCore::startNext(uint32_t start_us) {
  if (!count_) return false;
  Seg& s = q_[head_];
  head_ = (head_ + 1) % kQueue;
  --count_;
  active_seq_ = s.seq;
  active_is_move_ = true;
  mode_ = MOVING;
  beginSegment(s.t1, s.t2, s.speed, start_us);
  return true;
}

void ZenCore::tick(uint32_t now_us) {
  now_us_ = now_us;

  // homing search: rotate θ1 slowly until the switch closes
  if (mode_ == HOMING && home_stage_ == H_SEARCH) {
    if (hal_.homeSwitch()) {
      hal_.stepperHold();
      active_ = false;
      commandFromMotors();
      rezeroTheta1(cfg_.home_switch_t1);
      home_stage_ = H_TO_HOME;
      double t1 = cfg_.home_t1 + 360.0 * round((cmd_t1_ - cfg_.home_t1) / 360.0);
      beginSegment(t1, cfg_.home_t2, cfg_.homing_speed, now_us);
    } else if (fabs(cmd_t1_ - home_search_start_) >= cfg_.home_search_max) {
      mode_ = IDLE;
      home_stage_ = H_NONE;
      active_ = false;
      hal_.stepperHold();
      commandFromMotors();
      reply("ERR HOME no_switch");
    } else if (!active_) {
      beginSegment(cmd_t1_ + cfg_.home_search_max, cmd_t2_, cfg_.homing_speed, now_us);
    }
  }

  if (!active_ && mode_ == MOVING) startNext(now_us);
  if (!active_ && mode_ == IDLE && count_) startNext(now_us);

  if (active_) {
    uint32_t el = now_us - seg_start_us_;           // unsigned: survives micros() wrap
    if (seg_dur_us_ == 0 || el >= seg_dur_us_) {
      cmd_t1_ = e_t1_;
      cmd_t2_ = e_t2_;
      active_ = false;
      uint32_t end_us = seg_start_us_ + seg_dur_us_;
      if (mode_ == HOMING) {
        if (home_stage_ == H_ELBOW) {
          if (cfg_.has_home_switch) {
            home_stage_ = H_SEARCH;
            home_search_start_ = cmd_t1_;
          } else {
            home_stage_ = H_TO_HOME;               // no switch: nearest copy of home θ1
            double t1 = cfg_.home_t1 + 360.0 * round((cmd_t1_ - cfg_.home_t1) / 360.0);
            beginSegment(t1, cfg_.home_t2, cfg_.homing_speed, end_us);
          }
        } else if (home_stage_ == H_TO_HOME) {
          finishHoming();
        }
      } else {
        if (jogging_) { jogging_ = false; reply("JOGGED"); }
        else if (active_is_move_) reply("DONE %lu", (unsigned long)active_seq_);
        active_is_move_ = false;
        // carry on from the exact end time, so a chain of short segments has no gaps
        if (!startNext(end_us)) mode_ = IDLE;
      }
    } else {
      double f = (double)el / seg_dur_us_;
      cmd_t1_ = s_t1_ + (e_t1_ - s_t1_) * f;
      cmd_t2_ = s_t2_ + (e_t2_ - s_t2_) * f;
    }
    // Applied even when the segment just ended and nothing follows, so the motors
    // always get the exact end target.
    applyCommand();
  }

  if ((int32_t)(now_us - next_tel_us_) >= 0) {
    reply("T %.3f %.3f", theta1(), theta2());
    next_tel_us_ = now_us + 1000000u / cfg_.telemetry_hz;
  }
}
