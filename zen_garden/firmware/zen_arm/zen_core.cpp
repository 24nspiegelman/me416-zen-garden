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
  c.steps_per_deg = STEPS_PER_DEG;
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

// ---------------------------------------------------------------- core

ZenCore::ZenCore(Hal& hal, const CoreConfig& cfg) : hal_(hal), cfg_(cfg) {
  homed_ = !cfg_.has_home_switch;
}

double ZenCore::theta1() const {
  return hal_.stepperPosition() / cfg_.steps_per_deg;
}

void ZenCore::reply(const char* fmt, ...) {
  char buf[128];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  hal_.writeLine(buf);
}

void ZenCore::begin(uint32_t now_us) {
  now_us_ = now_us;
  // Power-up pose: without switches, the arm is assumed to be at the home pose.
  hal_.stepperShift((int32_t)llround(cfg_.home_t1 * cfg_.steps_per_deg) - hal_.stepperPosition());
  cmd_t1_ = cfg_.home_t1;
  cmd_t2_ = cfg_.home_t2;
  hal_.servoWrite(cmd_t2_);
  hal_.stepperHold();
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
  s.seq = seq; s.t1 = t1; s.t2 = (float)t2; s.speed = (float)spd;
  ++count_;
  reply("OK %lu", (unsigned long)seq);
}

void ZenCore::cmdStop() {
  count_ = 0;
  active_ = false;
  mode_ = IDLE;
  home_stage_ = H_NONE;
  hal_.stepperHold();
  cmd_t1_ = theta1();            // continue from where the stepper really is
  latched_ = true;
  reply("STOPPED");
}

void ZenCore::cmdStatus() {
  const char* st = latched_ ? "STOPPED" : mode_ == HOMING ? "HOMING" : (active_ || count_) ? "MOVING" : "IDLE";
  reply("STATUS %.3f %.3f %d %d %s", theta1(), cmd_t2_, homed_ ? 1 : 0, kQueue - count_, st);
}

void ZenCore::cmdHome() {
  if (latched_) { reply("ERR HOME stopped"); return; }
  count_ = 0;
  active_ = false;
  mode_ = HOMING;
  reply("OK HOME");
  // 1) bring θ2 to its home angle first (servo: absolute, no search needed)
  home_stage_ = H_SERVO;
  beginSegment(cmd_t1_, cfg_.home_t2, cfg_.homing_speed, now_us_);
}

void ZenCore::finishHoming() {
  // θ1 restarts from the home angle (protocol.md): re-zero the cumulative count.
  // Shift relative to the commanded target, not the position: the stepper may
  // still be a few steps behind, and it must finish those steps.
  int32_t want = (int32_t)llround(cfg_.home_t1 * cfg_.steps_per_deg);
  int32_t target = (int32_t)llround(cmd_t1_ * cfg_.steps_per_deg);
  hal_.stepperShift(want - target);
  cmd_t1_ = cfg_.home_t1;
  homed_ = true;
  mode_ = IDLE;
  home_stage_ = H_NONE;
  reply("HOMED");
}

void ZenCore::beginSegment(double t1, float t2, float speed, uint32_t start_us) {
  s_t1_ = cmd_t1_; s_t2_ = cmd_t2_;
  e_t1_ = t1; e_t2_ = t2;
  double d1 = fabs(e_t1_ - s_t1_), d2 = fabs((double)e_t2_ - s_t2_);
  double dist = d1 > d2 ? d1 : d2;
  double dur_s = dist / speed;
  double min_s = d1 * cfg_.steps_per_deg / cfg_.max_step_rate;   // never ask for more steps/s than the motor does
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

void ZenCore::applyCommand() {
  hal_.stepperTarget((int32_t)llround(cmd_t1_ * cfg_.steps_per_deg));
  hal_.servoWrite(cmd_t2_);
}

void ZenCore::tick(uint32_t now_us) {
  now_us_ = now_us;

  // homing search: rotate θ1 slowly until the switch closes
  if (mode_ == HOMING && home_stage_ == H_SEARCH) {
    if (hal_.homeSwitch()) {
      hal_.stepperHold();
      int32_t at = (int32_t)llround(cfg_.home_switch_t1 * cfg_.steps_per_deg);
      hal_.stepperShift(at - hal_.stepperPosition());
      cmd_t1_ = cfg_.home_switch_t1;
      home_stage_ = H_TO_HOME;
      double t1 = cfg_.home_t1 + 360.0 * round((cmd_t1_ - cfg_.home_t1) / 360.0);
      beginSegment(t1, cfg_.home_t2, cfg_.homing_speed, now_us);
    } else if (fabs(cmd_t1_ - home_search_start_) >= cfg_.home_search_max) {
      mode_ = IDLE;
      home_stage_ = H_NONE;
      active_ = false;
      hal_.stepperHold();
      cmd_t1_ = theta1();
      reply("ERR HOME no_switch");
    } else if (!active_) {
      beginSegment(cmd_t1_ + cfg_.home_search_max, cmd_t2_, cfg_.homing_speed, now_us);
    }
  }

  if (!active_ && mode_ == MOVING) startNext(now_us);
  if (!active_ && mode_ == IDLE && count_) startNext(now_us);

  if (active_) {
    uint32_t el = now_us - seg_start_us_;           // unsigned: survives micros() wrap
    // (applyCommand below runs even when this segment just ended and nothing follows,
    // so the stepper always gets the exact end target.)
    if (seg_dur_us_ == 0 || el >= seg_dur_us_) {
      cmd_t1_ = e_t1_;
      cmd_t2_ = e_t2_;
      active_ = false;
      uint32_t end_us = seg_start_us_ + seg_dur_us_;
      if (mode_ == HOMING) {
        if (home_stage_ == H_SERVO) {
          if (cfg_.has_home_switch) {
            home_stage_ = H_SEARCH;
            home_search_start_ = cmd_t1_;
          } else {
            home_stage_ = H_TO_HOME;               // no switch: go to the nearest copy of home θ1
            double t1 = cfg_.home_t1 + 360.0 * round((cmd_t1_ - cfg_.home_t1) / 360.0);
            beginSegment(t1, cfg_.home_t2, cfg_.homing_speed, end_us);
          }
        } else if (home_stage_ == H_TO_HOME) {
          finishHoming();
        }
      } else {
        if (active_is_move_) reply("DONE %lu", (unsigned long)active_seq_);
        active_is_move_ = false;
        // carry on from the exact end time, so a chain of short segments has no gaps
        if (!startNext(end_us)) mode_ = IDLE;
      }
    } else {
      double f = (double)el / seg_dur_us_;
      cmd_t1_ = s_t1_ + (e_t1_ - s_t1_) * f;
      cmd_t2_ = (float)(s_t2_ + (e_t2_ - s_t2_) * f);
    }
    applyCommand();
  }

  if ((int32_t)(now_us - next_tel_us_) >= 0) {
    reply("T %.3f %.3f", theta1(), cmd_t2_);
    next_tel_us_ = now_us + 1000000u / cfg_.telemetry_hz;
  }
}
