// zen_core.h: protocol, motion queue and homing for the zen garden arm.
//
// Pure C++ (no Arduino headers), so it can also be built and tested on a PC.
// The sketch (zen_arm.ino) supplies the hardware through the Hal interface and
// calls feedChar() for every received byte and tick() as often as it can.
//
// Implements protocol.md v1. θ1 is cumulative (continuous rotation): never wrapped.
#pragma once
#include <stdint.h>

struct Hal {
  virtual int32_t stepperPosition() = 0;           // θ1 steps, cumulative
  virtual void stepperTarget(int32_t steps) = 0;   // step ISR chases this
  virtual void stepperHold() = 0;                  // stop now: target = position
  virtual void stepperShift(int32_t delta) = 0;    // re-zero: position and target += delta
  virtual void servoWrite(float theta2_deg) = 0;   // command θ2 (sketch maps it to a pulse)
  virtual bool homeSwitch() = 0;                   // true while the θ1 switch is pressed
  virtual void writeLine(const char* line) = 0;    // send one line (sketch adds '\n')
  virtual ~Hal() {}
};

struct CoreConfig {
  double steps_per_deg;
  double max_step_rate;          // steps/s
  float theta2_min, theta2_max;  // deg
  double home_t1;                // deg
  float home_t2;                 // deg
  bool has_home_switch;
  double home_switch_t1;         // deg at the switch
  float homing_speed;            // deg/s
  float home_search_max;         // deg
  int telemetry_hz;
};

class ZenCore {
 public:
  static const int kQueue = 16;
  static const int kLineMax = 96;

  ZenCore(Hal& hal, const CoreConfig& cfg);
  void begin(uint32_t now_us);             // sends READY, commands the power-up pose
  void feedChar(char c);                   // bytes from the serial port
  void handleLine(char* line);             // one complete command (modified in place)
  void tick(uint32_t now_us);              // advance motion, emit telemetry

  // read-only state (for tests and the sketch)
  double theta1() const;                   // deg, from the stepper position
  float theta2() const { return cmd_t2_; }
  bool homed() const { return homed_; }
  bool latched() const { return latched_; }
  int queued() const { return count_; }

 private:
  struct Seg { uint32_t seq; double t1; float t2; float speed; };
  enum Mode { IDLE, MOVING, HOMING };
  enum HomeStage { H_NONE, H_SERVO, H_SEARCH, H_TO_HOME };

  void reply(const char* fmt, ...);
  void cmdMoveJ(char* args);
  void cmdStop();
  void cmdHome();
  void cmdStatus();
  bool startNext(uint32_t start_us);
  void beginSegment(double t1, float t2, float speed, uint32_t start_us);
  void applyCommand();
  void finishHoming();

  Hal& hal_;
  CoreConfig cfg_;
  Seg q_[kQueue];
  int head_ = 0, count_ = 0;

  // active segment (straight line in joint space)
  bool active_ = false;
  bool active_is_move_ = false;
  uint32_t active_seq_ = 0;
  double s_t1_ = 0, e_t1_ = 0;
  float s_t2_ = 0, e_t2_ = 0;
  uint32_t seg_start_us_ = 0, seg_dur_us_ = 0;

  double cmd_t1_ = 0;     // commanded θ1 (deg, cumulative)
  float cmd_t2_ = 0;      // commanded θ2 (deg)
  Mode mode_ = IDLE;
  HomeStage home_stage_ = H_NONE;
  double home_search_start_ = 0;
  bool homed_ = true;
  bool latched_ = false;

  char line_[kLineMax + 1];
  int line_len_ = 0;
  bool line_overflow_ = false;

  uint32_t now_us_ = 0;
  uint32_t next_tel_us_ = 0;
};

CoreConfig defaultCoreConfig();   // from config.h
