// zen_core.h: protocol, motion queue and homing for the zen garden arm.
//
// Pure C++ (no Arduino headers), so it also builds and runs on a PC (firmware/host)
// where the GUI's tests drive it. The sketch (zen_arm.ino) supplies the hardware
// through Hal, calls feedChar() for every received byte and tick() as often as it can.
//
// Implements protocol.md v1. On the wire everything is joint angles (θ1, θ2); the
// mapping to the actuators happens only in motorTargets(), applyCommand() and
// theta1()/theta2(). θ1 is always a stepper (motor A), cumulative and never wrapped.
// The elbow is one of (CoreConfig::elbow_drive):
//   ELBOW_SERVO            a hobby servo on link 1 (MG90S design): no feedback
//   ELBOW_STEPPER_COUPLED  motor B on the base, belts through the shoulder: B = θ1 + θ2
//   ELBOW_STEPPER_DIRECT   motor B drives the elbow joint itself:          B = θ2
#pragma once
#include <stdint.h>

enum ElbowDrive { ELBOW_SERVO = 0, ELBOW_STEPPER_COUPLED = 1, ELBOW_STEPPER_DIRECT = 2 };

struct Hal {
  // motor 0 = A (θ1), motor 1 = B (elbow stepper designs only)
  virtual int32_t stepperPosition(int m) = 0;          // steps issued, cumulative
  virtual void stepperTarget(int m, int32_t steps) = 0; // the step ISR chases this
  virtual void stepperHold() = 0;                       // both motors: target = position, now
  virtual void stepperShift(int m, int32_t delta) = 0;  // re-zero: position and target += delta
  virtual void servoWrite(float theta2_deg) = 0;        // elbow servo designs only
  virtual bool homeSwitch() = 0;                        // true while the θ1 switch is pressed
  virtual void writeLine(const char* line) = 0;         // send one line (sketch adds '\n')
  virtual ~Hal() {}
};

struct CoreConfig {
  double steps_per_deg_a;        // motor A steps per degree of θ1
  double steps_per_deg_b;        // motor B steps per degree of its joint angle
  int elbow_drive;               // ElbowDrive
  double max_step_rate;          // steps/s, per motor
  float theta2_min, theta2_max;  // deg
  double home_t1;                // deg
  float home_t2;                 // deg
  bool has_home_switch;
  double home_switch_t1;         // deg at the switch
  float homing_speed;            // deg/s
  float home_search_max;         // deg
  int telemetry_hz;
  bool require_calibration;      // no switch: position unknown until CAL
  double cal_t1;                 // deg: the pose CAL declares
  float cal_t2;
  float jog_max;                 // deg: largest single JOG
};

class ZenCore {
 public:
  static const int kQueue = 16;
  static const int kLineMax = 96;

  ZenCore(Hal& hal, const CoreConfig& cfg);
  void begin(uint32_t now_us);             // sends READY, sets the power-up pose
  void feedChar(char c);                   // bytes from the serial port
  void handleLine(char* line);             // one complete command (modified in place)
  void tick(uint32_t now_us);              // advance motion, emit telemetry

  // θ1 from motor A's step count; θ2 from motor B's (or the servo command) (deg)
  double theta1() const;
  double theta2() const;
  bool elbowIsServo() const { return cfg_.elbow_drive == ELBOW_SERVO; }
  bool homed() const { return homed_; }
  bool latched() const { return latched_; }
  int queued() const { return count_; }
  bool moving() const { return active_ || count_ > 0; }   // a segment, homing or jog is running
  bool jogging() const { return jogging_; }

  // joint angles -> motor step targets (the one place the belt coupling lives)
  void motorTargets(double t1, double t2, int32_t* a, int32_t* b) const;

 private:
  struct Seg { uint32_t seq; double t1; double t2; float speed; };
  enum Mode { IDLE, MOVING, HOMING };
  enum HomeStage { H_NONE, H_ELBOW, H_SEARCH, H_TO_HOME };

  void reply(const char* fmt, ...);
  void cmdMoveJ(char* args);
  void cmdStop();
  void cmdHome();
  void cmdStatus();
  void cmdJog(char* args);
  void cmdCal();
  bool startNext(uint32_t start_us);
  void beginSegment(double t1, double t2, float speed, uint32_t start_us);
  void applyCommand();
  void commandFromMotors();
  void rezeroTheta1(double new_t1);
  void finishHoming();

  Hal& hal_;
  CoreConfig cfg_;
  Seg q_[kQueue];
  int head_ = 0, count_ = 0;

  // active segment (straight line in joint space)
  bool active_ = false;
  bool active_is_move_ = false;
  uint32_t active_seq_ = 0;
  double s_t1_ = 0, e_t1_ = 0, s_t2_ = 0, e_t2_ = 0;
  uint32_t seg_start_us_ = 0, seg_dur_us_ = 0;

  double cmd_t1_ = 0;     // commanded joint angles (deg; θ1 cumulative)
  double cmd_t2_ = 0;
  Mode mode_ = IDLE;
  HomeStage home_stage_ = H_NONE;
  double home_search_start_ = 0;
  bool homed_ = true;
  bool latched_ = false;
  bool jogging_ = false;

  char line_[kLineMax + 1];
  int line_len_ = 0;
  bool line_overflow_ = false;

  uint32_t now_us_ = 0;
  uint32_t next_tel_us_ = 0;
};

CoreConfig defaultCoreConfig();   // from config.h
