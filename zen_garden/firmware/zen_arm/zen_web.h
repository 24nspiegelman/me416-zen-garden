// zen_web.h: the web page's commands (/api/...) turned into arm motion, LED, LCD and mic state.
//
// Pure C++ (no Arduino headers), like zen_core: the sketch supplies the HTTP server and the
// LED / LCD / mic hardware, and host/web_test.cpp runs this file on a PC against the real core.
//
// The page sends high-level commands; everything else happens here:
//   * patterns (same maths as the page) or a custom path -> points in table mm, kept inside
//     the workspace radius;
//   * inverse kinematics -> joint targets, θ1 continuous, the elbow always on one side;
//   * a speed profile in motor RPM: the faster motor cruises at the chosen 5–15 RPM, starts and
//     ends at 5 RPM, slows for corners, and ramps at MOTOR_ACCEL_RPM_S. Both motors move together
//     in every segment (the core interpolates them in step);
//   * the points are fed to the core as ordinary "MOVEJ seq θ1 θ2 speed" commands, a few ahead.
//     Sequence numbers start at kSeqBase and the sketch hides the core's replies to them, so the
//     desktop GUI on USB never sees them.
//
// Safety: nothing moves until the arm is calibrated (JOG to the calibration pose, then CAL).
// It never clears an E-STOP it didn't cause. If the page stops polling for WEB_LINK_TIMEOUT_MS,
// manual moves and jogs stop and drawings pause.
#pragma once
#include <stddef.h>
#include <stdint.h>

#include "zen_core.h"

struct WebConfig {
  double l1, l2;              // link lengths (mm)
  double t2_min, t2_max;      // elbow limits (deg), as in the core
  double pattern_r;           // mm at pattern radius 1.0 (the web page's RMM)
  double workspace_r;         // mm: no target beyond this radius
  double smooth_pitch;        // mm between turns of the sand-smoothing spiral
  double rpm_min, rpm_default, rpm_max;   // motor shaft RPM of the faster motor
  double accel_rpm_s;         // RPM per second
  double steps_per_motor_rev; // 3200 at 1/16 step
  double jog_max;             // deg
  uint32_t link_timeout_ms;
  bool draw_offline;          // drawings carry on when the page goes away
  int led_count;
  double led_angle0;          // angle of LED 0 (deg, counterclockwise from +x seen from above)
  double led_dir;             // +1 if LED numbers go counterclockwise, -1 if clockwise
  double led_max_level;       // brightness cap, 0..1
  double mic_quiet, mic_loud, mic_motors;   // smoothed RMS thresholds
};

class ZenWeb {
 public:
  static const int kMaxPoints = 3000;
  static const int kMaxTravel = 120;          // joint-space travel split into this many pieces at most
  static const int kMaxNodes = kMaxPoints + kMaxTravel;
  static const int kMaxCustom = 1000;         // points accepted in a custom path
  static const uint32_t kSeqBase = 2000000000u;

  ZenWeb(ZenCore& core, const WebConfig& cfg);

  // One HTTP request ("GET"/"POST", path like "/api/draw", body may be null). Writes a JSON
  // reply into out and returns the HTTP status code.
  int handle(const char* method, const char* path, const char* body, char* out, size_t cap);

  // Every line the core sends. True when it answers one of this module's own commands (the
  // sketch then doesn't forward it to USB).
  bool onCoreLine(const char* line);

  void tick(uint32_t now_ms);

  // Smoothed RMS from the mic (already 0.7/0.3 smoothed by the sketch); maps it to a 0..1 level.
  void setMicRms(float rms);
  float micLevel() const { return mic_; }
  float lightLevel() const { return light_lvl_; }   // mic level slowed down for the LEDs (~1.5 s)
  float speedLevel() const { return speed_lvl_; }   // mic level slowed down for the motors (~4 s)

  // Motor speed (faster motor, RPM) new plans use: the page's setting, or, with "speed follows
  // sound" on, 5 RPM in a quiet room up to 15 RPM in a loud one.
  double targetRpm() const;

  // The LED strip for this moment: led_count * 4 bytes, R G B W (RGBW strip), already scaled and
  // capped. Pure white goes on the W channel.
  void ledFrame(uint32_t now_ms, uint8_t* rgbw) const;
  const char* ledMode() const { return led_mode_; }

  // The LCD's two rows, 16 characters each plus a terminator. ip may be null.
  void lcdLines(uint32_t now_ms, const char* ip, char* row0, char* row1) const;

  // True once after the sound settings change (the sketch can then act on them).
  bool takeSoundChange() { bool c = sound_changed_; sound_changed_ = false; return c; }
  bool soundPlaying() const { return sound_playing_; }
  float soundVolume() const { return sound_volume_; }
  const char* soundLayers() const { return sound_layers_; }   // the raw JSON object

  // for tests
  int points() const { return n_; }
  const float* point(int i) const { return pts_[i]; }
  int nodes() const { return m_; }
  const float* node(int i) const { return jt_[i]; }
  float nodeSpeed(int i) const { return spd_[i]; }       // deg/s of the leading joint
  float nodeRpm(int i) const { return vel_[i]; }         // faster motor's RPM over segment i
  const char* phaseName() const;
  void ballXY(double* x, double* y) const;
  double rpm() const { return draw_.rpm; }
  bool linkLost() const { return link_lost_; }

 private:
  enum Phase { P_IDLE, P_RUN, P_HOLD, P_PAUSED, P_HOMING, P_MOVE };
  struct Draw {
    char pat[12];
    int detail;
    double rpm, size, rot;
    bool loop, smooth_after;
    bool custom;              // pts_ came from the page (path_mm), not a pattern
  };

  void cancel();
  void stopCore();
  void pause();
  void startDraw();
  void startSmooth(bool then_draw);
  void planFrom(int from);
  void planMove(double x, double y);
  int addTravel(double c1, double c2, double t1, double t2, int at);
  void profile(int from, double rpm);
  void beginJob(Phase ph);
  int pointReached() const;
  void sendNode(int k);
  void sendLine(const char* fmt, ...);
  void ik(double x, double y, double prev_t1, double* t1, double* t2) const;
  void fk(double t1, double t2, double* x, double* y) const;
  int build(const Draw& d);
  int buildSmooth();
  int parsePath(const char* body);
  void parseLed(const char* body);
  bool busy() const;
  int status(char* out, size_t cap) const;

  ZenCore& core_;
  WebConfig cfg_;

  Phase phase_ = P_IDLE;
  Draw draw_{};
  bool have_draw_ = false;
  bool smoothing_ = false;     // the current job is the smoothing spiral
  bool finished_ = false;      // the last drawing ran to its end
  bool then_draw_ = false;     // after smoothing, draw draw_
  float pts_[kMaxPoints][2];   // table mm, +y away from the viewer in the top view
  float custom_[kMaxCustom][2];// the last custom path as sent (mm), resampled into pts_ each run
  int n_ = 0, n_custom_ = 0;
  float jt_[kMaxNodes][2];     // job nodes: joint targets (deg)
  float spd_[kMaxNodes];       // MOVEJ speed of the segment ending at each node (deg/s)
  float vel_[kMaxNodes];       // faster motor's RPM over that segment
  int m_ = 0;                  // nodes in the job
  double start_t1_ = 0, start_t2_ = 0;   // where the arm was when the job was planned
  int travel_n_ = 0;           // the first travel_n_ nodes are the travel to pts_[base_pt_]
  int base_pt_ = 0;
  int resume_pt_ = -1;         // paused: point to resume from (-1 = start the next cycle)
  int sent_ = 0;               // nodes handed to the core
  int done_ = 0;               // nodes the core finished
  uint32_t seq_ = kSeqBase;
  uint32_t first_seq_ = kSeqBase;
  uint32_t now_ms_ = 0;
  uint32_t hold_until_ = 0;

  bool man_pending_ = false;   // a manual target waiting to be sent
  double man_x_ = 0, man_y_ = 0;

  int expect_stop_ = 0, expect_clear_ = 0;   // our own STOP/CLEAR replies to swallow
  bool expect_home_ = false, expect_jog_ = false, expect_cal_ = false;

  bool seen_req_ = false;      // the page has talked to us at least once
  bool link_lost_ = false;
  uint32_t last_req_ms_ = 0;

  char error_[72] = "";

  // LED: rainbow by default (white for solid), capped at led_max_level whatever the page asks
  char led_mode_[10] = "rainbow";   // as the team's tested firmware
  uint8_t led_r_ = 0xff, led_g_ = 0xff, led_b_ = 0xff;
  int led_bright_ = 100;       // percent of the cap
  char led_prev_[10] = "solid"; // mode to go back to when "light follows sound" is turned off
  uint32_t led_cycle_ms_ = 16000;   // rainbow: one full turn of the colour wheel

  // sound-responsive behaviour
  bool react_speed_ = false;   // motor speed follows the room's sound
  float light_lvl_ = 0, speed_lvl_ = 0;
  double plan_rpm_ = 0;        // RPM the current plan cruises at
  uint32_t last_tick_ms_ = 0, last_react_ms_ = 0;
  bool ticked_ = false;

  // sound (stored and reported; the speaker output is up to the sketch)
  bool sound_playing_ = false;
  float sound_volume_ = 0.7f;
  int sound_sleep_min_ = 0;
  char sound_layers_[160] = "{}";
  bool sound_changed_ = false;

  float mic_ = 0, mic_rms_ = 0;
};

WebConfig defaultWebConfig();   // from config.h
