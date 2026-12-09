// zen_web.h: the web page's commands (/api/...) turned into arm motion, LED and sound state.
//
// Pure C++ (no Arduino headers), like zen_core: the sketch supplies the HTTP server and the
// LED / mic hardware, and host/web_test.cpp runs this file on a PC against the real core.
//
// How it drives the arm: it generates the same patterns as the web page (same maths), turns
// each point into joint angles, and feeds the core ordinary "MOVEJ seq θ1 θ2 speed" commands,
// a few segments ahead. Its sequence numbers start at kSeqBase, and the sketch hides the core's
// replies to them (onCoreLine() returns true), so the desktop GUI on USB never sees them.
//
// Safety: it never clears an E-STOP it didn't cause. If the arm is latched (E-STOP from the
// GUI), drawing requests are refused until the GUI clears it.
#pragma once
#include <stddef.h>
#include <stdint.h>

#include "zen_core.h"

struct WebConfig {
  double l1, l2;              // link lengths (mm)
  double t2_min, t2_max;      // elbow limits (deg), as in the core
  double pattern_r;           // mm at pattern radius 1.0 (the web page's RMM)
  double max_joint_speed;     // deg/s cap for any segment
  double travel_speed;        // deg/s for moves that don't draw (to the start, manual moves)
  double smooth_pitch;        // mm between turns of the sand-smoothing spiral
  int led_count;              // LEDs in the ring
  double led_angle0;          // angle of LED 0 (deg, counterclockwise from +x seen from above)
  double led_dir;             // +1 if LED numbers go counterclockwise, -1 if clockwise
};

class ZenWeb {
 public:
  static const int kMaxPoints = 3000;
  static const uint32_t kSeqBase = 2000000000u;

  ZenWeb(ZenCore& core, const WebConfig& cfg);

  // One HTTP request ("GET"/"POST", path like "/api/draw", body may be null). Writes a JSON
  // reply into out and returns the HTTP status code.
  int handle(const char* method, const char* path, const char* body, char* out, size_t cap);

  // Every line the core sends. True when it answers one of this module's own commands (the
  // sketch then doesn't forward it to USB).
  bool onCoreLine(const char* line);

  void tick(uint32_t now_ms);
  void setMicLevel(float level) { mic_ = level; }

  // The LED ring for this moment: led_count * 3 bytes, R G B, already scaled by brightness.
  void ledFrame(uint32_t now_ms, uint8_t* rgb) const;

  // True once after the sound settings change (the sketch can then act on them).
  bool takeSoundChange() { bool c = sound_changed_; sound_changed_ = false; return c; }
  bool soundPlaying() const { return sound_playing_; }
  float soundVolume() const { return sound_volume_; }
  const char* soundLayers() const { return sound_layers_; }   // the raw JSON object

  // for tests
  int points() const { return n_; }
  const float* point(int i) const { return pts_[i]; }
  const char* phaseName() const;
  void ballXY(double* x, double* y) const;

 private:
  enum Phase { P_IDLE, P_RUN, P_HOLD, P_PAUSED, P_HOMING };
  struct Draw {
    char pat[12];
    int detail;
    double speed, size, rot;
    bool loop, smooth_after;
  };

  void cancel();
  void stopCore();
  void startDraw();
  void startSmooth(bool then_draw);
  void startJob(uint32_t now_ms);
  void sendPoint(int i);
  void sendLine(const char* fmt, ...);
  void ik(double x, double y, double prev_t1, double* t1, double* t2) const;
  void fk(double t1, double t2, double* x, double* y) const;
  int build(const Draw& d);
  int buildSmooth();
  void parseLed(const char* body);
  int status(char* out, size_t cap) const;

  ZenCore& core_;
  WebConfig cfg_;

  Phase phase_ = P_IDLE;
  Draw draw_{};
  bool have_draw_ = false;
  bool smoothing_ = false;     // the current job is the smoothing spiral
  bool then_draw_ = false;     // after smoothing, draw draw_
  float pts_[kMaxPoints][2];   // table mm, +y away from the viewer in the top view
  int n_ = 0;
  int sent_ = 0;               // points handed to the core
  int done_ = 0;               // points the core finished
  uint32_t seq_ = kSeqBase;
  uint32_t first_seq_ = kSeqBase;
  double last_t1_ = 0, last_t2_ = 0, last_x_ = 0, last_y_ = 0;   // last target sent
  double job_speed_ = 100;     // mm/s of the current job
  uint32_t now_ms_ = 0;
  uint32_t hold_until_ = 0;

  bool man_pending_ = false;   // a manual target waiting to be sent
  double man_x_ = 0, man_y_ = 0;
  uint32_t man_seq_ = 0;

  int expect_stop_ = 0, expect_clear_ = 0;   // our own STOP/CLEAR replies to swallow
  bool expect_home_ = false;

  char error_[64] = "";

  // LED
  char led_mode_[10] = "breathe";
  uint8_t led_r_ = 0xe9, led_g_ = 0xb8, led_b_ = 0x6b;
  int led_bright_ = 80;

  // sound (stored and reported; the speaker output is up to the sketch)
  bool sound_playing_ = false;
  float sound_volume_ = 0.7f;
  int sound_sleep_min_ = 0;
  char sound_layers_[160] = "{}";
  bool sound_changed_ = false;

  float mic_ = 0;
};

WebConfig defaultWebConfig();   // from config.h
