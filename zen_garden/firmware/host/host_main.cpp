// host_main.cpp: runs the real firmware core (zen_core.cpp) on a PC.
//
// Serial is stdin/stdout, so the GUI's Transport can drive it through a pipe
// exactly as it drives the ESP32 over USB. The hardware is modelled:
//   * motor A (link 1) and, in stepper-elbow modes, motor B: each position chases its
//     target at no more than MAX_STEP_RATE steps/s
//   * elbow servo (servo mode): follows the command instantly; the last command is kept
//   * home switch (optional): closed while link 1's physical angle is within
//     [switch_at, switch_at + 2°) modulo 360
//
// Options:  --scale X        run simulated time X times faster than real time
//           --switch-at DEG  fit a home switch at this physical θ1 (enables switch homing)
//           --dead-switch 1  switch homing enabled, but the switch never closes (broken wire)
//           --tick-us N      call tick() at most every N simulated µs (a slow, busy main loop)
//           --start-t1 DEG   link 1's physical angle at power-up (default: the home angle)
//           --elbow MODE     servo | coupled | direct (default: ELBOW_DRIVE from config.h)
//           --t2-min DEG / --t2-max DEG   override the θ2 limits
//
// Build: python -m ziglang c++ -std=c++17 -O2 -I../zen_arm ../zen_arm/zen_core.cpp host_main.cpp -o fw_host.exe

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>

#include "zen_core.h"

struct Motor {
  int32_t pos = 0, target = 0;
  int64_t phys = 0;          // physical steps (not changed by re-zeroing)
  double carry = 0;          // fractional steps owed by the rate limit

  void advance(double max_rate, double dt_s) {
    carry += max_rate * dt_s;
    int32_t budget = (int32_t)carry;
    carry -= budget;
    if (carry > 1.0) carry = 1.0;
    int32_t d = target - pos;
    if (d == 0) { carry = 0; return; }
    int32_t n = std::abs(d) < budget ? std::abs(d) : budget;
    int32_t step = d > 0 ? n : -n;
    pos += step;
    phys += step;
  }
};

struct SimHal : Hal {
  double steps_per_deg_a = 1;
  double max_rate = 1;
  Motor m[2];
  int64_t phys_a_zero = 0;   // physical steps of motor A when link 1 is at 0°
  bool has_switch = false;
  bool dead_switch = false;
  double switch_at = 0;

  int32_t stepperPosition(int i) override { return m[i].pos; }
  void stepperTarget(int i, int32_t s) override { m[i].target = s; }
  void stepperHold() override { for (auto& x : m) x.target = x.pos; }
  void stepperShift(int i, int32_t d) override { m[i].pos += d; m[i].target += d; }
  float servo_deg = 0;
  int servo_writes = 0;
  void servoWrite(float t2) override { servo_deg = t2; ++servo_writes; }
  bool homeSwitch() override {
    if (!has_switch || dead_switch) return false;
    double link1 = (m[0].phys - phys_a_zero) / steps_per_deg_a;
    double a = std::fmod(link1 - switch_at, 360.0);
    if (a < 0) a += 360.0;
    return a < 2.0;
  }
  void writeLine(const char* line) override {
    std::fputs(line, stdout);
    std::fputc('\n', stdout);
    std::fflush(stdout);
  }
  void advance(double dt_s) {
    for (auto& x : m) x.advance(max_rate, dt_s);
  }
};

int main(int argc, char** argv) {
  double scale = 1.0;
  uint32_t tick_us = 0;
  CoreConfig cfg = defaultCoreConfig();
  SimHal hal;
  double start_t1 = cfg.home_t1;
  for (int i = 1; i + 1 < argc; i += 2) {
    if (!std::strcmp(argv[i], "--scale")) scale = std::atof(argv[i + 1]);
    else if (!std::strcmp(argv[i], "--switch-at")) { hal.has_switch = true; hal.switch_at = std::atof(argv[i + 1]); }
    else if (!std::strcmp(argv[i], "--start-t1")) start_t1 = std::atof(argv[i + 1]);
    else if (!std::strcmp(argv[i], "--dead-switch")) { hal.has_switch = true; hal.dead_switch = true; }
    else if (!std::strcmp(argv[i], "--tick-us")) tick_us = (uint32_t)std::atol(argv[i + 1]);
    else if (!std::strcmp(argv[i], "--t2-min")) cfg.theta2_min = (float)std::atof(argv[i + 1]);
    else if (!std::strcmp(argv[i], "--t2-max")) cfg.theta2_max = (float)std::atof(argv[i + 1]);
    else if (!std::strcmp(argv[i], "--elbow")) {
      const char* v = argv[i + 1];
      cfg.elbow_drive = !std::strcmp(v, "coupled") ? ELBOW_STEPPER_COUPLED
                      : !std::strcmp(v, "direct") ? ELBOW_STEPPER_DIRECT : ELBOW_SERVO;
    }
  }
  cfg.has_home_switch = hal.has_switch;
  hal.steps_per_deg_a = cfg.steps_per_deg_a;
  hal.max_rate = cfg.max_step_rate;
  // Physical motor A count is 0 at power-up; link 1 is then at start_t1.
  hal.phys_a_zero = -(int64_t)std::llround(start_t1 * cfg.steps_per_deg_a);

  // stdin reader thread -> queue of bytes
  std::mutex mu;
  std::deque<char> inbox;
  std::atomic<bool> eof{false};
  std::thread reader([&] {
    std::string line;
    while (std::getline(std::cin, line)) {
      std::lock_guard<std::mutex> lk(mu);
      for (char c : line) inbox.push_back(c);
      inbox.push_back('\n');
    }
    eof = true;
  });
  reader.detach();

  ZenCore core(hal, cfg);
  auto t0 = std::chrono::steady_clock::now();
  auto sim_us = [&]() -> uint32_t {
    double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() * scale;
    return (uint32_t)(uint64_t)(s * 1e6);     // wraps like micros()
  };
  uint32_t last = sim_us();
  core.begin(last);
  uint32_t last_tick = last;

  while (!eof) {
    {
      std::lock_guard<std::mutex> lk(mu);
      while (!inbox.empty()) { core.feedChar(inbox.front()); inbox.pop_front(); }
    }
    uint32_t now = sim_us();
    hal.advance((uint32_t)(now - last) / 1e6);
    last = now;
    if ((uint32_t)(now - last_tick) >= tick_us) {
      core.tick(now);
      last_tick = now;
    }
    std::this_thread::yield();
  }
  return 0;
}
