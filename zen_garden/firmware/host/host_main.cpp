// host_main.cpp: runs the real firmware core (zen_core.cpp) on a PC.
//
// Serial is stdin/stdout, so the GUI's Transport can drive it through a pipe
// exactly as it drives the ESP32 over USB. The hardware is modelled:
//   * stepper: position chases the target at no more than MAX_STEP_RATE steps/s
//   * servo: follows the command instantly (a hobby servo has no feedback anyway)
//   * home switch (optional): closed while the arm's physical θ1 is within
//     [switch_at, switch_at + 2°) modulo 360
//
// Options:  --scale X        run simulated time X times faster than real time
//           --switch-at DEG  fit a home switch at this physical θ1 (enables switch homing)
//           --dead-switch 1  switch homing enabled, but the switch never closes (broken wire)
//           --tick-us N      call tick() at most every N simulated µs (a slow, busy main loop)
//           --start-t1 DEG   physical θ1 at power-up (default: the home angle)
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

struct SimHal : Hal {
  double steps_per_deg;
  double max_rate;
  int32_t pos = 0, target = 0;
  int64_t phys = 0;          // physical steps (not changed by re-zeroing)
  double carry = 0;          // fractional steps owed by the rate limit
  bool has_switch = false;
  bool dead_switch = false;
  double switch_at = 0;
  float servo = 0;

  int32_t stepperPosition() override { return pos; }
  void stepperTarget(int32_t s) override { target = s; }
  void stepperHold() override { target = pos; }
  void stepperShift(int32_t d) override { pos += d; target += d; }
  void servoWrite(float t2) override { servo = t2; }
  bool homeSwitch() override {
    if (!has_switch || dead_switch) return false;
    double a = std::fmod(phys / steps_per_deg - switch_at, 360.0);
    if (a < 0) a += 360.0;
    return a < 2.0;
  }
  void writeLine(const char* line) override {
    std::fputs(line, stdout);
    std::fputc('\n', stdout);
    std::fflush(stdout);
  }
  void advance(double dt_s) {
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

int main(int argc, char** argv) {
  double scale = 1.0;
  uint32_t tick_us = 0;
  CoreConfig cfg = defaultCoreConfig();
  SimHal hal;
  bool start_given = false;
  double start_t1 = cfg.home_t1;
  for (int i = 1; i + 1 < argc; i += 2) {
    if (!std::strcmp(argv[i], "--scale")) scale = std::atof(argv[i + 1]);
    else if (!std::strcmp(argv[i], "--switch-at")) { hal.has_switch = true; hal.switch_at = std::atof(argv[i + 1]); }
    else if (!std::strcmp(argv[i], "--start-t1")) { start_given = true; start_t1 = std::atof(argv[i + 1]); }
    else if (!std::strcmp(argv[i], "--dead-switch")) { hal.has_switch = true; hal.dead_switch = true; }
    else if (!std::strcmp(argv[i], "--tick-us")) tick_us = (uint32_t)std::atol(argv[i + 1]);
  }
  cfg.has_home_switch = hal.has_switch;
  hal.steps_per_deg = cfg.steps_per_deg;
  hal.max_rate = cfg.max_step_rate;
  hal.phys = (int64_t)std::llround(start_t1 * cfg.steps_per_deg);
  (void)start_given;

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
