#!/usr/bin/env python3
"""Codex R4 recheck 2 F (12-09): boundary test of the SUBMITTED r4_arm_hold / r4_heartbeat_connect / r4_arm_check.
The method definitions and R4 constants are copied out of the real .cpp at test time (no hand copy); OpenCR, readback
and logging are memory stubs. A firmware model applies 220 only if it is handled < 500 ms after the heartbeat send.
Not ROS, not firmware, not a physical test.   usage: python3 gen_hold_test.py && ./hold_test
"""
import re, subprocess, sys
from pathlib import Path
H = Path(__file__).resolve().parent
src = (H / '../../src/p3_capture_hardware/src/turtlebot3_manipulation_system.cpp').read_text()


def block(start):
    i = src.index(start)
    j = src.index('{', i)
    d = 0
    for k in range(j, len(src)):
        d += {'{': 1, '}': -1}.get(src[k], 0)
        if d == 0:
            return src[i:k + 1]


consts = src[src.index('constexpr uint16_t kR4AddrModel'):src.index('using R4Clock')]
extra = '\n'.join(l for l in src.splitlines() if re.match(r'constexpr (int32_t kGoalSentinel|uint16_t kAddrGoalRead)', l))
methods = [block(f'bool TurtleBot3ManipulationSystemHardware::{m}(') if m != 'r4_arm_check' else
           block('int TurtleBot3ManipulationSystemHardware::r4_arm_check(')
           for m in ('r4_read_u8', 'r4_read_i32', 'r4_arm_check', 'r4_arm_hold', 'r4_heartbeat_connect')]
prelude = r'''
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
static std::string LOG;
#define RCLCPP_FATAL(log, ...) do {char b_[512]; snprintf(b_, sizeof b_, __VA_ARGS__); LOG += std::string("FATAL ") + b_ + "\n";} while (0)
#define RCLCPP_WARN(log, ...) do {char b_[512]; snprintf(b_, sizeof b_, __VA_ARGS__); LOG += std::string("WARN ") + b_ + "\n";} while (0)
static int logger = 0;
using R4Clock = std::chrono::steady_clock;
static void put_i32(uint8_t * p, int32_t v) {std::memcpy(p, &v, 4);}
static double ms_since(R4Clock::time_point a) {return std::chrono::duration<double, std::milli>(R4Clock::now() - a).count();}
static void sleep_ms(double m) {std::this_thread::sleep_for(std::chrono::microseconds((int64_t)(m * 1000)));}
struct FakeOpenCR {
  std::array<uint8_t, 512> t{};
  std::array<int32_t, 5> goal{1500, 1800, 2500, 1800, 2000};
  R4Clock::time_point hb_send;          // host time just before the heartbeat write (set by send_heartbeat)
  double mailbox_stall_ms = 0, pre_check_wait_ms = 0, tx_ms = 2, reply_ms = 3;
  int triggers = 0, mailbox_writes = 0; double handled_ms = -1; bool applied = false;
  FakeOpenCR() {for (int k = 0; k < 4; k++) {put_i32(t.data() + 224 + 4 * k, goal[k]);} put_i32(t.data() + 240, 2000); t[199] = 1;}
  bool read_block(uint16_t a, uint16_t n, uint8_t * b) {std::memcpy(b, t.data() + a, n); return true;}
  bool write_block(uint16_t a, uint16_t n, uint8_t * b) {
    if (a == 200 && n == 16) {mailbox_writes++; sleep_ms(mailbox_stall_ms);}
    std::memcpy(t.data() + a, b, n);
    if (a == 222) {for (int k = 0; k < 5; k++) {put_i32(t.data() + 200 + 4 * k, goal[k]);}}
    return true;
  }
  // same contract as DynamixelSDKWrapper::write_before: the wait (mutex) is spent before the deadline check
  bool write_block_before(uint16_t a, uint16_t n, uint8_t * b, R4Clock::time_point dl, R4Clock::time_point & call,
                          R4Clock::time_point & ret, bool & late) {
    sleep_ms(pre_check_wait_ms);
    late = false; call = R4Clock::now(); ret = call;
    if (call > dl) {late = true; return false;}
    triggers++; sleep_ms(tx_ms);
    std::memcpy(t.data() + a, b, n);
    handled_ms = ms_since(hb_send);                        // firmware handles the write, then replies
    if (a == 220 && t[15] && handled_ms < 500.0) {applied = true; for (int k = 0; k < 4; k++) {std::memcpy(&goal[k], t.data() + 200 + 4 * k, 4);}}
    sleep_ms(reply_ms); ret = R4Clock::now();
    return true;
  }
  bool bus_locked() const {return false;}
  void send_heartbeat(uint8_t b) {hb_send = R4Clock::now(); t[19] = b; t[15] = 1;}
};
struct TurtleBot3ManipulationSystemHardware {
  std::unique_ptr<FakeOpenCR> opencr_ = std::make_unique<FakeOpenCR>();
  uint8_t heartbeat_ = 0; R4Clock::time_point last_heartbeat_t_;
  bool r4_read_u8(uint16_t, uint8_t &); bool r4_read_i32(uint16_t, int32_t &);
  int r4_arm_check(const char *, std::array<int32_t, 4> &, uint8_t &);
  bool r4_arm_hold(const std::array<int32_t, 4> &, const char *); bool r4_heartbeat_connect(const char *);
  int readback_goals(const std::array<int32_t, 4> & p, std::array<int32_t, 4> & g) {std::copy_n(opencr_->goal.begin(), 4, g.begin()); return g == p ? 0 : 1;}
};
double r4_ms(R4Clock::time_point a, R4Clock::time_point b) {return std::chrono::duration<double, std::milli>(b - a).count();}
'''
cases = r'''
struct Case {const char * name; double age_ms, mailbox, pre, reply; int goal_off; bool want_ok, want_sent; const char * want_msg;};
int main() {
  const Case C[] = {
    {"normal: heartbeat 50 ms ago", 50, 0, 0, 3, 0, true, true, "220 call"},
    {"Codex F: precheck 350 ms passes, mailbox stall 200 ms -> 220 not sent", 350, 200, 0, 3, 0, false, false, "would go"},
    {"stall BEFORE the check (mutex wait 150 ms) at 300 ms -> not sent", 300, 0, 150, 3, 0, false, false, "would go"},
    {"stall after the mailbox write, 80 ms at 340 ms -> not sent", 340, 80, 0, 3, 0, false, false, "would go"},
    {"220 called ~300 ms, reply 250 ms later (> 500) -> refused although applied", 300, 0, 0, 250, 0, false, true, "reply came"},
    {"entry check: 450 ms -> nothing written", 450, 0, 0, 3, 0, false, false, "since the heartbeat send"},
    {"old goal 80 ticks off, applied hold -> verified", 100, 0, 0, 3, 80, true, true, "220 call"},
  };
  int fails = 0;
  for (const auto & c : C) {
    TurtleBot3ManipulationSystemHardware h; LOG.clear();
    auto & o = *h.opencr_;
    o.mailbox_stall_ms = c.mailbox; o.pre_check_wait_ms = c.pre; o.reply_ms = c.reply; o.goal[0] += c.goal_off;
    std::array<int32_t, 4> p{1500, 1800, 2500, 1800};
    o.hb_send = R4Clock::now() - std::chrono::microseconds((int64_t)(c.age_ms * 1000));
    h.last_heartbeat_t_ = o.hb_send; o.t[15] = 1;
    const bool ok = h.r4_arm_hold(p, c.name);
    const bool sent = o.triggers > 0;
    const bool pass = ok == c.want_ok && sent == c.want_sent && LOG.find(c.want_msg) != std::string::npos &&
                      (!sent || o.handled_ms >= 0) && (!ok || (o.applied && o.handled_ms < 500.0));
    printf("%s | %s | ok=%d sent=%d handled=%.1f ms applied=%d mailbox_writes=%d\n  %s", pass ? "PASS" : "FAIL", c.name, ok, sent,
           o.handled_ms, o.applied, o.mailbox_writes, LOG.c_str());
    fails += !pass;
  }
  // full order with the real heartbeat helper: heartbeat -> hold, normal timing
  {
    TurtleBot3ManipulationSystemHardware h; LOG.clear(); std::array<int32_t, 4> p{1500, 1800, 2500, 1800};
    const bool ok = h.r4_heartbeat_connect("seq") && h.r4_arm_hold(p, "seq");
    const bool pass = ok && h.opencr_->applied && h.opencr_->handled_ms < 400.0;
    printf("%s | heartbeat_connect -> arm_hold (real helpers) | handled %.1f ms\n  %s", pass ? "PASS" : "FAIL", h.opencr_->handled_ms, LOG.c_str());
    fails += !pass;
  }
  printf("%s\n", fails ? "SOME FAILED" : "ALL PASS");
  return fails != 0;
}
'''
out = H / 'hold_test.cpp'
out.write_text(prelude + consts + extra + '\n' + '\n\n'.join(methods) + '\n' + cases)
r = subprocess.run(['g++', '-std=c++17', '-O1', '-g', '-fsanitize=address,undefined', '-fno-sanitize-recover=all', '-Wall',
                    '-Wno-unused-function', '-Wno-unused-variable', '-o', str(H / 'hold_test'), str(out)], capture_output=True, text=True)
print(r.stdout + r.stderr or 'build ok')
sys.exit(r.returncode)
