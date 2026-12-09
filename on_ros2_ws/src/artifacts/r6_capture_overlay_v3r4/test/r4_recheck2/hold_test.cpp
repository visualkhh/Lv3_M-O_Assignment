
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
constexpr uint16_t kR4AddrModel = 0, kR4AddrMillis = 10, kR4AddrConnect = 15, kR4AddrHeartbeat = 19;
constexpr uint16_t kR4AddrWheelVelL = 128, kR4AddrWheelVelR = 132, kR4AddrCmdVel = 150, kR4CmdVelLen = 24;
constexpr uint16_t kR4AddrTorqueJoint = 199, kR4AddrGoal = 200, kR4AddrPresent = 224;
constexpr double kR4MillisLowMs = 30.0, kR4MillisHighMs = 30.0;   // Lv3 12-08: 20 ms update quantisation + 10 ms
constexpr double kR4DisconnectDeadlineS = 3.0;                    // Lv3 S5
constexpr int32_t kR4WheelStillUnits = 2;                          // Lv3 S5 (0.229 rpm units), twice in a row
constexpr int32_t kR4GoalPresentMax = 60;                          // Lv3 S5 (ticks, joints 1..4)
constexpr int32_t kR4GripperGoalPresentMax = 60;                   // Codex R4-B (12-08): gripper 216 vs 240, value for Lv3
constexpr double kR4WindowMaxMs = 400.0;                           // Codex R4 (12-08): 220 only inside the 500 ms window
constexpr double kR4WindowEndMs = 500.0;                           // Codex R4 recheck 2 F (12-09): fw window (fw :956)
constexpr uint16_t kR4AddrGoalGripper = 216, kR4AddrPresentGripper = 240;
constexpr int32_t kGoalSentinel = 0x7FFFFF00;
constexpr uint16_t kAddrGoalRead = 222;
bool TurtleBot3ManipulationSystemHardware::r4_read_u8(uint16_t addr, uint8_t & v)
{
  return opencr_->read_block(addr, 1, &v);
}

bool TurtleBot3ManipulationSystemHardware::r4_read_i32(uint16_t addr, int32_t & v)
{
  uint8_t b[4];
  if (!opencr_->read_block(addr, 4, b)) {return false;}
  std::memcpy(&v, b, 4);
  return true;
}

int TurtleBot3ManipulationSystemHardware::r4_arm_check(
  const char * stage, std::array<int32_t, 4> & present, uint8_t & torque)
{
  // Codex R4-A (12-08): 199 is the AND of every servo's torque (open_manipulator_driver get_torque, a read failure also
  // gives 0), so 0 is NOT proof that all servos are off: some may be on and still executing an unknown goal. Anything
  // but 1 is refused here (all-off recovery needs per-servo evidence and its own reviewed procedure).
  // Codex R4-B (12-08): the gripper (present 240, goal 216) is checked too; nothing is commanded to the gripper here.
  // Order: torque flag, present 224..240, previous goal: sentinel 200..216 -> 222 (no connection gate) -> 200..216.
  uint8_t s[20];
  for (int k = 0; k < 5; k++) {put_i32(s + 4 * k, kGoalSentinel + k);}
  std::array<int32_t, 5> goal{}, pres{};
  if (!r4_read_u8(kR4AddrTorqueJoint, torque)) {return -1;}
  if (torque != 1) {
    RCLCPP_FATAL(logger, "P3_R4 %s arm torque flag (199, AND of all servos) = %u: not proof that every servo is off, "
      "unknown goals cannot be excluded -> refused (no write)", stage, torque);
    return -1;
  }
  for (uint16_t k = 0; k < 4; k++) {
    if (!r4_read_i32(static_cast<uint16_t>(kR4AddrPresent + 4 * k), pres[k])) {return -1;}
  }
  if (!r4_read_i32(kR4AddrPresentGripper, pres[4])) {return -1;}
  uint8_t one = 1;
  if (!opencr_->write_block(kR4AddrGoal, 20, s) || !opencr_->write_block(kAddrGoalRead, 1, &one)) {return -1;}
  for (uint16_t k = 0; k < 4; k++) {
    if (!r4_read_i32(static_cast<uint16_t>(kR4AddrGoal + 4 * k), goal[k])) {return -1;}
  }
  if (!r4_read_i32(kR4AddrGoalGripper, goal[4])) {return -1;}
  int32_t maxdev = 0;
  for (int k = 0; k < 5; k++) {
    if (goal[k] == kGoalSentinel + k) {
      RCLCPP_FATAL(logger, "P3_R4 %s previous goal read-back left the sentinel (%s%d): refused", stage,
        k < 4 ? "joint" : "gripper", k < 4 ? k + 1 : 0);
      return -1;
    }
    if (k < 4) {maxdev = std::max(maxdev, std::abs(goal[k] - pres[k]));}
  }
  const int32_t gdev = std::abs(goal[4] - pres[4]);
  for (int k = 0; k < 4; k++) {present[k] = pres[k];}
  RCLCPP_WARN(logger, "P3_R4 %s arm torque=%u present=[%d,%d,%d,%d] previous goal=[%d,%d,%d,%d] max|goal-present|=%d "
    "gripper present=%d goal=%d |d|=%d", stage, torque, pres[0], pres[1], pres[2], pres[3], goal[0], goal[1], goal[2],
    goal[3], maxdev, pres[4], goal[4], gdev);
  if (maxdev > kR4GoalPresentMax) {
    RCLCPP_FATAL(logger, "P3_R4 %s arm torque ON with an unfinished goal %d ticks from present (> %d): refused",
      stage, maxdev, kR4GoalPresentMax);
    return -1;
  }
  if (gdev > kR4GripperGoalPresentMax) {
    RCLCPP_FATAL(logger, "P3_R4 %s gripper goal %d ticks from present (> %d, unfinished/unknown): refused",
      stage, gdev, kR4GripperGoalPresentMax);
    return -1;
  }
  return 0;
}

bool TurtleBot3ManipulationSystemHardware::r4_arm_hold(const std::array<int32_t, 4> & present, const char * stage)
{
  // Codex R4 recheck 2 F (12-09). Host-side contract, every time counted from just BEFORE the heartbeat write:
  //  (1) the 220 trigger is handed to the bus only if, with the bus mutex held and just before writeTxRx, it is
  //      <= 400 ms (mailbox writes, mutex waits and stalls before it are inside this budget; late -> not sent);
  //  (2) its status reply must come back <= 500 ms, else refused (did it land inside the window: not established).
  // (2) bounds the firmware handling time only under two assumptions that are NOT measured here: the firmware window
  // starts no earlier than the firmware sees the heartbeat (after our send), and the firmware handles the 220 write
  // before it sends the status reply. Read-back of the goals stays as a third check (it cannot tell an applied hold
  // from an old goal that already equals present).
  uint8_t g[16];
  for (int k = 0; k < 4; k++) {put_i32(g + 4 * k, present[k]);}
  std::array<int32_t, 4> got{};
  uint8_t one = 1;
  const auto deadline = last_heartbeat_t_ + std::chrono::microseconds(static_cast<int64_t>(kR4WindowMaxMs * 1000.0));
  const double since_hb = r4_ms(last_heartbeat_t_, R4Clock::now());
  if (since_hb > kR4WindowMaxMs) {
    RCLCPP_FATAL(logger, "P3_R4 %s arm hold not sent: %.0f ms since the heartbeat send (> %.0f, 500 ms window): refused",
      stage, since_hb, kR4WindowMaxMs);
    return false;
  }
  if (!opencr_->write_block(kR4AddrGoal, 16, g)) {
    RCLCPP_FATAL(logger, "P3_R4 %s arm hold mailbox write failed (locked=%d): refused", stage, opencr_->bus_locked());
    return false;
  }
  R4Clock::time_point t_call{}, t_ret{};
  bool late = false;
  if (!opencr_->write_block_before(220, 1, &one, deadline, t_call, t_ret, late)) {
    if (late) {
      RCLCPP_FATAL(logger, "P3_R4 %s arm hold not sent: the 220 trigger would go %.0f ms after the heartbeat send "
        "(> %.0f, checked with the bus held, after the mailbox write): refused", stage, r4_ms(last_heartbeat_t_, t_call),
        kR4WindowMaxMs);
    } else {
      RCLCPP_FATAL(logger, "P3_R4 %s arm hold 220 write failed (locked=%d): refused", stage, opencr_->bus_locked());
    }
    return false;
  }
  const double call_ms = r4_ms(last_heartbeat_t_, t_call), reply_ms = r4_ms(last_heartbeat_t_, t_ret);
  if (reply_ms > kR4WindowEndMs) {
    RCLCPP_FATAL(logger, "P3_R4 %s arm hold 220 called %.0f ms but its reply came %.0f ms after the heartbeat send "
      "(> %.0f window): handled inside the window not established; the 220 may already be applied "
      "(220 applied state unknown, its goal = present): refused", stage, call_ms, reply_ms, kR4WindowEndMs);
    return false;
  }
  if (readback_goals(present, got) != 0) {
    RCLCPP_FATAL(logger, "P3_R4 %s arm hold = present not verified (got [%d,%d,%d,%d], locked=%d): refused",
      stage, got[0], got[1], got[2], got[3], opencr_->bus_locked());
    return false;
  }
  RCLCPP_WARN(logger, "P3_R4 %s arm hold = present verified [%d,%d,%d,%d] (220 call %.0f ms, 220 reply %.0f ms, "
    "verified %.0f ms after the heartbeat send)", stage, got[0], got[1], got[2], got[3], call_ms, reply_ms,
    r4_ms(last_heartbeat_t_, R4Clock::now()));
  return true;
}

bool TurtleBot3ManipulationSystemHardware::r4_heartbeat_connect(const char * stage)
{
  uint8_t last = 0;
  if (!r4_read_u8(kR4AddrHeartbeat, last)) {return false;}
  heartbeat_ = static_cast<uint8_t>(last + 1);   // uint8 wrap: 255 -> 0 is still a change (fw :956 needs a change)
  const uint8_t sent = heartbeat_;
  // Lv3 R4 window condition (12-08): the 500 ms firmware window starts when the firmware sees this heartbeat, which
  // is after this host time, so the 400 ms hold budget counts from just BEFORE the heartbeat write (not from the
  // 15=1 confirmation, which may come up to ~300 ms later).
  const auto t_send = R4Clock::now();
  opencr_->send_heartbeat(heartbeat_++);
  if (opencr_->bus_locked()) {return false;}
  const auto t0 = R4Clock::now();
  uint8_t c = 0;
  while (r4_ms(t0, R4Clock::now()) < 300.0) {
    if (!r4_read_u8(kR4AddrConnect, c)) {return false;}
    if (c == 1) {
      last_heartbeat_t_ = t_send;
      RCLCPP_WARN(logger, "P3_R4 %s heartbeat %u (previous %u) -> connected %.0f ms after the heartbeat send", stage, sent, last,
        r4_ms(t_send, R4Clock::now()));
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  RCLCPP_FATAL(logger, "P3_R4 %s heartbeat %u (previous %u) did not connect within 300 ms: refused", stage, sent, last);
  return false;
}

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
