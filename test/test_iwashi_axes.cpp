// IwashiAxes against a simulated board that follows the rules of iwashi1 (Servo.c, CanBus.c)
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <deque>
#include <map>
#include <string>
#include <vector>

#include "actuator_controller/iwashi_axes.hpp"

namespace ac = actuator_controller;
using ac::IwashiAxes;

struct Board
{
  int bus = 3, number = 1;
  bool alive = true, drive = false, estop = true, origin = true, brushed = false;
  uint8_t mode = SCP_MODE_OFF, fault = 0;
  float value = 0, pos = 0, speed = 0, wall = -1e9f;
  std::map<int, float> ram, flash;
  std::map<int, float> boot;
  bool solo = false;
  int reboots = 0, saves = 0, dead_ms = 0, cmd_age = 0, wall_ms = 0;
  std::vector<std::pair<uint8_t, float>> commands;      // changes only
  // trajectory
  uint8_t ts = 0;
  int delay = 0;
  uint32_t tt = 0, end = 0;
  size_t max_queue = 0;
  bool last = false;
  int dropped = 0;
  struct P {uint32_t t; float p, v;};
  std::deque<P> q;
  std::vector<P> passed;

  Board()
  {
    for (unsigned i = 0; i < iw_param_count; i++) {flash[iw_params[i].id] = iw_params[i].def;}
    ram = boot = flash;
  }
  bool ready() const {return !fault && (solo || (!estop && drive));}
  void off() {mode = SCP_MODE_OFF; if (ts == 1 || ts == 2) {ts = SCP_TRAJ_STOPPED;}}
  void notice(bool stopped, bool d)
  {
    if (stopped && !estop) {origin = false;}
    estop = stopped;
    drive = d && !stopped;
    if (!ready()) {off();}
  }
  void reboot() {ram = boot = flash; mode = 0; pos = 0; origin = true; solo = false; reboots++;}

  template<class Reply>
  void rx(uint32_t id, const uint8_t * d, Reply reply)
  {
    if (!alive || dead_ms > 0 || static_cast<int>(SCP_BOARD_OF(id)) != number) {return;}
    if (SCP_FUNC_OF(id) == SCP_FUNC_CMD) {
      scp_cmd_t c;
      std::memcpy(&c, d, 8);
      cmd_age = 0;
      if (c.mode == SCP_MODE_OFF) {fault = 0; off(); note(c.mode, c.value); return;}
      if (!ready() || ((c.mode == SCP_MODE_POSITION || c.mode == SCP_MODE_TRAJ) && !origin)) {
        return;
      }
      note(c.mode, c.value);
      if (c.mode == SCP_MODE_TRAJ) {
        ts = SCP_TRAJ_WAITING; delay = static_cast<int>(c.value); tt = end = 0; last = false;
        q.clear(); passed.clear(); dropped = 0;
      } else if (ts == 1 || ts == 2) {
        ts = SCP_TRAJ_STOPPED;
      } else {
        ts = 0;
      }
      if (c.mode == SCP_MODE_HOMING && mode != c.mode) {wall_ms = 0;}
      mode = c.mode; value = c.value;
    } else if (SCP_FUNC_OF(id) == SCP_FUNC_TRAJ) {
      scp_traj_point_t p;
      std::memcpy(&p, d, 8);
      if ((ts != 1 && ts != 2) || last) {return;}
      if (q.size() >= SCP_TRAJ_QUEUE) {dropped++; return;}
      end += p.dt_ms & 0x7FFF;
      q.push_back({end, p.position_deg, static_cast<float>(p.speed_rpm)});
      max_queue = std::max(max_queue, q.size());
      last = p.dt_ms & SCP_TRAJ_LAST;
    } else {
      scp_param_t r;
      std::memcpy(&r, d, 8);
      r.result = 0;
      bool rb = false;
      switch (r.op) {
        case SCP_OP_WRITE: ram[r.id] = r.value; break;
        case SCP_OP_READ: break;
        case SCP_OP_SAVE:
          if (mode) {r.result = SCP_RES_BUSY;} else {flash = ram; saves++;}
          break;
        case SCP_OP_REBOOT: rb = true; break;
        case SCP_OP_SOLO: if (r.id < 2) {solo = r.id;} break;
        case SCP_OP_SET_POSITION: pos = r.value; origin = true; break;
      }
      r.flags = need_reboot() ? SCP_PF_NEED_REBOOT : 0;
      r.value = r.op == SCP_OP_SOLO ? solo : r.id == SCP_P_MOTOR_TYPE ? brushed : ram[r.id];
      uint8_t out[8];
      std::memcpy(out, &r, 8);
      reply(SCP_ID(SCP_FUNC_PARAM_REPLY, number), out);
      if (rb) {reboot(); dead_ms = 1500;}
    }
  }
  void note(uint8_t m, float v)
  {
    if (commands.empty() || commands.back() != std::make_pair(m, v)) {commands.push_back({m, v});}
  }
  bool need_reboot()
  {
    for (int i = 2; i < 16; i++) {if (ram[i] != boot[i]) {return true;}}
    return false;
  }
  void step()                        // 1 ms
  {
    if (dead_ms > 0) {dead_ms--; return;}
    if (mode >= 1 && mode <= 3 && ram[SCP_P_CMD_TIMEOUT_MS] > 0 &&
      ++cmd_age > ram[SCP_P_CMD_TIMEOUT_MS]) {off();}
    float vmax = ram[SCP_P_VEL_MAX];
    speed = 0;
    if (mode == SCP_MODE_SPEED) {speed = std::clamp(value, -vmax, vmax);}
    if (mode == SCP_MODE_POSITION) {
      float st = std::clamp(value - pos, -vmax * 0.006f, vmax * 0.006f);
      speed = st / 0.006f;
    }
    if (mode == SCP_MODE_HOMING) {
      speed = value;
      if (pos + speed * 0.006f < wall) {
        speed = 0;
        if (++wall_ms > 400) {
          mode = SCP_MODE_POSITION; pos = value = ram[SCP_P_HOME_OFFSET]; origin = true;
        }
      }
    }
    pos += speed * 0.006f;
    if (mode != SCP_MODE_TRAJ) {return;}
    if (ts == 1) {if (--delay > 0) {return;} ts = 2;} else {tt++;}
    while (!q.empty() && tt >= q.front().t) {
      pos = q.front().p; passed.push_back(q.front()); q.pop_front();
    }
    if (q.empty()) {
      ts = last ? SCP_TRAJ_DONE : SCP_TRAJ_UNDERFLOW; mode = SCP_MODE_POSITION; value = pos;
    }
  }
};

class Iwashi : public ::testing::Test
{
protected:
  Iwashi()
  : axes([this](int bus, uint32_t id, uint8_t, const uint8_t * d, uint8_t) {
        frames++;
        for (Board & b : boards) {
          if (b.bus != bus) {continue;}
          b.rx(id, d, [&](uint32_t rid, const uint8_t * r) {
            axes.can_rx(bus, rid, false, r, 8, ms);
          });
        }
      },
      [this](IwashiAxes::Level, const std::string & t) {log.push_back(t);})
  {
    boards.resize(1);
    p.resize(1);
    p[0].enable = true;
    p[0].name = "arm";
  }
  void start(bool d = true)
  {
    axes.configure(p, ms);
    system(false, d);
    run(400);
  }
  void system(bool stop, bool d)
  {
    drive = d && !stop;
    for (Board & b : boards) {b.notice(stop, d);}
  }
  void run(int n)
  {
    for (int k = 0; k < n; k++) {
      ms++;
      for (Board & b : boards) {
        b.step();
        if (ms % 10 == 3 && b.alive && b.dead_ms == 0 && b.ram[SCP_P_STATE_PERIOD_MS] > 0) {
          send_state(b);
        }
      }
      if (ms % 2 == 0) {axes.flush(ms);}
      if (ms % 10 == 0) {axes.tick(ms, true, drive);}
    }
  }
  void send_state(Board & b)
  {
    uint8_t d[8];
    scp_state_t s{b.pos, b.speed};
    std::memcpy(d, &s, 8);
    axes.can_rx(b.bus, SCP_ID(SCP_FUNC_STATE, b.number), false, d, 8, ms);
    scp_state2_t s2{};
    s2.vbus_10mv = 2400;
    s2.fault = b.fault ? b.fault : b.estop ? SCP_FAULT_ESTOP : b.drive ? 0 : SCP_FAULT_NOT_DRIVE;
    s2.mode_flags = static_cast<uint8_t>(b.mode | (b.origin ? 0 : SCP_SF_NO_ORIGIN) |
      (b.ready() ? SCP_SF_READY : 0) | (b.need_reboot() ? SCP_SF_NEED_REBOOT : 0) |
      (b.fault ? SCP_SF_FAULT : 0));
    std::memcpy(d, &s2, 8);
    axes.can_rx(b.bus, SCP_ID(SCP_FUNC_STATE2, b.number), false, d, 8, ms);
    if (b.ts) {
      scp_state3_t s3{b.ts, static_cast<uint8_t>(b.q.size()), static_cast<uint8_t>(b.dropped), 0,
        b.tt};
      std::memcpy(d, &s3, 8);
      axes.can_rx(b.bus, SCP_ID(SCP_FUNC_STATE3, b.number), false, d, 8, ms);
    }
  }
  std::string cmd(uint8_t mode, double v = 0, double lim = 0)
  {
    return axes.command(0, mode, v, lim, ms);
  }
  std::vector<ac::IwashiTrajPoint> line(int n, uint32_t dt)
  {
    std::vector<ac::IwashiTrajPoint> out;
    for (int i = 1; i <= n; i++) {out.push_back({i * dt, i * 0.5f, 10.0f});}
    return out;
  }

  uint32_t ms = 0xFFFFFF00u;         // the clock wraps during the tests
  bool drive = false;
  int frames = 0;
  std::vector<Board> boards;
  std::vector<ac::IwashiParams> p;
  std::vector<std::string> log;
  IwashiAxes axes;
};

TEST(IwashiSettings, NamesForRos)
{
  ASSERT_NE(ac::iwashi_setting("cur_limit"), nullptr);
  EXPECT_EQ(ac::iwashi_setting("cur_limit")->id, SCP_P_CUR_LIMIT);
  for (const char * n : {"board_id", "motor_type", "estop_watch", "spring_k", "home_current",
      "x"})
  {
    EXPECT_EQ(ac::iwashi_setting(n), nullptr) << n;
  }
}

TEST_F(Iwashi, SettingsAreSentAndOthersAreKept)
{
  boards[0].ram[SCP_P_SPD_KP] = 0.5f;
  boards[0].ram[SCP_P_ESTOP_WATCH] = 0.0f;
  boards[0].solo = true;
  p[0].ram[SCP_P_CUR_LIMIT] = 5.0f;
  start();
  EXPECT_TRUE(axes.state(0).configured);
  EXPECT_TRUE(axes.state(0).ready);
  EXPECT_EQ(boards[0].ram[SCP_P_CUR_LIMIT], 5.0f);
  EXPECT_EQ(boards[0].ram[SCP_P_SPD_KP], 0.5f);
  EXPECT_EQ(boards[0].ram[SCP_P_ESTOP_WATCH], 1.0f);
  EXPECT_EQ(boards[0].ram[SCP_P_CMD_TIMEOUT_MS], 100.0f);
  EXPECT_FALSE(boards[0].solo);
}

TEST_F(Iwashi, SilentBoardIsWokenUp)
{
  boards[0].ram[SCP_P_STATE_PERIOD_MS] = 0.0f;
  start();
  run(2000);
  EXPECT_TRUE(axes.state(0).ready);
}

TEST_F(Iwashi, VelocityIsRepeatedThenHeld)
{
  start();
  EXPECT_EQ(cmd(ac::MM_VELOCITY, 100), "");
  run(400);
  EXPECT_EQ(boards[0].mode, SCP_MODE_SPEED);
  EXPECT_EQ(axes.state(0).mode, ac::MM_VELOCITY);
  run(400);                          // no command for 500 ms
  EXPECT_EQ(boards[0].mode, SCP_MODE_POSITION);
  EXPECT_EQ(axes.state(0).mode, ac::MM_HOLD);
  float at = boards[0].pos;
  run(500);
  EXPECT_NEAR(boards[0].pos, at, 0.1);
}

TEST_F(Iwashi, CurrentTimesOutToOff)
{
  start();
  EXPECT_EQ(cmd(ac::MM_CURRENT, 1500), "");
  run(100);
  EXPECT_EQ(boards[0].mode, SCP_MODE_CURRENT);
  EXPECT_FLOAT_EQ(boards[0].value, 1.5f);
  run(600);
  EXPECT_EQ(boards[0].mode, SCP_MODE_OFF);
}

TEST_F(Iwashi, VoltageOnlyForBrushedMotors)
{
  start();
  EXPECT_NE(cmd(ac::MM_VOLTAGE, 3), "");
  boards[0].brushed = true;
  boards[0].dead_ms = 1000;
  run(2000);
  EXPECT_EQ(cmd(ac::MM_VOLTAGE, 3), "");
  run(50);
  EXPECT_EQ(boards[0].mode, SCP_MODE_VOLTAGE);
}

TEST_F(Iwashi, SpeedLimitIsTemporary)
{
  p[0].ram[SCP_P_VEL_MAX] = 300.0f;
  start();
  EXPECT_EQ(cmd(ac::MM_POSITION, 90, 30), "");
  run(50);
  EXPECT_EQ(boards[0].ram[SCP_P_VEL_MAX], 30.0f);
  EXPECT_EQ(boards[0].mode, SCP_MODE_POSITION);
  EXPECT_EQ(cmd(ac::MM_POSITION, 0, 9999), "");           // never above the setting
  run(50);
  EXPECT_EQ(boards[0].ram[SCP_P_VEL_MAX], 300.0f);
  EXPECT_TRUE(axes.state(0).configured);
}

TEST_F(Iwashi, NothingResumesAfterDriveEnds)
{
  start();
  cmd(ac::MM_VELOCITY, 100);
  run(100);
  system(false, false);              // READY
  run(50);
  EXPECT_EQ(boards[0].mode, SCP_MODE_OFF);
  EXPECT_NE(cmd(ac::MM_VELOCITY, 100), "");
  system(false, true);
  run(300);
  EXPECT_EQ(boards[0].mode, SCP_MODE_OFF);
  EXPECT_TRUE(axes.state(0).homed);                       // READY keeps the zero
}

TEST_F(Iwashi, EmergencyLosesTheZero)
{
  start();
  system(true, false);
  run(100);
  system(false, true);
  run(100);
  EXPECT_FALSE(axes.state(0).homed);
  EXPECT_NE(cmd(ac::MM_POSITION, 10), "");
  EXPECT_NE(axes.trajectory_refusal(0), "");
  EXPECT_EQ(cmd(ac::MM_HOLD), "");                        // without a zero: speed 0
  run(500);
  EXPECT_EQ(boards[0].mode, SCP_MODE_SPEED);
  EXPECT_EQ(axes.state(0).mode, ac::MM_HOLD);
}

TEST_F(Iwashi, FaultDropsTheCommand)
{
  start();
  cmd(ac::MM_VELOCITY, 100);
  run(300);
  boards[0].fault = SCP_FAULT_OVERCURRENT;
  boards[0].off();
  run(50);
  boards[0].fault = 0;               // must not start again by itself
  run(300);
  EXPECT_EQ(boards[0].mode, SCP_MODE_OFF);
  boards[0].fault = SCP_FAULT_OVERCURRENT;
  run(50);
  EXPECT_NE(cmd(ac::MM_VELOCITY, 100), "");
  EXPECT_EQ(cmd(ac::MM_OFF), "");
  run(50);
  EXPECT_EQ(cmd(ac::MM_VELOCITY, 100), "");
}

TEST_F(Iwashi, HomingHardStopThenMove)
{
  p[0].home_method = ac::IwashiParams::HARD_STOP;
  p[0].home_auto = p[0].home_required = p[0].home_after_move = true;
  p[0].home_position_deg = -20.0;
  p[0].home_after_position_deg = 5.0;
  p[0].ram[SCP_P_HOME_OFFSET] = -20.0f;
  boards[0].wall = -30.0f;
  start(false);
  EXPECT_FALSE(axes.state(0).homed);
  system(false, true);
  run(100);
  EXPECT_TRUE(axes.state(0).homing);
  EXPECT_NE(cmd(ac::MM_VELOCITY, 10), "");
  run(1500);
  EXPECT_TRUE(axes.state(0).homed);
  EXPECT_NEAR(boards[0].pos, 5.0, 0.1);
  system(true, false);               // the zero is lost: homing again at the next DRIVE
  run(50);
  boards[0].wall = boards[0].pos - 10.0f;
  system(false, true);
  run(1500);
  EXPECT_TRUE(axes.state(0).homed);
  EXPECT_NEAR(boards[0].pos, 5.0, 0.1);
}

TEST_F(Iwashi, HomingHereAndTimeout)
{
  p[0].home_method = ac::IwashiParams::HERE;
  p[0].home_position_deg = 45.0;
  start();
  EXPECT_EQ(axes.home(0, 0.0, ms), "");
  run(200);
  EXPECT_TRUE(axes.state(0).homed);
  EXPECT_NEAR(boards[0].pos, 45.0, 0.1);
  p[0].home_timeout_s = 1.0;
  axes.configure(p, ms);
  EXPECT_EQ(cmd(ac::MM_HOMING, 50), "");                  // no wall in that direction
  run(1200);
  EXPECT_FALSE(axes.state(0).homing);
  EXPECT_EQ(boards[0].mode, SCP_MODE_OFF);
}

TEST_F(Iwashi, RebootSettingsBlockUntilSaved)
{
  p[0].reboot[SCP_P_GEAR] = 36.0f;
  p[0].ram[SCP_P_VEL_MAX] = 200.0f;
  start();
  EXPECT_FALSE(axes.state(0).configured);
  EXPECT_NE(cmd(ac::MM_VELOCITY, 10).find("GEAR"), std::string::npos);
  EXPECT_EQ(boards[0].ram[SCP_P_GEAR], 1.0f);             // not written by itself
  EXPECT_EQ(boards[0].saves, 0);
  EXPECT_EQ(axes.save(0, ms), "");
  run(3000);
  EXPECT_EQ(boards[0].saves, 1);
  EXPECT_EQ(boards[0].reboots, 1);
  EXPECT_EQ(boards[0].flash[SCP_P_GEAR], 36.0f);
  EXPECT_TRUE(axes.state(0).ready);
  EXPECT_EQ(axes.save(0, ms), "");                        // nothing to reboot for
  run(1000);
  EXPECT_EQ(boards[0].reboots, 1);
  EXPECT_TRUE(axes.state(0).ready);
}

TEST_F(Iwashi, RestartedBoardGetsTheSettingsAgain)
{
  p[0].ram[SCP_P_CUR_LIMIT] = 5.0f;
  start();
  cmd(ac::MM_VELOCITY, 100);
  run(50);
  boards[0].reboot();                // faster than the offline detection
  run(20);
  EXPECT_EQ(boards[0].ram[SCP_P_CUR_LIMIT], 3.0f);
  run(6000);
  EXPECT_EQ(boards[0].ram[SCP_P_CUR_LIMIT], 5.0f);
  EXPECT_TRUE(axes.state(0).ready);
  boards[0].alive = false;
  run(500);
  EXPECT_FALSE(axes.state(0).online);
  EXPECT_NE(cmd(ac::MM_VELOCITY, 10), "");
  boards[0].reboot();
  boards[0].alive = true;
  run(300);
  EXPECT_EQ(boards[0].ram[SCP_P_CUR_LIMIT], 5.0f);
  EXPECT_EQ(boards[0].mode, SCP_MODE_OFF);
}

TEST_F(Iwashi, TuningDoesNotStopTheMotor)
{
  start();
  cmd(ac::MM_VELOCITY, 100);
  run(100);
  size_t n = boards[0].commands.size();
  p[0].ram[SCP_P_SPD_KP] = 0.01f;
  axes.configure(p, ms);
  run(100);
  EXPECT_FLOAT_EQ(boards[0].ram[SCP_P_SPD_KP], 0.01f);
  EXPECT_EQ(boards[0].mode, SCP_MODE_SPEED);
  EXPECT_EQ(boards[0].commands.size(), n);
}

TEST_F(Iwashi, LongTrajectory)
{
  start();
  cmd(ac::MM_POSITION, 0, 20);       // leaves a low VEL_MAX behind
  run(50);
  ASSERT_EQ(axes.trajectory_refusal(0), "");
  auto pts = line(500, 10);
  ASSERT_EQ(IwashiAxes::check_trajectory(pts), "");
  axes.start_trajectory(0, pts, ms + 150, ms);
  run(140);
  EXPECT_EQ(boards[0].ts, SCP_TRAJ_WAITING);
  EXPECT_EQ(boards[0].ram[SCP_P_VEL_MAX], 500.0f);
  EXPECT_NE(cmd(ac::MM_VELOCITY, 10), "");
  run(5100);
  EXPECT_EQ(axes.trajectory(0), IwashiAxes::Traj::DONE) << axes.trajectory_error(0);
  EXPECT_EQ(boards[0].passed.size(), 500u);
  EXPECT_EQ(boards[0].dropped, 0);
  EXPECT_LE(boards[0].max_queue, 64u);
  EXPECT_NEAR(boards[0].pos, 250.0, 0.01);
  EXPECT_EQ(axes.state(0).mode, ac::MM_HOLD);
  axes.start_trajectory(0, line(3, 100), ms + 150, ms);   // the old DONE must not count
  run(100);
  EXPECT_EQ(axes.trajectory(0), IwashiAxes::Traj::ACTIVE);
  run(500);
  EXPECT_EQ(axes.trajectory(0), IwashiAxes::Traj::DONE);
}

TEST_F(Iwashi, TrajectoryStops)
{
  start();
  axes.start_trajectory(0, line(300, 10), ms + 150, ms);
  run(500);
  system(false, false);
  run(50);
  EXPECT_EQ(axes.trajectory(0), IwashiAxes::Traj::FAILED);
  system(false, true);
  run(200);
  EXPECT_EQ(boards[0].mode, SCP_MODE_OFF);
  axes.start_trajectory(0, line(300, 10), ms + 150, ms);
  run(500);
  EXPECT_EQ(cmd(ac::MM_HOLD), "");
  run(300);
  EXPECT_EQ(axes.trajectory(0), IwashiAxes::Traj::FAILED);
  EXPECT_EQ(boards[0].mode, SCP_MODE_POSITION);
}

TEST_F(Iwashi, CheckTrajectory)
{
  EXPECT_NE(IwashiAxes::check_trajectory({}), "");
  EXPECT_NE(IwashiAxes::check_trajectory({{0, 1, 0}}), "");
  EXPECT_NE(IwashiAxes::check_trajectory({{10, 1, 0}, {10, 2, 0}}), "");
  EXPECT_NE(IwashiAxes::check_trajectory({{40000, 1, 0}}), "");
}

TEST_F(Iwashi, SixteenBoardsOnOneBus)
{
  boards.resize(16);
  p.resize(16);
  for (int i = 0; i < 16; i++) {
    boards[i].number = i + 1;
    p[i].enable = true;
    p[i].board = i + 1;
    p[i].name = "i" + std::to_string(i);
  }
  start();
  run(400);
  for (int i = 0; i < 16; i++) {
    ASSERT_EQ(axes.trajectory_refusal(i), "") << i;
    axes.start_trajectory(i, line(300, 10), ms + 150, ms);
  }
  run(3300);
  for (int i = 0; i < 16; i++) {
    EXPECT_EQ(axes.trajectory(i), IwashiAxes::Traj::DONE) << axes.trajectory_error(i);
    EXPECT_EQ(boards[i].passed.size(), 300u);
  }
}
