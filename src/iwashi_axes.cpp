#include "actuator_controller/iwashi_axes.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <iterator>
#include <utility>

namespace actuator_controller
{
namespace
{
constexpr size_t kQueueMax = 200;          // frames waiting per bus
constexpr size_t kPointBacklog = 25;       // trajectory points are added while fewer frames are waiting
constexpr uint32_t kBoardPoints = 60;      // points kept on the board (its queue: SCP_TRAJ_QUEUE)
constexpr uint32_t kReactMs = 200;         // the board must have followed a command after this time

int32_t since(uint32_t now, uint32_t then) {return static_cast<int32_t>(now - then);}
}  // namespace

std::vector<const iw_param_info_t *> iwashi_settings()
{
  std::vector<const iw_param_info_t *> out;
  for (unsigned k = 0; k < iw_param_count; k++) {
    uint8_t id = iw_params[k].id;
    if (id == SCP_P_BOARD_ID || id == SCP_P_MOTOR_TYPE || id == SCP_P_ESTOP_WATCH ||
      id >= SCP_P_HOME_CURRENT)
    {
      continue;
    }
    out.push_back(&iw_params[k]);
  }
  return out;
}

const iw_param_info_t * iwashi_setting(const std::string & name)
{
  const iw_param_info_t * info = iw_param_by_name(name.c_str());
  for (const auto * s : iwashi_settings()) {
    if (s == info) {return s;}
  }
  return nullptr;
}

// ============================================================================
// setup
// ============================================================================
IwashiAxes::IwashiAxes(SendFn send, LogFn log)
: send_(std::move(send)), log_(std::move(log))
{
  for (int b = 0; b < kBuses; b++) {
    ctx_[b] = {this, b + 1};
    iw_init(&bus_[b], &IwashiAxes::send_cb, &ctx_[b]);
    bus_[b].on_reply = &IwashiAxes::reply_cb;
  }
}

void IwashiAxes::configure(const std::vector<IwashiParams> & params, uint32_t ms)
{
  std::vector<Axis> old = std::move(axes_);
  axes_.assign(params.size(), {});
  for (size_t i = 0; i < params.size(); i++) {
    const IwashiParams & n = params[i];
    bool keep = false;
    if (i < old.size() && old[i].p.enable) {
      const IwashiParams & o = old[i].p;
      keep = n.enable && n.bus == o.bus && n.board == o.board && n.reboot == o.reboot &&
        n.home_method == o.home_method && n.home_direction == o.home_direction &&
        n.home_position_deg == o.home_position_deg;
      if (!keep) {
        forget_motion(old[i], "settings changed");
        if (old[i].online) {send_off(old[i]);}
      }
    }
    Axis & a = axes_[i];
    std::map<uint8_t, float> before;
    if (keep) {
      a = std::move(old[i]);
      before = a.p.ram;
    }
    a.p = n;
    // always set by this node: the boards must stop by themselves when commands or the controller disappear
    a.p.ram[SCP_P_ESTOP_WATCH] = 1.0f;
    a.p.ram.emplace(SCP_P_CMD_TIMEOUT_MS, 100.0f);
    a.p.ram.emplace(SCP_P_STATE_PERIOD_MS, 10.0f);
    if (keep && before == a.p.ram) {continue;}
    a.synced = false;              // sync() sends what is different, the motor keeps running
    a.sync_at_ms = ms;
    a.verify_ms = ms;
    auto vel = a.p.ram.find(SCP_P_VEL_MAX);
    if (vel != a.p.ram.end()) {a.vel_base = a.vel_want = vel->second;}
  }
}

void IwashiAxes::set_timing(int64_t stream_period_ms, int64_t command_timeout_ms)
{
  stream_period_ms_ = stream_period_ms;
  command_timeout_ms_ = command_timeout_ms;
}

// ============================================================================
// CAN frames
// ============================================================================
int IwashiAxes::send_cb(void * ctx, uint32_t id, const uint8_t * data, uint8_t dlc)
{
  auto * c = static_cast<BusCtx *>(ctx);
  return c->self->queue_frame(c->bus, id, 0, data, dlc) ? 1 : 0;
}

bool IwashiAxes::queue_frame(
  int bus, uint32_t id, uint8_t flags, const uint8_t * data, uint8_t dlc)
{
  auto & q = queue_[bus - 1];
  if (q.size() >= kQueueMax) {return false;}
  Frame f{};
  f.id = id;
  f.flags = flags;
  f.dlc = dlc;
  std::memcpy(f.data, data, std::min<size_t>(dlc, 8));
  q.push_back(f);
  return true;
}

bool IwashiAxes::owns_command_id(int bus, uint32_t id) const
{
  if (!SCP_IS_SCP_ID(id) || id > 0x7FFu || SCP_FUNC_OF(id) >= SCP_FUNC_STATE) {return false;}
  for (const Axis & a : axes_) {
    if (a.p.enable && a.p.bus == bus && a.p.board == static_cast<int>(SCP_BOARD_OF(id))) {
      return true;
    }
  }
  return false;
}

bool IwashiAxes::can_rx(
  int bus, uint32_t id, bool ext_or_rtr, const uint8_t * data, uint8_t dlc, uint32_t ms)
{
  if (bus < 1 || bus > kBuses) {return false;}
  int n = iw_rx(&bus_[bus - 1], id, ext_or_rtr, data, dlc, ms);
  if (n == 0) {return false;}
  for (const Axis & a : axes_) {
    if (a.p.enable && a.p.bus == bus && a.p.board == n) {return true;}
  }
  return false;
}

// The controller has room for 32 frames per bus: spread them out
void IwashiAxes::flush(uint32_t ms)
{
  for (int b = 0; b < kBuses; b++) {
    iw_poll(&bus_[b], ms);
    auto & q = queue_[b];
    if (!connected_) {q.clear(); continue;}
    for (int k = 0; k < kFlushFrames && !q.empty(); k++) {
      const Frame & f = q.front();
      send_(b + 1, f.id, f.flags, f.data, f.dlc);
      q.pop_front();
    }
  }
}

void IwashiAxes::purge(const Axis & a)
{
  auto & q = queue_[a.p.bus - 1];
  const uint32_t cmd = SCP_ID(SCP_FUNC_CMD, a.p.board), pt = SCP_ID(SCP_FUNC_TRAJ, a.p.board);
  q.erase(
    std::remove_if(q.begin(), q.end(), [&](const Frame & f) {
      return f.flags == 0 && (f.id == cmd || f.id == pt);
    }), q.end());
}

void IwashiAxes::shutdown()
{
  for (Axis & a : axes_) {
    if (!a.p.enable || !a.online) {continue;}
    uint8_t d[8];
    iw_enc_cmd(d, SCP_MODE_OFF, 0.0f);
    send_(a.p.bus, SCP_ID(SCP_FUNC_CMD, a.p.board), 0, d, 8);
    if (!std::isnan(a.vel_base) && a.vel_want != a.vel_base) {    // a temporary speed limit must not stay
      iw_enc_param(d, SCP_OP_WRITE, SCP_P_VEL_MAX, a.vel_base);
      send_(a.p.bus, SCP_ID(SCP_FUNC_PARAM, a.p.board), 0, d, 8);
    }
  }
}

void IwashiAxes::reply_cb(
  void * ctx, iw_bus_t *, int board, const iw_req_t * req, uint8_t result,
  float)
{
  auto * c = static_cast<BusCtx *>(ctx);
  c->self->on_reply(c->bus, board, *req, result);
}

void IwashiAxes::on_reply(int bus, int board_no, const iw_req_t & req, uint8_t result)
{
  for (Axis & a : axes_) {
    if (!a.p.enable || a.p.bus != bus || a.p.board != board_no) {continue;}
    if (req.op == SCP_OP_SET_POSITION) {a.home_reply = result;}
    if (!a.online) {return;}                     // probing a board that is not there
    const iw_param_info_t * info = iw_param_find(req.id);
    if (result != SCP_RES_OK) {
      std::string what = req.op == SCP_OP_WRITE || req.op == SCP_OP_READ ?
        std::string(info ? info->name : "?") : req.op == SCP_OP_SAVE ? "SAVE" :
        req.op == SCP_OP_REBOOT ? "REBOOT" : req.op == SCP_OP_SOLO ? "SOLO" : "SET_POSITION";
      log_(ERROR, label(a) + ": " + what + " failed: " + iw_result_name(result));
      a.sync_at_ms += 2000;                      // do not repeat a refused value all the time
      if (a.saving) {
        a.saving = false;
        iw_cancel(&bus_[bus - 1], board_no);
        log_(ERROR, label(a) + ": settings not saved (the motor must be OFF)");
      }
      return;
    }
    if (a.saving && req.op == SCP_OP_SAVE) {
      if (board(a).param_flags & SCP_PF_NEED_REBOOT) {
        log_(INFO, label(a) + ": settings saved, rebooting the board");
        iw_reboot(&bus_[bus - 1], board_no);
      } else {
        log_(INFO, label(a) + ": settings saved");
        a.saving = false;
      }
    }
    if (a.saving && req.op == SCP_OP_REBOOT) {
      a.saving = false;
      uint32_t t = board(a).sent_ms;
      reset_session(a, t);
      a.sync_at_ms = t + 500;                    // it goes offline before that
    }
    return;
  }
}

// ============================================================================
// state
// ============================================================================
std::string IwashiAxes::label(const Axis & a) const
{
  return "iwashi \"" + a.p.name + "\" (bus " + std::to_string(a.p.bus) + ", board " +
         std::to_string(a.p.board) + ")";
}

bool IwashiAxes::vel_ready(const Axis & a) const
{
  const iw_board_t & b = board(a);
  return b.param_known[SCP_P_VEL_MAX] && b.param[SCP_P_VEL_MAX] == a.vel_want;
}

bool IwashiAxes::settings_ok(const Axis & a, bool with_reboot) const
{
  const iw_board_t & b = board(a);
  if (!b.solo_known || b.solo || std::isnan(a.vel_base)) {return false;}
  for (const auto & [id, v] : a.p.ram) {
    if (id != SCP_P_VEL_MAX && !(b.param_known[id] && b.param[id] == v)) {return false;}
  }
  if (!with_reboot) {return true;}
  for (const auto & [id, v] : a.p.reboot) {
    if (!(b.param_known[id] && b.param[id] == v)) {return false;}
  }
  return !(b.flags & SCP_SF_NEED_REBOOT);
}

// settings that only save() can put right
std::string IwashiAxes::setting_problem(const Axis & a) const
{
  const iw_board_t & b = board(a);
  std::string text;
  for (const auto & [id, v] : a.p.reboot) {
    if (b.param_known[id] && b.param[id] != v) {
      char s[96];
      std::snprintf(s, sizeof(s), " %s (file %g, board %g)", iw_param_find(id)->name, v,
          b.param[id]);
      text += s;
    }
  }
  if (text.empty() && (b.flags & SCP_SF_NEED_REBOOT)) {text = " (changed, not rebooted yet)";}
  return text.empty() ? "" : "settings differ from the board:" + text + ", call ~/save_iwashi";
}

std::string IwashiAxes::refusal(const Axis & a) const
{
  if (!a.p.enable) {return "not enabled";}
  if (!connected_ || !drive_) {
    return "controller is not in DRIVE (turn the start switch OFF -> ON)";
  }
  if (!a.online) {return "no answer from the board";}
  if (a.saving) {return "saving the settings";}
  if (!settings_ok(a, true)) {
    std::string p = setting_problem(a);
    return p.empty() ? "the settings are not on the board yet" : p;
  }
  const iw_board_t & b = board(a);
  if (b.flags & SCP_SF_READY) {return "";}
  std::string r = std::string("board not ready: ") + iw_fault_name(b.fault);
  if (b.flags & SCP_SF_FAULT) {r += " (OFF clears the fault)";}
  return r;
}

std::string IwashiAxes::origin_refusal(const Axis & a) const
{
  if ((board(a).flags & SCP_SF_NO_ORIGIN) ||
    (a.p.home_required && a.p.home_method != IwashiParams::NONE && !a.homed))
  {
    return "not homed (zero unknown, e.g. after an emergency stop): home it first";
  }
  return "";
}

IwashiState IwashiAxes::state(int i) const
{
  const Axis & a = axes_[i];
  IwashiState s;
  if (!a.p.enable || !connected_) {return s;}
  const iw_board_t & b = board(a);
  s.online = a.online;
  if (!s.online) {return s;}
  s.configured = settings_ok(a, true);
  s.ready = refusal(a).empty();
  s.homed = origin_refusal(a).empty();
  s.homing = a.home != Home::NONE;
  s.trajectory = a.traj.state == Traj::ACTIVE;
  s.motor_type_known = b.param_known[SCP_P_MOTOR_TYPE];
  s.brushed = b.param[SCP_P_MOTOR_TYPE] > 0.5f;
  s.fault = b.fault;
  s.position_deg = b.position_deg;
  s.speed_rpm = b.speed_rpm;
  s.current_a = b.current_a;
  s.voltage_v = b.vbus_v;
  switch (b.mode) {
    case SCP_MODE_OFF: s.mode = MM_OFF; break;
    case SCP_MODE_VOLTAGE: s.mode = MM_VOLTAGE; break;
    case SCP_MODE_CURRENT: s.mode = MM_CURRENT; break;
    case SCP_MODE_SPEED: s.mode = MM_VELOCITY; break;
    case SCP_MODE_POSITION:
    case SCP_MODE_TRAJ: s.mode = MM_POSITION; break;
    case SCP_MODE_HOMING: s.mode = MM_HOMING; break;
    default: s.mode = MM_OTHER; break;
  }
  if (a.hold != Hold::NONE && (s.mode == MM_VELOCITY || s.mode == MM_POSITION)) {s.mode = MM_HOLD;}
  return s;
}

uint32_t IwashiAxes::trajectory_time(int i) const
{
  return axes_[i].traj.live ? board(axes_[i]).traj_time_ms : 0;
}

// ============================================================================
// commands
// ============================================================================
void IwashiAxes::reset_session(Axis & a, uint32_t ms)
{
  iw_board_t & b = board(a);
  std::memset(b.param_known, 0, sizeof(b.param_known));
  b.solo_known = 0;
  a.synced = false;
  a.homed = false;
  a.sync_at_ms = ms;
  a.verify_ms = ms;
  auto vel = a.p.ram.find(SCP_P_VEL_MAX);
  a.vel_base = a.vel_want = vel != a.p.ram.end() ? vel->second : std::nanf("");
}

void IwashiAxes::begin(Axis & a)
{
  a.stream.active = false;
  a.hold = Hold::NONE;
  a.position_pending = false;
  a.expect = false;
  a.vel_want = a.vel_base;
  purge(a);
}

void IwashiAxes::forget_motion(Axis & a, const char * why)
{
  if (a.home != Home::NONE) {fail_homing(a, why);}
  if (a.traj.state == Traj::ACTIVE) {fail_trajectory(a, why);}
  begin(a);
}

void IwashiAxes::send_off(Axis & a)
{
  if (a.online) {iw_off(&bus(a), a.p.board);}
}

// slow down, then hold the position where it stopped (without a zero: hold the speed at 0)
void IwashiAxes::start_hold(Axis & a, uint32_t ms)
{
  begin(a);
  a.hold = Hold::STOPPING;
  a.hold_ms = ms;
  a.stream = Stream{true, SCP_MODE_SPEED, 0.0f, ms, ms};
  iw_command(&bus(a), a.p.board, SCP_MODE_SPEED, 0.0f);
}

void IwashiAxes::start_position(Axis & a, double deg, double speed_limit_rpm, uint32_t ms)
{
  begin(a);
  if (speed_limit_rpm > 0.0) {
    a.vel_want = std::min(a.vel_base, static_cast<float>(speed_limit_rpm));
  }
  a.position = static_cast<float>(deg);
  a.position_pending = true;
  a.position_ms = ms;
  step_motion(a, ms);              // at once when VEL_MAX is right already
}

std::string IwashiAxes::command(
  int i, uint8_t mode, double value, double speed_limit_rpm,
  uint32_t ms)
{
  Axis & a = axes_[i];
  if (!a.p.enable) {return "not enabled";}
  if (!std::isfinite(value) || !std::isfinite(speed_limit_rpm)) {return "not a number";}
  if (mode == MM_OFF) {            // always possible, also clears a fault
    forget_motion(a, "OFF command");
    send_off(a);
    return "";
  }
  std::string why = refusal(a);
  if (!why.empty()) {return why;}
  if (mode == MM_HOMING) {return home(i, value, ms);}
  if (a.home != Home::NONE && mode != MM_HOLD) {return "homing";}
  if (a.traj.state == Traj::ACTIVE && mode != MM_HOLD) {return "following a trajectory";}

  uint8_t scp;
  float v = static_cast<float>(value);
  switch (mode) {
    case MM_HOLD:
      if (a.hold != Hold::NONE) {return "";}
      forget_motion(a, "HOLD command");
      start_hold(a, ms);
      return "";
    case MM_POSITION:
      why = origin_refusal(a);
      if (!why.empty()) {return why;}
      start_position(a, value, speed_limit_rpm, ms);
      return "";
    case MM_CURRENT: scp = SCP_MODE_CURRENT; v *= 1e-3f; break;
    case MM_VELOCITY: scp = SCP_MODE_SPEED; break;
    case MM_VOLTAGE:
      if (!(board(a).param_known[SCP_P_MOTOR_TYPE] && board(a).param[SCP_P_MOTOR_TYPE] > 0.5f)) {
        return "VOLTAGE is for brushed motors only";
      }
      scp = SCP_MODE_VOLTAGE;
      break;
    default: return "unknown mode " + std::to_string(mode);
  }
  if (a.stream.active && a.hold == Hold::NONE && a.stream.mode == scp) {
    a.stream.value = v;
    a.stream.stamp_ms = ms;
  } else {
    begin(a);
    a.stream = Stream{true, scp, v, ms, ms};
  }
  iw_command(&bus(a), a.p.board, scp, v);
  return "";
}

// ============================================================================
// periodic
// ============================================================================
void IwashiAxes::tick(uint32_t ms, bool connected, bool drive)
{
  connected_ = connected;
  drive_ = connected && drive;
  for (Axis & a : axes_) {
    if (!a.p.enable) {continue;}
    bool online = connected && iw_online(&bus_[a.p.bus - 1], a.p.board, ms);
    if (online != a.online) {
      iw_cancel(&bus(a), a.p.board);
      forget_motion(a, "no answer from the board");
      a.saving = false;
      a.online = online;
      reset_session(a, ms);
      if (online) {
        log_(INFO, label(a) + ": connected, sending the settings");
      } else if (connected) {
        log_(ERROR, label(a) + ": no answer from the board");
      }
    }
    if (!online) {
      // a board whose STATE_PERIOD_MS is 0 is silent: ask for its state once a second
      if (connected && since(ms, a.sync_at_ms) >= 1000 && iw_pending(&bus(a), a.p.board) == 0) {
        a.sync_at_ms = ms;
        iw_param_write(&bus(a), a.p.board, SCP_P_STATE_PERIOD_MS, a.p.ram[SCP_P_STATE_PERIOD_MS]);
      }
      continue;
    }
    if (a.homed && (board(a).flags & SCP_SF_NO_ORIGIN)) {
      log_(WARN, label(a) + ": zero lost, homing needed");
      a.homed = false;
    }
    sync(a, ms);
    if (!drive_) {                 // never resume by itself after a stop
      forget_motion(a, "DRIVE ended");
      a.auto_tried = false;
      continue;
    }
    if (a.p.home_auto && a.p.home_method != IwashiParams::NONE && !a.homed && !a.auto_tried &&
      a.home == Home::NONE && refusal(a).empty())
    {
      a.auto_tried = true;
      home(static_cast<int>(&a - axes_.data()), 0.0, ms);
    }
    step_homing(a, ms);
    step_trajectory(a, ms);
    step_motion(a, ms);
  }
  send_points();

  if (since(ms, stream_ms_) < stream_period_ms_) {return;}
  stream_ms_ = ms;
  for (Axis & a : axes_) {
    if (a.p.enable && a.stream.active) {
      iw_command(&bus(a), a.p.board, a.stream.mode, a.stream.value);
    }
  }
}

// bring the settings of the board in line with the parameter file. param[] is what the board answered
void IwashiAxes::sync(Axis & a, uint32_t ms)
{
  iw_bus_t * bp = &bus(a);
  const int n = a.p.board;
  const iw_board_t & b = board(a);
  if (a.saving || iw_pending(bp, n) > 0 || since(ms, a.sync_at_ms) < 0) {return;}

  if (a.synced && !settings_ok(a, false)) {        // it answered with other values
    log_(WARN, label(a) + ": the board lost its settings (restarted?), sending them again");
    forget_motion(a, "the board restarted");
    send_off(a);
    reset_session(a, ms);
  }
  if (!b.solo_known || b.solo) {iw_solo(bp, n, 0);}   // always follow the E-stop of the controller
  for (const auto & [id, v] : a.p.ram) {
    if (id != SCP_P_VEL_MAX && !(b.param_known[id] && b.param[id] == v)) {
      iw_param_write(bp, n, id, v);
    }
  }
  if (std::isnan(a.vel_base)) {                    // not in the file: the value of the board
    if (b.param_known[SCP_P_VEL_MAX]) {
      a.vel_base = a.vel_want = b.param[SCP_P_VEL_MAX];
    } else {
      iw_param_read(bp, n, SCP_P_VEL_MAX);
    }
  } else if (!vel_ready(a)) {
    iw_param_write(bp, n, SCP_P_VEL_MAX, a.vel_want);
  }
  if (!b.param_known[SCP_P_MOTOR_TYPE]) {iw_param_read(bp, n, SCP_P_MOTOR_TYPE);}
  for (const auto & item : a.p.reboot) {
    if (!b.param_known[item.first]) {iw_param_read(bp, n, item.first);}
  }
  if (iw_pending(bp, n) > 0) {return;}

  if (!a.synced && settings_ok(a, false)) {
    a.synced = true;
    if (settings_ok(a, true)) {log_(INFO, label(a) + ": settings OK");}
  }
  std::string problem = setting_problem(a);
  if (!problem.empty() && since(ms, a.warn_ms) >= 5000) {
    a.warn_ms = ms;
    log_(ERROR, label(a) + ": " + problem);
  }
  if (since(ms, a.verify_ms) >= 1000) {            // notices a board that restarted very quickly
    a.verify_ms = ms;
    auto it = a.p.ram.begin();
    std::advance(it, a.verify++ % a.p.ram.size());
    iw_param_read(bp, n, it->first);
  }
}

void IwashiAxes::step_motion(Axis & a, uint32_t ms)
{
  const iw_board_t & b = board(a);
  if (a.position_pending) {
    if (vel_ready(a)) {
      a.position_pending = false;
      a.expect = iw_command(&bus(a), a.p.board, SCP_MODE_POSITION, a.position);
      a.expect_ms = ms;
    } else if (since(ms, a.position_ms) > 1000) {
      a.position_pending = false;
      log_(ERROR, label(a) + ": position command dropped: the speed limit was not accepted");
      start_hold(a, ms);
    }
  }
  if (a.expect && since(ms, a.expect_ms) > static_cast<int32_t>(kReactMs)) {
    a.expect = false;
    if (b.mode != SCP_MODE_POSITION) {
      log_(WARN, label(a) + ": the board did not follow the position command");
    }
  }
  if (!a.stream.active) {return;}

  // the board stopped by itself (fault, E-stop notice missed ...): a repeated command must not restart it
  if (since(ms, a.stream.begin_ms) > static_cast<int32_t>(kReactMs) &&
    (b.mode == SCP_MODE_OFF || !(b.flags & SCP_SF_READY)))
  {
    log_(WARN, label(a) + ": stopped by the board (" + iw_fault_name(b.fault) +
      "), command dropped");
    begin(a);
    return;
  }
  if (a.hold == Hold::STOPPING) {
    float slow = std::max(1.0f, 0.02f * a.vel_base);
    int32_t t = since(ms, a.hold_ms);
    if (t >= 50 && (std::fabs(b.speed_rpm) < slow || t > 3000) &&
      !(b.flags & SCP_SF_NO_ORIGIN))
    {
      a.stream.active = false;
      a.hold = Hold::HELD;
      iw_command(&bus(a), a.p.board, SCP_MODE_POSITION, b.position_deg);
    }
    return;
  }
  if (command_timeout_ms_ > 0 && since(ms, a.stream.stamp_ms) > command_timeout_ms_) {
    if (a.stream.mode == SCP_MODE_SPEED) {         // publisher stopped: same as the RoboMaster motors
      start_hold(a, ms);
    } else {
      begin(a);
      send_off(a);
    }
  }
}

// ============================================================================
// homing
// ============================================================================
std::string IwashiAxes::home(int i, double speed_rpm, uint32_t ms)
{
  Axis & a = axes_[i];
  std::string why = refusal(a);
  if (!why.empty()) {return why;}
  if (a.home != Home::NONE) {return "";}
  if (a.traj.state == Traj::ACTIVE) {return "following a trajectory";}
  if (a.p.home_method == IwashiParams::NONE && speed_rpm == 0.0) {return "no homing.method";}
  begin(a);
  // a speed in the command: always against the stop
  a.home_run_method = speed_rpm != 0.0 ? IwashiParams::HARD_STOP : a.p.home_method;
  a.home_speed = speed_rpm != 0.0 ? speed_rpm : a.p.home_direction * a.p.home_speed_rpm;
  a.home = Home::START;
  a.home_ms = ms;
  a.home_seen = false;
  a.home_reply = -1;
  a.homed = false;
  if (a.home_run_method == IwashiParams::HERE) {
    iw_set_position(&bus(a), a.p.board, static_cast<float>(a.p.home_position_deg));
  } else {
    log_(INFO, label(a) + ": homing towards the " + (a.home_speed > 0.0 ? "+" : "-") + " stop");
  }
  return "";
}

void IwashiAxes::fail_homing(Axis & a, const std::string & why)
{
  a.home = Home::NONE;
  log_(WARN, label(a) + ": homing failed: " + why);
}

void IwashiAxes::finish_homing(Axis & a, uint32_t ms)
{
  a.home = Home::NONE;
  a.homed = true;
  char s[64];
  std::snprintf(s, sizeof(s), ": homed (here = %.2f deg)", a.p.home_position_deg);
  log_(INFO, label(a) + s);
  if (a.p.home_after_move) {
    start_position(a, a.p.home_after_position_deg, a.p.home_speed_rpm, ms);
  } else if (a.home_run_method == IwashiParams::HARD_STOP) {
    a.hold = Hold::HELD;                           // the board holds the position at the stop
  } else {
    start_hold(a, ms);
  }
}

void IwashiAxes::step_homing(Axis & a, uint32_t ms)
{
  if (a.home == Home::NONE) {return;}
  const iw_board_t & b = board(a);
  if (since(ms, a.home_ms) > a.p.home_timeout_s * 1000.0) {
    fail_homing(a, "timeout");
    send_off(a);
    return;
  }
  if (a.home_run_method == IwashiParams::HERE) {
    if (a.home_reply == SCP_RES_OK) {
      finish_homing(a, ms);
    } else if (a.home_reply >= 0) {
      fail_homing(a, "SET_POSITION refused");
    }
    return;
  }
  if (a.home == Home::START) {
    if (!vel_ready(a)) {return;}
    if (iw_command(&bus(a), a.p.board, SCP_MODE_HOMING, static_cast<float>(a.home_speed))) {
      a.home = Home::RUN;
      a.home_sent_ms = ms;
    }
    return;
  }
  if (b.mode == SCP_MODE_HOMING) {a.home_seen = true; return;}
  if (a.home_seen && b.mode == SCP_MODE_POSITION) {finish_homing(a, ms); return;}
  if (a.home_seen || since(ms, a.home_sent_ms) > static_cast<int32_t>(kReactMs)) {
    fail_homing(a, std::string("stopped by the board (") + iw_fault_name(b.fault) + ")");
    send_off(a);
  }
}

// ============================================================================
// trajectories
// ============================================================================
std::string IwashiAxes::check_trajectory(const std::vector<IwashiTrajPoint> & points)
{
  uint32_t last = 0;
  if (points.empty()) {return "no points";}
  for (const auto & p : points) {
    if (p.t_ms <= last) {return "points closer than 1 ms";}
    if (p.t_ms - last > 32767) {return "points more than 32.7 s apart";}
    if (!std::isfinite(p.position_deg) || !std::isfinite(p.speed_rpm)) {return "not a number";}
    if (std::fabs(p.speed_rpm) > 32767.0f) {return "speed above 32767 rpm";}
    last = p.t_ms;
  }
  return "";
}

std::string IwashiAxes::trajectory_refusal(int i) const
{
  const Axis & a = axes_[i];
  std::string why = refusal(a);
  if (why.empty() && a.home != Home::NONE) {why = "homing";}
  if (why.empty()) {why = origin_refusal(a);}
  return why;
}

void IwashiAxes::start_trajectory(
  int i, std::vector<IwashiTrajPoint> points, uint32_t start_at_ms, uint32_t ms)
{
  Axis & a = axes_[i];
  begin(a);
  a.traj = TrajRun();
  a.traj.state = Traj::ACTIVE;
  a.traj.points = std::move(points);
  a.traj.start_at_ms = start_at_ms;
  step_trajectory(a, ms);
}

void IwashiAxes::fail_trajectory(Axis & a, const std::string & why)
{
  a.traj.state = Traj::FAILED;
  a.traj.error = a.p.name + ": " + why;
}

void IwashiAxes::stop_trajectory(int i, uint32_t ms)
{
  Axis & a = axes_[i];
  a.traj = TrajRun();
  if (refusal(a).empty()) {start_hold(a, ms);}
}

void IwashiAxes::step_trajectory(Axis & a, uint32_t ms)
{
  TrajRun & t = a.traj;
  if (t.state != Traj::ACTIVE) {return;}
  const iw_board_t & b = board(a);
  if (!t.sent) {
    int32_t delay = since(t.start_at_ms, ms);
    if (delay < 30) {
      fail_trajectory(a, "the board was not ready in time");
      start_hold(a, ms);
    } else if (delay <= 60000 && vel_ready(a)) {   // a longer delay: wait here
      t.sent = iw_command(&bus(a), a.p.board, SCP_MODE_TRAJ, static_cast<float>(delay));
      t.sent_ms = ms;
    }
    return;
  }
  if (!t.live) {                   // an older trajectory may still be reported
    if (b.mode == SCP_MODE_TRAJ && b.traj_state == SCP_TRAJ_WAITING &&
      since(b.traj_ms, t.sent_ms) > 0)
    {
      t.live = true;
    } else if (since(ms, t.start_at_ms) > 0) {
      fail_trajectory(a, "the board did not start the trajectory");
      start_hold(a, ms);
    }
    return;
  }
  if (b.traj_dropped > 0) {
    fail_trajectory(a, "the board dropped points");
    start_hold(a, ms);
    return;
  }
  switch (b.traj_state) {
    case SCP_TRAJ_WAITING:
    case SCP_TRAJ_RUNNING:
      return;
    case SCP_TRAJ_DONE:
      // each point carries the time since the previous one: a lost point shortens the trajectory
      if (b.traj_time_ms + 10 < t.points.back().t_ms) {
        fail_trajectory(a, "points were lost on the way to the board");
      } else {
        t.state = Traj::DONE;
      }
      a.hold = Hold::HELD;         // the board holds the last point
      return;
    case SCP_TRAJ_UNDERFLOW:
      fail_trajectory(a, "points arrived too late (underflow)");
      a.hold = Hold::HELD;
      return;
    default:
      fail_trajectory(a, std::string("stopped by the board (") + iw_fault_name(b.fault) + ")");
      return;
  }
}

// one point per board in turn, as long as the boards and the bus have room
void IwashiAxes::send_points()
{
  if (axes_.empty()) {return;}
  rotate_++;
  for (bool more = true; more; ) {
    more = false;
    for (size_t k = 0; k < axes_.size(); k++) {
      Axis & a = axes_[(k + rotate_) % axes_.size()];
      TrajRun & t = a.traj;
      if (t.state != Traj::ACTIVE || !t.sent || t.next >= t.points.size()) {continue;}
      if (queue_[a.p.bus - 1].size() >= kPointBacklog) {continue;}
      uint32_t time = t.live ? board(a).traj_time_ms : 0;      // points up to here have been used
      if (t.next >= kBoardPoints && t.points[t.next - kBoardPoints].t_ms > time) {continue;}
      const IwashiTrajPoint & p = t.points[t.next];
      uint32_t dt = p.t_ms - (t.next ? t.points[t.next - 1].t_ms : 0);
      if (!iw_traj_point(&bus(a), a.p.board, p.position_deg, p.speed_rpm,
        static_cast<uint16_t>(dt), t.next + 1 == t.points.size()))
      {
        continue;
      }
      t.next++;
      more = true;
    }
  }
}

// ============================================================================
// save
// ============================================================================
std::string IwashiAxes::save(int i, uint32_t ms)
{
  Axis & a = axes_[i];
  if (!a.p.enable) {return "not enabled";}
  if (!a.online) {return "no answer from the board";}
  if (a.saving) {return "";}
  if (board(a).mode != SCP_MODE_OFF) {return "the motor must be OFF";}
  if (!settings_ok(a, false)) {return "the settings are not on the board yet";}
  iw_bus_t * bp = &bus(a);
  forget_motion(a, "saving the settings");
  iw_cancel(bp, a.p.board);
  iw_param_write(bp, a.p.board, SCP_P_VEL_MAX, a.vel_base);
  for (const auto & [id, v] : a.p.reboot) {
    iw_param_write(bp, a.p.board, id, v);
  }
  iw_save(bp, a.p.board);
  a.saving = true;
  a.sync_at_ms = ms;
  return "";
}

}  // namespace actuator_controller
