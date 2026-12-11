// The iwashi motor boards (iwashiK) behind the CAN buses of the G474 controller.
//
// The controller only relays CAN frames, so everything about an iwashi board happens here: settings, command
// repetition, HOLD, speed limits, homing and trajectories. No ROS dependency, so that it can be tested alone.
// Protocol: iwashi1 docs/can_protocol.md. ServoCanProtocol.h and iwashi_host.{h,c} are shared, unmodified.
//
//   10 ms: tick()     2 ms: flush()     received frame: can_rx()     all from the same thread
#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <string>
#include <vector>

#include "actuator_controller/iwashi_host.h"

namespace actuator_controller
{

// modes of msg/MotorCommand.msg
enum MotorMode : uint8_t
{
  MM_OFF = 0, MM_CURRENT = 1, MM_VELOCITY = 2, MM_POSITION = 3, MM_HOLD = 4, MM_TRAJECTORY = 5,
  MM_VOLTAGE = 6, MM_HOMING = 7, MM_OTHER = 255
};

// iwashiK.* (output shaft values)
struct IwashiParams
{
  bool enable = false;
  std::string name;
  int bus = 3;                     // 1-3
  int board = 1;                   // 1-16 (solder jumpers of the board)
  // values written in the parameter file; anything else keeps the value stored on the board
  std::map<uint8_t, float> ram;    // SCP_P_*: sent whenever the board (re)appears
  std::map<uint8_t, float> reboot; // SCP_P_* that need SAVE + REBOOT: only compared, written by save()

  enum Method { NONE = 0, HARD_STOP = 1, HERE = 2 };
  int home_method = NONE;
  bool home_auto = false;
  bool home_required = false;
  int home_direction = -1;
  double home_speed_rpm = 100.0;
  double home_timeout_s = 10.0;
  double home_position_deg = 0.0;
  bool home_after_move = false;
  double home_after_position_deg = 0.0;
};

// Settings that the parameter file may contain, e.g. "cur_limit". nullptr: not a setting for ROS.
// Left out: board number and motor type (decided by the hardware), E-stop watch (always on), the haptic
// settings (not used from ROS) and the homing values (homing.*).
const iw_param_info_t * iwashi_setting(const std::string & name);
std::vector<const iw_param_info_t *> iwashi_settings();

struct IwashiState
{
  bool online = false;
  bool configured = false;         // the board works with the settings of the parameter file
  bool ready = false;              // motion commands are accepted
  bool homed = false;              // position commands are accepted
  bool homing = false;
  bool trajectory = false;
  bool motor_type_known = false;
  bool brushed = false;
  uint8_t mode = MM_OFF;           // MM_*
  uint8_t fault = 0;               // SCP_FAULT_*
  double position_deg = 0.0;
  double speed_rpm = 0.0;
  double current_a = 0.0;
  double voltage_v = 0.0;
};

struct IwashiTrajPoint
{
  uint32_t t_ms;                   // from the start of the trajectory
  float position_deg;
  float speed_rpm;
};

class IwashiAxes
{
public:
  enum Level { INFO, WARN, ERROR };
  enum class Traj { NONE, ACTIVE, DONE, FAILED };
  using SendFn = std::function<void(int bus, uint32_t id, uint8_t flags, const uint8_t * data,
      uint8_t dlc)>;
  using LogFn = std::function<void(Level, const std::string &)>;

  static constexpr int kBuses = 3;
  static constexpr int kFlushFrames = 5;          // per bus and flush() (2 ms): 2500 frames/s
  static constexpr uint32_t kTrajMinDelay = 150;  // ms, time to send the first points

  IwashiAxes(SendFn send, LogFn log);
  IwashiAxes(const IwashiAxes &) = delete;
  IwashiAxes & operator=(const IwashiAxes &) = delete;

  // new settings. Axes that move to another board or whose homing changes are switched off
  void configure(const std::vector<IwashiParams> & params, uint32_t ms);
  void set_timing(int64_t stream_period_ms, int64_t command_timeout_ms);

  // returns true if the frame came from a board in use
  bool can_rx(
    int bus, uint32_t id, bool ext_or_rtr, const uint8_t * data, uint8_t dlc,
    uint32_t ms);
  void tick(uint32_t ms, bool connected, bool drive);
  void flush(uint32_t ms);
  void shutdown();                 // everything OFF, sent at once

  // any other frame (~/can_tx) goes through the same queue. False: queue full
  bool queue_frame(int bus, uint32_t id, uint8_t flags, const uint8_t * data, uint8_t dlc);
  // command IDs of a board in use
  bool owns_command_id(int bus, uint32_t id) const;

  // commands. "" = accepted, otherwise the reason for the refusal.
  // value: mA (CURRENT), rpm (VELOCITY, HOMING: 0 = homing.speed_rpm), deg (POSITION), V (VOLTAGE)
  std::string command(int i, uint8_t mode, double value, double speed_limit_rpm, uint32_t ms);
  std::string home(int i, double speed_rpm, uint32_t ms);
  // save the settings of the parameter file in the Flash of the board, reboot it if a setting needs that
  std::string save(int i, uint32_t ms);

  // starts at start_at_ms (at least kTrajMinDelay from now)
  static std::string check_trajectory(const std::vector<IwashiTrajPoint> & points);
  std::string trajectory_refusal(int i) const;    // "" = start_trajectory would be accepted
  void start_trajectory(
    int i, std::vector<IwashiTrajPoint> points, uint32_t start_at_ms,
    uint32_t ms);
  Traj trajectory(int i) const {return axes_[i].traj.state;}
  const std::string & trajectory_error(int i) const {return axes_[i].traj.error;}
  uint32_t trajectory_time(int i) const;          // ms
  void stop_trajectory(int i, uint32_t ms);       // HOLD
  void clear_trajectory(int i) {axes_[i].traj = TrajRun();}

  bool used(int i) const {return axes_[i].p.enable;}
  size_t size() const {return axes_.size();}
  const IwashiParams & params(int i) const {return axes_[i].p;}
  IwashiState state(int i) const;

private:
  struct Stream                    // repeated command: VOLTAGE, CURRENT, SPEED
  {
    bool active = false;
    uint8_t mode = SCP_MODE_OFF;
    float value = 0.0f;
    uint32_t begin_ms = 0, stamp_ms = 0;
  };
  enum class Hold { NONE, STOPPING, HELD };
  enum class Home { NONE, START, RUN };
  struct TrajRun
  {
    Traj state = Traj::NONE;
    std::string error;
    std::vector<IwashiTrajPoint> points;
    size_t next = 0;
    uint32_t start_at_ms = 0, sent_ms = 0;
    bool sent = false;             // mode TRAJ was sent: points may follow
    bool live = false;             // the board reported the new trajectory
  };
  struct Axis
  {
    IwashiParams p;
    bool online = false;
    bool synced = false;
    uint32_t sync_at_ms = 0, verify_ms = 0, warn_ms = 0;
    size_t verify = 0;
    float vel_base = std::nanf("");    // normal VEL_MAX
    float vel_want = std::nanf("");    // VEL_MAX for the present command
    bool saving = false;
    Stream stream;
    Hold hold = Hold::NONE;
    uint32_t hold_ms = 0;
    bool position_pending = false;     // waits until VEL_MAX is vel_want
    float position = 0.0f;
    uint32_t position_ms = 0;
    bool expect = false;               // a POSITION command was sent: the board must follow
    uint32_t expect_ms = 0;
    Home home = Home::NONE;
    int home_run_method = IwashiParams::NONE;
    double home_speed = 0.0;
    uint32_t home_ms = 0, home_sent_ms = 0;
    bool home_seen = false;
    int home_reply = -1;               // result of SET_POSITION, -1: none yet
    bool homed = false;
    bool auto_tried = false;
    TrajRun traj;
  };
  struct Frame
  {
    uint32_t id;
    uint8_t flags, dlc;
    uint8_t data[8];
  };
  struct BusCtx
  {
    IwashiAxes * self;
    int bus;
  };

  static int send_cb(void * ctx, uint32_t id, const uint8_t * data, uint8_t dlc);
  static void reply_cb(
    void * ctx, iw_bus_t * bus, int board, const iw_req_t * req, uint8_t result,
    float value);
  void on_reply(int bus, int board, const iw_req_t & req, uint8_t result);

  iw_bus_t & bus(const Axis & a) {return bus_[a.p.bus - 1];}
  const iw_board_t & board(const Axis & a) const {return bus_[a.p.bus - 1].b[a.p.board - 1];}
  iw_board_t & board(const Axis & a) {return bus_[a.p.bus - 1].b[a.p.board - 1];}
  std::string label(const Axis & a) const;
  std::string refusal(const Axis & a) const;        // why motion commands are not possible now
  std::string origin_refusal(const Axis & a) const;
  std::string setting_problem(const Axis & a) const;
  bool settings_ok(const Axis & a, bool with_reboot) const;
  bool vel_ready(const Axis & a) const;

  void reset_session(Axis & a, uint32_t ms);        // the board (re)appeared: nothing is known
  void forget_motion(Axis & a, const char * why);   // no command is pending or repeated any more
  void purge(const Axis & a);                       // commands still waiting in the queue
  void begin(Axis & a);                             // a new command replaces the previous one
  void start_hold(Axis & a, uint32_t ms);
  void start_position(Axis & a, double deg, double speed_limit_rpm, uint32_t ms);
  void send_off(Axis & a);
  void sync(Axis & a, uint32_t ms);
  void step_motion(Axis & a, uint32_t ms);
  void step_homing(Axis & a, uint32_t ms);
  void fail_homing(Axis & a, const std::string & why);
  void finish_homing(Axis & a, uint32_t ms);
  void step_trajectory(Axis & a, uint32_t ms);
  void fail_trajectory(Axis & a, const std::string & why);
  void send_points();

  SendFn send_;
  LogFn log_;
  std::vector<Axis> axes_;
  std::array<iw_bus_t, kBuses> bus_;
  std::array<BusCtx, kBuses> ctx_;
  std::array<std::deque<Frame>, kBuses> queue_;
  bool connected_ = false, drive_ = false;
  int64_t stream_period_ms_ = 20, command_timeout_ms_ = 500;
  uint32_t stream_ms_ = 0;
  size_t rotate_ = 0;
};

}  // namespace actuator_controller
