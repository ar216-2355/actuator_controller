// ROS 2 node for the G474 RoboMaster controller (USB CDC, protocol v3) and the iwashi motor boards on its CAN buses.
// Protocols: G474_robomas_controller/docs/protocol_v3.md (rbm_protocol.h) and iwashi1/docs/can_protocol.md
// (ServoCanProtocol.h, iwashi_host.h), all shared, unmodified.
//
// Actuators, all addressed by name:
//   robomasK (K = 1-16)  RoboMaster joints: PID and trajectories run on the controller at 1 kHz
//   iwashiK  (K = 1-16)  iwashi boards (BLDC / brushed), closed loop on the board: iwashi_axes.hpp
//
//   ~/command   (actuator_controller/ActuatorCommand) mA / rpm / deg / V
//   ~/emergency (std_msgs/Bool)                       true = stop, false = release
//   ~/can_tx    (actuator_controller/CanFrame)        send on CAN1-3
//   ~/state     (actuator_controller/ActuatorState)   controller and actuator state, every 10 ms
//   ~/can_rx    (actuator_controller/CanFrame)        received CAN frames (except RoboMaster and iwashiK)
//   joint_states (sensor_msgs/JointState)             SI (rad, rad/s, effort = current [A])
//   ~/follow_joint_trajectory (control_msgs/FollowJointTrajectory)   RoboMaster and iwashi (rad, rad/s)
//   ~/home        (std_srvs/Trigger)                  start homing of every motor with homing.method
//   ~/save_iwashi (std_srvs/Trigger)                  write the iwashi settings to the Flash of the boards
#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <list>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "actuator_controller/iwashi_axes.hpp"
#include "actuator_controller/rbm_codec.hpp"
#include "actuator_controller/msg/actuator_command.hpp"
#include "actuator_controller/msg/actuator_state.hpp"
#include "actuator_controller/msg/can_frame.hpp"
#include "actuator_controller/msg/motor_command.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/trigger.hpp"

using namespace std::chrono_literals;
namespace rc = actuator_controller;
using actuator_controller::msg::CanFrame;
using actuator_controller::msg::ActuatorCommand;
using actuator_controller::msg::ActuatorState;
using actuator_controller::msg::MotorCommand;
using actuator_controller::msg::MotorState;
using actuator_controller::IwashiAxes;
using actuator_controller::IwashiParams;
using FollowJT = control_msgs::action::FollowJointTrajectory;
using GoalHandle = rclcpp_action::ServerGoalHandle<FollowJT>;

namespace
{
constexpr int kN = RBM_JOINTS;
constexpr int kIwashi = 16;         // iwashi1 .. iwashi16
// an "axis" is one motor of either kind: 0-15 = robomas1-16, 16-31 = iwashi1-16
constexpr int kAxes = kN + kIwashi;
constexpr bool is_iwashi(int axis) {return axis >= kN;}

static_assert(MotorCommand::MODE_OFF == rc::MM_OFF &&
    MotorCommand::MODE_CURRENT == rc::MM_CURRENT &&
  MotorCommand::MODE_VELOCITY == rc::MM_VELOCITY &&
    MotorCommand::MODE_POSITION == rc::MM_POSITION &&
  MotorCommand::MODE_HOLD == rc::MM_HOLD && MotorCommand::MODE_TRAJECTORY == rc::MM_TRAJECTORY &&
  MotorCommand::MODE_VOLTAGE == rc::MM_VOLTAGE && MotorCommand::MODE_HOMING == rc::MM_HOMING,
  "MotorCommand.msg and iwashi_axes.hpp");

constexpr double kPi = 3.14159265358979323846;
constexpr double kRpmToRadS = 2.0 * kPi / 60.0;
constexpr double kDegToRad = kPi / 180.0;

const char * nack_reason(int r)
{
  switch (r) {
    case RBM_NACK_NOT_DRIVE: return "NOT_DRIVE (start switch OFF->ON needed)";
    case RBM_NACK_NOT_CONFIGURED: return "NOT_CONFIGURED (enable the motor)";
    case RBM_NACK_BAD_JOINT: return "BAD_JOINT";
    case RBM_NACK_NO_SLOT: return "NO_SLOT (4 trajectories running)";
    case RBM_NACK_QUEUE_FULL: return "QUEUE_FULL";
    case RBM_NACK_BAD_TRAJ: return "BAD_TRAJ";
    case RBM_NACK_JOINT_BUSY: return "JOINT_BUSY (following a trajectory)";
    case RBM_NACK_BAD_LENGTH: return "BAD_LENGTH / bad value";
    case RBM_NACK_RESERVED_ID: return "RESERVED_ID (RoboMaster / E-stop CAN ID)";
    case RBM_NACK_FAULT: return "FAULT";
    case RBM_NACK_BAD_CONFIG: return "BAD_CONFIG";
    default: return "?";
  }
}

const char * msg_name(int t)
{
  switch (t) {
    case RBM_HELLO: return "HELLO";
    case RBM_JOINT_CONFIG: return "JOINT_CONFIG";
    case RBM_JOINT_GAINS: return "JOINT_GAINS";
    case RBM_JOINT_STREAM: return "JOINT_STREAM";
    case RBM_TRAJ_POINTS: return "TRAJ_POINTS";
    case RBM_TRAJ_CANCEL: return "TRAJ_CANCEL";
    case RBM_SET_MODE: return "SET_MODE";
    case RBM_EMERGENCY: return "EMERGENCY";
    case RBM_CAN_SEND: return "CAN_SEND";
    default: return "?";
  }
}

// per-motor settings (parameters robomas1 .. robomas16)
struct MotorParams
{
  bool enable = false;
  std::string name;
  double gear = 1.0;
  bool invert = false;
  double offset_deg = 0.0;
  double pos_min_deg = 0.0, pos_max_deg = 0.0;
  double vel_max_rpm = 0.0, acc_max_rpm_s = 0.0, cur_max_ma = 0.0, follow_err_deg = 0.0;
  int temp_max = 0;
  int stream_timeout_ms = 0;
  bool custom_gains = false;
  rbm_joint_gains_t gains{};

  // homing (robomasK.homing.*)
  enum Method { NONE = 0, HARD_STOP = 1, HERE = 2 };
  int home_method = NONE;
  bool home_auto = false;          // start when DRIVE begins and the motor is not homed
  bool home_required = false;      // position commands / trajectories only after homing
  int home_direction = -1;         // hard_stop: direction towards the stop (+1 / -1)
  double home_speed_rpm = 10.0;    // hard_stop: speed towards the stop, also the speed of the move after it
  double home_current_ma = 2000.0; // hard_stop: current limit while homing (pushing force on the stop)
  int home_detect_ms = 200;        // hard_stop: stopped (|speed| < 25 %) this long = the stop is reached
  double home_timeout_s = 10.0;    // hard_stop: give up after this long
  double home_position_deg = 0.0;  // the position given to the stop (hard_stop) / present position (here)
  bool home_after_move = false;    // after homing, move to after_position_deg (otherwise HOLD)
  double home_after_position_deg = 0.0;
};

// a running hard-stop homing
struct HomingRun
{
  bool active = false;
  rclcpp::Time start;
  int stall_ms = 0;
};

// current / velocity command that is repeated until it times out
struct Stream
{
  bool active = false;
  uint8_t mode = RBM_MODE_OFF;
  float value = 0.0f;           // A or rad/s
  rclcpp::Time stamp;
};

// a FollowJointTrajectory goal: the RoboMaster joints use one trajectory slot of the controller, each iwashi
// board follows its own column of the points (IwashiAxes)
struct TrajGoal
{
  std::shared_ptr<GoalHandle> gh;            // null for MODE_TRAJECTORY on ~/command
  uint16_t id = 0;
  std::vector<int> axes;                     // one per column of pos / vel
  std::vector<std::string> names;
  std::vector<uint32_t> t_us;
  std::vector<std::vector<double>> pos;      // [point][column] rad
  std::vector<std::vector<float>> vel;       // [point][column] rad/s
  std::vector<size_t> rbm;                   // columns of RoboMaster joints
  bool rbm_done = false;                     // no RoboMaster joints, or they reached the end
  uint16_t start_delay_ms = 0;
  size_t next = 0;                           // next point to send
  int credit = 0;                            // free queue entries we may fill
  bool waiting_ack = false;                  // sent points not yet seen in TRAJ_STATUS
  uint32_t ack_end_us = 0;                   // end_us that confirms them
  rclcpp::Time ack_deadline;
  bool started = false;                      // the controller reported the trajectory

  bool uses(int axis) const {return std::find(axes.begin(), axes.end(), axis) != axes.end();}
};
}  // namespace

class ActuatorController : public rclcpp::Node
{
public:
  ActuatorController()
  : Node("actuator_controller"),
    iwashi_(
      [this](int bus, uint32_t id, uint8_t flags, const uint8_t * data, uint8_t dlc) {
        send_can(bus, id, flags, data, dlc);
      },
      [this](IwashiAxes::Level l, const std::string & text) {
        if (l == IwashiAxes::ERROR) {
          RCLCPP_ERROR(get_logger(), "%s", text.c_str());
        } else if (l == IwashiAxes::WARN) {
          RCLCPP_WARN(get_logger(), "%s", text.c_str());
        } else {
          RCLCPP_INFO(get_logger(), "%s", text.c_str());
        }
      })
  {
    port_name_ = declare_parameter("port_name", "/dev/actuator_controller");
    command_timeout_ms_ = declare_parameter("command_timeout_ms", 500);
    stream_period_ms_ = declare_parameter("stream_period_ms", 20);
    status_display_ = declare_parameter("status_display", true);
    declare_motor_params();
    declare_iwashi_params();
    for (int i = 0; i < kN; i++) {load_motor(i);}
    load_iwashi();
    check_names();

    param_check_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & ps) {return check_params(ps);});
    param_apply_ = add_post_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & ps) {apply_params(ps);});

    pub_state_ = create_publisher<ActuatorState>("~/state", 10);
    pub_joint_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    pub_can_rx_ = create_publisher<CanFrame>("~/can_rx", 100);
    sub_cmd_ = create_subscription<ActuatorCommand>(
      "~/command", 10, [this](ActuatorCommand::ConstSharedPtr m) {on_command(*m);});
    sub_can_ = create_subscription<CanFrame>(
      "~/can_tx", 100, [this](CanFrame::ConstSharedPtr m) {on_can_tx(*m);});
    sub_emg_ = create_subscription<std_msgs::msg::Bool>(
      "~/emergency", 10, [this](std_msgs::msg::Bool::ConstSharedPtr m) {on_emergency(m->data);});

    srv_home_ = create_service<std_srvs::srv::Trigger>("~/home",
        [this](std_srvs::srv::Trigger::Request::ConstSharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr res) {
          on_home(*res);
        });
    srv_save_ = create_service<std_srvs::srv::Trigger>("~/save_iwashi",
        [this](std_srvs::srv::Trigger::Request::ConstSharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr res) {
          on_save_iwashi(*res);
        });
    action_ = rclcpp_action::create_server<FollowJT>(
      this, "~/follow_joint_trajectory",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const FollowJT::Goal> g) {
        return handle_goal(*g);
      },
      [](std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](std::shared_ptr<GoalHandle> gh) {handle_accepted(gh);});

    traj_id_ = static_cast<uint16_t>((std::chrono::steady_clock::now().time_since_epoch().count() >>
      10) & 0x7FFF);
    last_rx_ = now();
    config_sent_.fill(now());

    read_timer_ = create_wall_timer(2ms, [this]() {
          read_serial();
          iwashi_.flush(ms());
        });
    loop_timer_ = create_wall_timer(10ms, [this]() {loop();});
    if (status_display_) {display_timer_ = create_wall_timer(200ms, [this]() {display();});}

    open_serial();
    RCLCPP_INFO(get_logger(), "actuator_controller (protocol v%d) port %s", RBM_VERSION,
      port_name_.c_str());
  }

  ~ActuatorController() override
  {
    if (fd_ >= 0) {         // leave everything off (the controller would stop it after 500 ms)
      std::vector<uint8_t> p;
      rbm_mode_hdr_t h{};
      h.n = kN;
      rc::append(p, h);
      for (uint8_t j = 0; j < kN; j++) {rc::append(p, rbm_mode_item_t{j, RBM_MODE_OFF});}
      send(RBM_SET_MODE, p);
      iwashi_.shutdown();
      close(fd_);
    }
  }

private:
  // ==========================================================================
  // parameters
  // ==========================================================================
  void declare_motor_params()
  {
    for (int i = 0; i < kN; i++) {
      std::string m = "robomas" + std::to_string(i + 1) + ".";
      declare_parameter(m + "enable", false);
      declare_parameter(m + "name", "robomas" + std::to_string(i + 1));
      declare_parameter(m + "gear", 1.0);
      declare_parameter(m + "invert", false);
      declare_parameter(m + "offset_deg", 0.0);
      declare_parameter(m + "pos_min_deg", 0.0);
      declare_parameter(m + "pos_max_deg", 0.0);
      declare_parameter(m + "vel_max_rpm", 0.0);
      declare_parameter(m + "acc_max_rpm_s", 0.0);
      declare_parameter(m + "cur_max_ma", 0.0);
      declare_parameter(m + "follow_err_deg", 0.0);
      declare_parameter(m + "temp_max", 0);
      declare_parameter(m + "stream_timeout_ms", 0);
      declare_parameter(m + "custom_gains", false);
      // defaults: the controller's built-in M3508 rotor gains (gear = 1)
      declare_parameter(m + "gains.pos_kp", 22.38);
      declare_parameter(m + "gains.pos_ki", 4.764);
      declare_parameter(m + "gains.pos_kd", 0.00612);
      declare_parameter(m + "gains.pos_i_max", 8.2958);
      declare_parameter(m + "gains.vel_ff", 1.0);
      declare_parameter(m + "gains.vel_kp", 0.090714);
      declare_parameter(m + "gains.vel_ki", 0.0078633);
      declare_parameter(m + "gains.vel_kd", 1.5883e-4);
      declare_parameter(m + "gains.vel_i_max", 1.645);
      declare_parameter(m + "homing.method", "none");
      declare_parameter(m + "homing.auto", false);
      declare_parameter(m + "homing.required", false);
      declare_parameter(m + "homing.direction", -1);
      declare_parameter(m + "homing.speed_rpm", 10.0);
      declare_parameter(m + "homing.current_ma", 2000.0);
      declare_parameter(m + "homing.detect_ms", 200);
      declare_parameter(m + "homing.timeout_s", 10.0);
      declare_parameter(m + "homing.position_deg", 0.0);
      declare_parameter(m + "homing.after_move", false);
      declare_parameter(m + "homing.after_position_deg", 0.0);
    }
  }

  // iwashiK.*. The settings of the board (cur_limit, gear, ...) have no default here: a setting that is not in the
  // parameter file keeps the value stored on the board
  void declare_iwashi_params()
  {
    rcl_interfaces::msg::ParameterDescriptor optional;
    optional.dynamic_typing = true;                // 36 and 36.0 are both fine
    for (int i = 0; i < kIwashi; i++) {
      std::string m = "iwashi" + std::to_string(i + 1) + ".";
      declare_parameter(m + "enable", false);
      declare_parameter(m + "name", "iwashi" + std::to_string(i + 1));
      declare_parameter(m + "bus", 3);
      declare_parameter(m + "board", i + 1);
      for (const auto * s : rc::iwashi_settings()) {
        declare_parameter(m + lower(s->name), rclcpp::ParameterValue(), optional);
      }
      declare_parameter(m + "homing.method", "none");
      declare_parameter(m + "homing.auto", false);
      declare_parameter(m + "homing.required", false);
      declare_parameter(m + "homing.direction", -1);
      declare_parameter(m + "homing.speed_rpm", 100.0);
      declare_parameter(m + "homing.current_ma", 1000.0);
      declare_parameter(m + "homing.timeout_s", 10.0);
      declare_parameter(m + "homing.position_deg", 0.0);
      declare_parameter(m + "homing.after_move", false);
      declare_parameter(m + "homing.after_position_deg", 0.0);
    }
  }

  static std::string lower(std::string s)
  {
    for (char & c : s) {
      if (c >= 'A' && c <= 'Z') {c = static_cast<char>(c + 32);}
    }
    return s;
  }

  // number in a setting of any numeric type
  static bool number(const rclcpp::Parameter & p, double & v)
  {
    if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {v = p.as_double(); return true;}
    if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
      v = static_cast<double>(p.as_int());
      return true;
    }
    if (p.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
      v = p.as_bool() ? 1.0 : 0.0;
      return true;
    }
    return false;
  }

  // "" = ok
  static std::string check_setting(const iw_param_info_t & s, const rclcpp::Parameter & p)
  {
    double v = 0.0;
    if (!number(p, v)) {return "must be a number";}
    double lo = s.min, hi = s.max;
    if (s.id == SCP_P_CMD_TIMEOUT_MS) {lo = 50.0; hi = 10000.0;}    // 0 would switch the protection off
    if (s.id == SCP_P_STATE_PERIOD_MS) {lo = 1.0; hi = 50.0;}       // this node needs the state
    if (!(v >= lo && v <= hi)) {
      char t[80];
      std::snprintf(t, sizeof(t), "must be %g to %g", lo, hi);
      return t;
    }
    if ((s.id == SCP_P_ENC_DIR || s.id == SCP_P_OUT_DIR) && v != 1.0 && v != -1.0) {
      return "must be 1 or -1";
    }
    if (s.integer && v != std::floor(v)) {return "must be an integer";}
    return "";
  }

  void load_iwashi()
  {
    std::vector<IwashiParams> all(kIwashi);
    for (int i = 0; i < kIwashi; i++) {
      std::string m = "iwashi" + std::to_string(i + 1) + ".";
      auto d = [&](const char * n) {return get_parameter(m + n).as_double();};
      IwashiParams & p = all[i];
      p.enable = get_parameter(m + "enable").as_bool();
      p.name = get_parameter(m + "name").as_string();
      p.bus = static_cast<int>(get_parameter(m + "bus").as_int());
      p.board = static_cast<int>(get_parameter(m + "board").as_int());
      std::string err;
      for (const auto * s : rc::iwashi_settings()) {
        rclcpp::Parameter v;
        // not set: get_parameter is false for a parameter without a value
        if (!get_parameter(m + lower(s->name), v) ||
          v.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET)
        {
          continue;
        }
        std::string e = check_setting(*s, v);
        if (!e.empty()) {err += " " + lower(s->name) + " " + e + ";"; continue;}
        double x = 0.0;
        number(v, x);
        (s->reboot ? p.reboot : p.ram)[s->id] = static_cast<float>(x);
      }
      p.ram[SCP_P_HOME_CURRENT] = static_cast<float>(d("homing.current_ma") * 1e-3);
      p.ram[SCP_P_HOME_OFFSET] = static_cast<float>(d("homing.position_deg"));
      p.home_method = home_method(get_parameter(m + "homing.method").as_string());
      p.home_auto = get_parameter(m + "homing.auto").as_bool();
      p.home_required = get_parameter(m + "homing.required").as_bool();
      p.home_direction = get_parameter(m + "homing.direction").as_int() < 0 ? -1 : 1;
      p.home_speed_rpm = d("homing.speed_rpm");
      p.home_timeout_s = d("homing.timeout_s");
      p.home_position_deg = d("homing.position_deg");
      p.home_after_move = get_parameter(m + "homing.after_move").as_bool();
      p.home_after_position_deg = d("homing.after_position_deg");
      if (p.bus < 1 || p.bus > 3) {err += " bus must be 1-3;";}
      if (!iw_valid_board(p.board)) {err += " board must be 1-16;";}
      if (p.home_method < 0) {err += " homing.method must be none, hard_stop or here;";}
      if (!(p.home_speed_rpm > 0.0)) {err += " homing.speed_rpm must be > 0;";}
      if (!(d("homing.current_ma") >= 0.0 && d("homing.current_ma") <= 15000.0)) {
        err += " homing.current_ma must be 0 to 15000;";
      }
      for (int k = 0; k < i; k++) {
        if (all[k].enable && all[k].bus == p.bus && all[k].board == p.board) {
          err += " same bus and board as iwashi" + std::to_string(k + 1) + ";";
        }
      }
      if (p.enable && !err.empty()) {
        RCLCPP_ERROR(get_logger(), "iwashi%d (%s):%s not used", i + 1, p.name.c_str(), err.c_str());
        p.enable = false;
      }
      if (!p.enable) {p.bus = 1; p.board = 1;}     // never out of range
    }
    iwashi_.configure(all, ms());
    iwashi_.set_timing(stream_period_ms_, command_timeout_ms_);
  }

  void load_motor(int i)
  {
    std::string m = "robomas" + std::to_string(i + 1) + ".";
    auto d = [&](const char * n) {return get_parameter(m + n).as_double();};
    MotorParams & p = motors_[i];
    p.enable = get_parameter(m + "enable").as_bool();
    p.name = get_parameter(m + "name").as_string();
    p.gear = d("gear");
    p.invert = get_parameter(m + "invert").as_bool();
    p.offset_deg = d("offset_deg");
    p.pos_min_deg = d("pos_min_deg");
    p.pos_max_deg = d("pos_max_deg");
    p.vel_max_rpm = d("vel_max_rpm");
    p.acc_max_rpm_s = d("acc_max_rpm_s");
    p.cur_max_ma = d("cur_max_ma");
    p.follow_err_deg = d("follow_err_deg");
    p.temp_max = static_cast<int>(get_parameter(m + "temp_max").as_int());
    p.stream_timeout_ms = static_cast<int>(get_parameter(m + "stream_timeout_ms").as_int());
    p.custom_gains = get_parameter(m + "custom_gains").as_bool();
    rbm_joint_gains_t & g = p.gains;
    g = rbm_joint_gains_t{};
    g.joint = static_cast<uint8_t>(i);
    g.pos_kp = static_cast<float>(d("gains.pos_kp"));
    g.pos_ki = static_cast<float>(d("gains.pos_ki"));
    g.pos_kd = static_cast<float>(d("gains.pos_kd"));
    g.pos_i_max = static_cast<float>(d("gains.pos_i_max"));
    g.vel_ff = static_cast<float>(d("gains.vel_ff"));
    g.vel_kp = static_cast<float>(d("gains.vel_kp"));
    g.vel_ki = static_cast<float>(d("gains.vel_ki"));
    g.vel_kd = static_cast<float>(d("gains.vel_kd"));
    g.vel_i_max = static_cast<float>(d("gains.vel_i_max"));
    p.home_method = std::max(0, home_method(get_parameter(m + "homing.method").as_string()));
    p.home_auto = get_parameter(m + "homing.auto").as_bool();
    p.home_required = get_parameter(m + "homing.required").as_bool();
    p.home_direction = get_parameter(m + "homing.direction").as_int() < 0 ? -1 : 1;
    p.home_speed_rpm = d("homing.speed_rpm");
    p.home_current_ma = d("homing.current_ma");
    p.home_detect_ms = static_cast<int>(get_parameter(m + "homing.detect_ms").as_int());
    p.home_timeout_s = d("homing.timeout_s");
    p.home_position_deg = d("homing.position_deg");
    p.home_after_move = get_parameter(m + "homing.after_move").as_bool();
    p.home_after_position_deg = d("homing.after_position_deg");
  }

  static int home_method(const std::string & s)
  {
    if (s == "none") {return MotorParams::NONE;}
    if (s == "hard_stop") {return MotorParams::HARD_STOP;}
    if (s == "here") {return MotorParams::HERE;}
    return -1;
  }

  static int motor_index(const std::string & name)    // "robomasK.xxx" -> K-1, else -1
  {
    if (name.rfind("robomas", 0) != 0) {return -1;}
    size_t dot = name.find('.');
    if (dot == std::string::npos || dot == 7) {return -1;}
    int k = 0;
    for (size_t c = 7; c < dot; c++) {
      if (name[c] < '0' || name[c] > '9') {return -1;}
      k = k * 10 + (name[c] - '0');
    }
    return (k >= 1 && k <= kN) ? k - 1 : -1;
  }

  // "iwashiK.xxx" -> "xxx", else ""
  static std::string iwashi_key(const std::string & name)
  {
    size_t dot = name.find('.');
    if (name.rfind("iwashi", 0) != 0 || dot == std::string::npos) {return "";}
    return name.substr(dot + 1);
  }

  rcl_interfaces::msg::SetParametersResult check_params(const std::vector<rclcpp::Parameter> & ps)
  {
    rcl_interfaces::msg::SetParametersResult r;
    r.successful = true;
    for (const auto & p : ps) {
      const std::string & n = p.get_name();
      std::string ik = iwashi_key(n);
      auto reject = [&](const std::string & why) {r.successful = false; r.reason = n + ": " + why;};
      if (ik == "bus" && (p.as_int() < 1 || p.as_int() > 3)) {reject("must be 1-3");}
      if (ik == "board" && (p.as_int() < 1 || p.as_int() > 16)) {reject("must be 1-16");}
      if (ik == "homing.method" && home_method(p.as_string()) < 0) {
        reject("must be none, hard_stop or here");
      }
      if (ik == "homing.speed_rpm" && !(p.as_double() > 0.0)) {reject("must be > 0");}
      if (ik == "homing.current_ma" && !(p.as_double() >= 0.0 && p.as_double() <= 15000.0)) {
        reject("must be 0 to 15000");
      }
      const iw_param_info_t * setting = ik.empty() ? nullptr : rc::iwashi_setting(ik);
      if (setting) {
        std::string e = check_setting(*setting, p);
        if (!e.empty()) {reject(e);}
      }
      if (n == "port_name" || n == "status_display") {
        r.successful = false;
        r.reason = n + " is read at startup only";
      } else if (motor_index(n) >= 0 && n.substr(n.find('.')) == ".gear" &&
        !(p.as_double() > 0.0))
      {
        r.successful = false;
        r.reason = "gear must be > 0";
      } else if (motor_index(n) >= 0 && n.substr(n.find('.')) == ".homing.method" &&
        home_method(p.as_string()) < 0)
      {
        r.successful = false;
        r.reason = "homing.method must be none, hard_stop or here";
      } else if (motor_index(n) >= 0 && n.substr(n.find('.')) == ".homing.speed_rpm" &&
        !(p.as_double() > 0.0))
      {
        r.successful = false;
        r.reason = "homing.speed_rpm must be > 0";
      }
    }
    return r;
  }

  void apply_params(const std::vector<rclcpp::Parameter> & ps)
  {
    uint16_t changed = 0, moved_zero = 0;
    bool iwashi = false;
    for (const auto & p : ps) {
      const std::string & n = p.get_name();
      if (n == "command_timeout_ms") {command_timeout_ms_ = p.as_int();}
      if (n == "stream_period_ms") {stream_period_ms_ = p.as_int();}
      if (!iwashi_key(n).empty()) {iwashi = true;}
      int i = motor_index(n);
      if (i < 0) {continue;}
      changed |= static_cast<uint16_t>(1u << i);
      std::string key = n.substr(n.find('.') + 1);
      if (key == "enable" || key == "gear" || key == "invert" || key == "offset_deg" ||
        key.rfind("homing.", 0) == 0)
      {
        moved_zero |= static_cast<uint16_t>(1u << i);   // the position changes meaning
      }
    }
    for (int i = 0; i < kN; i++) {
      if (moved_zero & (1u << i)) {
        if (homing_[i].active) {stop_homing(i, "settings changed");}
        homed_[i] = false;
      }
    }
    if (changed) {
      for (int i = 0; i < kN; i++) {
        if (changed & (1u << i)) {load_motor(i);}
      }
      check_names();
    }
    for (int i = 0; i < kN; i++) {
      if (!(changed & (1u << i))) {continue;}
      if (connected_) {
        send_config(i);
        RCLCPP_INFO(get_logger(), "robomas%d: settings sent", i + 1);
      }
    }
    if (iwashi) {
      load_iwashi();
      check_names();
    }
    iwashi_.set_timing(stream_period_ms_, command_timeout_ms_);
  }

  // ==========================================================================
  // serial port
  // ==========================================================================
  bool open_serial()
  {
    fd_ = open(port_name_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "cannot open %s (%s), retrying",
        port_name_.c_str(), strerror(errno));
      return false;
    }
    // one node per port: a second reader steals the frames of the first (both lose data and the
    // controller gets every command twice). The lock goes with the descriptor (close, process exit).
    if (flock(fd_, LOCK_EX | LOCK_NB) != 0) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
        "%s is used by another process (another actuator_controller?), retrying",
        port_name_.c_str());
      close(fd_);
      fd_ = -1;
      return false;
    }
    termios t{};
    tcgetattr(fd_, &t);
    cfmakeraw(&t);
    t.c_cc[VMIN] = 0;
    t.c_cc[VTIME] = 0;
    cfsetispeed(&t, B115200);       // ignored by USB CDC
    cfsetospeed(&t, B115200);
    tcsetattr(fd_, TCSANOW, &t);
    tcflush(fd_, TCIOFLUSH);
    decoder_.reset();
    RCLCPP_INFO(get_logger(), "opened %s", port_name_.c_str());
    send_hello();
    return true;
  }

  void close_serial(const char * why)
  {
    if (fd_ < 0) {return;}
    RCLCPP_ERROR(get_logger(), "serial port closed: %s", why);
    close(fd_);
    fd_ = -1;     // loop() then drops the connection (not here: we may be iterating over the goals)
  }

  void read_serial()
  {
    if (fd_ < 0) {return;}
    uint8_t buf[4096];
    while (true) {
      pollfd pfd{fd_, POLLIN, 0};
      int pr = poll(&pfd, 1, 0);
      if (pr < 0) {close_serial(strerror(errno)); return;}
      if (pr == 0) {return;}
      if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {close_serial("device removed"); return;}
      ssize_t n = read(fd_, buf, sizeof(buf));
      if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {return;}
        close_serial(strerror(errno));
        return;
      }
      // VMIN = VTIME = 0: read() returns 0 (not EAGAIN) when there is nothing to read. A removed
      // device shows as POLLHUP / POLLERR or EIO above, never as 0 bytes.
      if (n == 0) {return;}
      decoder_.feed(buf, static_cast<size_t>(n),
        [this](uint8_t type, const uint8_t * p, uint16_t len) {on_frame(type, p, len);});
      if (fd_ < 0) {return;}
    }
  }

  void send(uint8_t type, const std::vector<uint8_t> & payload)
  {
    if (fd_ < 0) {return;}
    auto f = rc::encode_frame(type, payload);
    size_t off = 0;
    auto deadline = std::chrono::steady_clock::now() + 50ms;
    while (off < f.size()) {
      ssize_t n = write(fd_, f.data() + off, f.size() - off);
      if (n > 0) {off += static_cast<size_t>(n); continue;}
      if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
        close_serial(strerror(errno));
        return;
      }
      if (std::chrono::steady_clock::now() > deadline) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "USB write timeout (%s dropped)",
          msg_name(type));
        return;
      }
      pollfd pfd{fd_, POLLOUT, 0};
      poll(&pfd, 1, 5);
    }
  }

  template<class T>
  void send_struct(uint8_t type, const T & v)
  {
    std::vector<uint8_t> p;
    rc::append(p, v);
    send(type, p);
  }

  // ==========================================================================
  // host -> controller
  // ==========================================================================
  void send_hello()
  {
    rbm_hello_t h{};
    h.host = RBM_HOST_PC;
    h.version = RBM_VERSION;
    send_struct(RBM_HELLO, h);
  }

  void send_config(int i)
  {
    const MotorParams & m = motors_[i];
    // soft limits only once the zero is known; while homing the current is limited to homing.current_ma
    bool zero_known = m.home_method == MotorParams::NONE || homed_[i];
    bool limits = m.pos_min_deg < m.pos_max_deg && zero_known;
    double cur_ma = m.cur_max_ma;
    if (homing_[i].active) {
      cur_ma = cur_ma > 0.0 ? std::min(cur_ma, m.home_current_ma) : m.home_current_ma;
    }
    rbm_joint_config_t c{};
    c.joint = static_cast<uint8_t>(i);
    c.flags = static_cast<uint8_t>((m.enable ? RBM_JF_ENABLE : 0) | (m.invert ? RBM_JF_INVERT : 0) |
      (limits ? RBM_JF_LIMITS : 0));
    c.motor = RBM_MOTOR_AUTO;     // the controller tells M3508 / M2006 apart (C610 reports no temperature)
    c.temp_max = static_cast<uint8_t>(std::clamp(m.temp_max, 0, 255));
    c.gear = static_cast<float>(m.gear);
    c.offset = homed_[i] ? homed_offset_[i] : m.offset_deg * kDegToRad;
    c.pos_min = static_cast<float>(m.pos_min_deg * kDegToRad);
    c.pos_max = static_cast<float>(m.pos_max_deg * kDegToRad);
    c.vel_max = static_cast<float>(m.vel_max_rpm * kRpmToRadS);
    c.acc_max = static_cast<float>(m.acc_max_rpm_s * kRpmToRadS);
    c.cur_max = static_cast<float>(cur_ma * 1e-3);
    c.follow_err = static_cast<float>(m.follow_err_deg * kDegToRad);
    c.stream_timeout_ms = static_cast<uint16_t>(std::clamp(m.stream_timeout_ms, 0, 65535));
    send_struct(RBM_JOINT_CONFIG, c);
    if (m.enable && m.custom_gains) {send_struct(RBM_JOINT_GAINS, m.gains);}
    config_sent_[i] = now();
  }

  void send_all_configs()
  {
    for (int i = 0; i < kN; i++) {send_config(i);}
  }

  void send_can(int bus, uint32_t id, uint8_t flags, const uint8_t * data, uint8_t dlc)
  {
    rbm_can_send_t c{};
    c.bus = static_cast<uint8_t>(bus);
    c.flags = flags;
    c.dlc = dlc;
    c.id = id;
    std::memcpy(c.data, data, std::min<size_t>(dlc, 8));
    send_struct(RBM_CAN_SEND, c);
  }

  static uint32_t ms()             // clock of IwashiAxes
  {
    return static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
             std::chrono::steady_clock::now().time_since_epoch()).count());
  }

  bool drive() const {return connected_ && state_.sys_state == RBM_SYS_DRIVE;}

  void on_command(const ActuatorCommand & msg)
  {
    std::vector<uint8_t> stream, modes;
    uint8_t n_stream = 0, n_mode = 0;
    std::vector<TrajCmd> trajs;
    auto t = now();
    for (const auto & c : msg.motors) {
      int i = command_target(c);          // axis: name, or motor_id when the name is empty
      if (i < 0) {continue;}
      if (is_iwashi(i)) {iwashi_command(i - kN, c, trajs); continue;}
      uint8_t j = static_cast<uint8_t>(i);
      if (!motors_[i].enable) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
          "robomas%d (%s) is not enabled (robomas%d.enable)", i + 1, motors_[i].name.c_str(),
          i + 1);
        continue;
      }
      if (homing_[i].active) {
        if (c.mode != MotorCommand::MODE_OFF && c.mode != MotorCommand::MODE_HOLD) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
            "robomas%d is homing: command ignored", i + 1);
          continue;
        }
        stop_homing(i, "OFF / HOLD command");
      }
      if ((c.mode == MotorCommand::MODE_POSITION || c.mode == MotorCommand::MODE_TRAJECTORY) &&
        !zero_ready(i))
      {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
          "robomas%d is not homed: position command ignored (call ~/home)", i + 1);
        continue;
      }
      switch (c.mode) {
        case MotorCommand::MODE_OFF:
        case MotorCommand::MODE_HOLD:
          streams_[i].active = false;
          rc::append(modes, rbm_mode_item_t{j, c.mode});
          n_mode++;
          break;
        case MotorCommand::MODE_CURRENT:
        case MotorCommand::MODE_VELOCITY:
        case MotorCommand::MODE_POSITION: {
            if (!drive()) {
              RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
              "command ignored: controller is not in DRIVE (turn the start switch OFF -> ON)");
              continue;
            }
            rbm_stream_item_t it{};
            it.joint = j;
            it.mode = c.mode;
            if (c.mode == MotorCommand::MODE_CURRENT) {
              it.value = c.target * 1e-3f;
            } else if (c.mode == MotorCommand::MODE_VELOCITY) {
              it.value = static_cast<float>(c.target * kRpmToRadS);
            } else {
              it.value = static_cast<float>(c.target * kDegToRad);
              double vl = std::max(0.0, static_cast<double>(c.speed_limit)) * kRpmToRadS * 1000.0;
              if (vl > 65535.0) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                "speed_limit above %.0f rpm (65.535 rad/s) is clamped", 65.535 / kRpmToRadS);
              }
              it.vlim = static_cast<uint16_t>(std::lround(std::min(vl, 65535.0)));
            }
            if (c.mode == MotorCommand::MODE_POSITION) {
              streams_[i].active = false;   // sent once, the controller holds the target
            } else {
              streams_[i] = Stream{true, c.mode, it.value, t};
            }
            rc::append(stream, it);
            n_stream++;
            break;
          }
        case MotorCommand::MODE_TRAJECTORY: {
            if (!drive()) {
              RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
              "command ignored: controller is not in DRIVE (turn the start switch OFF -> ON)");
              continue;
            }
            std::string err = check_points(c.points);
            if (!err.empty()) {
              RCLCPP_WARN(get_logger(), "robomas%d: trajectory ignored: %s", i + 1, err.c_str());
              continue;
            }
            trajs.emplace_back(i, &c.points);
            break;
          }
        case MotorCommand::MODE_HOMING: {          // always with the settings robomasK.homing.*
            std::string why;
            if (!start_homing(i, why)) {
              RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "robomas%d: homing: %s", i + 1,
              why.c_str());
            }
            break;
          }
        case MotorCommand::MODE_VOLTAGE:
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
            "robomas%d (%s): MODE_VOLTAGE is for iwashi boards only", i + 1,
          motors_[i].name.c_str());
          break;
        default:
          RCLCPP_WARN(get_logger(), "robomas%d: unknown mode %d", i + 1, c.mode);
      }
    }
    if (n_mode) {send_modes(modes, n_mode);}
    if (n_stream) {send_stream(stream, n_stream);}
    if (!trajs.empty()) {start_command_trajectories(trajs);}
  }

  using TrajCmd = std::pair<int, const std::vector<actuator_controller::msg::TrajectoryPoint> *>;

  void iwashi_command(int i, const MotorCommand & c, std::vector<TrajCmd> & trajs)
  {
    std::string why;
    if (c.mode == MotorCommand::MODE_TRAJECTORY) {
      why = iwashi_.trajectory_refusal(i);
      if (why.empty()) {why = check_points(c.points);}
      if (why.empty()) {trajs.emplace_back(kN + i, &c.points);}
    } else {
      why = iwashi_.command(i, c.mode, c.target, c.speed_limit, ms());
    }
    if (!why.empty()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "iwashi%d (%s): command ignored: %s",
        i + 1, iwashi_.params(i).name.c_str(), why.c_str());
    }
  }

  static std::string check_points(
    const std::vector<actuator_controller::msg::TrajectoryPoint> & pts)
  {
    if (pts.empty()) {return "no points";}
    if (pts.size() > 10000) {return "too many points";}
    double last = 0.0;
    for (const auto & p : pts) {
      if (!(p.time > last)) {return "time must be > 0 and increase";}
      if (p.time > 4000.0) {return "longer than 4000 s";}
      if (!std::isfinite(p.position)) {return "position is not a number";}
      last = p.time;
    }
    return "";
  }

  // motors of one ~/command message whose points have the same times run as one trajectory (in step)
  void start_command_trajectories(const std::vector<TrajCmd> & cmds)
  {
    std::vector<bool> used(cmds.size(), false);
    for (size_t a = 0; a < cmds.size(); a++) {
      if (used[a]) {continue;}
      const auto & pa = *cmds[a].second;
      TrajGoal g;
      std::vector<size_t> mine;
      for (size_t b = a; b < cmds.size(); b++) {
        const auto & pb = *cmds[b].second;
        bool same = !used[b] && pb.size() == pa.size() &&
          std::equal(pa.begin(), pa.end(), pb.begin(), [](const auto & x, const auto & y) {
              return x.time == y.time;
            });
        if (!same) {continue;}
        used[b] = true;
        g.axes.push_back(cmds[b].first);
        g.names.push_back(axis_name(cmds[b].first));
        mine.push_back(b);
      }
      for (size_t k = 0; k < pa.size(); k++) {
        g.t_us.push_back(static_cast<uint32_t>(std::lround(pa[k].time * 1e6)));
        std::vector<double> pos;
        std::vector<float> vel;
        for (size_t b : mine) {
          const auto & p = (*cmds[b].second)[k];
          pos.push_back(p.position * kDegToRad);
          vel.push_back(std::isnan(p.velocity) ? std::nanf("") : static_cast<float>(p.velocity *
            kRpmToRadS));
        }
        g.pos.push_back(pos);
        g.vel.push_back(vel);
      }
      std::string err = check_iwashi_points(g);
      if (err.empty()) {
        start_trajectory(std::move(g));
      } else {
        RCLCPP_WARN(get_logger(), "trajectory ignored: %s", err.c_str());
      }
    }
  }

  std::string axis_name(int axis) const
  {
    return is_iwashi(axis) ? iwashi_.params(axis - kN).name : motors_[axis].name;
  }

  // where a trajectory starts [rad]
  double start_position(int axis) const
  {
    return is_iwashi(axis) ? iwashi_.state(axis - kN).position_deg * kDegToRad :
           joints_[axis].ref_pos;
  }

  // the axis of a command: by name (robomasK, then enabled iwashiK), otherwise by motor_id (RoboMaster 1-16).
  // -1: unknown
  int command_target(const MotorCommand & c)
  {
    if (!c.name.empty()) {
      for (int i = 0; i < kN; i++) {
        if (motors_[i].enable && motors_[i].name == c.name) {return i;}
      }
      for (int i = 0; i < kIwashi; i++) {
        if (iwashi_.used(i) && iwashi_.params(i).name == c.name) {return kN + i;}
      }
      for (int i = 0; i < kN; i++) {
        if (motors_[i].name == c.name) {return i;}             // "not enabled" is reported later
      }
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
        "unknown motor name \"%s\" (robomasK.name / iwashiK.name)", c.name.c_str());
      return -1;
    }
    if (c.motor_id < 1 || c.motor_id > kN) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
        "motor_id %d out of range (1-16)", c.motor_id);
      return -1;
    }
    return c.motor_id - 1;
  }

  // two actuators with the same name could not be told apart (commands, joint_states)
  void check_names()
  {
    std::vector<std::pair<std::string, std::string>> all;     // name, parameter
    for (int i = 0; i < kN; i++) {
      if (motors_[i].enable) {all.emplace_back(motors_[i].name, "robomas" + std::to_string(i + 1));}
    }
    for (int i = 0; i < kIwashi; i++) {
      if (iwashi_.used(i)) {
        all.emplace_back(iwashi_.params(i).name, "iwashi" + std::to_string(i + 1));
      }
    }
    for (size_t a = 0; a < all.size(); a++) {
      for (size_t b = a + 1; b < all.size(); b++) {
        if (all[a].first == all[b].first) {
          RCLCPP_ERROR(get_logger(), "%s and %s have the same name \"%s\"", all[a].second.c_str(),
            all[b].second.c_str(), all[a].first.c_str());
        }
      }
    }
  }

  void send_modes(const std::vector<uint8_t> & items, uint8_t n)
  {
    std::vector<uint8_t> p;
    rbm_mode_hdr_t h{};
    h.n = n;
    rc::append(p, h);
    p.insert(p.end(), items.begin(), items.end());
    send(RBM_SET_MODE, p);
  }

  void send_stream(const std::vector<uint8_t> & items, uint8_t n)
  {
    std::vector<uint8_t> p;
    rbm_stream_hdr_t h{};
    h.n = n;
    rc::append(p, h);
    p.insert(p.end(), items.begin(), items.end());
    send(RBM_JOINT_STREAM, p);
  }

  // current / velocity commands must arrive within stream_timeout_ms: repeat the latest one
  void repeat_streams()
  {
    if (!drive()) {
      for (auto & s : streams_) {s.active = false;}    // never resume by itself after a stop
      return;
    }
    std::vector<uint8_t> items;
    uint8_t n = 0;
    auto t = now();
    for (int i = 0; i < kN; i++) {
      Stream & s = streams_[i];
      if (!s.active) {continue;}
      if (command_timeout_ms_ > 0 &&
        (t - s.stamp).nanoseconds() > command_timeout_ms_ * 1000000LL)
      {
        s.active = false;             // publisher stopped: let the controller time out (OFF / HOLD)
        continue;
      }
      rbm_stream_item_t it{};
      it.joint = static_cast<uint8_t>(i);
      it.mode = s.mode;
      it.value = s.value;
      rc::append(items, it);
      n++;
    }
    if (n) {send_stream(items, n);}
  }

  void on_can_tx(const CanFrame & m)
  {
    if (m.bus < 1 || m.bus > 3 || m.dlc > 8) {
      RCLCPP_WARN(get_logger(), "can_tx: bus must be 1-3 and dlc 0-8");
      return;
    }
    uint32_t id = m.id & (m.is_extended ? 0x1FFFFFFFu : 0x7FFu);
    if (!m.is_extended && !m.is_rtr && iwashi_.owns_command_id(m.bus, id)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
        "can_tx: 0x%03X on CAN%d belongs to an iwashiK of the settings, use ~/command", id, m.bus);
      return;
    }
    uint8_t flags = static_cast<uint8_t>((m.is_extended ? RBM_CANF_EXT : 0) |
      (m.is_rtr ? RBM_CANF_RTR : 0));
    if (!iwashi_.queue_frame(m.bus, id, flags, m.data.data(), m.dlc)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "can_tx: queue full, frame dropped");
    }
  }

  void on_emergency(bool stop)
  {
    rbm_emergency_t e{};
    e.stop = stop ? 1 : 0;
    send_struct(RBM_EMERGENCY, e);
    if (stop) {
      RCLCPP_WARN(get_logger(), "EMERGENCY stop sent");
    } else {
      RCLCPP_INFO(get_logger(), "EMERGENCY released (turn the start switch OFF -> ON to drive)");
    }
  }

  // ==========================================================================
  // controller -> host
  // ==========================================================================
  void on_frame(uint8_t type, const uint8_t * p, uint16_t len)
  {
    last_rx_ = now();
    switch (type) {
      case RBM_STATE: on_state(p, len); break;
      case RBM_TRAJ_STATUS: on_traj_status(p, len); break;
      case RBM_CAN_FRAME: on_can_frame(p, len); break;
      case RBM_NACK: on_nack(p, len); break;
      default: break;     // BUS_STATUS / CAN_ENTRY are for the panel
    }
  }

  void on_state(const uint8_t * p, uint16_t len)
  {
    rbm_state_hdr_t h;
    if (len < sizeof(h)) {return;}
    std::memcpy(&h, p, sizeof(h));
    if (h.n > kN || len != sizeof(h) + h.n * sizeof(rbm_joint_state_t)) {return;}
    if (h.version != RBM_VERSION) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "controller protocol v%d, bridge v%d",
        h.version, RBM_VERSION);
    }
    bool rebooted = connected_ && h.tick_ms + 1000 < state_.tick_ms;
    bool first = !connected_;
    if (first && ever_connected_) {
      // tells a USB drop (the controller kept running) from a restart of the controller (power, reset)
      if (h.tick_ms < state_.tick_ms) {
        RCLCPP_WARN(get_logger(),
          "reconnected: the controller had restarted (up %.1f s): power or reset",
          h.tick_ms * 1e-3);
      } else {
        RCLCPP_WARN(get_logger(),
          "reconnected: only the link was lost (controller up %.1f s, %.1f s gap)",
          h.tick_ms * 1e-3, (h.tick_ms - state_.tick_ms) * 1e-3);
      }
    }
    ever_connected_ = true;
    state_ = h;
    connected_ = true;
    present_ = 0;
    for (int k = 0; k < h.n; k++) {
      rbm_joint_state_t s;
      std::memcpy(&s, p + sizeof(h) + k * sizeof(s), sizeof(s));
      if (s.joint >= kN) {continue;}
      joints_[s.joint] = s;
      present_ |= static_cast<uint16_t>(1u << s.joint);
    }
    bool ems = h.flags & RBM_SF_EMS;
    if (first || rebooted) {
      RCLCPP_INFO(get_logger(), "controller %s: sending the motor settings",
        first ? "connected" : "restarted");
      forget_homing();
      send_all_configs();
    } else if (ems && !ems_) {
      // the E-stop button discards the positions on the controller: the zero is lost
      forget_homing();
      for (int i = 0; i < kN; i++) {
        if (motors_[i].enable && motors_[i].home_method != MotorParams::NONE) {send_config(i);}
      }
    } else {
      // the controller lost a configuration (e.g. restart): send it again, at most every 0.5 s
      auto t = now();
      for (int i = 0; i < kN; i++) {
        bool want = motors_[i].enable, have = h.configured_mask & (1u << i);
        if (want != have && (t - config_sent_[i]).seconds() > 0.5) {send_config(i);}
      }
    }
    ems_ = ems;
    publish_state();
  }

  void publish_state()
  {
    auto stamp = now();
    const float nan = std::nanf("");
    ActuatorState m;
    m.header.stamp = stamp;
    m.connected = connected_;
    m.controller_ms = state_.tick_ms;
    m.system_state = state_.sys_state;
    m.start_switch = state_.flags & RBM_SF_START_SW;
    m.ems = state_.flags & RBM_SF_EMS;
    m.host_emergency = state_.flags & RBM_SF_HOST_EMERGENCY;
    m.need_switch_cycle = state_.flags & RBM_SF_NEED_SW_CYCLE;
    uint16_t in_traj = 0;
    for (const auto & g : goals_) {
      for (int a : g.axes) {
        if (!is_iwashi(a)) {in_traj |= static_cast<uint16_t>(1u << a);}
      }
    }

    sensor_msgs::msg::JointState js;
    js.header.stamp = stamp;
    auto joint = [&](const std::string & name, double pos, double vel, double eff) {
        js.name.push_back(name);
        js.position.push_back(pos);
        js.velocity.push_back(vel);
        js.effort.push_back(eff);
      };

    // RoboMaster joints (enabled ones)
    for (int i = 0; i < kN; i++) {
      if (!motors_[i].enable) {continue;}
      uint16_t bit = static_cast<uint16_t>(1u << i);
      MotorState s;
      s.name = motors_[i].name;
      s.id = static_cast<uint8_t>(i + 1);
      s.online = connected_ && (state_.online_mask & bit);
      s.type = !s.online ? MotorState::TYPE_UNKNOWN :
        (state_.m2006_mask & bit) ? MotorState::TYPE_M2006 : MotorState::TYPE_M3508;
      s.configured = connected_ && (state_.configured_mask & bit);
      s.ready = drive() && s.online && s.configured;
      s.homed = zero_ready(i);
      s.homing = homing_[i].active;
      s.trajectory = in_traj & bit;
      s.voltage = nan;
      if (connected_ && (present_ & bit)) {
        const rbm_joint_state_t & j = joints_[i];
        s.mode = j.mode;
        s.fault = j.fault;
        s.temperature = j.temp;
        s.position = j.pos / kDegToRad;
        s.velocity = static_cast<float>(j.vel / kRpmToRadS);
        s.current = j.cur * 1e3f;
        s.ref_position = j.ref_pos / kDegToRad;
        s.ref_velocity = static_cast<float>(j.ref_vel / kRpmToRadS);
        s.cmd_current = j.cmd_cur * 1e3f;
        joint(s.name, j.pos, j.vel, j.cur);
      } else {
        s.position = s.ref_position = nan;
        s.velocity = s.current = s.ref_velocity = s.cmd_current = nan;
      }
      m.motors.push_back(s);
    }

    for (int i = 0; i < kIwashi; i++) {
      if (!iwashi_.used(i)) {continue;}
      const rc::IwashiState w = iwashi_.state(i);
      MotorState s;
      s.name = iwashi_.params(i).name;
      s.id = static_cast<uint8_t>(i + 1);
      s.type = !w.motor_type_known ? MotorState::TYPE_UNKNOWN :
        w.brushed ? MotorState::TYPE_IWASHI_BDC : MotorState::TYPE_IWASHI_BLDC;
      s.online = w.online;
      s.configured = w.configured;
      s.ready = w.ready;
      s.homed = w.homed;
      s.homing = w.homing;
      s.trajectory = w.trajectory;
      s.mode = w.mode;
      s.fault = w.fault;
      s.ref_position = nan;
      s.ref_velocity = s.cmd_current = nan;
      if (w.online) {
        s.position = w.position_deg;
        s.velocity = static_cast<float>(w.speed_rpm);
        s.current = static_cast<float>(w.current_a * 1e3);
        s.voltage = static_cast<float>(w.voltage_v);
        joint(s.name, w.position_deg * kDegToRad, w.speed_rpm * kRpmToRadS, w.current_a);
      } else {
        s.position = nan;
        s.velocity = s.current = s.voltage = nan;
      }
      m.motors.push_back(s);
    }

    pub_state_->publish(m);
    if (!js.name.empty()) {pub_joint_->publish(js);}
  }

  void on_can_frame(const uint8_t * p, uint16_t len)
  {
    rbm_can_frame_t f;
    if (len != sizeof(f)) {return;}
    std::memcpy(&f, p, sizeof(f));
    if (iwashi_.can_rx(f.bus, f.id, f.flags & (RBM_CANF_EXT | RBM_CANF_RTR), f.data, f.dlc, ms())) {
      return;
    }
    CanFrame m;
    m.header.stamp = now();
    m.bus = f.bus;
    m.id = f.id;
    m.is_extended = f.flags & RBM_CANF_EXT;
    m.is_rtr = f.flags & RBM_CANF_RTR;
    m.dlc = f.dlc;
    std::copy(f.data, f.data + 8, m.data.begin());
    pub_can_rx_->publish(m);
  }

  void on_nack(const uint8_t * p, uint16_t len)
  {
    rbm_nack_t n;
    if (len != sizeof(n)) {return;}
    std::memcpy(&n, p, sizeof(n));
    char text[160];
    if (n.type == RBM_TRAJ_POINTS || n.type == RBM_TRAJ_CANCEL || n.type == RBM_CAN_SEND) {
      snprintf(text, sizeof(text), "%s rejected: %s (detail %u)", msg_name(n.type),
        nack_reason(n.reason), n.detail);
    } else {
      snprintf(text, sizeof(text), "%s rejected: robomas%u %s", msg_name(n.type), n.detail + 1u,
        nack_reason(n.reason));
    }
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 500, "%s", text);
    nacks_.emplace_front(now(), text);
    if (nacks_.size() > 4) {nacks_.pop_back();}
    if (n.type == RBM_TRAJ_POINTS) {      // the detail cannot always name the trajectory: fail the unconfirmed ones
      for (auto it = goals_.begin(); it != goals_.end(); ) {
        if (it->waiting_ack) {
          finish(*it, false, FollowJT::Result::INVALID_GOAL, std::string("controller: ") + text,
            true);
          it = goals_.erase(it);
        } else {
          ++it;
        }
      }
    }
  }

  void lost_connection()
  {
    if (connected_) {RCLCPP_ERROR(get_logger(), "no data from the controller");}
    connected_ = false;
    present_ = 0;
    ems_ = false;
    for (auto & s : streams_) {s.active = false;}
    for (auto & h : homing_) {h.active = false;}
    homed_.fill(false);
    iwashi_.tick(ms(), false, false);
    for (auto & g : goals_) {
      finish(g, false, FollowJT::Result::PATH_TOLERANCE_VIOLATED, "connection lost", false);
    }
    goals_.clear();
  }

  // ==========================================================================
  // FollowJointTrajectory -> TRAJ_POINTS
  // ==========================================================================
  rclcpp_action::GoalResponse handle_goal(const FollowJT::Goal & g)
  {
    std::string err = check_goal(g);
    if (!err.empty()) {
      RCLCPP_WARN(get_logger(), "trajectory rejected: %s", err.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  std::string check_goal(const FollowJT::Goal & g)
  {
    const auto & tr = g.trajectory;
    if (!drive()) {return "controller is not in DRIVE";}
    if (tr.joint_names.empty() || tr.points.empty()) {return "empty trajectory";}
    if (tr.joint_names.size() > kAxes) {return "too many joints";}
    uint32_t seen = 0;
    for (const auto & n : tr.joint_names) {
      int i = joint_by_name(n);
      if (i < 0) {return "unknown or disabled joint " + n;}
      if (is_iwashi(i)) {
        std::string why = iwashi_.trajectory_refusal(i - kN);
        if (!why.empty()) {return n + ": " + why;}
      } else {
        if (homing_[i].active) {return n + " is homing";}
        if (!zero_ready(i)) {return n + " is not homed";}
      }
      if (seen & (1u << i)) {return "duplicated joint " + n;}
      seen |= 1u << i;
    }
    double last = 0.0;
    for (const auto & pt : tr.points) {
      if (pt.positions.size() != tr.joint_names.size()) {return "positions size mismatch";}
      if (!pt.velocities.empty() && pt.velocities.size() != tr.joint_names.size()) {
        return "velocities size mismatch";
      }
      double t = rclcpp::Duration(pt.time_from_start).seconds();
      if (t <= 0.0) {continue;}                 // a start point at t = 0 is skipped
      if (t <= last) {return "time_from_start must increase";}
      if (t > 4000.0) {return "trajectory longer than 4000 s";}
      last = t;
    }
    if (last <= 0.0) {return "no point with time_from_start > 0";}
    return check_iwashi_points(make_goal(g));
  }

  int joint_by_name(const std::string & n) const
  {
    for (int i = 0; i < kN; i++) {
      if (motors_[i].enable && motors_[i].name == n) {return i;}
    }
    for (int i = 0; i < kIwashi; i++) {
      if (iwashi_.used(i) && iwashi_.params(i).name == n) {return kN + i;}
    }
    return -1;
  }

  TrajGoal make_goal(const FollowJT::Goal & goal) const
  {
    const auto & tr = goal.trajectory;
    TrajGoal g;
    g.names = tr.joint_names;
    for (const auto & n : tr.joint_names) {
      g.axes.push_back(joint_by_name(n));
    }
    size_t nj = g.axes.size();
    for (const auto & pt : tr.points) {
      double t = rclcpp::Duration(pt.time_from_start).seconds();
      if (t <= 0.0) {continue;}
      g.t_us.push_back(static_cast<uint32_t>(std::lround(t * 1e6)));
      g.pos.push_back(pt.positions);
      std::vector<float> v(nj, std::nanf(""));
      for (size_t k = 0; k < pt.velocities.size(); k++) {
        v[k] = static_cast<float>(pt.velocities[k]);
      }
      g.vel.push_back(v);
    }
    return g;
  }

  void handle_accepted(std::shared_ptr<GoalHandle> gh)
  {
    const auto & tr = gh->get_goal()->trajectory;
    TrajGoal g = make_goal(*gh->get_goal());
    g.gh = gh;
    rclcpp::Time stamp(tr.header.stamp, get_clock()->get_clock_type());
    if (stamp.nanoseconds() > 0) {
      double d = (stamp - now()).seconds();
      g.start_delay_ms = static_cast<uint16_t>(std::clamp(d * 1000.0, 0.0, 65535.0));
    }
    start_trajectory(std::move(g));
  }

  // the column of an iwashi board in its units
  static std::vector<rc::IwashiTrajPoint> iwashi_points(const TrajGoal & g, size_t col)
  {
    std::vector<rc::IwashiTrajPoint> out;
    out.reserve(g.t_us.size());
    for (size_t i = 0; i < g.t_us.size(); i++) {
      out.push_back({(g.t_us[i] + 500) / 1000, static_cast<float>(g.pos[i][col] / kDegToRad),
          static_cast<float>(g.vel[i][col] / kRpmToRadS)});
    }
    return out;
  }

  std::string check_iwashi_points(TrajGoal g) const
  {
    fill_velocities(g);
    for (size_t k = 0; k < g.axes.size(); k++) {
      if (!is_iwashi(g.axes[k])) {continue;}
      std::string err = IwashiAxes::check_trajectory(iwashi_points(g, k));
      if (!err.empty()) {return g.names[k] + ": " + err;}
    }
    return "";
  }

  // missing velocities (NaN): slope through the neighbours (0 at the last point) so the motion does not stop at
  // each point
  void fill_velocities(TrajGoal & g) const
  {
    size_t nj = g.axes.size();
    size_t np = g.t_us.size();
    for (size_t i = 0; i < np; i++) {
      for (size_t k = 0; k < nj; k++) {
        if (!std::isnan(g.vel[i][k])) {continue;}
        if (i + 1 >= np) {g.vel[i][k] = 0.0f; continue;}
        size_t a = i ? i - 1 : i;
        double dt = (g.t_us[i + 1] - (i ? g.t_us[a] : 0)) * 1e-6;
        double p0 = i ? g.pos[a][k] : start_position(g.axes[k]);
        g.vel[i][k] = static_cast<float>((g.pos[i + 1][k] - p0) / dt);
      }
    }
  }

  // send a new trajectory; running ones that share a motor are preempted
  void start_trajectory(TrajGoal && g)
  {
    fill_velocities(g);
    bool with_iwashi = false;
    for (size_t k = 0; k < g.axes.size(); k++) {
      if (is_iwashi(g.axes[k])) {
        with_iwashi = true;
      } else {
        g.rbm.push_back(k);
        streams_[g.axes[k]].active = false;
      }
    }
    for (auto it = goals_.begin(); it != goals_.end(); ) {
      bool overlap = std::any_of(it->axes.begin(), it->axes.end(),
          [&](int a) {return g.uses(a);});
      if (overlap) {
        finish(*it, false, FollowJT::Result::INVALID_GOAL, "preempted by a new trajectory", true);
        it = goals_.erase(it);
      } else {
        ++it;
      }
    }
    if (with_iwashi) {        // the boards need some points before they start: all motors wait for that
      g.start_delay_ms = std::max<uint16_t>(g.start_delay_ms, IwashiAxes::kTrajMinDelay);
      uint32_t t = ms();
      for (size_t k = 0; k < g.axes.size(); k++) {
        if (is_iwashi(g.axes[k])) {
          iwashi_.start_trajectory(g.axes[k] - kN, iwashi_points(g, k), t + g.start_delay_ms, t);
        }
      }
    }
    do {traj_id_ = static_cast<uint16_t>(traj_id_ + 1);} while (traj_id_ == 0xFFFF);
    g.id = traj_id_;
    g.credit = RBM_TRAJ_QUEUE;
    g.rbm_done = g.rbm.empty();
    goals_.push_back(std::move(g));
    if (!goals_.back().rbm_done) {send_points(goals_.back(), true);}
  }

  // send as many queued points as the controller has room for (packets of <= 1024 bytes)
  void send_points(TrajGoal & g, bool first)
  {
    size_t nj = g.rbm.size();
    size_t per_pkt = std::min<size_t>(255,
        (RBM_MAX_PAYLOAD - sizeof(rbm_traj_hdr_t) - nj) / RBM_TRAJ_POINT_SIZE(nj));
    bool sent = false;
    while (g.next < g.t_us.size() && g.credit > 0) {
      size_t np = std::min({per_pkt, g.t_us.size() - g.next, static_cast<size_t>(g.credit)});
      rbm_traj_hdr_t h{};
      h.traj_id = g.id;
      h.flags = static_cast<uint8_t>((first ? RBM_TF_FIRST : 0) | (g.next + np ==
        g.t_us.size() ? RBM_TF_LAST : 0));
      h.n_joints = static_cast<uint8_t>(nj);
      h.start_delay_ms = first ? g.start_delay_ms : 0;
      h.n_points = static_cast<uint8_t>(np);
      std::vector<uint8_t> p;
      rc::append(p, h);
      for (size_t k : g.rbm) {p.push_back(static_cast<uint8_t>(g.axes[k]));}
      for (size_t i = g.next; i < g.next + np; i++) {
        rc::append(p, g.t_us[i]);
        for (size_t k : g.rbm) {
          rc::append(p, g.pos[i][k]);
          rc::append(p, g.vel[i][k]);
        }
      }
      send(RBM_TRAJ_POINTS, p);
      g.next += np;
      g.credit -= static_cast<int>(np);
      first = false;
      sent = true;
    }
    if (sent) {
      g.waiting_ack = true;
      g.ack_end_us = g.t_us[g.next - 1];
      g.ack_deadline = now() + rclcpp::Duration(1s);
    }
  }

  void on_traj_status(const uint8_t * p, uint16_t len)
  {
    if (len != RBM_TRAJ_SLOTS * sizeof(rbm_traj_status_t)) {return;}
    rbm_traj_status_t st[RBM_TRAJ_SLOTS];
    std::memcpy(st, p, sizeof(st));
    auto t = now();
    for (auto it = goals_.begin(); it != goals_.end(); ) {
      TrajGoal & g = *it;
      const rbm_traj_status_t * s = nullptr;
      for (const auto & e : st) {
        if (e.traj_id == g.id && e.state != RBM_TRAJ_IDLE &&
          (!s || e.state == RBM_TRAJ_WAITING || e.state == RBM_TRAJ_RUNNING))
        {
          s = &e;
        }
      }
      bool done = false;
      if (g.gh && g.gh->is_canceling()) {
        stop_motors(g);
        auto r = std::make_shared<FollowJT::Result>();
        r->error_code = FollowJT::Result::SUCCESSFUL;
        r->error_string = "canceled";
        g.gh->canceled(r);
        done = true;
      } else if (g.waiting_ack) {
        if (s && s->end_us == g.ack_end_us) {           // the points arrived: free tells the room left
          g.waiting_ack = false;
          g.started = true;
          g.credit = s->free;
        } else if (t > g.ack_deadline) {
          finish(g, false, FollowJT::Result::INVALID_GOAL,
            "controller did not accept the trajectory", true);
          done = true;
        }
      }
      if (!done && g.started && !g.waiting_ack && !g.rbm_done) {
        if (!s) {
          finish(g, false, FollowJT::Result::PATH_TOLERANCE_VIOLATED, "trajectory disappeared",
            true);
          done = true;
        } else if (s->state == RBM_TRAJ_DONE) {
          g.rbm_done = true;
        } else if (s->state == RBM_TRAJ_UNDERFLOW) {
          finish(g, false, FollowJT::Result::PATH_TOLERANCE_VIOLATED,
            "points arrived too late (underflow)", true);
          done = true;
        } else if (s->state == RBM_TRAJ_CANCELED) {
          finish(g, false, FollowJT::Result::INVALID_GOAL,
            "canceled by the controller (taken over)", true);
          done = true;
        } else if (s->state == RBM_TRAJ_ABORTED) {
          finish(g, false, FollowJT::Result::PATH_TOLERANCE_VIOLATED,
            "aborted by the controller (DRIVE ended, emergency or joint fault)", true);
          done = true;
        } else {
          g.credit = s->free;
          send_points(g, false);
          publish_feedback(g, s->t_us);
        }
      }
      if (!done) {done = check_iwashi_goal(g);}
      it = done ? goals_.erase(it) : std::next(it);
    }
  }

  // the iwashi motors of a goal. True: the goal is finished
  bool check_iwashi_goal(TrajGoal & g)
  {
    bool all = true;
    uint32_t t_ms = 0;
    for (int a : g.axes) {
      if (!is_iwashi(a)) {continue;}
      auto st = iwashi_.trajectory(a - kN);
      if (st == IwashiAxes::Traj::FAILED || st == IwashiAxes::Traj::NONE) {
        const std::string text = iwashi_.trajectory_error(a - kN);     // finish() clears it
        finish(g, false, FollowJT::Result::PATH_TOLERANCE_VIOLATED, text, true);
        return true;
      }
      if (st != IwashiAxes::Traj::DONE) {all = false;}
      t_ms = std::max(t_ms, iwashi_.trajectory_time(a - kN));
    }
    if (all && g.rbm_done) {
      finish(g, true, FollowJT::Result::SUCCESSFUL, "", false);
      return true;
    }
    if (g.rbm_done) {publish_feedback(g, t_ms * 1000);}
    return false;
  }

  // motors of a goal that is given up: HOLD (those that were stopped otherwise stay as they are)
  void stop_motors(const TrajGoal & g)
  {
    if (!g.rbm.empty() && !g.rbm_done) {send_struct(RBM_TRAJ_CANCEL, rbm_traj_cancel_t{g.id});}
    for (int a : g.axes) {
      if (is_iwashi(a) && iwashi_.trajectory(a - kN) == IwashiAxes::Traj::ACTIVE) {
        iwashi_.stop_trajectory(a - kN, ms());
      }
    }
  }

  void publish_feedback(TrajGoal & g, uint32_t t_us)
  {
    if (!g.gh) {return;}
    auto fb = std::make_shared<FollowJT::Feedback>();
    fb->header.stamp = now();
    fb->joint_names = g.names;
    fb->desired.time_from_start = rclcpp::Duration::from_nanoseconds(static_cast<int64_t>(t_us) *
      1000);
    fb->actual.time_from_start = fb->desired.time_from_start;
    const double nan = std::nan("");               // the iwashi boards do not report their reference
    for (int a : g.axes) {
      if (is_iwashi(a)) {
        const rc::IwashiState w = iwashi_.state(a - kN);
        fb->desired.positions.push_back(nan);
        fb->actual.positions.push_back(w.position_deg * kDegToRad);
        fb->actual.velocities.push_back(w.speed_rpm * kRpmToRadS);
        fb->error.positions.push_back(nan);
        continue;
      }
      const rbm_joint_state_t & s = joints_[a];
      fb->desired.positions.push_back(s.ref_pos);
      fb->actual.positions.push_back(s.pos);
      fb->actual.velocities.push_back(s.vel);
      fb->error.positions.push_back(s.ref_pos - s.pos);
    }
    g.gh->publish_feedback(fb);
  }

  void finish(TrajGoal & g, bool ok, int code, const std::string & text, bool stop)
  {
    if (stop) {stop_motors(g);}
    for (int a : g.axes) {
      if (is_iwashi(a)) {iwashi_.clear_trajectory(a - kN);}
    }
    auto r = std::make_shared<FollowJT::Result>();
    r->error_code = code;
    r->error_string = text;
    if (!g.gh) {                                     // ~/command trajectory: only a log line
      std::string who;
      for (const auto & n : g.names) {who += " " + n;}
      if (ok) {
        RCLCPP_INFO(get_logger(), "trajectory%s: done", who.c_str());
      } else {
        RCLCPP_WARN(get_logger(), "trajectory%s: %s", who.c_str(), text.c_str());
      }
      return;
    }
    if (!g.gh->is_active()) {return;}
    if (ok) {
      g.gh->succeed(r);
    } else {
      RCLCPP_WARN(get_logger(), "trajectory %u: %s", g.id, text.c_str());
      g.gh->abort(r);
    }
  }

  // ==========================================================================
  // periodic
  // ==========================================================================
  void loop()
  {
    if (!connected_ && ++idle_publish_ >= 10) {idle_publish_ = 0; publish_state();}   // connected: false
    if (fd_ < 0) {
      if (connected_) {lost_connection();}
      if (++reopen_count_ >= 100) {reopen_count_ = 0; open_serial();}   // every 1 s
      return;
    }
    auto t = now();
    if (connected_ && (t - last_rx_).seconds() > 0.5) {lost_connection();}
    if (++hello_count_ >= 10) {hello_count_ = 0; send_hello();}         // keep-alive (controller: 500 ms)
    stream_ms_ += 10;
    if (stream_ms_ >= stream_period_ms_) {stream_ms_ = 0; repeat_streams();}
    update_homing();
    iwashi_.tick(ms(), connected_, drive());
  }

  // ==========================================================================
  // homing
  // ==========================================================================
  // position commands are allowed: no homing configured, or homed
  bool zero_ready(int i) const
  {
    const MotorParams & m = motors_[i];
    return !m.home_required || m.home_method == MotorParams::NONE || homed_[i];
  }

  void forget_homing()
  {
    for (int i = 0; i < kN; i++) {
      if (homing_[i].active) {
        RCLCPP_WARN(get_logger(), "robomas%d: homing aborted (position lost)", i + 1);
      }
      homing_[i].active = false;
      if (homed_[i]) {RCLCPP_WARN(get_logger(), "robomas%d: zero lost, homing needed", i + 1);}
    }
    homed_.fill(false);
  }

  // returns false if it cannot start
  bool start_homing(int i, std::string & why)
  {
    const MotorParams & m = motors_[i];
    if (!m.enable || m.home_method == MotorParams::NONE) {why = "no homing"; return false;}
    if (!drive()) {why = "controller is not in DRIVE"; return false;}
    if (!(state_.online_mask & (1u << i))) {why = "no ESC feedback"; return false;}
    for (auto & g : goals_) {
      if (g.uses(i)) {
        why = "following a trajectory";
        return false;
      }
    }
    streams_[i].active = false;
    if (m.home_method == MotorParams::HERE) {        // the present position becomes homing.position_deg
      set_zero(i);
      return true;
    }
    homed_[i] = false;
    homing_[i].active = true;
    homing_[i].start = now();
    homing_[i].stall_ms = 0;
    send_config(i);                                  // configured offset, no soft limits, homing current
    RCLCPP_INFO(get_logger(), "robomas%d (%s): homing towards the %s stop", i + 1, m.name.c_str(),
      m.home_direction > 0 ? "+" : "-");
    return true;
  }

  void stop_homing(int i, const char * why)
  {
    homing_[i].active = false;
    send_config(i);                                  // normal current limit again
    std::vector<uint8_t> it;
    rc::append(it, rbm_mode_item_t{static_cast<uint8_t>(i), RBM_MODE_OFF});
    send_modes(it, 1);
    RCLCPP_WARN(get_logger(), "robomas%d: homing failed: %s", i + 1, why);
  }

  // the present position is homing.position_deg from now on
  void set_zero(int i)
  {
    const MotorParams & m = motors_[i];
    double used = homed_[i] ? homed_offset_[i] : m.offset_deg * kDegToRad;   // offset the controller uses now
    homed_offset_[i] = used + (m.home_position_deg * kDegToRad - joints_[i].pos);
    homed_[i] = true;
    homing_[i].active = false;
    send_config(i);                                  // new offset (the joint turns OFF), soft limits on
    if (m.home_after_move) {
      rbm_stream_item_t it{};
      it.joint = static_cast<uint8_t>(i);
      it.mode = RBM_MODE_POSITION;
      it.value = static_cast<float>(m.home_after_position_deg * kDegToRad);
      it.vlim = static_cast<uint16_t>(std::clamp(m.home_speed_rpm * kRpmToRadS * 1000.0, 1.0,
        65535.0));
      std::vector<uint8_t> items;
      rc::append(items, it);
      send_stream(items, 1);
    } else {
      std::vector<uint8_t> items;
      rc::append(items, rbm_mode_item_t{static_cast<uint8_t>(i), RBM_MODE_HOLD});
      send_modes(items, 1);
    }
    RCLCPP_INFO(get_logger(), "robomas%d (%s): homed (here = %.2f deg)", i + 1, m.name.c_str(),
      m.home_position_deg);
  }

  void update_homing()
  {
    if (!connected_) {return;}
    auto t = now();
    std::vector<uint8_t> items;
    uint8_t n = 0;
    for (int i = 0; i < kN; i++) {
      const MotorParams & m = motors_[i];
      if (!drive()) {
        auto_tried_[i] = false;                      // auto homing again at the next DRIVE
        if (homing_[i].active) {stop_homing(i, "DRIVE ended");}
        continue;
      }
      if (!homing_[i].active) {
        if (m.enable && m.home_auto && m.home_method != MotorParams::NONE && !homed_[i] &&
          !auto_tried_[i] &&
          (state_.online_mask & (1u << i)))
        {
          auto_tried_[i] = true;
          std::string why;
          if (!start_homing(i, why)) {
            RCLCPP_WARN(get_logger(), "robomas%d: auto homing: %s", i + 1, why.c_str());
          }
        }
        if (!homing_[i].active) {continue;}
      }
      HomingRun & h = homing_[i];
      double el = (t - h.start).seconds();
      double speed = m.home_speed_rpm * kRpmToRadS;
      if (el > m.home_timeout_s) {stop_homing(i, "timeout (no stop found)"); continue;}
      if (el > 0.3 && joints_[i].fault != RBM_FAULT_NONE) {stop_homing(i, "motor fault"); continue;}
      if (el > 0.3 && std::fabs(joints_[i].vel) < 0.25 * speed) {
        h.stall_ms += 10;
      } else {
        h.stall_ms = 0;
      }
      if (h.stall_ms >= m.home_detect_ms) {set_zero(i); continue;}
      rbm_stream_item_t it{};
      it.joint = static_cast<uint8_t>(i);
      it.mode = RBM_MODE_VELOCITY;
      it.value = static_cast<float>(m.home_direction * speed);
      rc::append(items, it);
      n++;
    }
    if (n) {send_stream(items, n);}
  }

  void on_home(std_srvs::srv::Trigger::Response & res)
  {
    std::string started, failed;
    for (int i = 0; i < kN; i++) {
      const MotorParams & m = motors_[i];
      if (!m.enable || m.home_method == MotorParams::NONE) {continue;}
      if (homing_[i].active) {started += " " + m.name; continue;}
      std::string why;
      if (start_homing(i, why)) {
        started += " " + m.name;
      } else {
        failed += " " + m.name + "(" + why + ")";
      }
    }
    for (int i = 0; i < kIwashi; i++) {
      const IwashiParams & p = iwashi_.params(i);
      if (!p.enable || p.home_method == IwashiParams::NONE) {continue;}
      std::string why = iwashi_.home(i, 0.0, ms());
      (why.empty() ? started : failed) += " " + p.name + (why.empty() ? "" : "(" + why + ")");
    }
    res.success = !started.empty() && failed.empty();
    res.message = started.empty() && failed.empty() ? "no motor has homing.method" :
      "started:" + started + (failed.empty() ? "" : "  failed:" + failed) +
      "  (wait for ~/state motors[].homed)";
  }

  void on_save_iwashi(std_srvs::srv::Trigger::Response & res)
  {
    std::string started, failed;
    for (int i = 0; i < kIwashi; i++) {
      if (!iwashi_.used(i)) {continue;}
      std::string why = iwashi_.save(i, ms());
      (why.empty() ? started : failed) += " " + iwashi_.params(i).name +
        (why.empty() ? "" : "(" + why + ")");
    }
    res.success = !started.empty() && failed.empty();
    res.message = started.empty() && failed.empty() ? "no iwashiK is enabled" :
      "started:" + started + (failed.empty() ? "" : "  failed:" + failed) +
      "  (result: log, ~/state motors[].configured)";
  }

  void display()
  {
    static const char * sys[] = {"\033[1;31mEMERGENCY\033[0m", "\033[1;33mREADY\033[0m",
      "\033[1;32mDRIVE\033[0m"};
    static const char * modes[] = {"OFF", "CURRENT", "VELOCITY", "POSITION", "HOLD"};
    static const char * faults[] = {"", "OFFLINE", "FOLLOWING", "OVERTEMP"};
    const auto & st = decoder_.stats();
    std::printf("\033[H\033[J=== actuator_controller  %s ===\n", port_name_.c_str());
    if (!connected_) {
      std::printf("\033[1;31m%s\033[0m\n",
        fd_ < 0 ? "port not open" : "no data from the controller");
    } else {
      std::printf("state %s%s%s%s%s\n", sys[std::min<int>(state_.sys_state, 2)],
        (state_.flags & RBM_SF_START_SW) ? "  start:ON" : "  start:OFF",
        (state_.flags & RBM_SF_EMS) ? "  [EMS switch]" : "",
        (state_.flags & RBM_SF_HOST_EMERGENCY) ? "  [~/emergency stop]" : "",
        (state_.flags & RBM_SF_NEED_SW_CYCLE) ? "  (turn the start switch OFF once)" : "");
    }
    std::printf("frames %lu  crc errors %lu  trajectories %zu\n",
      static_cast<unsigned long>(st.frames), static_cast<unsigned long>(st.crc_errors),
      goals_.size());
    std::printf(" # name         type  mode      fault      pos[deg]   vel[rpm]  cur[mA] temp\n");
    for (int i = 0; i < kN; i++) {
      bool on = state_.online_mask & (1u << i);
      if (!connected_ || (!(present_ & (1u << i)))) {continue;}
      const rbm_joint_state_t & s = joints_[i];
      std::printf("%2d %-12.12s %-5s %-9s %-9s %9.1f %10.1f %8.0f %4d%s\n", i + 1,
        motors_[i].name.c_str(),
        !on ? "--" : (state_.m2006_mask & (1u << i)) ? "M2006" : "M3508",
        modes[std::min<int>(s.mode, 4)], faults[std::min<int>(s.fault, 3)],
        s.pos / kDegToRad, s.vel / kRpmToRadS, s.cur * 1e3, s.temp,
        !motors_[i].enable ? "  (not enabled)" : homing_[i].active ? "  HOMING" :
        !zero_ready(i) ? "  (not homed)" : "");
    }
    if (connected_) {display_iwashi();}
    // recent rejections only (they used to stay on the screen forever and looked current)
    auto t = now();
    while (!nacks_.empty() && (t - nacks_.back().first).seconds() > 10.0) {nacks_.pop_back();}
    for (const auto & n : nacks_) {
      std::printf("\033[1;33m%s\033[0m  (%.0f s ago)\n", n.second.c_str(),
        (t - n.first).seconds());
    }
    std::fflush(stdout);
  }

  void display_iwashi()
  {
    static const char * modes[] = {"OFF", "CURRENT", "VELOCITY", "POSITION", "HOLD", "TRAJ",
      "VOLTAGE", "HOMING"};
    bool header = false;
    for (int i = 0; i < kIwashi; i++) {
      if (!iwashi_.used(i)) {continue;}
      if (!header) {
        std::printf(
          "iw name         type  mode      fault        pos[deg]   vel[rpm]  cur[mA]    V\n");
        header = true;
      }
      const rc::IwashiState s = iwashi_.state(i);
      const char * name = iwashi_.params(i).name.c_str();
      if (!s.online) {std::printf("%2d %-12.12s offline\n", i + 1, name); continue;}
      std::printf("%2d %-12.12s %-5s %-9s %-11s %9.1f %10.1f %8.0f %4.1f%s\n", i + 1, name,
        !s.motor_type_known ? "--" : s.brushed ? "BDC" : "BLDC",
        s.trajectory ? "TRAJ" : s.mode < 8 ? modes[s.mode] : "?",
        s.fault ? iw_fault_name(s.fault) : "", s.position_deg, s.speed_rpm, s.current_a * 1e3,
        s.voltage_v, !s.configured ? "  (settings differ)" : !s.homed ? "  (not homed)" : "");
    }
  }

  // ==========================================================================
  std::string port_name_;
  int64_t command_timeout_ms_ = 500;
  int64_t stream_period_ms_ = 20;
  bool status_display_ = true;
  std::array<MotorParams, kN> motors_;
  std::array<rclcpp::Time, kN> config_sent_;

  int fd_ = -1;
  rc::FrameDecoder decoder_;
  bool connected_ = false;
  bool ever_connected_ = false;   // state_ holds the last state of an earlier connection
  rclcpp::Time last_rx_;
  rbm_state_hdr_t state_{};
  std::array<rbm_joint_state_t, kN> joints_{};
  uint16_t present_ = 0;
  std::array<Stream, kN> streams_;
  IwashiAxes iwashi_;
  std::array<HomingRun, kN> homing_;
  std::array<bool, kN> homed_{};
  std::array<double, kN> homed_offset_{};     // rad, offset that puts the zero where homing found it
  std::array<bool, kN> auto_tried_{};
  bool ems_ = false;
  std::list<TrajGoal> goals_;
  uint16_t traj_id_ = 0;
  std::deque<std::pair<rclcpp::Time, std::string>> nacks_;   // recent rejections (display)
  int reopen_count_ = 0, hello_count_ = 0, idle_publish_ = 0;
  int64_t stream_ms_ = 0;

  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_check_;
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr param_apply_;
  rclcpp::Publisher<ActuatorState>::SharedPtr pub_state_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_joint_;
  rclcpp::Publisher<CanFrame>::SharedPtr pub_can_rx_;
  rclcpp::Subscription<ActuatorCommand>::SharedPtr sub_cmd_;
  rclcpp::Subscription<CanFrame>::SharedPtr sub_can_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_emg_;
  rclcpp_action::Server<FollowJT>::SharedPtr action_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_home_, srv_save_;
  rclcpp::TimerBase::SharedPtr read_timer_, loop_timer_, display_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  {
    auto node = std::make_shared<ActuatorController>();
    rclcpp::spin(node);
  }
  rclcpp::shutdown();
  return 0;
}
