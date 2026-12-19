#include "px4_hold_test/controller.hpp"
#include "px4_hold_test/visual_servo.hpp"

#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace px4_hold_test {
using namespace px4_msgs::msg;
using Clock = std::chrono::steady_clock;
using Point = std::array<double, 3>;
constexpr double pi = 3.14159265358979323846;
volatile std::sig_atomic_t interrupted = 0;
void on_signal(int) { interrupted = 1; }

double seconds(Clock::time_point since) {
  return std::chrono::duration<double>(Clock::now() - since).count();
}
double distance(const Point &a, const Point &b) {
  return std::hypot(std::hypot(a[0] - b[0], a[1] - b[1]), a[2] - b[2]);
}
Point position(const VehicleLocalPosition &m) { return {m.x, m.y, m.z}; }
bool finite(const Point &p) {
  return std::all_of(p.begin(), p.end(), [](double v) { return std::isfinite(v); });
}

enum class Stage { Waiting, Ready, Prestream, Mode, Arm, Tracking, Hold, Follow, Lost, Landing, Done, Aborted };
const char *name(Stage s) {
  switch (s) {
    case Stage::Waiting: return "waiting";
    case Stage::Ready: return "ready";
    case Stage::Prestream: return "prestream";
    case Stage::Mode: return "request_offboard";
    case Stage::Arm: return "request_arm";
    case Stage::Tracking: return "tracking";
    case Stage::Hold: return "HOLD";
    case Stage::Follow: return "TRACK";
    case Stage::Lost: return "TRACK_LOST_GRACE";
    case Stage::Landing: return "landing";
    case Stage::Done: return "complete";
    case Stage::Aborted: return "aborted";
  }
  return "unknown";
}

// Keep terminal input in the executor thread so callbacks and keys share state.
class Terminal {
 public:
  Terminal() {
    saved_ = isatty(STDIN_FILENO) && tcgetattr(STDIN_FILENO, &original_) == 0;
    if (saved_) {
      auto raw = original_;
      raw.c_lflag &= ~(ICANON | ECHO);
      tcsetattr(STDIN_FILENO, TCSANOW, &raw);
    }
  }
  ~Terminal() { if (saved_) tcsetattr(STDIN_FILENO, TCSANOW, &original_); }
  std::optional<char> key() {
    if (eof_) return {};
    pollfd fd{STDIN_FILENO, POLLIN, 0};
    if (poll(&fd, 1, 0) <= 0) return {};
    char c;
    if (read(STDIN_FILENO, &c, 1) == 1) return c;
    eof_ = true;
    return 'q';
  }
 private:
  termios original_{};
  bool saved_ = false;
  bool eof_ = false;
};

class Controller : public rclcpp::Node {
 public:
  explicit Controller(int default_vertices) : Node("px4_experiment") {
    follow_mode_ = default_vertices == -1;
    if (follow_mode_) default_vertices = 0;
    enabled_ = declare_parameter("enable_commands", false);
    vertices_ = declare_parameter("vertices", default_vertices);
    height_ = positive("target_height_m", default_vertices ? 0.4 : 0.5);
    side_ = positive("leg_length_m", 0.4);
    tolerance_ = positive("arrival_tolerance_m", 0.10);
    age_ = positive("max_position_age_sec", 0.30);
    stable_radius_ = positive("stable_radius_m", 0.05);
    hold_seconds_ = positive("hold_duration_sec", 15.0);
    phase_timeout_ = positive("phase_timeout_sec", 60.0);
    max_radius_ = positive("max_horizontal_radius_m", 2.0);
    max_height_ = positive("max_relative_height_m", 1.5);
    stable_required_ = declare_parameter("required_stable_samples", 40);
    prestream_required_ = declare_parameter("required_prearm_setpoints", 20);
    hold_cycles_ = declare_parameter("phase_hold_cycles", 10);
    target_system_ = declare_parameter("target_system", 1);
    if ((vertices_ != 0 && vertices_ != 3 && vertices_ != 4 && vertices_ != 5) ||
        stable_required_ < 2 || prestream_required_ < 20 || hold_cycles_ < 1 ||
        target_system_ < 1 || target_system_ > 255 || height_ > max_height_) {
      throw std::invalid_argument("Invalid polygon, sample count, system ID or height limit");
    }
    auto qos = rclcpp::SensorDataQoS();
    auto topic = declare_parameter("local_position_topic", std::string("/fmu/out/vehicle_local_position_v1"));
    local_sub_ = create_subscription<VehicleLocalPosition>(topic, qos,
      [this](VehicleLocalPosition::SharedPtr m) { on_position(*m); });
    status_sub_ = create_subscription<VehicleStatus>("/fmu/out/vehicle_status_v1", qos,
      [this](VehicleStatus::SharedPtr m) { status_ = *m; status_rx_ = Clock::now(); });
    land_sub_ = create_subscription<VehicleLandDetected>("/fmu/out/vehicle_land_detected", qos,
      [this](VehicleLandDetected::SharedPtr m) { land_ = *m; land_rx_ = Clock::now(); });
    ack_sub_ = create_subscription<VehicleCommandAck>("/fmu/out/vehicle_command_ack", qos,
      [this](VehicleCommandAck::SharedPtr m) { on_ack(*m); });
    if (enabled_) {
      mode_pub_ = create_publisher<OffboardControlMode>("/fmu/in/offboard_control_mode", 10);
      target_pub_ = create_publisher<TrajectorySetpoint>("/fmu/in/trajectory_setpoint", 10);
      command_pub_ = create_publisher<VehicleCommand>("/fmu/in/vehicle_command", 10);
      bridge_parameters_ = std::make_shared<rclcpp::AsyncParametersClient>(this, "/vins_px4_bridge");
    }
    plan_pub_ = create_publisher<nav_msgs::msg::Path>("/px4_experiment/plan_ned",
      rclcpp::QoS(1).transient_local());
    debug_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/px4_experiment/target_ned", 10);
    auto dir = declare_parameter("log_directory", std::string("control_logs"));
    std::filesystem::create_directories(dir);
    auto file = std::filesystem::path(dir) / ("control_" + std::to_string(now().nanoseconds()) +
      "_" + std::to_string(getpid()) + ".csv");
    csv_.open(file);
    if (!csv_) throw std::runtime_error("Cannot create CSV log");
    csv_ << "time_s,stage,phase,enabled,target_x,target_y,target_z,actual_x,actual_y,actual_z,"
            "error_m,vx,vy,vz,yaw,xy_valid,z_valid,position_age_s,nav_state,arming_state\n";
    csv_ << std::setprecision(12);
    if (follow_mode_) servo_ = std::make_unique<VisualServo>(*this, dir);
    std::ofstream config(file.string() + ".params.txt");
    for (const auto &key : list_parameters({}, 1).names) {
      config << key << "=" << get_parameter(key).value_to_string() << '\n';
    }
    RCLCPP_INFO(get_logger(), "CSV %s", file.c_str());
    RCLCPP_INFO(get_logger(), "Mode=%s, vertices=%d. s=start, r=recapture",
      enabled_ ? "PX4 COMMANDS ENABLED" : "PREVIEW", vertices_);
    if (follow_mode_) RCLCPP_INFO(get_logger(), "AprilTag: s=takeoff preview/start, f=track, p=hold, q=exit (stops setpoints; does not land)");
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this] { tick(); });
  }

  bool finished() const { return stage_ == Stage::Done || stage_ == Stage::Aborted; }

  void key(char c) {
    if (c == 'q') { stop("operator stop"); return; }
    if (follow_mode_ && c == 'p' && (stage_ == Stage::Follow || stage_ == Stage::Lost)) {
      target_ = position(local_); servo_->reset(); velocity_ = {}; change(Stage::Hold); return;
    }
    if (follow_mode_ && c == 'f' && stage_ == Stage::Hold && healthy() && servo_->fresh() &&
        (!enabled_ || (armed() && offboard()))) {
      yaw_ = local_.heading; servo_->reset(); change(Stage::Follow); return;
    }
    if (c == 'r' && (stage_ == Stage::Waiting || stage_ == Stage::Ready) && disarmed()) {
      stable_count_ = 0; origin_.reset(); plan_.clear(); change(Stage::Waiting);
    }
    if (c == 's' && stage_ == Stage::Ready) {
      if (!healthy() || !disarmed() || !landed() || conflicting_publisher()) {
        RCLCPP_WARN(get_logger(), "Start rejected: need fresh valid position, disarmed/landed state and exclusive setpoints");
        return;
      }
      if (enabled_ && (!bridge_parameters_->service_is_ready() || !flight_bridge_confirmed_)) {
        RCLCPP_WARN(get_logger(), "Start rejected: VINS bridge must confirm send_to_px4=true, disarmed_only=false, ground_pose_continuity=false");
        return;
      }
      reset_counters_ = counters(local_);
      if (follow_mode_) yaw_ = local_.heading;
      target_ = *origin_;
      prestream_count_ = 0;
      change(Stage::Prestream);
    }
  }

  void stop(const std::string &reason) {
    if (finished() || stage_ == Stage::Landing) return;
    RCLCPP_WARN(get_logger(), "%s", reason.c_str());
    if (follow_mode_) {
      servo_->reset(); velocity_ = {}; change(Stage::Aborted); return;
    }
    if (enabled_ && fresh_status() && armed() && offboard()) {
      change(Stage::Landing);
      landed_since_.reset();
      request(VehicleCommand::VEHICLE_CMD_NAV_LAND);
    } else {
      change(Stage::Aborted);
    }
  }

 private:
  double positive(const char *key, double value) {
    double p = declare_parameter(key, value);
    if (!std::isfinite(p) || p <= 0) throw std::invalid_argument(key);
    return p;
  }
  std::array<uint8_t, 3> counters(const VehicleLocalPosition &m) const {
    return {m.xy_reset_counter, m.z_reset_counter, m.heading_reset_counter};
  }
  bool fresh_status() const { return status_rx_ && seconds(*status_rx_) < 1.0; }
  bool disarmed() const { return fresh_status() && status_.arming_state == VehicleStatus::ARMING_STATE_DISARMED; }
  bool armed() const { return status_.arming_state == VehicleStatus::ARMING_STATE_ARMED; }
  bool offboard() const { return status_.nav_state == VehicleStatus::NAVIGATION_STATE_OFFBOARD; }
  bool landed() const { return land_rx_ && seconds(*land_rx_) < 1.0 && land_.landed; }
  double position_age() const {
    return (static_cast<double>(now().nanoseconds()) / 1000.0 - local_.timestamp_sample) / 1e6;
  }
  bool valid(const VehicleLocalPosition &m) const {
    double stamp_age = (static_cast<double>(now().nanoseconds()) / 1000.0 - m.timestamp_sample) / 1e6;
    return m.xy_valid && m.z_valid && !m.dead_reckoning && m.heading_good_for_control &&
      finite(position(m)) && std::isfinite(m.heading) && stamp_age >= -0.05 && stamp_age <= age_;
  }
  bool healthy() const {
    return local_rx_ && seconds(*local_rx_) <= age_ && valid(local_) &&
      fresh_status() && !status_.failsafe;
  }
  bool conflicting_publisher() const {
    return enabled_ && (count_publishers("/fmu/in/trajectory_setpoint") > 1 ||
                        count_publishers("/fmu/in/offboard_control_mode") > 1);
  }
  void change(Stage s) {
    stage_ = s; stage_time_ = Clock::now();
    RCLCPP_INFO(get_logger(), "stage=%s", name(s));
    if (finished()) log();
    csv_.flush();
  }
  void on_position(const VehicleLocalPosition &m) {
    // Replayed, duplicate or time-reversed samples cannot satisfy stability/arrival counts.
    if (local_rx_ && m.timestamp_sample <= local_.timestamp_sample) return;
    bool contiguous = local_rx_ && seconds(*local_rx_) <= age_ &&
      m.timestamp_sample - local_.timestamp_sample <= age_ * 1e6;
    bool reset = local_rx_ && counters(m) != counters(local_);
    local_ = m; local_rx_ = Clock::now();
    if (stage_ == Stage::Waiting || stage_ == Stage::Ready) {
      bool stationary = valid(m) && disarmed() && landed() &&
        m.v_xy_valid && m.v_z_valid && finite({m.vx, m.vy, m.vz}) &&
        std::hypot(std::hypot(m.vx, m.vy), m.vz) < 0.2;
      if (!stationary || !contiguous || reset || !stable_count_ ||
          distance(position(m), stable_anchor_) > stable_radius_ ||
          std::abs(std::remainder(m.heading - stable_yaw_, 2 * pi)) > 0.1) {
        stable_count_ = 0; origin_.reset();
        if (stage_ == Stage::Ready) change(Stage::Waiting);
        stable_anchor_ = position(m); stable_yaw_ = m.heading;
      }
      if (!stationary) return;
      if (++stable_count_ >= stable_required_ && !origin_) capture();
    }
  }
  void capture() {
    origin_ = position(local_); yaw_ = local_.heading;
    plan_.clear();
    Point p = *origin_; p[2] -= height_; plan_.push_back(p);
    for (int i = 0; i < vertices_; ++i) {
      // Positive NED yaw turns right. A left turn decreases heading.
      double heading = yaw_ - i * 2 * pi / vertices_;
      p[0] += side_ * std::cos(heading); p[1] += side_ * std::sin(heading);
      plan_.push_back(p);
    }
    if (vertices_) plan_.back() = plan_.front();
    for (const auto &point : plan_) {
      if (std::hypot(point[0] - (*origin_)[0], point[1] - (*origin_)[1]) > max_radius_) {
        throw std::runtime_error("Polygon exceeds horizontal limit");
      }
    }
    nav_msgs::msg::Path msg; msg.header.frame_id = "px4_local_ned"; msg.header.stamp = now();
    for (const auto &point : plan_) {
      auto pose = pose_for(point); msg.poses.push_back(pose);
      RCLCPP_INFO(get_logger(), "NED target %.3f %.3f %.3f", point[0], point[1], point[2]);
    }
    plan_pub_->publish(msg); target_ = *origin_;
    change(Stage::Ready);
  }
  geometry_msgs::msg::PoseStamped pose_for(const Point &p) const {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = now(); pose.header.frame_id = "px4_local_ned";
    pose.pose.position.x = p[0]; pose.pose.position.y = p[1]; pose.pose.position.z = p[2];
    pose.pose.orientation.z = std::sin(yaw_ / 2); pose.pose.orientation.w = std::cos(yaw_ / 2);
    return pose;
  }
  void request(uint32_t command, float p1 = 0, float p2 = 0) {
    if (!enabled_) return;
    VehicleCommand m{}; m.timestamp = now().nanoseconds() / 1000;
    m.command = command; m.param1 = p1; m.param2 = p2;
    m.target_system = target_system_; m.target_component = 1;
    m.source_system = 245; m.source_component = 191; m.from_external = true;
    command_pub_->publish(m); pending_command_ = command;
    RCLCPP_INFO(get_logger(), "command=%u param1=%.1f param2=%.1f", command, p1, p2);
  }
  void on_ack(const VehicleCommandAck &ack) {
    if (!enabled_ || !pending_command_ || ack.command != *pending_command_ ||
        ack.target_system != 245 || ack.target_component != 191) return;
    RCLCPP_INFO(get_logger(), "command=%u result=%u", ack.command, ack.result);
    if (ack.result != VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED &&
        ack.result != VehicleCommandAck::VEHICLE_CMD_RESULT_IN_PROGRESS) {
      pending_command_.reset();
      if (stage_ == Stage::Landing) change(Stage::Aborted);
      else stop("PX4 rejected command");
    }
  }
  void publish_setpoint() {
    debug_pub_->publish(pose_for(target_));
    if (!enabled_) return;
    const bool velocity_mode = follow_mode_ && (stage_ == Stage::Follow || stage_ == Stage::Lost);
    OffboardControlMode mode{}; mode.timestamp = now().nanoseconds() / 1000;
    mode.position = !velocity_mode; mode.velocity = velocity_mode;
    mode_pub_->publish(mode);
    TrajectorySetpoint setpoint{}; setpoint.timestamp = mode.timestamp;
    for (size_t i = 0; i < 3; ++i) setpoint.position[i] = target_[i];
    float nan = std::numeric_limits<float>::quiet_NaN();
    setpoint.velocity.fill(nan);
    if (velocity_mode) {
      setpoint.position.fill(nan);
      for (size_t i = 0; i < 3; ++i) setpoint.velocity[i] = velocity_[i];
    }
    setpoint.acceleration.fill(nan); setpoint.jerk.fill(nan);
    setpoint.yaw = yaw_; setpoint.yawspeed = nan;
    target_pub_->publish(setpoint);
  }
  void log() {
    if (servo_) servo_->telemetry(name(stage_), enabled_, position(local_), target_);
    csv_ << now().seconds() << ',' << name(stage_) << ',' << phase_ << ',' << enabled_;
    for (double x : target_) csv_ << ',' << x;
    for (double x : position(local_)) csv_ << ',' << x;
    csv_ << ',' << distance(target_, position(local_)) << ',' << local_.vx << ',' << local_.vy
         << ',' << local_.vz << ',' << local_.heading << ',' << local_.xy_valid << ',' << local_.z_valid
         << ',' << position_age() << ',' << unsigned(status_.nav_state) << ',' << unsigned(status_.arming_state) << '\n';
    if (++log_ticks_ % 20 == 0) csv_.flush();
  }
  void tick() {
    log();
    if (finished()) return;
    if (stage_ == Stage::Waiting || stage_ == Stage::Ready) {
      if (enabled_ && bridge_parameters_->service_is_ready() && !bridge_query_pending_ &&
          seconds(last_bridge_query_) > 0.5) {
        bridge_query_pending_ = true; last_bridge_query_ = Clock::now();
        bridge_parameters_->get_parameters({"send_to_px4", "disarmed_only", "ground_pose_continuity"},
          [this](std::shared_future<std::vector<rclcpp::Parameter>> future) {
            bridge_query_pending_ = false;
            auto values = future.get();
            flight_bridge_confirmed_ = values.size() == 3 &&
              std::all_of(values.begin(), values.end(), [](const auto &p) {
                return p.get_type() == rclcpp::ParameterType::PARAMETER_BOOL;
              }) && values[0].as_bool() && !values[1].as_bool() && !values[2].as_bool();
          });
      }
      if (!healthy() && stage_ == Stage::Ready) {
        stable_count_ = 0; origin_.reset(); change(Stage::Waiting);
      }
      return;
    }
    if (stage_ == Stage::Landing) {
      // NAV_LAND owns descent. Stop Offboard heartbeats and never re-arm after takeover.
      if (disarmed()) { change(Stage::Done); return; }
      if (!fresh_status() || (status_.nav_state != VehicleStatus::NAVIGATION_STATE_AUTO_LAND &&
          seconds(stage_time_) > 5.0)) { change(Stage::Aborted); return; }
      if (landed() && land_rx_ && *land_rx_ > stage_time_ &&
          status_.nav_state == VehicleStatus::NAVIGATION_STATE_AUTO_LAND) {
        if (!landed_since_) landed_since_ = Clock::now();
        if (seconds(*landed_since_) > 1.0 && !disarm_sent_) {
          request(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0); disarm_sent_ = true;
        }
      } else landed_since_.reset();
      if (seconds(stage_time_) > phase_timeout_) change(Stage::Aborted);
      return;
    }
    if (!healthy() || counters(local_) != reset_counters_ || conflicting_publisher()) {
      stop("Position/status lost, estimator reset or conflicting setpoint publisher"); return;
    }
    if (std::hypot(local_.x - (*origin_)[0], local_.y - (*origin_)[1]) > max_radius_ ||
        (*origin_)[2] - local_.z > max_height_ || local_.z - (*origin_)[2] > 0.3) {
      stop("Position outside experiment bounds"); return;
    }
    if (stage_ == Stage::Prestream) {
      if (!disarmed() || !landed()) { stop("Pre-arm ground state changed"); return; }
      publish_setpoint();
      if (++prestream_count_ >= prestream_required_ && seconds(stage_time_) >= 1.1) {
        if (enabled_) { change(Stage::Mode); request(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 6); }
        else { phase_ = 0; target_ = plan_[0]; change(Stage::Tracking); }
      }
      return;
    }
    if (stage_ == Stage::Mode) {
      if (!disarmed()) { stop("Unexpected arming while waiting for Offboard"); return; }
      if (offboard()) { change(Stage::Arm); request(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1); }
    } else if (stage_ == Stage::Arm) {
      if (!offboard()) { stop("Offboard request interrupted"); return; }
      if (armed()) { phase_ = 0; arrival_count_ = 0; target_ = plan_[0]; change(Stage::Tracking); }
    } else if (follow_mode_ && (stage_ == Stage::Hold || stage_ == Stage::Follow || stage_ == Stage::Lost)) {
      if (enabled_ && (!armed() || !offboard())) { change(Stage::Aborted); return; }
      if (stage_ == Stage::Follow && !servo_->fresh()) {
        servo_->reset(); velocity_ = {}; target_ = position(local_); change(Stage::Lost);
      }
      if (stage_ == Stage::Lost) {
        if (seconds(stage_time_) >= servo_->grace()) {
          target_ = position(local_); servo_->reset(); velocity_ = {}; change(Stage::Hold);
        } else if (servo_->fresh()) { servo_->reset(); change(Stage::Follow); }
      }
      if (stage_ == Stage::Follow) {
        target_ = position(local_);
        velocity_ = servo_->velocity(yaw_, position(local_), *origin_, max_radius_, max_height_);
      }
      publish_setpoint(); return;
    } else if (stage_ == Stage::Tracking) {
      if (enabled_ && (!armed() || !offboard())) { change(Stage::Aborted); return; }
      if (local_.timestamp_sample != arrival_stamp_) {
        arrival_stamp_ = local_.timestamp_sample;
        arrival_count_ = distance(position(local_), target_) <= tolerance_ ? arrival_count_ + 1 : 0;
      }
      if (arrival_count_ >= hold_cycles_ && follow_mode_) {
        target_ = plan_[0]; change(Stage::Hold); publish_setpoint(); return;
      }
      if (arrival_count_ >= hold_cycles_) {
        if (!arrival_since_) arrival_since_ = Clock::now();
        if (vertices_ || seconds(*arrival_since_) >= hold_seconds_) {
          if (++phase_ < plan_.size()) {
            target_ = plan_[phase_]; arrival_count_ = 0; arrival_since_.reset(); stage_time_ = Clock::now();
            RCLCPP_INFO(get_logger(), "phase=%zu NED %.3f %.3f %.3f", phase_, target_[0], target_[1], target_[2]);
          } else { stop("Trajectory finished"); if (!enabled_) change(Stage::Done); return; }
        }
      } else arrival_since_.reset();
    }
    double timeout = (stage_ == Stage::Mode || stage_ == Stage::Arm) ? 5.0 : phase_timeout_;
    if (seconds(stage_time_) > timeout) { stop("Phase timeout"); return; }
    publish_setpoint();
  }

  bool enabled_, follow_mode_ = false, disarm_sent_ = false;
  std::unique_ptr<VisualServo> servo_;
  Point velocity_{};
  bool flight_bridge_confirmed_ = false, bridge_query_pending_ = false;
  Clock::time_point last_bridge_query_ = Clock::now();
  uint64_t arrival_stamp_ = 0;
  int vertices_, stable_required_, prestream_required_, hold_cycles_, target_system_;
  int stable_count_ = 0, prestream_count_ = 0, arrival_count_ = 0, log_ticks_ = 0;
  double height_, side_, tolerance_, age_, stable_radius_, hold_seconds_, phase_timeout_, max_radius_, max_height_;
  double stable_yaw_ = 0, yaw_ = 0;
  Stage stage_ = Stage::Waiting;
  Clock::time_point stage_time_ = Clock::now();
  std::optional<Clock::time_point> local_rx_, status_rx_, land_rx_, arrival_since_, landed_since_;
  std::optional<Point> origin_;
  Point stable_anchor_{}, target_{};
  std::vector<Point> plan_;
  size_t phase_ = 0;
  std::array<uint8_t, 3> reset_counters_{};
  std::optional<uint32_t> pending_command_;
  VehicleLocalPosition local_{};
  VehicleStatus status_{};
  VehicleLandDetected land_{};
  std::ofstream csv_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Subscription<VehicleLocalPosition>::SharedPtr local_sub_;
  rclcpp::Subscription<VehicleStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<VehicleLandDetected>::SharedPtr land_sub_;
  rclcpp::Subscription<VehicleCommandAck>::SharedPtr ack_sub_;
  rclcpp::Publisher<OffboardControlMode>::SharedPtr mode_pub_;
  rclcpp::Publisher<TrajectorySetpoint>::SharedPtr target_pub_;
  rclcpp::Publisher<VehicleCommand>::SharedPtr command_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr plan_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr debug_pub_;
  std::shared_ptr<rclcpp::AsyncParametersClient> bridge_parameters_;
};

int run(int argc, char **argv, int default_vertices) {
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, on_signal); std::signal(SIGTERM, on_signal);
  Terminal terminal;
  int result = 0;
  try {
    auto node = std::make_shared<Controller>(default_vertices);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while (rclcpp::ok() && !node->finished()) {
      executor.spin_some();
      if (auto key = terminal.key()) node->key(*key);
      if (interrupted) { interrupted = 0; node->stop("Process stop requested"); }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  } catch (const std::exception &e) {
    std::cerr << "Control error: " << e.what() << std::endl; result = 1;
  }
  rclcpp::shutdown();
  return result;
}
}  // namespace px4_hold_test
