#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <thread>
#include <termios.h>
#include <unistd.h>

#include "px4_msgs/msg/offboard_control_mode.hpp"
#include "px4_msgs/msg/trajectory_setpoint.hpp"
#include "px4_msgs/msg/vehicle_command.hpp"
#include "px4_msgs/msg/vehicle_local_position.hpp"
#include "px4_msgs/msg/vehicle_status.hpp"
#include "px4_msgs/msg/vehicle_land_detected.hpp"
#include <stdexcept>
#include "rclcpp/rclcpp.hpp"

using std::placeholders::_1;
using namespace std::chrono_literals;

class RelativeTakeoffTargetDryRun : public rclcpp::Node
{
public:
  RelativeTakeoffTargetDryRun()
  : Node("relative_takeoff_target_dry_run")
  {
    target_height_m_ = std::max(0.0, declare_parameter<double>("target_height_m", 0.6));
    max_position_age_sec_ = std::max(0.05, declare_parameter<double>("max_position_age_sec", 0.30));
    required_stable_samples_ = static_cast<int>(std::max<int64_t>(5, declare_parameter<int64_t>("required_stable_samples", 40)));
    max_initial_spread_m_ = std::max(0.01, declare_parameter<double>("max_initial_spread_m", 0.10));
    reset_jump_threshold_m_ = std::max(0.10, declare_parameter<double>("reset_jump_threshold_m", 1.0));
    required_prearm_setpoints_ = std::max<int>(20, declare_parameter<int>("required_prearm_setpoints", 20));

    if (!std::isfinite(get_parameter("target_height_m").as_double()) ||
      !std::isfinite(get_parameter("max_position_age_sec").as_double()) ||
      !std::isfinite(get_parameter("max_initial_spread_m").as_double()) ||
      !std::isfinite(get_parameter("reset_jump_threshold_m").as_double()))
    {
      throw std::invalid_argument("悬停参数必须为有限数值");
    }

    rclcpp::QoS px4_qos(rclcpp::KeepLast(10));
    px4_qos.best_effort();
    px4_qos.durability_volatile();

    local_position_sub_ = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
      "/fmu/out/vehicle_local_position_v1", px4_qos,
      std::bind(&RelativeTakeoffTargetDryRun::localPositionCallback, this, _1));
    status_sub_ = create_subscription<px4_msgs::msg::VehicleStatus>(
      "/fmu/out/vehicle_status_v1", px4_qos,
      [this](px4_msgs::msg::VehicleStatus::SharedPtr msg) {
        if (status_received_ && msg->timestamp <= status_.timestamp) return;
        status_ = *msg;
        status_received_ = true;
        last_status_receive_ = SteadyClock::now();
      });
    land_sub_ = create_subscription<px4_msgs::msg::VehicleLandDetected>(
      "/fmu/out/vehicle_land_detected", px4_qos,
      [this](px4_msgs::msg::VehicleLandDetected::SharedPtr msg) {
        if (msg->timestamp <= last_land_timestamp_) return;
        last_land_timestamp_ = msg->timestamp;
        landed_ = msg->landed;
        land_received_ = true;
        last_land_receive_ = SteadyClock::now();
      });
    offboard_mode_pub_ = create_publisher<px4_msgs::msg::OffboardControlMode>(
      "/fmu/in/offboard_control_mode", px4_qos);
    trajectory_setpoint_pub_ = create_publisher<px4_msgs::msg::TrajectorySetpoint>(
      "/fmu/in/trajectory_setpoint", px4_qos);
    vehicle_command_pub_ = create_publisher<px4_msgs::msg::VehicleCommand>(
      "/fmu/in/vehicle_command", px4_qos);

    initKeyboard();
    keyboard_thread_ = std::thread(&RelativeTakeoffTargetDryRun::keyboardLoop, this);
    timer_ = create_wall_timer(50ms, std::bind(&RelativeTakeoffTargetDryRun::timerCallback, this));

    RCLCPP_WARN(get_logger(), "悬停控制：按 s 后预发送，等待 Offboard 确认后请求 ARM；q 退出且不代替降落。");
    RCLCPP_INFO(get_logger(), "稳定采集启动位置后，目标为当前位置正上方 %.2f m。", target_height_m_);
    RCLCPP_INFO(get_logger(), "按 s 确认目标并自动发送 ARM；按 r 重新采集；按 q 退出。");
  }

  ~RelativeTakeoffTargetDryRun() override
  {
    exit_requested_ = true;
    if (keyboard_thread_.joinable()) {
      keyboard_thread_.join();
    }
    if (keyboard_available_) {
      tcsetattr(STDIN_FILENO, TCSANOW, &original_termios_);
    }
  }

private:
  void initKeyboard()
  {
    if (tcgetattr(STDIN_FILENO, &original_termios_) != 0) {
      keyboard_available_ = false;
      return;
    }
    termios t = original_termios_;
    t.c_lflag &= ~(ICANON | ECHO);
    t.c_cc[VMIN] = 0;
    t.c_cc[VTIME] = 0;
    if (tcsetattr(STDIN_FILENO, TCSANOW, &t) != 0) {
      keyboard_available_ = false;
    }
  }

  void keyboardLoop()
  {
    while (!exit_requested_) {
      if (keyboard_available_) {
        char c = 0;
        if (read(STDIN_FILENO, &c, 1) > 0) {
          if (c == 's' || c == 'S') confirm_requested_ = true;
          if (c == 'r' || c == 'R') recapture_requested_ = true;
          if (c == 'q' || c == 'Q') exit_requested_ = true;
        }
      }
      std::this_thread::sleep_for(20ms);
    }
  }

  using SteadyClock = std::chrono::steady_clock;
  enum class ControlPhase { Standby, Prestream, WaitOffboard, WaitArm, Holding, Aborted };

  static double elapsed(SteadyClock::time_point since)
  {
    return std::chrono::duration<double>(SteadyClock::now() - since).count();
  }

  bool positionFresh() const
  {
    const double sample_age = now().seconds() - last_sample_timestamp_ / 1e6;
    return position_received_ && position_valid_ && elapsed(last_position_receive_) <= max_position_age_sec_ &&
      sample_age >= -0.05 && sample_age <= max_position_age_sec_;
  }

  bool statusFresh() const
  {
    const double age = now().seconds() - status_.timestamp / 1e6;
    return status_received_ && elapsed(last_status_receive_) <= 1.0 &&
      age >= -0.05 && age <= 1.0 && !status_.failsafe;
  }

  bool disarmed() const
  {
    return statusFresh() && status_.arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
  }

  bool offboard() const
  {
    return status_.nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
  }

  bool landed() const
  {
    // The measured PX4 landing topic is 1 Hz. Allow one delayed update.
    const double age = now().seconds() - last_land_timestamp_ / 1e6;
    return land_received_ && elapsed(last_land_receive_) <= 2.0 &&
      age >= -0.05 && age <= 2.0 && landed_;
  }

  bool controlling() const
  {
    return phase_ != ControlPhase::Standby && phase_ != ControlPhase::Aborted;
  }

  void abortControl(const char *reason)
  {
    if (phase_ == ControlPhase::Aborted) return;
    phase_ = ControlPhase::Aborted;
    confirmed_ = false;
    arm_after_confirm_ = false;
    RCLCPP_ERROR(get_logger(), "%s；停止设定值，需接管并在落地上锁后按 r。", reason);
  }

  void clearSamples()
  {
    stable_count_ = 0;
    sum_x_ = sum_y_ = sum_z_ = 0.0;
    min_x_ = min_y_ = min_z_ = 0.0;
    max_x_ = max_y_ = max_z_ = 0.0;
    target_initialized_ = false;
  }

  static float nanValue()
  {
    return std::numeric_limits<float>::quiet_NaN();
  }

  uint64_t timestampUs() const
  {
    return static_cast<uint64_t>(now().nanoseconds() / 1000LL);
  }

  void sendVehicleCommand(uint16_t command, float param1 = 0.0f, float param2 = 0.0f)
  {
    auto cmd = px4_msgs::msg::VehicleCommand{};
    cmd.timestamp = timestampUs();
    cmd.command = command;
    cmd.param1 = param1;
    cmd.param2 = param2;
    cmd.target_system = 1;
    cmd.target_component = 1;
    cmd.source_system = 245;
    cmd.source_component = 191;
    cmd.from_external = true;
    vehicle_command_pub_->publish(cmd);
  }

  void requestOffboardMode()
  {
    sendVehicleCommand(176, 1.0f, 6.0f);
    offboard_requested_ = true;
    RCLCPP_INFO(get_logger(), "已发送 Offboard 模式切换请求");
  }

  void requestArm()
  {
    sendVehicleCommand(
      px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM,
      1.0f);
  }

  void publishControlSetpoint()
  {
    px4_msgs::msg::OffboardControlMode mode{};
    mode.timestamp = timestampUs();
    mode.position = true;
    mode.velocity = false;
    mode.acceleration = false;
    mode.attitude = false;
    mode.body_rate = false;
    offboard_mode_pub_->publish(mode);

    px4_msgs::msg::TrajectorySetpoint setpoint{};
    setpoint.timestamp = timestampUs();
    setpoint.position = {
      static_cast<float>(target_x_),
      static_cast<float>(target_y_),
      static_cast<float>(phase_ == ControlPhase::Holding ? target_z_ : initial_z_)
    };
    setpoint.velocity = {nanValue(), nanValue(), nanValue()};
    setpoint.acceleration = {nanValue(), nanValue(), nanValue()};
    setpoint.yaw = std::isfinite(hold_yaw_) ? hold_yaw_ : nanValue();
    setpoint.yawspeed = nanValue();
    trajectory_setpoint_pub_->publish(setpoint);
  }

  void resetCapture()
  {
    clearSamples();
    confirmed_ = false;
    consecutive_good_setpoints_ = 0;
    offboard_requested_ = false;
    arm_after_confirm_ = false;
    have_previous_ = false;
    phase_ = ControlPhase::Standby;
  }

  void localPositionCallback(const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg)
  {
    // A duplicate/replayed sample cannot refresh receipt time or startup counts.
    if (msg->timestamp_sample <= last_sample_timestamp_) return;
    const double sample_age = now().seconds() - msg->timestamp_sample / 1e6;
    if (sample_age < -0.05 || sample_age > max_position_age_sec_) return;
    const bool gap = position_received_ && elapsed(last_position_receive_) > max_position_age_sec_;
    last_sample_timestamp_ = msg->timestamp_sample;
    position_received_ = true;
    last_position_time_ = now();
    last_position_receive_ = SteadyClock::now();
    position_valid_ = msg->xy_valid && msg->z_valid && !msg->dead_reckoning &&
      std::isfinite(msg->heading) &&
      std::isfinite(msg->x) && std::isfinite(msg->y) && std::isfinite(msg->z);
    const bool reset = have_previous_ &&
      (msg->xy_reset_counter != xy_reset_counter_ || msg->z_reset_counter != z_reset_counter_ ||
       msg->heading_reset_counter != heading_reset_counter_);
    xy_reset_counter_ = msg->xy_reset_counter;
    z_reset_counter_ = msg->z_reset_counter;
    heading_reset_counter_ = msg->heading_reset_counter;
    if (!position_valid_ || gap || reset) {
      clearSamples();
      if (controlling()) abortControl("位置失效、断流或 EKF 坐标重置");
      if (!position_valid_ || phase_ == ControlPhase::Aborted) return;
    }

    current_x_ = msg->x;
    current_y_ = msg->y;
    current_z_ = msg->z;
    if (std::isfinite(msg->heading)) current_yaw_ = msg->heading;

    if (have_previous_) {
      const double jump = std::sqrt(
        std::pow(current_x_ - previous_x_, 2.0) +
        std::pow(current_y_ - previous_y_, 2.0) +
        std::pow(current_z_ - previous_z_, 2.0));
      if (target_initialized_ && jump > reset_jump_threshold_m_) {
        RCLCPP_ERROR(get_logger(), "检测到位置跳变 %.2f m，旧目标作废。", jump);
        clearSamples();
        if (controlling()) {
          abortControl("定位跳变，禁止重新生成上升目标");
          return;
        }
      }
    }
    previous_x_ = current_x_;
    previous_y_ = current_y_;
    previous_z_ = current_z_;
    have_previous_ = true;

    if (phase_ == ControlPhase::Aborted) return;
    if (target_initialized_) return;
    if (!disarmed() || !landed() || !msg->v_xy_valid || !msg->v_z_valid ||
      !std::isfinite(msg->vx) || !std::isfinite(msg->vy) || !std::isfinite(msg->vz) ||
      std::hypot(std::hypot(msg->vx, msg->vy), msg->vz) > 0.2)
    {
      clearSamples();
      return;
    }

    if (stable_count_ == 0) {
      initial_heading_sample_ = current_yaw_;
      min_x_ = max_x_ = current_x_;
      min_y_ = max_y_ = current_y_;
      min_z_ = max_z_ = current_z_;
    } else {
      min_x_ = std::min(min_x_, current_x_); max_x_ = std::max(max_x_, current_x_);
      min_y_ = std::min(min_y_, current_y_); max_y_ = std::max(max_y_, current_y_);
      min_z_ = std::min(min_z_, current_z_); max_z_ = std::max(max_z_, current_z_);
    }

    sum_x_ += current_x_;
    sum_y_ += current_y_;
    sum_z_ += current_z_;
    ++stable_count_;

    const double spread = std::max({max_x_ - min_x_, max_y_ - min_y_, max_z_ - min_z_});
    const double heading_change = std::abs(std::remainder(
      current_yaw_ - initial_heading_sample_, 2.0 * std::acos(-1.0)));
    if (spread > max_initial_spread_m_ || heading_change > 0.1) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
        "启动位置不稳定：窗口变化 %.3f m，重新采集。", spread);
      stable_count_ = 0;
      sum_x_ = sum_y_ = sum_z_ = 0.0;
      return;
    }

    if (stable_count_ >= required_stable_samples_) {
      initial_x_ = sum_x_ / stable_count_;
      initial_y_ = sum_y_ / stable_count_;
      initial_z_ = sum_z_ / stable_count_;
      target_x_ = initial_x_;
      target_y_ = initial_y_;
      target_z_ = initial_z_ - target_height_m_;  // NED: 上升对应 z 变小
      hold_yaw_ = current_yaw_;
      target_initialized_ = true;
      RCLCPP_WARN(get_logger(),
        "目标锁定：初始NED=(%.3f, %.3f, %.3f)，目标NED=(%.3f, %.3f, %.3f)。",
        initial_x_, initial_y_, initial_z_, target_x_, target_y_, target_z_);
    }
  }

  void timerCallback()
  {
    if (exit_requested_) {
      rclcpp::shutdown();
      return;
    }

    const bool confirm_now = confirm_requested_.exchange(false);
    if (recapture_requested_.exchange(false)) {
      if (disarmed() && landed()) {
        resetCapture();
        RCLCPP_INFO(get_logger(), "重新采集起点");
      } else {
        RCLCPP_WARN(get_logger(), "r 仅在状态新鲜、落地且上锁时可用");
      }
    }
    if (phase_ == ControlPhase::Aborted) return;
    if (!positionFresh() || !statusFresh()) {
      if (controlling()) abortControl("位置或飞控状态失效");
      else clearSamples();
      return;
    }
    const bool armed = status_.arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
    if (controlling() && (count_publishers("/fmu/in/trajectory_setpoint") > 1 ||
      count_publishers("/fmu/in/offboard_control_mode") > 1))
    {
      abortControl("检测到其他设定值发布器");
      return;
    }
    if (phase_ == ControlPhase::Standby) {
      if (!disarmed() || !landed()) { clearSamples(); return; }
      if (!target_initialized_ || !confirm_now) return;
      if (offboard()) {
        RCLCPP_WARN(get_logger(), "启动前先通过遥控器退出已有 Offboard");
        return;
      }
      confirmed_ = true;
      consecutive_good_setpoints_ = 0;
      phase_ = ControlPhase::Prestream;
      phase_start_ = SteadyClock::now();
    }
    if (phase_ == ControlPhase::Prestream) {
      if (!disarmed() || !landed()) { abortControl("预发送期间地面状态改变"); return; }
      if (++consecutive_good_setpoints_ >= required_prearm_setpoints_ && elapsed(phase_start_) >= 1.1) {
        requestOffboardMode();
        phase_ = ControlPhase::WaitOffboard;
        phase_start_ = SteadyClock::now();
        mode_request_status_receive_ = last_status_receive_;
      }
    } else if (phase_ == ControlPhase::WaitOffboard) {
      if (!disarmed()) { abortControl("等待模式期间解锁状态改变"); return; }
      if (offboard() && last_status_receive_ > mode_request_status_receive_ && status_.pre_flight_checks_pass) {
        requestArm();
        phase_ = ControlPhase::WaitArm;
        phase_start_ = SteadyClock::now();
        arm_request_status_receive_ = last_status_receive_;
      } else if (elapsed(phase_start_) > 5.0) {
        abortControl("Offboard 确认超时或飞控预飞行检查未通过"); return;
      }
    } else if (phase_ == ControlPhase::WaitArm) {
      if (!offboard()) { abortControl("解锁等待期间已退出 Offboard"); return; }
      if (armed && last_status_receive_ > arm_request_status_receive_) {
        phase_ = ControlPhase::Holding;
        RCLCPP_WARN(get_logger(), "Offboard 与解锁均已确认，开始上升并悬停");
      } else if (elapsed(phase_start_) > 5.0) {
        abortControl("等待解锁确认超时"); return;
      }
    } else if (phase_ == ControlPhase::Holding && (!armed || !offboard())) {
      abortControl("飞控已上锁或操作员切换模式"); return;
    }
    publishControlSetpoint();

    const double position_age_sec = now().seconds() - last_sample_timestamp_ / 1e6;
    const double dx = target_x_ - current_x_;
    const double dy = target_y_ - current_y_;
    const double dz = target_z_ - current_z_;

    const double error =
      std::sqrt(dx * dx + dy * dy + dz * dz);

    RCLCPP_INFO_THROTTLE(
      get_logger(),
      *get_clock(),
      1000,
      "%s | position_age=%.3f s | "
      "当前NED=(%.3f, %.3f, %.3f) | "
      "目标NED=(%.3f, %.3f, %.3f) | 误差=%.3f m",
      confirmed_ ? "已确认" : "待按s确认",
      position_age_sec,
      current_x_,
      current_y_,
      current_z_,
      target_x_,
      target_y_,
      target_z_,
      error);
  }
  ControlPhase phase_{ControlPhase::Standby};
  px4_msgs::msg::VehicleStatus status_{};
  bool status_received_{false}, land_received_{false}, landed_{false};
  uint64_t last_sample_timestamp_{0}, last_land_timestamp_{0};
  uint8_t xy_reset_counter_{0}, z_reset_counter_{0}, heading_reset_counter_{0};
  SteadyClock::time_point last_position_receive_{}, last_status_receive_{}, last_land_receive_{};
  SteadyClock::time_point phase_start_{}, mode_request_status_receive_{}, arm_request_status_receive_{};
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr land_sub_;

  double target_height_m_{2.0};
  double max_position_age_sec_{0.30};
  int required_stable_samples_{40};
  int required_prearm_setpoints_{20};
  double max_initial_spread_m_{0.10};
  double reset_jump_threshold_m_{1.0};

  bool position_received_{false};
  bool last_xy_valid_{false};
  bool last_z_valid_{false};
  bool last_dead_reckoning_{false};
  bool position_valid_{false};
  bool target_initialized_{false};
  bool confirmed_{false};
  bool keyboard_available_{true};
  bool have_previous_{false};
  bool offboard_requested_{false};
  bool arm_after_confirm_{false};

  double current_x_{0.0}, current_y_{0.0}, current_z_{0.0};
  double previous_x_{0.0}, previous_y_{0.0}, previous_z_{0.0};
  double initial_x_{0.0}, initial_y_{0.0}, initial_z_{0.0};
  double target_x_{0.0}, target_y_{0.0}, target_z_{0.0};
  float current_yaw_{0.0F}, hold_yaw_{0.0F};
  double initial_heading_sample_{0.0};

  int stable_count_{0};
  int consecutive_good_setpoints_{0};
  double sum_x_{0.0}, sum_y_{0.0}, sum_z_{0.0};
  double min_x_{0.0}, min_y_{0.0}, min_z_{0.0};
  double max_x_{0.0}, max_y_{0.0}, max_z_{0.0};

  rclcpp::Time last_position_time_{0, 0, RCL_ROS_TIME};
  std::atomic<bool> confirm_requested_{false};
  std::atomic<bool> recapture_requested_{false};
  std::atomic<bool> exit_requested_{false};

  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr local_position_sub_;
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_mode_pub_;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr trajectory_setpoint_pub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr vehicle_command_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::thread keyboard_thread_;
  termios original_termios_{};
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RelativeTakeoffTargetDryRun>());
  rclcpp::shutdown();
  return 0;
}
