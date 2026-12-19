#pragma once
#include <rclcpp/rclcpp.hpp>
#include <array>
#include <memory>
#include <string>

namespace px4_hold_test {
// Optical z/x/y correspond to forward/right/down for the forward-facing camera.
// The experiment locks yaw when entering TRACK; small roll/pitch is assumed.
class VisualServo {
 public:
  explicit VisualServo(rclcpp::Node &node, const std::string &directory);
  ~VisualServo();
  bool fresh() const;
  double age() const;
  double grace() const;
  void reset();
  std::array<double,3> velocity(double yaw, const std::array<double,3> &current,
    const std::array<double,3> &origin, double radius, double height);
  void telemetry(const std::string &state, bool enabled,
    const std::array<double,3> &current, const std::array<double,3> &target);
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}
