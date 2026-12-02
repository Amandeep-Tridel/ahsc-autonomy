#pragma once

#include <cmath>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <vector>

namespace usv_control {

struct ThrusterConfig {
  double max_thrust = 500.0;
  double max_rpm = 3000.0;
  double thrust_coefficient = 0.1;
  double thruster_x = 1.6;
  double thruster_y = 0.4;
  int num_thrusters = 2;
};

struct PIDGains {
  double kp = 1.0;
  double ki = 0.0;
  double kd = 0.1;
  double integral_limit = 10.0;
};

class ThrusterController {
public:
  ThrusterController(const ThrusterConfig &config);

  void setDesiredTwist(const geometry_msgs::msg::Twist &twist);
  void setCurrentOdometry(const nav_msgs::msg::Odometry &odom);
  void setEmergencyStop(bool stop);

  std::vector<double> computeThrustCommands();
  geometry_msgs::msg::WrenchStamped getWrenchCommand();

  void setSpeedGains(const PIDGains &gains) { speed_gains_ = gains; }
  void setHeadingGains(const PIDGains &gains) { heading_gains_ = gains; }

private:
  double computeSpeedControl(double desired_speed, double current_speed,
                             double dt);
  double computeAngularRateControl(double desired_rate, double current_rate,
                                   double dt);
  double normalizeAngle(double angle);

  ThrusterConfig config_;
  PIDGains speed_gains_;
  PIDGains heading_gains_;

  geometry_msgs::msg::Twist desired_twist_;
  nav_msgs::msg::Odometry current_odom_;
  bool emergency_stop_ = false;

  double speed_integral_ = 0.0;
  double heading_integral_ = 0.0;
  double last_speed_error_ = 0.0;
  double last_heading_error_ = 0.0;
  rclcpp::Time last_time_;
  bool first_update_ = true;
};

} // namespace usv_control
