#include "usv_control/thruster_controller.hpp"
#include <algorithm>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

namespace usv_control {

ThrusterController::ThrusterController(const ThrusterConfig &config)
    : config_(config), last_time_(rclcpp::Clock().now()) {
  speed_gains_.kp = 200.0;
  speed_gains_.ki = 10.0;
  speed_gains_.kd = 50.0;

  heading_gains_.kp = 50.0;
  heading_gains_.ki = 5.0;
  heading_gains_.kd = 20.0;
}

void ThrusterController::setDesiredTwist(
    const geometry_msgs::msg::Twist &twist) {
  desired_twist_ = twist;
}

void ThrusterController::setCurrentOdometry(
    const nav_msgs::msg::Odometry &odom) {
  current_odom_ = odom;
}

void ThrusterController::setEmergencyStop(bool stop) { emergency_stop_ = stop; }

double ThrusterController::normalizeAngle(double angle) {
  while (angle > M_PI)
    angle -= 2.0 * M_PI;
  while (angle < -M_PI)
    angle += 2.0 * M_PI;
  return angle;
}

double ThrusterController::computeSpeedControl(double desired_speed,
                                               double current_speed,
                                               double dt) {
  double error = desired_speed - current_speed;

  speed_integral_ += error * dt;
  speed_integral_ = std::clamp(speed_integral_, -speed_gains_.integral_limit,
                               speed_gains_.integral_limit);

  double derivative = (error - last_speed_error_) / dt;
  last_speed_error_ = error;

  double output = speed_gains_.kp * error + speed_gains_.ki * speed_integral_ +
                  speed_gains_.kd * derivative;

  return std::clamp(output, -config_.max_thrust, config_.max_thrust);
}

double ThrusterController::computeAngularRateControl(double desired_rate,
                                                     double current_rate,
                                                     double dt) {
  double error = desired_rate - current_rate;

  heading_integral_ += error * dt;
  heading_integral_ =
      std::clamp(heading_integral_, -heading_gains_.integral_limit,
                 heading_gains_.integral_limit);

  double derivative = (error - last_heading_error_) / dt;
  last_heading_error_ = error;

  double output = heading_gains_.kp * error +
                  heading_gains_.ki * heading_integral_ +
                  heading_gains_.kd * derivative;

  return std::clamp(output, -config_.max_thrust * config_.thruster_y,
                    config_.max_thrust * config_.thruster_y);
}

std::vector<double> ThrusterController::computeThrustCommands() {
  std::vector<double> thrusts(config_.num_thrusters, 0.0);

  if (emergency_stop_) {
    return thrusts;
  }

  rclcpp::Time now = rclcpp::Clock().now();
  double dt = first_update_ ? 0.01 : (now - last_time_).seconds();
  last_time_ = now;
  first_update_ = false;

  double current_speed = std::sqrt(
      current_odom_.twist.twist.linear.x * current_odom_.twist.twist.linear.x +
      current_odom_.twist.twist.linear.y * current_odom_.twist.twist.linear.y);

  tf2::Quaternion q(current_odom_.pose.pose.orientation.x,
                    current_odom_.pose.pose.orientation.y,
                    current_odom_.pose.pose.orientation.z,
                    current_odom_.pose.pose.orientation.w);
  tf2::Matrix3x3 m(q);
  double roll, pitch, yaw;
  m.getRPY(roll, pitch, yaw);

  double desired_speed =
      std::sqrt(desired_twist_.linear.x * desired_twist_.linear.x +
                desired_twist_.linear.y * desired_twist_.linear.y);

  double speed_thrust = computeSpeedControl(desired_speed, current_speed, dt);
  double heading_thrust = computeAngularRateControl(
      desired_twist_.angular.z, current_odom_.twist.twist.angular.z, dt);

  double left_thrust = speed_thrust + heading_thrust;
  double right_thrust = speed_thrust - heading_thrust;

  thrusts[0] = std::clamp(left_thrust, -config_.max_thrust, config_.max_thrust);
  thrusts[1] =
      std::clamp(right_thrust, -config_.max_thrust, config_.max_thrust);

  return thrusts;
}

geometry_msgs::msg::WrenchStamped ThrusterController::getWrenchCommand() {
  auto thrusts = computeThrustCommands();

  geometry_msgs::msg::WrenchStamped wrench;
  wrench.header.stamp = rclcpp::Clock().now();
  wrench.header.frame_id = "base_link";

  double total_force = 0.0;
  double total_torque = 0.0;

  total_force = thrusts[0] + thrusts[1];
  total_torque = config_.thruster_y * (thrusts[0] - thrusts[1]);

  wrench.wrench.force.x = total_force;
  wrench.wrench.torque.z = total_torque;

  return wrench;
}

} // namespace usv_control
