#include <chrono>
#include <cmath>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <limits>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <string>
#include <usv_msgs/msg/obstacle.hpp>
#include <usv_msgs/msg/obstacle_array.hpp>
#include <vector>

struct DetectedObstacle {
  double x;
  double y;
  double vx;
  double vy;
  double size;
  std::string type;
  double cpa;
  double tcpa;
  double risk;
};

class COLREGSAvoidance {
public:
  enum class Situation {
    HEAD_ON,
    CROSSING_RIGHT,
    CROSSING_LEFT,
    OVERTAKING,
    OVERTAKEN,
    SAFE
  };

  Situation analyzeSituation(const DetectedObstacle &obs, double own_heading);
  geometry_msgs::msg::Twist computeAvoidance(const DetectedObstacle &obs,
                                             Situation sit,
                                             double current_speed);

private:
  double calculateCPA(double ox, double oy, double ovx, double ovy,
                      double own_x, double own_y, double own_vx, double own_vy);
};

class ObstacleAvoidanceNode : public rclcpp::Node {
public:
  ObstacleAvoidanceNode() : Node("obstacle_avoidance") {
    declare_parameter("safety_radius", 20.0);
    declare_parameter("critical_radius", 5.0);
    declare_parameter("detection_range", 100.0);
    declare_parameter("avoidance_speed", 1.0);
    declare_parameter("update_rate", 10.0);

    safety_radius_ = get_parameter("safety_radius").as_double();
    critical_radius_ = get_parameter("critical_radius").as_double();
    detection_range_ = get_parameter("detection_range").as_double();
    avoidance_speed_ = get_parameter("avoidance_speed").as_double();

    lidar_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "/usv/sensors/lidar", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
          processLidar(msg);
        });

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/usv/navigation/odometry", rclcpp::SensorDataQoS(),
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
          current_odom_ = *msg;
        });

    obstacle_pub_ = create_publisher<usv_msgs::msg::ObstacleArray>(
        "/usv/safety/obstacles", 10);

    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
        "/usv/control/cmd_vel", 10);

    double update_rate = get_parameter("update_rate").as_double();
    current_odom_.pose.pose.orientation.w = 1.0;
    last_time_ = now();
    update_timer_ = create_wall_timer(
        std::chrono::milliseconds(static_cast<int>(1000.0 / update_rate)),
        [this]() { updateLoop(); });

    RCLCPP_INFO(get_logger(), "Obstacle avoidance initialized");
  }

private:
  void processLidar(const sensor_msgs::msg::LaserScan::SharedPtr scan) {
    obstacles_.clear();

    double qw = current_odom_.pose.pose.orientation.w;
    double qz = current_odom_.pose.pose.orientation.z;
    double current_yaw = 2.0 * std::atan2(qz, qw);

    for (size_t i = 0; i < scan->ranges.size(); ++i) {
      double range = scan->ranges[i];
      if (std::isnan(range) || range > detection_range_ ||
          range < scan->range_min) {
        continue;
      }

      double angle = scan->angle_min + i * scan->angle_increment;
      double world_angle = current_yaw + angle;

      DetectedObstacle obs;
      obs.x = current_odom_.pose.pose.position.x + range * std::cos(world_angle);
      obs.y = current_odom_.pose.pose.position.y + range * std::sin(world_angle);
      obs.vx = 0.0;
      obs.vy = 0.0;
      obs.size = 2.0;
      obs.type = "unknown";
      obs.cpa = range;
      obs.tcpa = 0.0;
      obs.risk = 1.0 / (range + 0.1);

      obstacles_.push_back(obs);
    }
  }

  void updateLoop() {
    usv_msgs::msg::ObstacleArray obstacle_msg;
    obstacle_msg.header.stamp = now();
    obstacle_msg.header.frame_id = "base_link";

    bool critical_threat = false;
    DetectedObstacle *closest_threat = nullptr;
    double min_cpa = std::numeric_limits<double>::max();

    for (const auto &obs : obstacles_) {
      usv_msgs::msg::Obstacle msg;
      msg.header = obstacle_msg.header;
      msg.x = obs.x;
      msg.y = obs.y;
      msg.cpa = obs.cpa;
      msg.tcpa = obs.tcpa;
      msg.risk_level = static_cast<float>(obs.risk);
      msg.type = obs.type;

      if (obs.cpa < safety_radius_) {
        msg.colregs_situation = "AVOID";
        if (obs.cpa < min_cpa) {
          min_cpa = obs.cpa;
          closest_threat = const_cast<DetectedObstacle *>(&obs);
        }
      } else {
        msg.colregs_situation = "SAFE";
      }

      obstacle_msg.obstacles.push_back(msg);

      if (obs.cpa < critical_radius_) {
        critical_threat = true;
      }
    }

    obstacle_msg.total_count = obstacles_.size();
    obstacle_pub_->publish(obstacle_msg);

    // --- Added PID Control logic for Evasive Action ---
    if (closest_threat != nullptr && min_cpa < safety_radius_) {
      double dx = closest_threat->x - current_odom_.pose.pose.position.x;
      double dy = closest_threat->y - current_odom_.pose.pose.position.y;
      double angle_to_obs = std::atan2(dy, dx);

      double qw = current_odom_.pose.pose.orientation.w;
      double qz = current_odom_.pose.pose.orientation.z;
      double current_yaw = 2.0 * std::atan2(qz, qw);

      double obs_relative_angle = angle_to_obs - current_yaw;
      while (obs_relative_angle > M_PI)
        obs_relative_angle -= 2 * M_PI;
      while (obs_relative_angle < -M_PI)
        obs_relative_angle += 2 * M_PI;

      // Set error as a gentle shift over (45 degrees) to avoid the
      // collision responsively without overextending
      double desired_relative_angle =
          (obs_relative_angle > 0) ? -M_PI / 4 : M_PI / 4;
      double error = desired_relative_angle - obs_relative_angle;

      rclcpp::Time now_time = now();
      double dt = (now_time - last_time_).seconds();
      if (dt <= 0)
        dt = 0.1;

      integral_error_ += error * dt;
      double derivative = (error - prev_error_) / dt;

      double angular_cmd =
          kp_ * error + ki_ * integral_error_ + kd_ * derivative;

      if (angular_cmd > 0.5)
        angular_cmd = 0.5;
      if (angular_cmd < -0.5)
        angular_cmd = -0.5;

      geometry_msgs::msg::TwistStamped cmd;
      cmd.header.stamp = now_time;
      cmd.twist.linear.x = avoidance_speed_;
      cmd.twist.angular.z = angular_cmd;

      cmd_vel_pub_->publish(cmd);

      prev_error_ = error;
      last_time_ = now_time;

      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                           "Evasive maneuver PID -> Target: %.2f | Cmd: %.2f",
                           desired_relative_angle, angular_cmd);
    } else {
      // Reset PID states when no threat
      integral_error_ = 0.0;
      prev_error_ = 0.0;
      last_time_ = now();
    }
  }

  // Config parameters
  double safety_radius_;
  double critical_radius_;
  double detection_range_;
  double avoidance_speed_;

  // PID terms
  double kp_ = 0.4;
  double ki_ = 0.02;
  double kd_ = 0.1;
  double integral_error_ = 0.0;
  double prev_error_ = 0.0;
  rclcpp::Time last_time_;

  nav_msgs::msg::Odometry current_odom_;
  std::vector<DetectedObstacle> obstacles_;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr lidar_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<usv_msgs::msg::ObstacleArray>::SharedPtr obstacle_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_pub_;
  rclcpp::TimerBase::SharedPtr update_timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstacleAvoidanceNode>());
  rclcpp::shutdown();
  return 0;
}
