#include <algorithm>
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
  double range;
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
    declare_parameter("forward_sector_deg", 85.0);
    declare_parameter("release_bearing_deg", 95.0);
    declare_parameter("release_margin_m", 3.0);
    declare_parameter("cluster_dist_m", 2.5);
    declare_parameter("colregs_starboard_bias", true);

    safety_radius_ = get_parameter("safety_radius").as_double();
    critical_radius_ = get_parameter("critical_radius").as_double();
    detection_range_ = get_parameter("detection_range").as_double();
    avoidance_speed_ = get_parameter("avoidance_speed").as_double();
    forward_sector_deg_ = get_parameter("forward_sector_deg").as_double();
    release_bearing_deg_ = get_parameter("release_bearing_deg").as_double();
    release_margin_m_ = get_parameter("release_margin_m").as_double();
    cluster_dist_m_ = get_parameter("cluster_dist_m").as_double();
    colregs_starboard_bias_ = get_parameter("colregs_starboard_bias").as_bool();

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
    prev_scan_time_ = last_time_;
    update_timer_ = create_wall_timer(
        std::chrono::milliseconds(static_cast<int>(1000.0 / update_rate)),
        [this]() { updateLoop(); });

    RCLCPP_INFO(get_logger(), "Obstacle avoidance initialized");
  }

private:
  struct ScanHit {
    double x;
    double y;
    double range;
  };

  static double wrapAngle(double angle) {
    while (angle > M_PI)
      angle -= 2.0 * M_PI;
    while (angle < -M_PI)
      angle += 2.0 * M_PI;
    return angle;
  }

  double getCurrentYaw() const {
    double qx = current_odom_.pose.pose.orientation.x;
    double qy = current_odom_.pose.pose.orientation.y;
    double qz = current_odom_.pose.pose.orientation.z;
    double qw = current_odom_.pose.pose.orientation.w;
    return std::atan2(2.0 * (qw * qz + qx * qy),
                      1.0 - 2.0 * (qy * qy + qz * qz));
  }

  void processLidar(const sensor_msgs::msg::LaserScan::SharedPtr scan) {
    obstacles_.clear();

    double own_x = current_odom_.pose.pose.position.x;
    double own_y = current_odom_.pose.pose.position.y;
    double current_yaw = getCurrentYaw();

    rclcpp::Time scan_time =
        (scan->header.stamp.sec != 0 || scan->header.stamp.nanosec != 0)
            ? rclcpp::Time(scan->header.stamp, get_clock()->get_clock_type())
            : now();
    double scan_dt =
        has_prev_scan_ ? (scan_time - prev_scan_time_).seconds() : 0.0;

    // Ownship velocity in world frame (rotate body twist, fallback to position delta)
    double vx_body = current_odom_.twist.twist.linear.x;
    double vy_body = current_odom_.twist.twist.linear.y;
    double own_vx =
        vx_body * std::cos(current_yaw) - vy_body * std::sin(current_yaw);
    double own_vy =
        vx_body * std::sin(current_yaw) + vy_body * std::cos(current_yaw);
    if (std::hypot(own_vx, own_vy) < 1e-4 && has_prev_scan_ &&
        scan_dt > 0.02 && scan_dt < 1.0) {
      own_vx = (own_x - prev_own_x_) / scan_dt;
      own_vy = (own_y - prev_own_y_) / scan_dt;
    }

    // Group contiguous valid laser rays into physical clusters
    std::vector<std::vector<ScanHit>> clusters;
    for (size_t i = 0; i < scan->ranges.size(); ++i) {
      double range = scan->ranges[i];
      if (!std::isfinite(range) || range > detection_range_ ||
          range < scan->range_min) {
        continue;
      }

      double angle = scan->angle_min + i * scan->angle_increment;
      double world_angle = current_yaw + angle;
      ScanHit hit{own_x + range * std::cos(world_angle),
                  own_y + range * std::sin(world_angle), range};

      if (!clusters.empty()) {
        const auto &prev_hit = clusters.back().back();
        if (std::hypot(hit.x - prev_hit.x, hit.y - prev_hit.y) <=
            cluster_dist_m_) {
          clusters.back().push_back(hit);
          continue;
        }
      }
      clusters.push_back({hit});
    }

    // Merge wrap-around cluster for full 360-degree scans
    if (clusters.size() > 1 && (scan->angle_max - scan->angle_min) > 5.5) {
      const auto &first_hit = clusters.front().front();
      const auto &last_hit = clusters.back().back();
      if (std::hypot(first_hit.x - last_hit.x, first_hit.y - last_hit.y) <=
          cluster_dist_m_) {
        clusters.front().insert(clusters.front().begin(),
                                clusters.back().begin(), clusters.back().end());
        clusters.pop_back();
      }
    }

    std::vector<bool> prev_matched(prev_clusters_.size(), false);
    for (const auto &cluster : clusters) {
      double sum_x = 0.0;
      double sum_y = 0.0;
      double min_range = std::numeric_limits<double>::max();
      double min_x = cluster.front().x;
      double max_x = cluster.front().x;
      double min_y = cluster.front().y;
      double max_y = cluster.front().y;

      for (const auto &h : cluster) {
        sum_x += h.x;
        sum_y += h.y;
        if (h.range < min_range)
          min_range = h.range;
        if (h.x < min_x)
          min_x = h.x;
        if (h.x > max_x)
          max_x = h.x;
        if (h.y < min_y)
          min_y = h.y;
        if (h.y > max_y)
          max_y = h.y;
      }

      DetectedObstacle obs;
      obs.x = sum_x / static_cast<double>(cluster.size());
      obs.y = sum_y / static_cast<double>(cluster.size());
      obs.vx = 0.0;
      obs.vy = 0.0;
      obs.size = std::max(1.0, std::hypot(max_x - min_x, max_y - min_y));
      obs.range = min_range;

      // Nearest-neighbor cluster tracking for dynamic obstacle velocity
      if (has_prev_scan_ && scan_dt > 0.02 && scan_dt < 1.0) {
        int best_idx = -1;
        double best_dist = 4.0;
        for (size_t j = 0; j < prev_clusters_.size(); ++j) {
          if (prev_matched[j])
            continue;
          double d = std::hypot(obs.x - prev_clusters_[j].x,
                                obs.y - prev_clusters_[j].y);
          if (d < best_dist) {
            best_dist = d;
            best_idx = static_cast<int>(j);
          }
        }
        if (best_idx >= 0) {
          prev_matched[best_idx] = true;
          double raw_vx = (obs.x - prev_clusters_[best_idx].x) / scan_dt;
          double raw_vy = (obs.y - prev_clusters_[best_idx].y) / scan_dt;
          obs.vx = 0.4 * raw_vx + 0.6 * prev_clusters_[best_idx].vx;
          obs.vy = 0.4 * raw_vy + 0.6 * prev_clusters_[best_idx].vy;
          double spd = std::hypot(obs.vx, obs.vy);
          if (spd < 0.15) {
            obs.vx = 0.0;
            obs.vy = 0.0;
          } else if (spd > 10.0) {
            obs.vx *= 10.0 / spd;
            obs.vy *= 10.0 / spd;
          }
        }
      }

      // True velocity-vector CPA & TCPA against ownship velocity
      double rx = obs.x - own_x;
      double ry = obs.y - own_y;
      double dvx = obs.vx - own_vx;
      double dvy = obs.vy - own_vy;
      double dv2 = dvx * dvx + dvy * dvy;

      if (dv2 > 1e-4) {
        double tcpa = -(rx * dvx + ry * dvy) / dv2;
        if (tcpa > 0.0) {
          obs.tcpa = tcpa;
          obs.cpa = std::hypot(rx + dvx * tcpa, ry + dvy * tcpa);
        } else {
          obs.tcpa = 0.0;
          obs.cpa = obs.range;
        }
      } else {
        obs.tcpa = 0.0;
        obs.cpa = obs.range;
      }

      obs.type =
          (std::hypot(obs.vx, obs.vy) >= 0.35) ? "vessel" : "buoy_or_static";
      obs.risk = 1.0 / (std::min(obs.range, obs.cpa) + 0.1);
      obstacles_.push_back(obs);
    }

    prev_clusters_ = obstacles_;
    prev_scan_time_ = scan_time;
    prev_own_x_ = own_x;
    prev_own_y_ = own_y;
    has_prev_scan_ = true;
  }

  void updateLoop() {
    usv_msgs::msg::ObstacleArray obstacle_msg;
    obstacle_msg.header.stamp = now();
    obstacle_msg.header.frame_id = "base_link";

    double own_x = current_odom_.pose.pose.position.x;
    double own_y = current_odom_.pose.pose.position.y;
    double current_yaw = getCurrentYaw();

    const DetectedObstacle *entry_threat = nullptr;
    double entry_threat_rel_b = 0.0;
    double min_entry_metric = std::numeric_limits<double>::max();

    const DetectedObstacle *release_threat = nullptr;
    double min_release_range = std::numeric_limits<double>::max();

    for (const auto &obs : obstacles_) {
      double rel_b =
          wrapAngle(std::atan2(obs.y - own_y, obs.x - own_x) - current_yaw);
      double abs_rel_b_deg = std::abs(rel_b) * 180.0 / M_PI;

      bool in_forward = (abs_rel_b_deg < forward_sector_deg_);
      bool close_or_closing =
          (obs.range < safety_radius_) ||
          (obs.range < safety_radius_ * 1.45 && obs.tcpa > 0.0 &&
           obs.tcpa < 8.0 && obs.cpa < safety_radius_ * 0.65);
      bool is_entry_threat = in_forward && close_or_closing;
      bool in_release_env = (abs_rel_b_deg <= release_bearing_deg_) &&
                            (obs.range <= safety_radius_ + release_margin_m_);

      usv_msgs::msg::Obstacle msg;
      msg.header = obstacle_msg.header;
      msg.x = obs.x;
      msg.y = obs.y;
      msg.cpa = obs.cpa;
      msg.tcpa = obs.tcpa;
      msg.risk_level = static_cast<float>(obs.risk);
      msg.type = obs.type;

      if (is_entry_threat || (avoiding_active_ && in_release_env)) {
        msg.colregs_situation = "AVOID";
      } else {
        msg.colregs_situation = "SAFE";
      }

      if (is_entry_threat) {
        double metric = std::min(obs.range, obs.cpa);
        if (metric < min_entry_metric) {
          min_entry_metric = metric;
          entry_threat = &obs;
          entry_threat_rel_b = rel_b;
        }
      }
      if (in_release_env && obs.range < min_release_range) {
        min_release_range = obs.range;
        release_threat = &obs;
      }

      obstacle_msg.obstacles.push_back(msg);
    }

    obstacle_msg.total_count = obstacles_.size();
    obstacle_pub_->publish(obstacle_msg);

    const DetectedObstacle *active_threat = nullptr;
    if (entry_threat != nullptr) {
      if (!avoiding_active_) {
        constexpr double kPassOffsetRad = 88.0 * M_PI / 180.0;
        // Starboard pass puts obstacle on our port beam (+88 deg) via negative yaw
        if (colregs_starboard_bias_) {
          double v_port_comp =
              -entry_threat->vx * std::sin(current_yaw) +
              entry_threat->vy * std::cos(current_yaw);
          if (entry_threat_rel_b > -0.35 || v_port_comp > 0.25) {
            avoid_desired_rel_angle_ = kPassOffsetRad;
          } else {
            avoid_desired_rel_angle_ = -kPassOffsetRad;
          }
        } else {
          avoid_desired_rel_angle_ = (entry_threat_rel_b >= 0.0)
                                         ? kPassOffsetRad
                                         : -kPassOffsetRad;
        }
      }
      avoiding_active_ = true;
      active_threat = entry_threat;
    } else if (avoiding_active_ && release_threat != nullptr) {
      active_threat = release_threat;
    } else {
      avoiding_active_ = false;
    }

    if (avoiding_active_ && active_threat != nullptr) {
      double dx = active_threat->x - own_x;
      double dy = active_threat->y - own_y;
      double angle_to_obs = std::atan2(dy, dx);
      double obs_relative_angle = wrapAngle(angle_to_obs - current_yaw);

      // Desired yaw = angle_to_obs - avoid_desired_rel_angle_
      double error = wrapAngle(obs_relative_angle - avoid_desired_rel_angle_);

      rclcpp::Time now_time = now();
      double dt = (now_time - last_time_).seconds();
      if (dt <= 0.0 || dt > 1.0)
        dt = 0.1;

      integral_error_ = std::clamp(integral_error_ + error * dt, -1.0, 1.0);
      double derivative = (error - prev_error_) / dt;

      double angular_cmd = std::clamp(
          kp_ * error + ki_ * integral_error_ + kd_ * derivative, -0.55, 0.55);

      geometry_msgs::msg::TwistStamped cmd;
      cmd.header.stamp = now_time;
      cmd.twist.linear.x = avoidance_speed_;
      cmd.twist.angular.z = angular_cmd;

      cmd_vel_pub_->publish(cmd);

      prev_error_ = error;
      last_time_ = now_time;

      RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "COLREGs avoidance -> rel=%.2f target_rel=%.2f cpa=%.2fm cmd=%.2f",
          obs_relative_angle, avoid_desired_rel_angle_, active_threat->cpa,
          angular_cmd);
    } else {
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
  double forward_sector_deg_;
  double release_bearing_deg_;
  double release_margin_m_;
  double cluster_dist_m_;
  bool colregs_starboard_bias_;

  // Avoidance hysteresis & PID terms
  bool avoiding_active_ = false;
  double avoid_desired_rel_angle_ = 55.0 * M_PI / 180.0;
  double kp_ = 0.85;
  double ki_ = 0.02;
  double kd_ = 0.15;
  double integral_error_ = 0.0;
  double prev_error_ = 0.0;
  rclcpp::Time last_time_;

  nav_msgs::msg::Odometry current_odom_;
  std::vector<DetectedObstacle> obstacles_;
  std::vector<DetectedObstacle> prev_clusters_;
  rclcpp::Time prev_scan_time_;
  double prev_own_x_ = 0.0;
  double prev_own_y_ = 0.0;
  bool has_prev_scan_ = false;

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
