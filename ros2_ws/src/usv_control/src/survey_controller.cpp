#include <algorithm>
#include <chrono>
#include <cmath>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <usv_msgs/msg/mission_status.hpp>
#include <vector>

class SurveyController : public rclcpp::Node {
public:
  SurveyController() : Node("survey_controller") {
    declare_parameter("survey_spacing", 20.0);
    declare_parameter("survey_speed", 1.5);
    declare_parameter("waypoint_radius", 5.0);
    declare_parameter("survey_area_x", 160.0);
    declare_parameter("survey_area_y", 160.0);
    declare_parameter("lookahead_dist", 8.0);
    declare_parameter("kp_yaw", 1.2);
    declare_parameter("kd_yaw", 0.35);
    declare_parameter("max_yaw_rate", 0.55);
    declare_parameter("min_turn_speed_ratio", 0.40);
    declare_parameter("enable_rtb", true);
    declare_parameter("home_x", 0.0);
    declare_parameter("home_y", 0.0);

    survey_spacing_ = get_parameter("survey_spacing").as_double();
    survey_speed_ = get_parameter("survey_speed").as_double();
    waypoint_radius_ = get_parameter("waypoint_radius").as_double();
    survey_area_x_ = get_parameter("survey_area_x").as_double();
    survey_area_y_ = get_parameter("survey_area_y").as_double();
    lookahead_dist_ = get_parameter("lookahead_dist").as_double();
    kp_yaw_ = get_parameter("kp_yaw").as_double();
    kd_yaw_ = get_parameter("kd_yaw").as_double();
    max_yaw_rate_ = get_parameter("max_yaw_rate").as_double();
    min_turn_speed_ratio_ = get_parameter("min_turn_speed_ratio").as_double();
    enable_rtb_ = get_parameter("enable_rtb").as_bool();
    home_x_ = get_parameter("home_x").as_double();
    home_y_ = get_parameter("home_y").as_double();

    last_time_ = now();

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/usv/navigation/odometry", rclcpp::SensorDataQoS(),
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
          current_odom_ = *msg;
          odom_received_ = true;
        });

    path_pub_ =
        create_publisher<nav_msgs::msg::Path>("/usv/mission/survey_path", 10);
    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
        "/usv/control/cmd_vel", 10);
    status_pub_ = create_publisher<usv_msgs::msg::MissionStatus>(
        "/usv/mission/status", 10);

    generate_survey_path();

    control_timer_ = create_wall_timer(std::chrono::milliseconds(100),
                                       [this]() { controlLoop(); });

    RCLCPP_INFO(get_logger(),
                "Survey controller initialized with %zu waypoints",
                survey_path_.poses.size());
  }

private:
  void generate_survey_path() {
    survey_path_.header.frame_id = "map";
    survey_path_.header.stamp = now();

    double start_x = -survey_area_x_ / 2 + 10;
    double start_y = -survey_area_y_ / 2 + 10;
    double end_x = survey_area_x_ / 2 - 10;
    double end_y = survey_area_y_ / 2 - 10;

    int num_lines = static_cast<int>((end_y - start_y) / survey_spacing_);
    bool go_right = true;

    for (int i = 0; i <= num_lines; ++i) {
      double y = start_y + i * survey_spacing_;

      geometry_msgs::msg::PoseStamped pose1, pose2;
      pose1.header.frame_id = "map";
      pose1.pose.position.x = go_right ? start_x : end_x;
      pose1.pose.position.y = y;
      pose1.pose.position.z = 0;
      pose1.pose.orientation.w = 1.0;

      pose2.header.frame_id = "map";
      pose2.pose.position.x = go_right ? end_x : start_x;
      pose2.pose.position.y = y;
      pose2.pose.position.z = 0;
      pose2.pose.orientation.w = 1.0;

      survey_path_.poses.push_back(pose1);
      survey_path_.poses.push_back(pose2);

      go_right = !go_right;
    }

    num_survey_waypoints_ = survey_path_.poses.size();
    if (enable_rtb_) {
      geometry_msgs::msg::PoseStamped home_pose;
      home_pose.header.frame_id = "map";
      home_pose.pose.position.x = home_x_;
      home_pose.pose.position.y = home_y_;
      home_pose.pose.position.z = 0.0;
      home_pose.pose.orientation.w = 1.0;
      survey_path_.poses.push_back(home_pose);
    }

    path_pub_->publish(survey_path_);
    current_waypoint_idx_ = 0;
  }

  static double wrapAngle(double angle) {
    while (angle > M_PI)
      angle -= 2.0 * M_PI;
    while (angle < -M_PI)
      angle += 2.0 * M_PI;
    return angle;
  }

  void controlLoop() {
    if (survey_path_.poses.empty())
      return;

    double current_x, current_y, current_yaw;

    if (odom_received_) {
      current_x = current_odom_.pose.pose.position.x;
      current_y = current_odom_.pose.pose.position.y;
      double qx = current_odom_.pose.pose.orientation.x;
      double qy = current_odom_.pose.pose.orientation.y;
      double qz = current_odom_.pose.pose.orientation.z;
      double qw = current_odom_.pose.pose.orientation.w;
      current_yaw = std::atan2(2.0 * (qw * qz + qx * qy),
                               1.0 - 2.0 * (qy * qy + qz * qz));
    } else {
      current_x = -70.0;
      current_y = -70.0;
      current_yaw = 0.0;
    }

    while (current_waypoint_idx_ < survey_path_.poses.size()) {
      const auto &wp = survey_path_.poses[current_waypoint_idx_];
      double wdx = wp.pose.position.x - current_x;
      double wdy = wp.pose.position.y - current_y;
      if (std::hypot(wdx, wdy) < waypoint_radius_) {
        current_waypoint_idx_++;
        has_prev_error_ = false;
        RCLCPP_INFO(get_logger(), "Reached waypoint %zu/%zu, proceeding",
                    current_waypoint_idx_, survey_path_.poses.size());
      } else {
        break;
      }
    }

    if (current_waypoint_idx_ >= survey_path_.poses.size()) {
      usv_msgs::msg::MissionStatus status;
      status.header.stamp = now();
      status.state = usv_msgs::msg::MissionStatus::STATE_STATION_KEEP;
      status.state_name = "SURVEY_COMPLETE";
      status.progress = 100.0f;
      status.waypoints_completed = survey_path_.poses.size();
      status.waypoints_total = survey_path_.poses.size();
      status_pub_->publish(status);

      geometry_msgs::msg::TwistStamped cmd;
      cmd.header.stamp = now();
      cmd.twist.linear.x = 0.0;
      cmd.twist.angular.z = 0.0;
      cmd_vel_pub_->publish(cmd);
      return;
    }

    const auto &target = survey_path_.poses[current_waypoint_idx_];
    double tx = target.pose.position.x;
    double ty = target.pose.position.y;
    double dx = tx - current_x;
    double dy = ty - current_y;
    double direct_heading = std::atan2(dy, dx);
    double desired_heading = direct_heading;

    // Fossen Line-of-Sight (LOS) guidance along segment P_prev -> P_curr
    if (current_waypoint_idx_ > 0) {
      const auto &prev = survey_path_.poses[current_waypoint_idx_ - 1];
      double px = prev.pose.position.x;
      double py = prev.pose.position.y;
      double seg_dx = tx - px;
      double seg_dy = ty - py;
      double seg_len = std::hypot(seg_dx, seg_dy);

      if (seg_len > 1e-3) {
        double alpha = std::atan2(seg_dy, seg_dx);
        double rx = current_x - px;
        double ry = current_y - py;
        double along_track = rx * std::cos(alpha) + ry * std::sin(alpha);
        double xte = -rx * std::sin(alpha) + ry * std::cos(alpha);
        double los_heading =
            alpha - std::atan2(xte, std::max(lookahead_dist_, 0.5));

        if (along_track > seg_len) {
          desired_heading = direct_heading;
        } else if (along_track < 0.0) {
          double blend =
              std::clamp(-along_track / std::max(lookahead_dist_, 1.0), 0.0, 1.0);
          desired_heading =
              wrapAngle(los_heading + blend * wrapAngle(direct_heading - los_heading));
        } else {
          desired_heading = los_heading;
        }
      }
    }

    double heading_error = wrapAngle(desired_heading - current_yaw);

    rclcpp::Time now_time = now();
    double dt = (now_time - last_time_).seconds();
    if (dt <= 0.0 || dt > 1.0) {
      dt = 0.1;
    }
    double d_heading_error =
        has_prev_error_ ? wrapAngle(heading_error - prev_heading_error_) / dt
                        : 0.0;
    prev_heading_error_ = heading_error;
    has_prev_error_ = true;
    last_time_ = now_time;

    double angular_vel = std::clamp(
        kp_yaw_ * heading_error + kd_yaw_ * d_heading_error, -max_yaw_rate_,
        max_yaw_rate_);

    // Continuous steerageway: never drop linear velocity to zero mid-mission
    double linear_vel =
        survey_speed_ * std::max(min_turn_speed_ratio_, std::cos(heading_error));

    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.stamp = now_time;
    cmd.twist.linear.x = linear_vel;
    cmd.twist.angular.z = angular_vel;

    cmd_vel_pub_->publish(cmd);

    bool is_rtb_leg = enable_rtb_ && (current_waypoint_idx_ >= num_survey_waypoints_);
    usv_msgs::msg::MissionStatus status;
    status.header.stamp = now_time;
    status.state = is_rtb_leg ? usv_msgs::msg::MissionStatus::STATE_RETURNING
                              : usv_msgs::msg::MissionStatus::STATE_SURVEY;
    status.state_name = is_rtb_leg ? "RTB" : "SURVEY";
    status.progress =
        100.0f * static_cast<float>(current_waypoint_idx_) /
        static_cast<float>(survey_path_.poses.size());
    status.waypoints_completed = current_waypoint_idx_;
    status.waypoints_total = survey_path_.poses.size();
    status_pub_->publish(status);
  }

  double survey_spacing_;
  double survey_speed_;
  double waypoint_radius_;
  double survey_area_x_;
  double survey_area_y_;
  double lookahead_dist_;
  double kp_yaw_;
  double kd_yaw_;
  double max_yaw_rate_;
  double min_turn_speed_ratio_;
  bool enable_rtb_;
  double home_x_;
  double home_y_;

  nav_msgs::msg::Odometry current_odom_;
  nav_msgs::msg::Path survey_path_;
  size_t num_survey_waypoints_ = 0;
  size_t current_waypoint_idx_ = 0;
  bool odom_received_ = false;
  double prev_heading_error_ = 0.0;
  bool has_prev_error_ = false;
  rclcpp::Time last_time_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<usv_msgs::msg::MissionStatus>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SurveyController>());
  rclcpp::shutdown();
  return 0;
}
