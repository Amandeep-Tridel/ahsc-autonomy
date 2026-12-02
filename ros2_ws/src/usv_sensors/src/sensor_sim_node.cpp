#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <usv_msgs/msg/mbes_ping.hpp>
#include <usv_msgs/msg/dvl_data.hpp>
#include <usv_msgs/msg/mru_data.hpp>
#include <usv_msgs/msg/svp_data.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include "usv_sensors/sensor_simulators.hpp"
#include <chrono>
#include <memory>
#include <vector>
#include <cmath>
#include <string>

struct SimObstacle {
    double x;
    double y;
    double radius;
    std::string type;
};

class SensorSimNode : public rclcpp::Node {
public:
    SensorSimNode() : Node("sensor_sim_node"), tf_broadcaster_(*this) {
        declare_parameter("water_depth", 20.0);
        declare_parameter("mbes_rate", 5.0);
        declare_parameter("dvl_rate", 5.0);
        declare_parameter("mru_rate", 100.0);
        declare_parameter("svp_rate", 0.1);
        declare_parameter("lidar_rate", 10.0);
        
        double water_depth = get_parameter("water_depth").as_double();
        
        usv_sensors::MBESConfig mbes_config;
        mbes_config.update_rate = get_parameter("mbes_rate").as_double();
        mbes_sim_ = std::make_unique<usv_sensors::MESSimulator>(mbes_config);
        
        usv_sensors::DVLConfig dvl_config;
        dvl_config.update_rate = get_parameter("dvl_rate").as_double();
        dvl_sim_ = std::make_unique<usv_sensors::DVLSimulator>(dvl_config);
        
        mru_sim_ = std::make_unique<usv_sensors::MRUSimulator>(get_parameter("mru_rate").as_double());
        svp_sim_ = std::make_unique<usv_sensors::SVPSimulator>(get_parameter("svp_rate").as_double());
        
        generateObstacles();
        
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            "/usv/navigation/odometry", rclcpp::SensorDataQoS(),
            [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
                current_odom_ = *msg;
                odom_received_ = true;
            });
        
        cmd_vel_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
            "/usv/control/cmd_vel", rclcpp::SensorDataQoS(),
            [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
                cmd_vel_ = *msg;
            });
        
        mbes_pub_ = create_publisher<usv_msgs::msg::MBESPing>("/usv/sensors/mbes", 10);
        dvl_pub_ = create_publisher<usv_msgs::msg::DVLData>("/usv/sensors/dvl", 10);
        mru_pub_ = create_publisher<usv_msgs::msg::MRUData>("/usv/sensors/mru", 10);
        svp_pub_ = create_publisher<usv_msgs::msg::SVPData>("/usv/sensors/svp", 10);
        imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/usv/sensors/imu", 10);
        gps_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/usv/sensors/gps/pose", 10);
        odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/usv/navigation/wheel_odom", 10);
        fused_odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/usv/navigation/odometry", 10);
        lidar_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("/usv/sensors/lidar", 10);
        marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/usv/simulation/obstacles", 10);
        
        init_odom_.header.frame_id = "odom";
        init_odom_.child_frame_id = "base_link";
        init_odom_.pose.pose.position.x = -70.0;
        init_odom_.pose.pose.position.y = -70.0;
        init_odom_.pose.pose.position.z = 0.0;
        init_odom_.pose.pose.orientation.w = 1.0;
        init_odom_.twist.twist.linear.x = 0.0;
        
        cmd_vel_.twist.linear.x = 0.0;
        cmd_vel_.twist.angular.z = 0.0;
        
        mbes_timer_ = create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(1000.0 / mbes_config.update_rate)),
            [this, water_depth]() {
                auto odom = odom_received_ ? current_odom_ : init_odom_;
                mbes_pub_->publish(mbes_sim_->generatePing(odom, water_depth));
            });
        
        dvl_timer_ = create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(1000.0 / dvl_config.update_rate)),
            [this, water_depth]() {
                auto odom = odom_received_ ? current_odom_ : init_odom_;
                dvl_pub_->publish(dvl_sim_->generateData(odom, water_depth));
            });
        
        mru_timer_ = create_wall_timer(
            std::chrono::milliseconds(10),
            [this]() {
                auto odom = odom_received_ ? current_odom_ : init_odom_;
                mru_pub_->publish(mru_sim_->generateData(odom));
            });
        
        svp_timer_ = create_wall_timer(
            std::chrono::seconds(10),
            [this]() {
                svp_pub_->publish(svp_sim_->generateData(15.0));
            });
        
        sensor_timer_ = create_wall_timer(
            std::chrono::milliseconds(50),
            [this]() {
                rclcpp::Time now = this->now();
                
                double linear_x = cmd_vel_.twist.linear.x;
                double angular_z = cmd_vel_.twist.angular.z;
                
                double qw = init_odom_.pose.pose.orientation.w;
                double qz = init_odom_.pose.pose.orientation.z;
                double yaw = 2.0 * std::atan2(qz, qw);
                yaw += angular_z * 0.05;
                
                init_odom_.pose.pose.position.x += linear_x * std::cos(yaw) * 0.05;
                init_odom_.pose.pose.position.y += linear_x * std::sin(yaw) * 0.05;
                
                double half_yaw = yaw * 0.5;
                init_odom_.pose.pose.orientation.x = 0.0;
                init_odom_.pose.pose.orientation.y = 0.0;
                init_odom_.pose.pose.orientation.z = std::sin(half_yaw);
                init_odom_.pose.pose.orientation.w = std::cos(half_yaw);
                
                init_odom_.header.stamp = now;
                init_odom_.twist.twist = cmd_vel_.twist;
                odom_pub_->publish(init_odom_);
                fused_odom_pub_->publish(init_odom_);
                
                RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                    "USV pos: (%.1f, %.1f) yaw: %.1f cmd: linear=%.2f angular=%.2f",
                    init_odom_.pose.pose.position.x, init_odom_.pose.pose.position.y, yaw,
                    linear_x, angular_z);
                
                geometry_msgs::msg::PoseWithCovarianceStamped gps_pose;
                gps_pose.header.stamp = now;
                gps_pose.header.frame_id = "map";
                gps_pose.pose.pose = init_odom_.pose.pose;
                gps_pub_->publish(gps_pose);
                
                sensor_msgs::msg::Imu imu_msg;
                imu_msg.header.stamp = now;
                imu_msg.header.frame_id = "imu_link";
                imu_msg.orientation = init_odom_.pose.pose.orientation;
                imu_msg.angular_velocity.z = angular_z;
                imu_msg.linear_acceleration.x = linear_x * 0.1;
                imu_pub_->publish(imu_msg);
                
                geometry_msgs::msg::TransformStamped tf;
                tf.header.stamp = now;
                tf.header.frame_id = "odom";
                tf.child_frame_id = "base_link";
                tf.transform.translation.x = init_odom_.pose.pose.position.x;
                tf.transform.translation.y = init_odom_.pose.pose.position.y;
                tf.transform.translation.z = init_odom_.pose.pose.position.z;
                tf.transform.rotation = init_odom_.pose.pose.orientation;
                tf_broadcaster_.sendTransform(tf);
            });
        
        lidar_timer_ = create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(1000.0 / get_parameter("lidar_rate").as_double())),
            [this]() {
                publishLidarScan();
            });
        
        marker_timer_ = create_wall_timer(
            std::chrono::milliseconds(500),
            [this]() {
                publishObstacleMarkers();
            });
        
        RCLCPP_INFO(get_logger(), "Sensor simulation node initialized with %zu obstacles", obstacles_.size());
    }

private:
    void generateObstacles() {
        obstacles_ = {
            {-30.0, 0.0, 5.0, "buoy"},
            {30.0, 20.0, 4.0, "buoy"},
            {0.0, 40.0, 8.0, "rock"},
            {-50.0, -30.0, 6.0, "boat"},
            {50.0, -20.0, 7.0, "buoy"},
            {-20.0, 60.0, 5.0, "rock"},
            {40.0, 50.0, 4.0, "buoy"},
            {-60.0, 40.0, 6.0, "boat"},
            {20.0, -50.0, 5.0, "buoy"},
            {-40.0, -60.0, 7.0, "rock"},
            {60.0, 10.0, 5.0, "buoy"},
            {10.0, 70.0, 6.0, "boat"},
            {-70.0, 20.0, 4.0, "buoy"},
            {70.0, 60.0, 8.0, "rock"},
            {0.0, -40.0, 5.0, "buoy"},
        };
    }
    
    void publishLidarScan() {
        auto odom = odom_received_ ? current_odom_ : init_odom_;
        
        sensor_msgs::msg::LaserScan scan;
        scan.header.stamp = now();
        scan.header.frame_id = "lidar_link";
        scan.angle_min = -M_PI;
        scan.angle_max = M_PI;
        scan.angle_increment = M_PI / 180.0;
        scan.range_min = 0.5;
        scan.range_max = 100.0;
        scan.ranges.resize(360, 100.0);
        
        double usv_x = odom.pose.pose.position.x;
        double usv_y = odom.pose.pose.position.y;
        
        for (const auto& obs : obstacles_) {
            double dx = obs.x - usv_x;
            double dy = obs.y - usv_y;
            double dist = std::sqrt(dx * dx + dy * dy);
            
            if (dist < scan.range_max) {
                double angle = std::atan2(dy, dx);
                int idx = static_cast<int>((angle + M_PI) / scan.angle_increment);
                
                if (idx >= 0 && idx < 360) {
                    double effective_range = dist - obs.radius;
                    if (effective_range < scan.ranges[idx]) {
                        for (int j = -5; j <= 5; ++j) {
                            int scan_idx = (idx + j + 360) % 360;
                            double spread_angle = std::abs(j) * scan.angle_increment;
                            double spread_dist = effective_range / std::cos(spread_angle);
                            if (spread_dist > 0 && spread_dist < scan.ranges[scan_idx]) {
                                scan.ranges[scan_idx] = spread_dist;
                            }
                        }
                    }
                }
            }
        }
        
        lidar_pub_->publish(scan);
    }
    
    void publishObstacleMarkers() {
        visualization_msgs::msg::MarkerArray marker_array;
        
        for (size_t i = 0; i < obstacles_.size(); ++i) {
            const auto& obs = obstacles_[i];
            
            visualization_msgs::msg::Marker marker;
            marker.header.stamp = now();
            marker.header.frame_id = "map";
            marker.ns = "obstacles";
            marker.id = static_cast<int>(i);
            marker.type = visualization_msgs::msg::Marker::CYLINDER;
            marker.action = visualization_msgs::msg::Marker::ADD;
            
            marker.pose.position.x = obs.x;
            marker.pose.position.y = obs.y;
            marker.pose.position.z = 0.0;
            marker.pose.orientation.w = 1.0;
            
            marker.scale.x = obs.radius * 2;
            marker.scale.y = obs.radius * 2;
            marker.scale.z = 3.0;
            
            if (obs.type == "buoy") {
                marker.color.r = 1.0f;
                marker.color.g = 0.5f;
                marker.color.b = 0.0f;
            } else if (obs.type == "rock") {
                marker.color.r = 0.5f;
                marker.color.g = 0.5f;
                marker.color.b = 0.5f;
            } else {
                marker.color.r = 0.0f;
                marker.color.g = 0.5f;
                marker.color.b = 1.0f;
            }
            marker.color.a = 0.8f;
            
            marker_array.markers.push_back(marker);
            
            visualization_msgs::msg::Marker label;
            label.header = marker.header;
            label.ns = "obstacle_labels";
            label.id = static_cast<int>(i);
            label.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
            label.action = visualization_msgs::msg::Marker::ADD;
            label.pose.position.x = obs.x;
            label.pose.position.y = obs.y;
            label.pose.position.z = 4.0;
            label.pose.orientation.w = 1.0;
            label.scale.z = 1.5;
            label.color.r = 1.0f;
            label.color.g = 1.0f;
            label.color.b = 1.0f;
            label.color.a = 1.0f;
            label.text = obs.type;
            
            marker_array.markers.push_back(label);
        }
        
        marker_pub_->publish(marker_array);
    }
    
    std::unique_ptr<usv_sensors::MESSimulator> mbes_sim_;
    std::unique_ptr<usv_sensors::DVLSimulator> dvl_sim_;
    std::unique_ptr<usv_sensors::MRUSimulator> mru_sim_;
    std::unique_ptr<usv_sensors::SVPSimulator> svp_sim_;
    
    std::vector<SimObstacle> obstacles_;
    
    nav_msgs::msg::Odometry current_odom_;
    nav_msgs::msg::Odometry init_odom_;
    geometry_msgs::msg::TwistStamped cmd_vel_;
    bool odom_received_ = false;
    
    tf2_ros::TransformBroadcaster tf_broadcaster_;
    
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_sub_;
    
    rclcpp::Publisher<usv_msgs::msg::MBESPing>::SharedPtr mbes_pub_;
    rclcpp::Publisher<usv_msgs::msg::DVLData>::SharedPtr dvl_pub_;
    rclcpp::Publisher<usv_msgs::msg::MRUData>::SharedPtr mru_pub_;
    rclcpp::Publisher<usv_msgs::msg::SVPData>::SharedPtr svp_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr gps_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr fused_odom_pub_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr lidar_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
    
    rclcpp::TimerBase::SharedPtr mbes_timer_;
    rclcpp::TimerBase::SharedPtr dvl_timer_;
    rclcpp::TimerBase::SharedPtr mru_timer_;
    rclcpp::TimerBase::SharedPtr svp_timer_;
    rclcpp::TimerBase::SharedPtr sensor_timer_;
    rclcpp::TimerBase::SharedPtr lidar_timer_;
    rclcpp::TimerBase::SharedPtr marker_timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SensorSimNode>());
    rclcpp::shutdown();
    return 0;
}
