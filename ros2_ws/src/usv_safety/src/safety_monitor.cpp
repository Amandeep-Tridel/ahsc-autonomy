#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <usv_msgs/msg/battery_status.hpp>
#include <usv_msgs/msg/obstacle_array.hpp>
#include <usv_msgs/msg/mission_status.hpp>
#include <std_msgs/msg/bool.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <vector>
#include <string>

enum class SafetyState {
    OK = 0,
    WARNING = 1,
    ERROR = 2,
    CRITICAL = 3
};

class SafetyMonitor : public rclcpp::Node {
public:
    SafetyMonitor() : Node("safety_monitor") {
        declare_parameter("geofence_radius", 500.0);
        declare_parameter("min_battery_pct", 20.0);
        declare_parameter("min_water_depth", 2.0);
        declare_parameter("max_wind_speed", 15.0);
        declare_parameter("max_wave_height", 1.5);
        declare_parameter("collision_threshold", 10.0);
        declare_parameter("check_rate", 10.0);
        
        geofence_radius_ = get_parameter("geofence_radius").as_double();
        min_battery_pct_ = get_parameter("min_battery_pct").as_double();
        collision_threshold_ = get_parameter("collision_threshold").as_double();
        double check_rate = get_parameter("check_rate").as_double();
        
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            "/usv/navigation/odometry", rclcpp::SensorDataQoS(),
            [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
                current_odom_ = *msg;
                odom_received_ = true;
            });
        
        battery_sub_ = create_subscription<usv_msgs::msg::BatteryStatus>(
            "/usv/system/battery", rclcpp::SensorDataQoS(),
            [this](const usv_msgs::msg::BatteryStatus::SharedPtr msg) {
                battery_status_ = *msg;
                battery_received_ = true;
            });
        
        obstacle_sub_ = create_subscription<usv_msgs::msg::ObstacleArray>(
            "/usv/safety/obstacles", rclcpp::SensorDataQoS(),
            [this](const usv_msgs::msg::ObstacleArray::SharedPtr msg) {
                obstacles_ = *msg;
            });
        
        emergency_pub_ = create_publisher<std_msgs::msg::Bool>(
            "/usv/safety/emergency", 10);
        
        status_pub_ = create_publisher<usv_msgs::msg::MissionStatus>(
            "/usv/safety/status", 10);
        
        cmd_vel_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
            "/usv/control/cmd_vel", 10);
        
        check_timer_ = create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(1000.0 / check_rate)),
            [this]() { performSafetyChecks(); });
        
        RCLCPP_INFO(get_logger(), "Safety monitor initialized");
    }

private:
    void performSafetyChecks() {
        if (!odom_received_) return;
        
        std::vector<std::string> warnings;
        std::vector<std::string> errors;
        SafetyState state = SafetyState::OK;
        
        double distance_from_origin = std::sqrt(
            current_odom_.pose.pose.position.x * current_odom_.pose.pose.position.x +
            current_odom_.pose.pose.position.y * current_odom_.pose.pose.position.y
        );
        
        if (distance_from_origin > geofence_radius_) {
            errors.push_back("GEOFENCE VIOLATION: Distance " + 
                           std::to_string(distance_from_origin) + "m exceeds limit");
            state = SafetyState::ERROR;
        }
        
        if (battery_received_ && battery_status_.state_of_charge < min_battery_pct_) {
            if (battery_status_.state_of_charge < 10.0) {
                errors.push_back("CRITICAL BATTERY: " + 
                               std::to_string(battery_status_.state_of_charge) + "%");
                state = SafetyState::CRITICAL;
            } else {
                warnings.push_back("LOW BATTERY: " + 
                                 std::to_string(battery_status_.state_of_charge) + "%");
                if (state < SafetyState::WARNING) state = SafetyState::WARNING;
            }
        }
        
        for (const auto& obs : obstacles_.obstacles) {
            double obs_range = std::hypot(
                obs.x - current_odom_.pose.pose.position.x,
                obs.y - current_odom_.pose.pose.position.y);
            if (obs.cpa < collision_threshold_ && obs.tcpa < 60.0) {
                if (obs_range < 2.4) {
                    errors.push_back("COLLISION IMMINENT: " + obs.type + 
                                   " CPA=" + std::to_string(obs.cpa) + "m");
                    state = SafetyState::CRITICAL;
                } else {
                    warnings.push_back("COLLISION RISK: " + obs.type + 
                                     " CPA=" + std::to_string(obs.cpa) + "m");
                    if (state < SafetyState::WARNING) state = SafetyState::WARNING;
                }
            }
        }
        
        if (state == SafetyState::CRITICAL) {
            triggerEmergency();
        }
        
        publishStatus(state, warnings, errors);
    }
    
    void triggerEmergency() {
        std_msgs::msg::Bool emergency;
        emergency.data = true;
        emergency_pub_->publish(emergency);
        
        geometry_msgs::msg::TwistStamped stop_cmd;
        stop_cmd.header.stamp = now();
        stop_cmd.twist.linear.x = 0.0;
        stop_cmd.twist.linear.y = 0.0;
        stop_cmd.twist.angular.z = 0.0;
        cmd_vel_pub_->publish(stop_cmd);
        
        RCLCPP_ERROR(get_logger(), "EMERGENCY STOP TRIGGERED");
    }
    
    void publishStatus(SafetyState state, 
                       const std::vector<std::string>& warnings,
                       const std::vector<std::string>& errors) {
        usv_msgs::msg::MissionStatus status;
        status.header.stamp = now();
        status.state = static_cast<uint8_t>(state);
        
        switch (state) {
            case SafetyState::OK: status.state_name = "OK"; break;
            case SafetyState::WARNING: status.state_name = "WARNING"; break;
            case SafetyState::ERROR: status.state_name = "ERROR"; break;
            case SafetyState::CRITICAL: status.state_name = "CRITICAL"; break;
        }
        
        status.current_speed = std::sqrt(
            current_odom_.twist.twist.linear.x * current_odom_.twist.twist.linear.x +
            current_odom_.twist.twist.linear.y * current_odom_.twist.twist.linear.y
        );
        
        status_pub_->publish(status);
        
        for (const auto& w : warnings) {
            if (w.rfind("COLLISION RISK:", 0) == 0) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "%s", w.c_str());
            } else {
                RCLCPP_WARN(get_logger(), "%s", w.c_str());
            }
        }
        for (const auto& e : errors) {
            RCLCPP_ERROR(get_logger(), "%s", e.c_str());
        }
    }
    
    double geofence_radius_;
    double min_battery_pct_;
    double collision_threshold_;
    
    nav_msgs::msg::Odometry current_odom_;
    usv_msgs::msg::BatteryStatus battery_status_;
    usv_msgs::msg::ObstacleArray obstacles_;
    bool odom_received_ = false;
    bool battery_received_ = false;
    
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<usv_msgs::msg::BatteryStatus>::SharedPtr battery_sub_;
    rclcpp::Subscription<usv_msgs::msg::ObstacleArray>::SharedPtr obstacle_sub_;
    
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr emergency_pub_;
    rclcpp::Publisher<usv_msgs::msg::MissionStatus>::SharedPtr status_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_pub_;
    
    rclcpp::TimerBase::SharedPtr check_timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SafetyMonitor>());
    rclcpp::shutdown();
    return 0;
}
