#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <usv_msgs/msg/mission_status.hpp>
#include <chrono>
#include <cmath>
#include <memory>
#include "moos_bridge/moos_interface.hpp"

class MOOSBridgeNode : public rclcpp::Node {
public:
    MOOSBridgeNode() : Node("moos_bridge_node") {
        declare_parameter("tick_rate", 10.0);
        declare_parameter("moos_community", "AHSC_USV");
        
        moos_bridge::MOOSConfig config;
        config.tick_rate = get_parameter("tick_rate").as_double();
        config.moos_community = get_parameter("moos_community").as_string();
        
        moos_interface_ = std::make_unique<moos_bridge::MOOSInterface>(config);
        moos_interface_->initialize();
        
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            "/usv/navigation/odometry", rclcpp::SensorDataQoS(),
            [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
                moos_interface_->setNavPosition(msg->pose.pose.position.x, msg->pose.pose.position.y);
                
                double yaw = atan2(2.0 * (msg->pose.pose.orientation.w * msg->pose.pose.orientation.z +
                                          msg->pose.pose.orientation.x * msg->pose.pose.orientation.y),
                                   1.0 - 2.0 * (msg->pose.pose.orientation.y * msg->pose.pose.orientation.y +
                                                msg->pose.pose.orientation.z * msg->pose.pose.orientation.z));
                moos_interface_->setNavHeading(yaw * 180.0 / M_PI);
                
                double speed = sqrt(msg->twist.twist.linear.x * msg->twist.twist.linear.x +
                                    msg->twist.twist.linear.y * msg->twist.twist.linear.y);
                moos_interface_->setNavSpeed(speed);
            });
        
        path_pub_ = create_publisher<nav_msgs::msg::Path>(
            "/usv/mission/path", 10);
        
        status_pub_ = create_publisher<usv_msgs::msg::MissionStatus>(
            "/usv/mission/status", 10);
        
        cmd_vel_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
            "/usv/control/cmd_vel", 10);
        
        moos_interface_->registerCallback("WPT_X", 
            [this](const std::string& var, const std::string& value) {
                RCLCPP_INFO(get_logger(), "Received waypoint: %s = %s", var.c_str(), value.c_str());
            });
        
        moos_interface_->registerCallback("DEPLOY",
            [this](const std::string& var, const std::string& value) {
                RCLCPP_INFO(get_logger(), "Deploy command: %s", value.c_str());
            });
        
        spin_timer_ = create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(1000.0 / config.tick_rate)),
            [this]() {
                moos_interface_->spin();
                path_pub_->publish(moos_interface_->getCurrentPath());
                status_pub_->publish(moos_interface_->getMissionStatus());
            });
        
        RCLCPP_INFO(get_logger(), "MOOS-IVP Bridge initialized");
    }

private:
    std::unique_ptr<moos_bridge::MOOSInterface> moos_interface_;
    
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<usv_msgs::msg::MissionStatus>::SharedPtr status_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_pub_;
    
    rclcpp::TimerBase::SharedPtr spin_timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MOOSBridgeNode>());
    rclcpp::shutdown();
    return 0;
}
