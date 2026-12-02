#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <chrono>
#include <memory>
#include "usv_control/thruster_controller.hpp"

class ThrusterControllerNode : public rclcpp::Node {
public:
    ThrusterControllerNode() : Node("thruster_controller") {
        declare_parameter("max_thrust", 500.0);
        declare_parameter("max_rpm", 3000.0);
        declare_parameter("thruster_x", 1.6);
        declare_parameter("thruster_y", 0.4);
        declare_parameter("control_rate", 50.0);
        
        usv_control::ThrusterConfig config;
        config.max_thrust = get_parameter("max_thrust").as_double();
        config.max_rpm = get_parameter("max_rpm").as_double();
        config.thruster_x = get_parameter("thruster_x").as_double();
        config.thruster_y = get_parameter("thruster_y").as_double();
        
        controller_ = std::make_unique<usv_control::ThrusterController>(config);
        
        cmd_vel_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
            "/usv/control/cmd_vel", 10,
            [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
                controller_->setDesiredTwist(msg->twist);
            });
        
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            "/usv/navigation/odometry", rclcpp::SensorDataQoS(),
            [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
                controller_->setCurrentOdometry(*msg);
            });
        
        emergency_sub_ = create_subscription<std_msgs::msg::Bool>(
            "/usv/safety/emergency", 10,
            [this](const std_msgs::msg::Bool::SharedPtr msg) {
                controller_->setEmergencyStop(msg->data);
                if (msg->data) {
                    RCLCPP_WARN(get_logger(), "Emergency stop activated!");
                }
            });
        
        wrench_pub_ = create_publisher<geometry_msgs::msg::WrenchStamped>(
            "/usv/control/wrench", 10);
        
        thrust_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>(
            "/usv/control/thrusters", 10);
        
        double control_rate = get_parameter("control_rate").as_double();
        control_timer_ = create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(1000.0 / control_rate)),
            [this]() { controlLoop(); });
        
        RCLCPP_INFO(get_logger(), "Thruster controller initialized");
    }

private:
    void controlLoop() {
        auto wrench = controller_->getWrenchCommand();
        wrench_pub_->publish(wrench);
        
        auto thrusts = controller_->computeThrustCommands();
        std_msgs::msg::Float32MultiArray thrust_msg;
        thrust_msg.data = {static_cast<float>(thrusts[0]), static_cast<float>(thrusts[1])};
        thrust_pub_->publish(thrust_msg);
    }
    
    std::unique_ptr<usv_control::ThrusterController> controller_;
    
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr emergency_sub_;
    
    rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr thrust_pub_;
    
    rclcpp::TimerBase::SharedPtr control_timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ThrusterControllerNode>());
    rclcpp::shutdown();
    return 0;
}
