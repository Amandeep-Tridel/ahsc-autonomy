#include <rclcpp/rclcpp.hpp>
#include <usv_msgs/msg/battery_status.hpp>
#include <usv_msgs/msg/system_status.hpp>
#include <std_msgs/msg/string.hpp>
#include <chrono>
#include <cmath>
#include <memory>

class PowerManagement : public rclcpp::Node {
public:
    PowerManagement() : Node("power_management") {
        declare_parameter("battery_capacity_wh", 10000.0);
        declare_parameter("critical_soc", 20.0);
        declare_parameter("low_soc", 40.0);
        declare_parameter("economy_soc", 60.0);
        declare_parameter("nominal_voltage", 48.0);
        declare_parameter("update_rate", 1.0);
        declare_parameter("discharge_rate", 0.01);
        declare_parameter("auto_reset_soc", false);
        
        battery_capacity_ = get_parameter("battery_capacity_wh").as_double();
        critical_soc_ = get_parameter("critical_soc").as_double();
        low_soc_ = get_parameter("low_soc").as_double();
        economy_soc_ = get_parameter("economy_soc").as_double();
        nominal_voltage_ = get_parameter("nominal_voltage").as_double();
        discharge_rate_ = get_parameter("discharge_rate").as_double();
        auto_reset_soc_ = get_parameter("auto_reset_soc").as_bool();
        
        battery_pub_ = create_publisher<usv_msgs::msg::BatteryStatus>(
            "/usv/system/battery", 10);
        status_pub_ = create_publisher<usv_msgs::msg::SystemStatus>(
            "/usv/system/status", 10);
        mode_pub_ = create_publisher<std_msgs::msg::String>(
            "/usv/power/mode", 10);
        
        double update_rate = get_parameter("update_rate").as_double();
        update_timer_ = create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(1000.0 / update_rate)),
            [this]() { updateLoop(); });
        
        soc_ = 100.0;
        
        updateLoop();
        
        RCLCPP_INFO(get_logger(), "Power management initialized");
    }

private:
    void updateLoop() {
        soc_ -= discharge_rate_ * (1.0 + 0.5 * (100.0 - soc_) / 100.0);
        if (soc_ < 5.0) {
            soc_ = auto_reset_soc_ ? 100.0 : 5.0;
        }
        
        usv_msgs::msg::BatteryStatus battery;
        battery.header.stamp = now();
        battery.voltage = nominal_voltage_ * (0.85 + 0.15 * soc_ / 100.0);
        battery.current = 15.0 + 5.0 * (100.0 - soc_) / 100.0;
        battery.power = battery.voltage * battery.current;
        battery.state_of_charge = soc_;
        battery.state_of_health = 95.0;
        battery.temperature = 25.0 + 5.0 * std::sin(now().seconds() * 0.01);
        battery.remaining_capacity = battery_capacity_ * soc_ / 100.0;
        battery.full_charge_capacity = battery_capacity_ * 0.95;
        battery.estimated_runtime = 3600.0 * battery.remaining_capacity / (battery.power + 0.1);
        battery.healthy = soc_ > critical_soc_;
        battery_pub_->publish(battery);
        
        usv_msgs::msg::SystemStatus status;
        status.header.stamp = now();
        status.cpu_usage = 30.0 + 20.0 * std::sin(now().seconds() * 0.1);
        status.gpu_usage = 50.0 + 30.0 * std::sin(now().seconds() * 0.05);
        status.memory_usage = 40.0;
        status.cpu_temp = 45.0 + 10.0 * status.cpu_usage / 100.0;
        status.gpu_temp = 50.0 + 15.0 * status.gpu_usage / 100.0;
        status_pub_->publish(status);
        
        std_msgs::msg::String mode;
        if (soc_ < critical_soc_) {
            mode.data = "CRITICAL";
        } else if (soc_ < low_soc_) {
            mode.data = "LOW_POWER";
        } else if (soc_ < economy_soc_) {
            mode.data = "ECONOMY";
        } else {
            mode.data = "NORMAL";
        }
        mode_pub_->publish(mode);
        
        if (soc_ < low_soc_) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 30000,
                "Battery low: %.1f%%, mode: %s", soc_, mode.data.c_str());
        }
    }
    
    double battery_capacity_;
    double critical_soc_;
    double low_soc_;
    double economy_soc_;
    double nominal_voltage_;
    double soc_;
    double discharge_rate_;
    bool auto_reset_soc_;
    
    rclcpp::Publisher<usv_msgs::msg::BatteryStatus>::SharedPtr battery_pub_;
    rclcpp::Publisher<usv_msgs::msg::SystemStatus>::SharedPtr status_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_pub_;
    rclcpp::TimerBase::SharedPtr update_timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PowerManagement>());
    rclcpp::shutdown();
    return 0;
}
