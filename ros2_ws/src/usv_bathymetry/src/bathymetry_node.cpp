#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <usv_msgs/msg/mbes_ping.hpp>
#include <usv_msgs/msg/mru_data.hpp>
#include <usv_msgs/msg/svp_data.hpp>
#include <usv_msgs/msg/bathymetric_grid.hpp>
#include <usv_msgs/msg/mission_status.hpp>
#include <chrono>
#include <memory>
#include "usv_bathymetry/bathymetry_processor.hpp"

class BathymetryNode : public rclcpp::Node {
public:
    BathymetryNode() : Node("bathymetry_node") {
        declare_parameter("num_beams", 512);
        declare_parameter("swath_angle_deg", 120.0);
        declare_parameter("grid_resolution", 0.5);
        declare_parameter("grid_width", 1000);
        declare_parameter("grid_height", 1000);
        declare_parameter("grid_origin_x", 0.0);
        declare_parameter("grid_origin_y", 0.0);
        declare_parameter("outlier_threshold_sigma", 3.0);
        
        usv_bathymetry::ProcessingParams params;
        params.num_beams = get_parameter("num_beams").as_int();
        params.swath_angle_deg = get_parameter("swath_angle_deg").as_double();
        params.grid_resolution = get_parameter("grid_resolution").as_double();
        params.grid_width = get_parameter("grid_width").as_int();
        params.grid_height = get_parameter("grid_height").as_int();
        params.grid_origin_x = static_cast<float>(get_parameter("grid_origin_x").as_double());
        params.grid_origin_y = static_cast<float>(get_parameter("grid_origin_y").as_double());
        params.outlier_threshold_sigma = get_parameter("outlier_threshold_sigma").as_double();
        
        processor_ = std::make_unique<usv_bathymetry::BathymetryProcessor>(params);
        
        mbes_sub_ = create_subscription<usv_msgs::msg::MBESPing>(
            "/usv/sensors/mbes", rclcpp::SensorDataQoS(),
            [this](const usv_msgs::msg::MBESPing::SharedPtr msg) {
                processor_->processPing(msg);
                processing_count_++;
            });
        
        mru_sub_ = create_subscription<usv_msgs::msg::MRUData>(
            "/usv/sensors/mru", rclcpp::SensorDataQoS(),
            [this](const usv_msgs::msg::MRUData::SharedPtr msg) {
                processor_->setMotionData(msg);
            });
        
        svp_sub_ = create_subscription<usv_msgs::msg::SVPData>(
            "/usv/sensors/svp", rclcpp::SensorDataQoS(),
            [this](const usv_msgs::msg::SVPData::SharedPtr msg) {
                std::vector<float> depths(msg->depth_samples.begin(), msg->depth_samples.end());
                std::vector<float> velocities(msg->velocity_samples.begin(), msg->velocity_samples.end());
                processor_->setSVP(depths, velocities);
            });
        
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            "/usv/navigation/odometry", rclcpp::SensorDataQoS(),
            [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
                processor_->setPosition(msg);
            });
        
        pointcloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
            "/usv/bathymetry/pointcloud", 10);
        
        grid_pub_ = create_publisher<usv_msgs::msg::BathymetricGrid>(
            "/usv/bathymetry/grid", 10);
        
        status_pub_ = create_publisher<usv_msgs::msg::MissionStatus>(
            "/usv/bathymetry/status", 10);
        
        publish_timer_ = create_wall_timer(
            std::chrono::milliseconds(100),
            [this]() {
                pointcloud_pub_->publish(processor_->getPointCloud());
                const auto grid = processor_->getGrid();
                grid_pub_->publish(grid);
                publishStatus(grid.coverage_percent);
            });
        
        RCLCPP_INFO(get_logger(), "Bathymetry node initialized (backend=%s)",
                    processor_->isCudaEnabled() ? "CUDA" : "CPU");
    }

private:
    void publishStatus(float coverage_percent) {
        usv_msgs::msg::MissionStatus status;
        status.header.stamp = now();
        status.distance_traveled = 0.0;
        status.current_speed = 0.0;
        status.survey_area_coverage = coverage_percent;
        status.state_name = "SURVEY";
        status.current_behavior = "bathymetry_processing";
        
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
            "Processed %d points, coverage: %.1f%%, last ping: %.2f ms",
            processor_->getTotalPointsProcessed(),
            status.survey_area_coverage,
            processor_->getLastProcessingTime());
        
        status_pub_->publish(status);
    }
    
    std::unique_ptr<usv_bathymetry::BathymetryProcessor> processor_;
    
    rclcpp::Subscription<usv_msgs::msg::MBESPing>::SharedPtr mbes_sub_;
    rclcpp::Subscription<usv_msgs::msg::MRUData>::SharedPtr mru_sub_;
    rclcpp::Subscription<usv_msgs::msg::SVPData>::SharedPtr svp_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_pub_;
    rclcpp::Publisher<usv_msgs::msg::BathymetricGrid>::SharedPtr grid_pub_;
    rclcpp::Publisher<usv_msgs::msg::MissionStatus>::SharedPtr status_pub_;
    
    rclcpp::TimerBase::SharedPtr publish_timer_;
    
    int processing_count_ = 0;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<BathymetryNode>());
    rclcpp::shutdown();
    return 0;
}
