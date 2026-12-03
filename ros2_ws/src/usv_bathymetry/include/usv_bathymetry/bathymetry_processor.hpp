#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <usv_msgs/msg/mbes_ping.hpp>
#include <usv_msgs/msg/mru_data.hpp>
#include <usv_msgs/msg/svp_data.hpp>
#include <usv_msgs/msg/bathymetric_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <Eigen/Dense>
#include <memory>
#include <vector>

#ifdef WITH_CUDA
#include "usv_bathymetry/cuda_bathymetry.cuh"
#endif

namespace usv_bathymetry {

struct ProcessingParams {
    int num_beams = 512;
    float swath_angle_deg = 120.0f;
    float frequency = 400000.0f;
    float max_range = 200.0f;
    float outlier_threshold_sigma = 3.0f;
    float grid_resolution = 0.5f;
    int grid_width = 1000;
    int grid_height = 1000;
    float grid_origin_x = 0.0f;
    float grid_origin_y = 0.0f;
};

class BathymetryProcessor {
public:
    BathymetryProcessor(const ProcessingParams& params);
    ~BathymetryProcessor();
    
    void setSVP(const std::vector<float>& depths, const std::vector<float>& velocities);
    void setMotionData(const usv_msgs::msg::MRUData::SharedPtr mru);
    void setPosition(const nav_msgs::msg::Odometry::SharedPtr odom);
    
    void processPing(const usv_msgs::msg::MBESPing::SharedPtr ping);
    
    sensor_msgs::msg::PointCloud2 getPointCloud() const;
    usv_msgs::msg::BathymetricGrid getGrid() const;
    
    float getLastProcessingTime() const { return last_processing_time_ms_; }
    int getTotalPointsProcessed() const { return total_points_; }
    bool isCudaEnabled() const {
#ifdef WITH_CUDA
        return cuda_initialized_;
#else
        return false;
#endif
    }
    
private:
    void processCPUPipeline(const usv_msgs::msg::MBESPing::SharedPtr ping);
    
#ifdef WITH_CUDA
    void processCUDAPipeline(const usv_msgs::msg::MBESPing::SharedPtr ping);
#endif
    
    ProcessingParams params_;
    
    std::vector<float> svp_depths_;
    std::vector<float> svp_velocities_;
    
    Eigen::Vector3f current_position_;
    Eigen::Quaternionf current_orientation_;
    float current_roll_ = 0.0f;
    float current_pitch_ = 0.0f;
    float current_yaw_ = 0.0f;
    float current_heave_ = 0.0f;
    bool has_mru_ = false;
    
    pcl::PointCloud<pcl::PointXYZI>::Ptr point_cloud_;
    std::vector<float> grid_depths_;
    std::vector<float> grid_quality_;
    std::vector<int> grid_counts_;
    
    float grid_origin_x_ = 0.0f;
    float grid_origin_y_ = 0.0f;
    
    float last_processing_time_ms_ = 0.0f;
    int total_points_ = 0;
    
#ifdef WITH_CUDA
    cudaStream_t cuda_stream_;
    float* d_raw_ = nullptr;
    cuda::BeamData* d_input_beams_ = nullptr;
    cuda::BeamData* d_output_beams_ = nullptr;
    cuda::BathymetricPoint* d_points_ = nullptr;
    bool* d_valid_mask_ = nullptr;
    float* d_grid_depths_ = nullptr;
    float* d_grid_quality_ = nullptr;
    int* d_grid_counts_ = nullptr;
    float* d_svp_depths_ = nullptr;
    float* d_svp_velocities_ = nullptr;
    float* d_position_ = nullptr;
    
    bool cuda_initialized_ = false;
    void initCUDA();
    void cleanupCUDA();
#endif
};

}
