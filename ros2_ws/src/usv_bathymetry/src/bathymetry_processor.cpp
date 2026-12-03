#include "usv_bathymetry/bathymetry_processor.hpp"
#include <pcl_conversions/pcl_conversions.h>
#include <cmath>
#include <algorithm>
#include <chrono>
#include <limits>

namespace usv_bathymetry {

BathymetryProcessor::BathymetryProcessor(const ProcessingParams& params)
    : params_(params)
    , current_position_(Eigen::Vector3f::Zero())
    , current_orientation_(Eigen::Quaternionf::Identity())
    , point_cloud_(new pcl::PointCloud<pcl::PointXYZI>())
    , grid_origin_x_(params.grid_origin_x)
    , grid_origin_y_(params.grid_origin_y)
{
    point_cloud_->reserve(1000000);
    
    grid_depths_.resize(params_.grid_width * params_.grid_height, 0.0f);
    grid_quality_.resize(params_.grid_width * params_.grid_height, 0.0f);
    grid_counts_.resize(params_.grid_width * params_.grid_height, 0);
    
#ifdef WITH_CUDA
    initCUDA();
#endif
}

BathymetryProcessor::~BathymetryProcessor() {
#ifdef WITH_CUDA
    cleanupCUDA();
#endif
}

void BathymetryProcessor::setSVP(const std::vector<float>& depths, const std::vector<float>& velocities) {
    svp_depths_ = depths;
    svp_velocities_ = velocities;
    
#ifdef WITH_CUDA
    if (cuda_initialized_ && d_svp_depths_ && d_svp_velocities_) {
        size_t count = std::min({depths.size(), velocities.size(),
                                 static_cast<size_t>(cuda::MAX_SVP_SAMPLES)});
        if (count > 0) {
            cudaMemcpyAsync(d_svp_depths_, depths.data(), count * sizeof(float), 
                            cudaMemcpyHostToDevice, cuda_stream_);
            cudaMemcpyAsync(d_svp_velocities_, velocities.data(), count * sizeof(float),
                            cudaMemcpyHostToDevice, cuda_stream_);
        }
    }
#endif
}

void BathymetryProcessor::setMotionData(const usv_msgs::msg::MRUData::SharedPtr mru) {
    current_roll_ = mru->roll;
    current_pitch_ = mru->pitch;
    current_heave_ = mru->heave;
    current_yaw_ = mru->heading;
    has_mru_ = true;
}

void BathymetryProcessor::setPosition(const nav_msgs::msg::Odometry::SharedPtr odom) {
    current_position_ = Eigen::Vector3f(
        odom->pose.pose.position.x,
        odom->pose.pose.position.y,
        odom->pose.pose.position.z
    );
    current_orientation_ = Eigen::Quaternionf(
        odom->pose.pose.orientation.w,
        odom->pose.pose.orientation.x,
        odom->pose.pose.orientation.y,
        odom->pose.pose.orientation.z
    );
    if (!has_mru_) {
        double qx = odom->pose.pose.orientation.x;
        double qy = odom->pose.pose.orientation.y;
        double qz = odom->pose.pose.orientation.z;
        double qw = odom->pose.pose.orientation.w;
        current_yaw_ = static_cast<float>(std::atan2(2.0 * (qw * qz + qx * qy),
                                                     1.0 - 2.0 * (qy * qy + qz * qz)));
    }
}

void BathymetryProcessor::processPing(const usv_msgs::msg::MBESPing::SharedPtr ping) {
    auto start = std::chrono::high_resolution_clock::now();
    
#ifdef WITH_CUDA
    if (cuda_initialized_) {
        processCUDAPipeline(ping);
    } else {
        processCPUPipeline(ping);
    }
#else
    processCPUPipeline(ping);
#endif
    
    auto end = std::chrono::high_resolution_clock::now();
    last_processing_time_ms_ = std::chrono::duration<float, std::milli>(end - start).count();
}

void BathymetryProcessor::processCPUPipeline(const usv_msgs::msg::MBESPing::SharedPtr ping) {
    const size_t num_beams = ping->num_beams;
    
    for (size_t i = 0; i < num_beams; ++i) {
        float range = ping->ranges[i];
        float angle = ping->beam_angles[i];
        float intensity = ping->intensities[i];
        
        float cr = std::cos(current_roll_);
        float sr = std::sin(current_roll_);
        float cp = std::cos(current_pitch_);
        float sp = std::sin(current_pitch_);
        float ch = std::cos(current_yaw_);
        float sh = std::sin(current_yaw_);
        
        float beam_y = range * std::sin(angle);
        float beam_z = -range * std::cos(angle);
        
        float y1 = beam_y * cr - beam_z * sr;
        float z1 = beam_y * sr + beam_z * cr;
        float x1 = z1 * sp;
        float z2 = z1 * cp;
        float x2 = x1 * ch - y1 * sh;
        float y2 = x1 * sh + y1 * ch;
        
        float world_x = current_position_.x() + x2;
        float world_y = current_position_.y() + y2;
        float world_z = current_position_.z() + z2;
        
        pcl::PointXYZI point;
        point.x = world_x;
        point.y = world_y;
        point.z = world_z;
        point.intensity = intensity;
        
        point_cloud_->points.push_back(point);
        
        int grid_x = static_cast<int>((world_x - grid_origin_x_) / params_.grid_resolution);
        int grid_y = static_cast<int>((world_y - grid_origin_y_) / params_.grid_resolution);
        
        if (grid_x >= 0 && grid_x < params_.grid_width && 
            grid_y >= 0 && grid_y < params_.grid_height) {
            size_t idx = grid_y * params_.grid_width + grid_x;
            grid_depths_[idx] += world_z;
            grid_counts_[idx]++;
            grid_quality_[idx] += 1.0f;
        }
    }
    
    total_points_ += num_beams;
}

#ifdef WITH_CUDA
void BathymetryProcessor::initCUDA() {
    cudaError_t err = cudaStreamCreate(&cuda_stream_);
    if (err != cudaSuccess) {
        return;
    }
    
    size_t raw_bytes = static_cast<size_t>(params_.num_beams) * 3 * sizeof(float);
    size_t beam_bytes = params_.num_beams * sizeof(cuda::BeamData);
    size_t point_bytes = params_.num_beams * sizeof(cuda::BathymetricPoint);
    size_t mask_bytes = params_.num_beams * sizeof(bool);
    size_t grid_bytes = params_.grid_width * params_.grid_height * sizeof(float);
    size_t grid_int_bytes = params_.grid_width * params_.grid_height * sizeof(int);
    size_t svp_bytes = cuda::MAX_SVP_SAMPLES * sizeof(float);
    
    cudaMalloc(&d_raw_, raw_bytes);
    cudaMalloc(&d_input_beams_, beam_bytes);
    cudaMalloc(&d_output_beams_, beam_bytes);
    cudaMalloc(&d_points_, point_bytes);
    cudaMalloc(&d_valid_mask_, mask_bytes);
    cudaMalloc(&d_grid_depths_, grid_bytes);
    cudaMalloc(&d_grid_quality_, grid_bytes);
    cudaMalloc(&d_grid_counts_, grid_int_bytes);
    cudaMalloc(&d_svp_depths_, svp_bytes);
    cudaMalloc(&d_svp_velocities_, svp_bytes);
    cudaMalloc(&d_position_, 3 * sizeof(float));
    
    cudaMemset(d_grid_depths_, 0, grid_bytes);
    cudaMemset(d_grid_quality_, 0, grid_bytes);
    cudaMemset(d_grid_counts_, 0, grid_int_bytes);
    
    cuda_initialized_ = true;
}

void BathymetryProcessor::cleanupCUDA() {
    if (cuda_initialized_) {
        cudaFree(d_raw_);
        cudaFree(d_input_beams_);
        cudaFree(d_output_beams_);
        cudaFree(d_points_);
        cudaFree(d_valid_mask_);
        cudaFree(d_grid_depths_);
        cudaFree(d_grid_quality_);
        cudaFree(d_grid_counts_);
        cudaFree(d_svp_depths_);
        cudaFree(d_svp_velocities_);
        cudaFree(d_position_);
        cudaStreamDestroy(cuda_stream_);
        cuda_initialized_ = false;
    }
}

void BathymetryProcessor::processCUDAPipeline(const usv_msgs::msg::MBESPing::SharedPtr ping) {
    const size_t num_beams = std::min({
        static_cast<size_t>(ping->num_beams),
        ping->ranges.size(),
        static_cast<size_t>(params_.num_beams)
    });
    if (num_beams == 0) {
        return;
    }
    
    std::vector<float> raw_data(num_beams * 3);
    for (size_t i = 0; i < num_beams; ++i) {
        raw_data[i] = static_cast<float>(ping->ranges[i]);
        raw_data[i + num_beams] = i < ping->intensities.size() ? static_cast<float>(ping->intensities[i]) : 0.0f;
        raw_data[i + 2 * num_beams] = i < ping->quality_flags.size() ? static_cast<float>(ping->quality_flags[i]) : 1.0f;
    }
    
    cudaMemcpyAsync(d_raw_, raw_data.data(), raw_data.size() * sizeof(float),
                    cudaMemcpyHostToDevice, cuda_stream_);
    
    cuda::launch_beam_forming(d_raw_, d_input_beams_, num_beams, cuda_stream_);
    
    cuda::MotionData motion{};
    motion.roll = current_roll_;
    motion.pitch = current_pitch_;
    motion.heave = current_heave_;
    // Yaw rotation of the across-track swath is applied in launch_svp_correction
    motion.heading = 0.0f;
    
    cuda::launch_motion_compensation(d_input_beams_, d_output_beams_, motion, 
                                      num_beams, cuda_stream_);
    
    float position[3] = {current_position_.x(), current_position_.y(), current_position_.z()};
    cudaMemcpyAsync(d_position_, position, 3 * sizeof(float), cudaMemcpyHostToDevice, cuda_stream_);
    
    cuda::SVPProfile svp;
    svp.depths = d_svp_depths_;
    svp.velocities = d_svp_velocities_;
    svp.num_samples = static_cast<int>(std::min({
        svp_depths_.size(),
        svp_velocities_.size(),
        static_cast<size_t>(cuda::MAX_SVP_SAMPLES)
    }));
    
    cuda::launch_svp_correction(d_output_beams_, d_points_, svp, d_position_, 
                                 num_beams, current_yaw_, cuda_stream_);
    
    cuda::launch_outlier_filter(d_points_, d_valid_mask_, num_beams, 
                                 params_.outlier_threshold_sigma, cuda_stream_);
    
    cuda::GridParams grid_params;
    grid_params.origin_x = grid_origin_x_;
    grid_params.origin_y = grid_origin_y_;
    grid_params.resolution = params_.grid_resolution;
    grid_params.width = params_.grid_width;
    grid_params.height = params_.grid_height;
    
    cuda::launch_grid_generation(d_points_, d_valid_mask_, d_grid_depths_, 
                                  d_grid_quality_, d_grid_counts_, grid_params,
                                  num_beams, cuda_stream_);
    
    std::vector<cuda::BathymetricPoint> h_points(num_beams);
    cudaMemcpyAsync(h_points.data(), d_points_, num_beams * sizeof(cuda::BathymetricPoint),
                    cudaMemcpyDeviceToHost, cuda_stream_);
    
    cudaStreamSynchronize(cuda_stream_);
    
    for (size_t i = 0; i < num_beams; ++i) {
        pcl::PointXYZI point;
        point.x = h_points[i].x;
        point.y = h_points[i].y;
        point.z = h_points[i].z;
        point.intensity = h_points[i].intensity;
        point_cloud_->points.push_back(point);
    }
    
    total_points_ += num_beams;
}
#endif

sensor_msgs::msg::PointCloud2 BathymetryProcessor::getPointCloud() const {
    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(*point_cloud_, msg);
    msg.header.frame_id = "world";
    msg.header.stamp = rclcpp::Clock().now();
    return msg;
}

usv_msgs::msg::BathymetricGrid BathymetryProcessor::getGrid() const {
    usv_msgs::msg::BathymetricGrid msg;
    msg.header.frame_id = "world";
    msg.header.stamp = rclcpp::Clock().now();
    msg.origin_x = grid_origin_x_;
    msg.origin_y = grid_origin_y_;
    msg.resolution = params_.grid_resolution;
    msg.width = params_.grid_width;
    msg.height = params_.grid_height;
    
    const size_t grid_cells = static_cast<size_t>(params_.grid_width) * params_.grid_height;
    msg.depths.resize(grid_cells);
    msg.quality.resize(grid_cells);
    
    const std::vector<float>* depths_src = &grid_depths_;
    const std::vector<float>* quality_src = &grid_quality_;
    const std::vector<int>* counts_src = &grid_counts_;
    
#ifdef WITH_CUDA
    std::vector<float> h_grid_depths;
    std::vector<float> h_grid_quality;
    std::vector<int> h_grid_counts;
    if (cuda_initialized_) {
        h_grid_depths.resize(grid_cells, 0.0f);
        h_grid_quality.resize(grid_cells, 0.0f);
        h_grid_counts.resize(grid_cells, 0);
        cudaStreamSynchronize(cuda_stream_);
        cudaMemcpy(h_grid_depths.data(), d_grid_depths_, grid_cells * sizeof(float), cudaMemcpyDeviceToHost);
        cudaMemcpy(h_grid_quality.data(), d_grid_quality_, grid_cells * sizeof(float), cudaMemcpyDeviceToHost);
        cudaMemcpy(h_grid_counts.data(), d_grid_counts_, grid_cells * sizeof(int), cudaMemcpyDeviceToHost);
        depths_src = &h_grid_depths;
        quality_src = &h_grid_quality;
        counts_src = &h_grid_counts;
    }
#endif
    
    for (size_t i = 0; i < counts_src->size(); ++i) {
        if ((*counts_src)[i] > 0) {
            msg.depths[i] = (*depths_src)[i] / (*counts_src)[i];
            msg.quality[i] = (*quality_src)[i] / (*counts_src)[i];
        } else {
            msg.depths[i] = std::numeric_limits<float>::quiet_NaN();
            msg.quality[i] = 0.0f;
        }
    }
    
    msg.valid_count = std::count_if(counts_src->begin(), counts_src->end(), 
                                     [](int c) { return c > 0; });
    msg.coverage_percent = counts_src->empty() ? 0.0f : (100.0f * msg.valid_count / counts_src->size());
    
    return msg;
}

}
