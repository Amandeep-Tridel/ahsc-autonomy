#include "usv_sensors/sensor_simulators.hpp"
#include <algorithm>
#include <cmath>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

namespace usv_sensors {

MESSimulator::MESSimulator(const MBESConfig& config)
    : config_(config)
    , rng_(std::random_device{}())
    , range_noise_(0.0, 0.02)
    , intensity_noise_(0.0, 5.0)
{
}

usv_msgs::msg::MBESPing MESSimulator::generatePing(
    const nav_msgs::msg::Odometry& odom,
    double water_depth)
{
    usv_msgs::msg::MBESPing ping;
    ping.header.stamp = rclcpp::Clock().now();
    ping.header.frame_id = "mbes_link";
    
    ping.num_beams = config_.num_beams;
    ping.frequency = config_.frequency;
    ping.swath_angle = config_.swath_angle * M_PI / 180.0;
    ping.sound_velocity = 1500.0;
    ping.sample_rate = config_.frequency;
    
    ping.ranges.resize(config_.num_beams);
    ping.beam_angles.resize(config_.num_beams);
    ping.intensities.resize(config_.num_beams);
    ping.quality_flags.resize(config_.num_beams);
    
    double half_swath = (config_.swath_angle * M_PI / 180.0) / 2.0;
    
    for (int i = 0; i < config_.num_beams; ++i) {
        double angle = -half_swath + (2.0 * half_swath * i) / (config_.num_beams - 1);
        ping.beam_angles[i] = angle;
        
        double vessel_depth = 0.0;
        double beam_depth = vessel_depth + std::tan(angle) * 10.0;
        double total_depth = water_depth + beam_depth;
        
        if (total_depth > 0) {
            double range = total_depth / std::cos(angle);
            range += range_noise_(rng_) * range;
            
            ping.ranges[i] = std::clamp(range, config_.min_range, config_.max_range);
            ping.intensities[i] = -20.0 * std::log10(ping.ranges[i]) + intensity_noise_(rng_);
            ping.quality_flags[i] = 1.0;
        } else {
            ping.ranges[i] = config_.max_range;
            ping.intensities[i] = 0.0;
            ping.quality_flags[i] = 0.0;
        }
    }
    
    return ping;
}

DVLSimulator::DVLSimulator(const DVLConfig& config)
    : config_(config)
    , rng_(std::random_device{}())
    , velocity_noise_(0.0, 0.01)
    , altitude_noise_(0.0, 0.05)
{
}

usv_msgs::msg::DVLData DVLSimulator::generateData(
    const nav_msgs::msg::Odometry& odom,
    double altitude)
{
    usv_msgs::msg::DVLData data;
    data.header.stamp = rclcpp::Clock().now();
    data.header.frame_id = "dvl_link";
    
    data.velocity_x = odom.twist.twist.linear.x + velocity_noise_(rng_);
    data.velocity_y = odom.twist.twist.linear.y + velocity_noise_(rng_);
    data.velocity_z = odom.twist.twist.linear.z + velocity_noise_(rng_);
    
    data.velocity_bottom_x = data.velocity_x;
    data.velocity_bottom_y = data.velocity_y;
    data.velocity_bottom_z = data.velocity_z;
    
    data.altitude = altitude + altitude_noise_(rng_);
    data.figure_of_merit = 0.5f;
    data.bottom_lock = (altitude < config_.max_range && altitude > config_.min_range);
    
    data.beam_ranges.resize(config_.num_beams);
    for (int i = 0; i < config_.num_beams; ++i) {
        data.beam_ranges[i] = altitude + altitude_noise_(rng_);
    }
    
    return data;
}

MRUSimulator::MRUSimulator(double update_rate)
    : update_rate_(update_rate)
    , rng_(std::random_device{}())
    , roll_pitch_noise_(0.0, 0.001)
    , heave_noise_(0.0, 0.005)
{
}

usv_msgs::msg::MRUData MRUSimulator::generateData(
    const nav_msgs::msg::Odometry& odom)
{
    usv_msgs::msg::MRUData data;
    data.header.stamp = rclcpp::Clock().now();
    data.header.frame_id = "imu_link";
    
    tf2::Quaternion q(
        odom.pose.pose.orientation.x,
        odom.pose.pose.orientation.y,
        odom.pose.pose.orientation.z,
        odom.pose.pose.orientation.w
    );
    tf2::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);
    
    data.roll = roll + roll_pitch_noise_(rng_);
    data.pitch = pitch + roll_pitch_noise_(rng_);
    data.heading = yaw;
    data.heave = odom.pose.pose.position.z + heave_noise_(rng_);
    
    data.roll_rate = odom.twist.twist.angular.x;
    data.pitch_rate = odom.twist.twist.angular.y;
    data.heading_rate = odom.twist.twist.angular.z;
    data.heave_rate = odom.twist.twist.linear.z;
    
    prev_roll_ = data.roll;
    prev_pitch_ = data.pitch;
    
    return data;
}

SVPSimulator::SVPSimulator(double update_rate)
    : update_rate_(update_rate)
    , rng_(std::random_device{}())
{
}

usv_msgs::msg::SVPData SVPSimulator::generateData(double surface_temp)
{
    usv_msgs::msg::SVPData data;
    data.header.stamp = rclcpp::Clock().now();
    data.header.frame_id = "svp_link";
    
    data.temperature = surface_temp;
    data.pressure = 101325.0;
    data.conductivity = 4.0;
    data.salinity = 35.0;
    
    data.depth_samples = {0, 5, 10, 20, 30, 50, 75, 100, 150, 200};
    data.velocity_samples.clear();
    
    for (auto depth : data.depth_samples) {
        double temp = surface_temp - 0.1 * depth;
        double vel = 1449.2 + 4.6 * temp - 0.055 * temp * temp + 0.00029 * temp * temp * temp
                   + (1.34 - 0.010 * temp) * (data.salinity - 35.0) + 0.016 * depth;
        data.velocity_samples.push_back(vel);
    }
    
    return data;
}

}
