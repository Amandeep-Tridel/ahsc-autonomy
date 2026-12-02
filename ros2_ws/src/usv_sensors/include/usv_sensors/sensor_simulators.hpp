#pragma once

#include <rclcpp/rclcpp.hpp>
#include <usv_msgs/msg/mbes_ping.hpp>
#include <usv_msgs/msg/dvl_data.hpp>
#include <usv_msgs/msg/mru_data.hpp>
#include <usv_msgs/msg/svp_data.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <random>
#include <cmath>

namespace usv_sensors {

struct MBESConfig {
    int num_beams = 512;
    double frequency = 400000.0;
    double max_range = 200.0;
    double min_range = 0.5;
    double swath_angle = 120.0;
    double update_rate = 5.0;
};

struct DVLConfig {
    double max_range = 200.0;
    double min_range = 0.3;
    double frequency = 300000.0;
    int num_beams = 4;
    double update_rate = 5.0;
};

class MESSimulator {
public:
    MESSimulator(const MBESConfig& config);
    
    usv_msgs::msg::MBESPing generatePing(
        const nav_msgs::msg::Odometry& odom,
        double water_depth);
    
private:
    MBESConfig config_;
    std::mt19937 rng_;
    std::normal_distribution<double> range_noise_;
    std::normal_distribution<double> intensity_noise_;
};

class DVLSimulator {
public:
    DVLSimulator(const DVLConfig& config);
    
    usv_msgs::msg::DVLData generateData(
        const nav_msgs::msg::Odometry& odom,
        double altitude);
    
private:
    DVLConfig config_;
    std::mt19937 rng_;
    std::normal_distribution<double> velocity_noise_;
    std::normal_distribution<double> altitude_noise_;
};

class MRUSimulator {
public:
    MRUSimulator(double update_rate = 100.0);
    
    usv_msgs::msg::MRUData generateData(
        const nav_msgs::msg::Odometry& odom);
    
private:
    double update_rate_;
    std::mt19937 rng_;
    std::normal_distribution<double> roll_pitch_noise_;
    std::normal_distribution<double> heave_noise_;
    double prev_roll_ = 0.0;
    double prev_pitch_ = 0.0;
};

class SVPSimulator {
public:
    SVPSimulator(double update_rate = 0.1);
    
    usv_msgs::msg::SVPData generateData(double surface_temp = 15.0);
    
private:
    double update_rate_;
    std::mt19937 rng_;
};

}
