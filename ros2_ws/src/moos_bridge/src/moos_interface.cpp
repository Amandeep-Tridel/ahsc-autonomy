#include "moos_bridge/moos_interface.hpp"
#include <sstream>
#include <cmath>

namespace moos_bridge {

MOOSInterface::MOOSInterface(const MOOSConfig& config)
    : config_(config)
    , running_(false)
    , nav_x_(0.0)
    , nav_y_(0.0)
    , nav_heading_(0.0)
    , nav_speed_(0.0)
    , vehicle_state_(STANDBY)
{
    mission_status_.state = usv_msgs::msg::MissionStatus::STATE_STANDBY;
    mission_status_.state_name = "STANDBY";
}

MOOSInterface::~MOOSInterface() {
    shutdown();
}

bool MOOSInterface::initialize() {
    running_ = true;
    return true;
}

void MOOSInterface::spin() {
    if (!running_) return;
    processMOOSMessages();
    updateMissionState();
}

void MOOSInterface::shutdown() {
    running_ = false;
}

void MOOSInterface::publishToMOOS(const std::string& var, const std::string& value) {
    RCLCPP_DEBUG(rclcpp::get_logger("moos_bridge"), 
                 "Publishing to MOOS: %s = %s", var.c_str(), value.c_str());
}

void MOOSInterface::publishToMOOS(const std::string& var, double value) {
    publishToMOOS(var, std::to_string(value));
}

void MOOSInterface::registerCallback(const std::string& var, MOOSCallback callback) {
    callbacks_[var].push_back(callback);
}

void MOOSInterface::setNavPosition(double x, double y) {
    nav_x_ = x;
    nav_y_ = y;
    publishToMOOS(config_.subscribe_nav_x, x);
    publishToMOOS(config_.subscribe_nav_y, y);
}

void MOOSInterface::setNavHeading(double heading) {
    nav_heading_ = heading;
    publishToMOOS(config_.subscribe_nav_heading, heading);
}

void MOOSInterface::setNavSpeed(double speed) {
    nav_speed_ = speed;
    publishToMOOS(config_.subscribe_nav_speed, speed);
}

void MOOSInterface::setVehicleState(int state) {
    vehicle_state_ = state;
    publishToMOOS(config_.subscribe_vehicle_state, state);
}

void MOOSInterface::receiveWaypoint(const std::string& name, double x, double y) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = rclcpp::Clock().now();
    pose.header.frame_id = "map";
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    pose.pose.position.z = 0;
    pose.pose.orientation.w = 1.0;
    
    current_path_.header = pose.header;
    current_path_.poses.push_back(pose);
    
    mission_status_.waypoints_total = current_path_.poses.size();
    
    for (auto& cb : callbacks_[config_.publish_wpt_name]) {
        cb(config_.publish_wpt_name, name);
    }
}

void MOOSInterface::receiveDeploy(bool deploy) {
    if (deploy) {
        mission_status_.state = usv_msgs::msg::MissionStatus::STATE_TRANSIT;
        mission_status_.state_name = "TRANSIT";
        vehicle_state_ = TRANSIT;
    }
    
    for (auto& cb : callbacks_[config_.publish_deploy]) {
        cb(config_.publish_deploy, deploy ? "true" : "false");
    }
}

void MOOSInterface::receiveBehavior(const std::string& behavior) {
    mission_status_.current_behavior = behavior;
    
    if (behavior.find("Survey") != std::string::npos) {
        mission_status_.state = usv_msgs::msg::MissionStatus::STATE_SURVEY;
        mission_status_.state_name = "SURVEY";
        vehicle_state_ = SURVEY;
    } else if (behavior.find("Avoid") != std::string::npos) {
        mission_status_.state = usv_msgs::msg::MissionStatus::STATE_AVOIDING;
        mission_status_.state_name = "AVOIDING";
        vehicle_state_ = AVOIDING;
    } else if (behavior.find("Return") != std::string::npos) {
        mission_status_.state = usv_msgs::msg::MissionStatus::STATE_RETURNING;
        mission_status_.state_name = "RETURNING";
        vehicle_state_ = RETURNING;
    } else if (behavior.find("StationKeep") != std::string::npos) {
        mission_status_.state = usv_msgs::msg::MissionStatus::STATE_STATION_KEEP;
        mission_status_.state_name = "STATION_KEEP";
        vehicle_state_ = STATION_KEEP;
    }
}

void MOOSInterface::processMOOSMessages() {
}

void MOOSInterface::updateMissionState() {
    mission_status_.header.stamp = rclcpp::Clock().now();
    mission_status_.current_speed = nav_speed_;
}

}
