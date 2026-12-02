#pragma once

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <usv_msgs/msg/mission_status.hpp>
#include <usv_msgs/msg/obstacle_array.hpp>
#include <string>
#include <vector>
#include <map>
#include <functional>

namespace moos_bridge {

struct MOOSConfig {
    std::string moos_community = "AHSC_USV";
    std::string moos_app_name = "pROSBridge";
    double tick_rate = 10.0;
    
    std::string subscribe_nav_x = "NAV_X";
    std::string subscribe_nav_y = "NAV_Y";
    std::string subscribe_nav_heading = "NAV_HEADING";
    std::string subscribe_nav_speed = "NAV_SPEED";
    
    std::string publish_wpt_name = "WPT_NAME";
    std::string publish_wpt_x = "WPT_X";
    std::string publish_wpt_y = "WPT_Y";
    std::string publish_deploy = "DEPLOY";
    std::string publish_return = "RETURN";
    
    std::string subscribe_behavior = "BEHAVIOR";
    std::string subscribe_vehicle_state = "VEHICLE_STATE";
};

class MOOSInterface {
public:
    using MOOSCallback = std::function<void(const std::string&, const std::string&)>;
    
    MOOSInterface(const MOOSConfig& config);
    ~MOOSInterface();
    
    bool initialize();
    void spin();
    void shutdown();
    
    void publishToMOOS(const std::string& var, const std::string& value);
    void publishToMOOS(const std::string& var, double value);
    
    void registerCallback(const std::string& var, MOOSCallback callback);
    
    void setNavPosition(double x, double y);
    void setNavHeading(double heading);
    void setNavSpeed(double speed);
    void setVehicleState(int state);
    
    void receiveWaypoint(const std::string& name, double x, double y);
    void receiveDeploy(bool deploy);
    void receiveBehavior(const std::string& behavior);
    
    nav_msgs::msg::Path getCurrentPath() const { return current_path_; }
    usv_msgs::msg::MissionStatus getMissionStatus() const { return mission_status_; }
    
private:
    void processMOOSMessages();
    void updateMissionState();
    
    MOOSConfig config_;
    bool running_;
    
    std::map<std::string, std::vector<MOOSCallback>> callbacks_;
    
    double nav_x_;
    double nav_y_;
    double nav_heading_;
    double nav_speed_;
    int vehicle_state_;
    
    nav_msgs::msg::Path current_path_;
    usv_msgs::msg::MissionStatus mission_status_;
    
    enum VehicleState {
        STANDBY = 0,
        TRANSIT = 1,
        SURVEY = 2,
        AVOIDING = 3,
        RETURNING = 4,
        STATION_KEEP = 5,
        EMERGENCY = 6
    };
};

}
