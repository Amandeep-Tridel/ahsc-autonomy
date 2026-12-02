from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    enable_ardupilot = LaunchConfiguration("enable_ardupilot")

    ekf_params = PathJoinSubstitution(
        [FindPackageShare("usv_navigation"), "config", "ekf_params.yaml"]
    )
    ardupilot_launch = PathJoinSubstitution(
        [FindPackageShare("usv_ardupilot_bridge"), "launch", "ardupilot_bridge.launch.py"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("enable_ardupilot", default_value="true"),
            Node(
                package="usv_vrx_integration",
                executable="vrx_topic_bridge_node",
                name="vrx_topic_bridge_node",
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        # Disable direct VRX thrust when ArduPilot SITL drives the Gazebo JSON backend
                        "use_direct_thrusters": False,
                    }
                ],
                output="screen",
            ),
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_filter_node",
                parameters=[ekf_params, {"use_sim_time": use_sim_time}],
                output="screen",
            ),
            Node(
                package="usv_control",
                executable="survey_controller",
                name="survey_controller",
                parameters=[{"use_sim_time": use_sim_time}],
                output="screen",
            ),
            Node(
                package="usv_obstacle",
                executable="obstacle_avoidance_node",
                name="obstacle_avoidance",
                parameters=[{"use_sim_time": use_sim_time, "safety_radius": 15.0}],
                output="screen",
            ),
            Node(
                package="usv_safety",
                executable="safety_monitor_node",
                name="safety_monitor",
                parameters=[{"use_sim_time": use_sim_time}],
                output="screen",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(ardupilot_launch),
                condition=IfCondition(enable_ardupilot),
                launch_arguments={"use_sim_time": use_sim_time}.items(),
            ),
        ]
    )
