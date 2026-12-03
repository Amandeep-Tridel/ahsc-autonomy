from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    enable_rviz = LaunchConfiguration("enable_rviz")
    enable_necklink = LaunchConfiguration("enable_necklink")

    ekf_params = PathJoinSubstitution(
        [FindPackageShare("usv_navigation"), "config", "ekf_params.yaml"]
    )
    rviz_config = PathJoinSubstitution(
        [FindPackageShare("usv_description"), "config", "usv.rviz"]
    )
    urdf_file = PathJoinSubstitution(
        [FindPackageShare("usv_description"), "urdf", "usv.urdf.xacro"]
    )
    robot_description = Command(["xacro ", urdf_file])

    nodes = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            parameters=[
                {"use_sim_time": use_sim_time, "robot_description": robot_description}
            ],
            output="screen",
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="map_to_odom",
            arguments=["0", "0", "0", "0", "0", "0", "map", "odom"],
            parameters=[{"use_sim_time": use_sim_time}],
        ),
        Node(
            package="usv_sensors",
            executable="sensor_sim_node",
            name="sensor_sim_node",
            parameters=[{"use_sim_time": use_sim_time, "water_depth": 20.0}],
            output="screen",
        ),
        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            parameters=[ekf_params, {"use_sim_time": use_sim_time}],
            remappings=[("/odometry/filtered", "/usv/navigation/odometry")],
            output="screen",
        ),
        Node(
            package="usv_bathymetry",
            executable="bathymetry_node",
            name="bathymetry_node",
            parameters=[{"use_sim_time": use_sim_time}],
            output="screen",
        ),
        Node(
            package="usv_control",
            executable="thruster_controller",
            name="thruster_controller",
            parameters=[{"use_sim_time": use_sim_time}],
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
            parameters=[{"use_sim_time": use_sim_time, "safety_radius": 10.0}],
            output="screen",
        ),
        Node(
            package="usv_safety",
            executable="safety_monitor_node",
            name="safety_monitor",
            parameters=[{"use_sim_time": use_sim_time}],
            output="screen",
        ),
        Node(
            package="usv_safety",
            executable="power_management",
            name="power_management",
            parameters=[{"use_sim_time": use_sim_time}],
            output="screen",
        ),
        Node(
            package="usv_vrx_integration",
            executable="necklink_reflex_node",
            name="necklink_reflex_node",
            condition=IfCondition(enable_necklink),
            parameters=[{"use_sim_time": use_sim_time}],
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            condition=IfCondition(enable_rviz),
            arguments=["-d", rviz_config],
            parameters=[{"use_sim_time": use_sim_time}],
            output="screen",
        ),
    ]

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("enable_rviz", default_value="false"),
            DeclareLaunchArgument("enable_necklink", default_value="false"),
            GroupAction(nodes),
        ]
    )
