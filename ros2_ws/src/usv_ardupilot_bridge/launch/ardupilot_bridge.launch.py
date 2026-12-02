from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    fcu_url = LaunchConfiguration("fcu_url")
    gcs_url = LaunchConfiguration("gcs_url")

    bridge_cfg = PathJoinSubstitution(
        [FindPackageShare("usv_ardupilot_bridge"), "config", "mavros_ardupilot.yaml"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("fcu_url", default_value="udp://127.0.0.1:14550@14555"),
            DeclareLaunchArgument("gcs_url", default_value="udp://@127.0.0.1:14551"),
            Node(
                package="mavros",
                executable="mavros_node",
                name="mavros_node",
                parameters=[
                    bridge_cfg,
                    {
                        "use_sim_time": use_sim_time,
                        "fcu_url": fcu_url,
                        "gcs_url": gcs_url,
                    },
                ],
                output="screen",
            ),
            Node(
                package="usv_ardupilot_bridge",
                executable="ardupilot_bridge_node",
                name="ardupilot_bridge_node",
                parameters=[bridge_cfg, {"use_sim_time": use_sim_time}],
                output="screen",
            ),
        ]
    )
