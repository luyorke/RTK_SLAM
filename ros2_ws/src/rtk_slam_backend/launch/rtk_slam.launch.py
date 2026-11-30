from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config_file = LaunchConfiguration("config_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    output_dir = LaunchConfiguration("output_dir")

    return LaunchDescription([
        DeclareLaunchArgument("config_file", description="Path to unified RTK-SLAM YAML profile"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("output_dir", default_value=""),
        Node(
            package="fast_lio",
            executable="fastlio_mapping",
            name="fast_lio",
            output="screen",
            parameters=[config_file, {"use_sim_time": use_sim_time}],
        ),
        Node(
            package="rtk_slam_backend",
            executable="rtk_slam_backend_node",
            name="rtk_slam_backend",
            output="screen",
            parameters=[
                config_file,
                {"use_sim_time": use_sim_time, "output.dir": output_dir},
            ],
        ),
    ])
