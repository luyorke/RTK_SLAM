from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config_file = LaunchConfiguration("config_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    output_dir = LaunchConfiguration("output_dir")
    enable_rtk = LaunchConfiguration("enable_rtk")
    enable_lever_arm = LaunchConfiguration("enable_lever_arm")
    enable_outlier_gating = LaunchConfiguration("enable_outlier_gating")
    enable_loop_closure = LaunchConfiguration("enable_loop_closure")
    use_float = LaunchConfiguration("use_float")

    return LaunchDescription([
        DeclareLaunchArgument("config_file", description="Path to unified RTK-SLAM YAML profile"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("output_dir", default_value=""),
        DeclareLaunchArgument("enable_rtk", default_value="true"),
        DeclareLaunchArgument("enable_lever_arm", default_value="true"),
        DeclareLaunchArgument("enable_outlier_gating", default_value="true"),
        DeclareLaunchArgument("enable_loop_closure", default_value="true"),
        DeclareLaunchArgument("use_float", default_value="true"),
        Node(
            package="fast_lio",
            executable="fastlio_mapping",
            name="fast_lio",
            output="screen",
            parameters=[config_file, {"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}],
        ),
        Node(
            package="rtk_slam_backend",
            executable="rtk_slam_backend_node",
            name="rtk_slam_backend",
            output="screen",
            parameters=[
                config_file,
                {
                    "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                    "output.dir": output_dir,
                    "backend.enable_rtk": ParameterValue(enable_rtk, value_type=bool),
                    "backend.enable_lever_arm": ParameterValue(enable_lever_arm, value_type=bool),
                    "backend.enable_outlier_gating": ParameterValue(enable_outlier_gating, value_type=bool),
                    "backend.enable_loop_closure": ParameterValue(enable_loop_closure, value_type=bool),
                    "backend.use_float": ParameterValue(use_float, value_type=bool),
                },
            ],
        ),
    ])
