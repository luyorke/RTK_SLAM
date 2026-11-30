import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_sim = get_package_share_directory("quadruped_sim_bringup")
    pkg_gazebo = get_package_share_directory("gazebo_ros")

    gui = LaunchConfiguration("gui")
    degrader_cfg = LaunchConfiguration("degrader_config")
    gt_log_path = LaunchConfiguration("gt_log_path")
    run_patrol = LaunchConfiguration("run_patrol")
    lidar_h_samples = LaunchConfiguration("lidar_h_samples")

    urdf_path = os.path.join(pkg_sim, "urdf", "go2_rtk_lidar.xacro")
    world_path = os.path.join(pkg_sim, "worlds", "rtk_4zone_campus.world")
    robot_desc = ParameterValue(
        Command([
            "xacro ", urdf_path,
            " lidar_h_samples:=", lidar_h_samples,
            " lidar_v_samples:=40",
        ]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument(
            "degrader_config",
            default_value="/mnt/d/RTK_SLAM/configs/sim_degrader_4zone.yaml",
        ),
        DeclareLaunchArgument("gt_log_path", default_value=""),
        DeclareLaunchArgument("run_patrol", default_value="true"),
        DeclareLaunchArgument("lidar_h_samples", default_value="360"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_gazebo, "launch", "gzserver.launch.py")
            ),
            launch_arguments={"world": world_path}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_gazebo, "launch", "gzclient.launch.py")
            ),
            condition=IfCondition(gui),
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_desc, "use_sim_time": True}],
        ),
        Node(
            package="gazebo_ros",
            executable="spawn_entity.py",
            arguments=[
                "-topic", "robot_description",
                "-entity", "go2_rtk_quadruped",
                "-x", "0.0", "-y", "0.0", "-z", "0.36",
            ],
            output="screen",
        ),
        Node(
            package="rtk_sim_degrader",
            executable="degrader_node",
            name="rtk_sim_degrader",
            output="screen",
            parameters=[{
                "use_sim_time": True,
                "config_file": degrader_cfg,
                "gt_topic": "/sim/ground_truth/odom",
                "fix_topic": "/gnss/fix",
                "gt_log_path": gt_log_path,
            }],
        ),
        Node(
            package="quadruped_sim_bringup",
            executable="patrol_waypoints.py",
            name="patrol_waypoints",
            output="screen",
            condition=IfCondition(run_patrol),
            parameters=[{"use_sim_time": True}],
        ),
    ])
