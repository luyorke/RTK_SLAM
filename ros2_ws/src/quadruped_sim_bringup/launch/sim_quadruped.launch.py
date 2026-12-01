from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def robot_nodes(context, rig_dir):
    model = LaunchConfiguration("model").perform(context)
    mappings = {"lidar_h_samples": LaunchConfiguration("lidar_h_samples").perform(context)}
    legged = model == "champ_go2"
    actions = []
    if legged:
        go2 = Path(get_package_share_directory("go2_description"))
        robot = ET.fromstring(xacro.process_file(str(go2 / "xacro/robot.xacro")).toxml())
        # Replace the upstream IMU and noisy ground truth with the calibrated project rig.
        for target in ("link[@name='imu_link']", "joint[@name='imu_joint']",
                       "gazebo[@reference='imu_link']", "gazebo/plugin[@name='p3d_base_controller']/.."):
            robot.remove(robot.find(target))
        rig = xacro.process_file(str(rig_dir / "rtk_rig.xacro"), mappings=mappings)
        robot.extend(ET.fromstring(rig.toxml()))
        description = ET.tostring(robot, encoding="unicode")
        config = Path(get_package_share_directory("go2_config")) / "config"
        actions.append(Node(package="champ_base", executable="quadruped_controller_node",
                            parameters=[{"use_sim_time": True, "gazebo": True,
                                         "publish_joint_states": False, "publish_foot_contacts": False,
                                         "publish_joint_control": True, "urdf": description,
                                         "joint_controller_topic": "joint_group_effort_controller/joint_trajectory"},
                                        *(str(config / part / (part + ".yaml"))
                                          for part in ("joints", "links", "gait"))],
                            remappings=[("cmd_vel/smooth", "/cmd_vel")]))
        actions.append(Node(package="controller_manager", executable="spawner",
                            arguments=["joint_states_controller", "joint_group_effort_controller",
                                       "--controller-manager-timeout", "120"]))
    else:
        description = xacro.process_file(str(rig_dir / "go2_rtk_lidar.xacro"), mappings=mappings).toxml()

    actions.extend([
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": ParameterValue(description, value_type=str),
                          "use_sim_time": True}]),
        Node(package="gazebo_ros", executable="spawn_entity.py", output="screen",
             arguments=["-topic", "robot_description", "-entity", model, "-z", "0.275" if legged else "0.36"]),
        Node(package="quadruped_sim_bringup", executable="patrol_waypoints.py",
             condition=IfCondition(LaunchConfiguration("run_patrol")), output="screen",
             parameters=[{"use_sim_time": True, "linear_speed": 0.28 if legged else 1.1,
                          "pose_source": LaunchConfiguration("pose_source"),
                          "startup_wait_s": 10.0 if legged else 3.0}]),
    ])
    return actions


def generate_launch_description():
    sim = Path(get_package_share_directory("quadruped_sim_bringup"))
    gazebo = Path(get_package_share_directory("gazebo_ros")) / "launch"
    return LaunchDescription([
        DeclareLaunchArgument("model", default_value="wheeled_proxy", choices=["wheeled_proxy", "champ_go2"]),
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument("degrader_config", default_value="/mnt/d/RTK_SLAM/configs/sim_degrader_4zone.yaml"),
        DeclareLaunchArgument("quality_transitions", default_value="false"),
        DeclareLaunchArgument("gt_log_path", default_value=""),
        DeclareLaunchArgument("run_patrol", default_value="true"),
        DeclareLaunchArgument("pose_source", default_value="ground_truth", choices=["ground_truth", "slam_tf"]),
        DeclareLaunchArgument("lidar_h_samples", default_value="360"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gazebo / "gzserver.launch.py")),
                                 launch_arguments={"world": str(sim / "worlds/rtk_4zone_campus.world")}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gazebo / "gzclient.launch.py")),
                                 condition=IfCondition(LaunchConfiguration("gui"))),
        OpaqueFunction(function=robot_nodes, kwargs={"rig_dir": sim / "urdf"}),
        Node(package="rtk_sim_degrader", executable="degrader_node", name="rtk_sim_degrader", output="screen",
             parameters=[{"use_sim_time": True, "config_file": LaunchConfiguration("degrader_config"),
                          "quality_transitions": ParameterValue(LaunchConfiguration("quality_transitions"), value_type=bool),
                          "gt_log_path": ParameterValue(LaunchConfiguration("gt_log_path"), value_type=str)}]),
    ])
