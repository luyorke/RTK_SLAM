#!/usr/bin/env python3
"""ROS 2 node subscribing Gazebo ground-truth odom and publishing degraded /gnss/fix."""

from pathlib import Path
import numpy as np
import yaml

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix, NavSatStatus

from rtk_sim_degrader.degrader_core import RtkDegraderCore


def _quat_to_rot_matrix(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    n = np.linalg.norm([qx, qy, qz, qw])
    if n < 1e-12:
        return np.eye(3)
    x, y, z, w = qx / n, qy / n, qz / n, qw / n
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ], dtype=float)


class RtkDegraderNode(Node):
    def __init__(self):
        super().__init__("rtk_sim_degrader")
        self.declare_parameter("config_file", "")
        self.declare_parameter("quality_transitions", False)
        self.declare_parameter("gt_topic", "/sim/ground_truth/odom")
        self.declare_parameter("fix_topic", "/gnss/fix")
        self.declare_parameter("gt_log_path", "")

        cfg_path = self.get_parameter("config_file").get_parameter_value().string_value
        if not cfg_path:
            raise RuntimeError("rtk_sim_degrader requires parameter 'config_file'")
        cfg = yaml.safe_load(Path(cfg_path).read_text(encoding="utf-8"))

        self.core = RtkDegraderCore(cfg, self.get_parameter("quality_transitions").value)
        self.publish_period = 1.0 / max(0.5, float(cfg.get("publish_rate_hz", 5.0)))
        self.last_pub_stamp = -1e18

        self.gt_file = None
        gt_log_path = self.get_parameter("gt_log_path").get_parameter_value().string_value
        if gt_log_path:
            Path(gt_log_path).parent.mkdir(parents=True, exist_ok=True)
            self.gt_file = open(gt_log_path, "w", encoding="utf-8")

        gt_topic = self.get_parameter("gt_topic").get_parameter_value().string_value
        fix_topic = self.get_parameter("fix_topic").get_parameter_value().string_value

        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub_fix = self.create_publisher(NavSatFix, fix_topic, 20)
        self.sub_gt = self.create_subscription(Odometry, gt_topic, self._gt_cb, qos)
        self.get_logger().info(
            f"rtk_sim_degrader started: config={cfg_path}, gt={gt_topic} -> fix={fix_topic}"
        )

    def _gt_cb(self, msg: Odometry) -> None:
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        if self.gt_file is not None:
            self.gt_file.write(
                f"{stamp:.9f} {p.x:.6f} {p.y:.6f} {p.z:.6f} "
                f"{q.x:.9f} {q.y:.9f} {q.z:.9f} {q.w:.9f}\n"
            )

        if stamp - self.last_pub_stamp < self.publish_period - 1e-4:
            return
        self.last_pub_stamp = stamp

        pos_enu = np.array([p.x, p.y, p.z], dtype=float)
        rot = _quat_to_rot_matrix(q.x, q.y, q.z, q.w)
        sim_fix = self.core.step(stamp, pos_enu, rot)
        if sim_fix is None:
            return

        out = NavSatFix()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = "gnss_ant_link"
        out.status.status = sim_fix.status
        out.status.service = NavSatStatus.SERVICE_GPS | NavSatStatus.SERVICE_GALILEO
        out.latitude = sim_fix.latitude
        out.longitude = sim_fix.longitude
        out.altitude = sim_fix.altitude
        out.position_covariance = [float(v) for v in sim_fix.position_covariance]
        out.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self.pub_fix.publish(out)

    def destroy_node(self):
        if self.gt_file is not None:
            self.gt_file.flush()
            self.gt_file.close()
            self.gt_file = None
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RtkDegraderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
