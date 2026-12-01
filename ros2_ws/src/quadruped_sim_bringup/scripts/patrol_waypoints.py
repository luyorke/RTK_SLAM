#!/usr/bin/env python3
"""Closed-loop waypoint patrol driver for the 4-zone campus Gazebo quadruped simulation."""

import math
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformException, TransformListener


WAYPOINTS = [
    (16.0, 0.0),   # End of Zone A open-sky straight (init completes)
    (36.0, 0.0),   # Exit Zone B urban spoofed NLOS corridor
    (58.0, 0.0),   # East plaza corner
    (58.0, 20.0),  # Tunnel entrance (Zone C)
    (20.0, 20.0),  # Tunnel exit (end Zone C -> recapture in open sky)
    (16.5, 20.0),  # Ramp approach (Zone D)
    (1.0, 20.0),   # Ramp exit (end Zone D)
    (0.0, 20.0),   # Northwest corner
    (0.0, 0.5),    # Return to start plaza (loop closure)
]


def _yaw_from_quat(qx: float, qy: float, qz: float, qw: float) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


class PatrolNode(Node):
    def __init__(self):
        super().__init__("patrol_waypoints")
        self.declare_parameter("linear_speed", 1.1)
        self.declare_parameter("angular_kp", 1.4)
        self.declare_parameter("max_angular", 0.7)
        self.declare_parameter("reach_tol", 0.6)
        self.declare_parameter("startup_wait_s", 3.0)
        self.declare_parameter("pose_source", "ground_truth")

        self.v_nom = self.get_parameter("linear_speed").value
        self.kp_ang = self.get_parameter("angular_kp").value
        self.w_max = self.get_parameter("max_angular").value
        self.tol = self.get_parameter("reach_tol").value
        self.wait_s = self.get_parameter("startup_wait_s").value

        self.pose = None
        self.t0 = None
        self.wp_idx = 0
        self.done = False

        source = self.get_parameter("pose_source").value
        self.tf = None
        self.boot_position = None
        self.has_global_pose = False
        if source == "slam_tf":
            self.tf = Buffer(node=self)
            self.listener = TransformListener(self.tf, self)
        elif source == "ground_truth":
            qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.sub = self.create_subscription(Odometry, "/sim/ground_truth/odom", self._odom_cb, qos)
        else:
            raise ValueError(f"Unknown pose_source: {source}")
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.timer = self.create_timer(0.05, self._control_cb)

    def _odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.t0 is None:
            self.t0 = t
        self.pose = (t, p.x, p.y, _yaw_from_quat(q.x, q.y, q.z, q.w))

    def _tf_pose(self, frame):
        try:
            transform = self.tf.lookup_transform(frame, "base_link", Time())
        except TransformException:
            return None
        stamp = Time.from_msg(transform.header.stamp).nanoseconds / 1e9
        if self.get_clock().now().nanoseconds / 1e9 - stamp > 0.5:
            return None
        p, q = transform.transform.translation, transform.transform.rotation
        return stamp, p.x, p.y, _yaw_from_quat(q.x, q.y, q.z, q.w)

    def _control_cb(self):
        cmd = Twist()
        if self.tf is not None and not self.done:
            self.pose = self._tf_pose("map")
            if self.pose is not None:
                self.has_global_pose = True
            elif not self.has_global_pose:
                local = self._tf_pose("odom")
                if local is not None:
                    stamp, x, y, _ = local
                    if self.boot_position is None:
                        self.t0 = stamp
                        self.boot_position = (x, y)
                    if stamp - self.t0 >= self.wait_s:
                        travel = math.hypot(x - self.boot_position[0], y - self.boot_position[1])
                        if travel < 3.5:
                            cmd.linear.x = min(self.v_nom, 0.35)
                        else:
                            self.get_logger().warn("Waiting for map TF after 3.5 m of startup travel",
                                                   throttle_duration_sec=5.0)
                self.pub.publish(cmd)
                return
        if self.pose is None or self.done:
            self.pub.publish(cmd)
            return

        t, x, y, yaw = self.pose
        if self.t0 is None:
            self.t0 = t
        # Stand still for startup_wait_s so FAST-LIO2 static IMU gravity alignment finishes cleanly
        if t - self.t0 < self.wait_s:
            self.pub.publish(cmd)
            return

        gx, gy = WAYPOINTS[self.wp_idx]
        dx, dy = gx - x, gy - y
        dist = math.hypot(dx, dy)
        if dist < self.tol:
            self.get_logger().info(
                f"Reached waypoint {self.wp_idx + 1}/{len(WAYPOINTS)} ({gx:.1f}, {gy:.1f}) at t={t:.1f}s"
            )
            self.wp_idx += 1
            if self.wp_idx >= len(WAYPOINTS):
                self.done = True
                self.pub.publish(Twist())
                self.get_logger().info("PATROL_COMPLETE")
                return
            gx, gy = WAYPOINTS[self.wp_idx]
            dx, dy = gx - x, gy - y

        desired_yaw = math.atan2(dy, dx)
        err_yaw = math.atan2(math.sin(desired_yaw - yaw), math.cos(desired_yaw - yaw))
        w = max(-self.w_max, min(self.w_max, self.kp_ang * err_yaw))

        if abs(err_yaw) > 0.45:
            cmd.linear.x = 0.0
            cmd.angular.z = w
        else:
            cmd.linear.x = self.v_nom * max(0.35, math.cos(err_yaw))
            cmd.angular.z = w
        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = PatrolNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
