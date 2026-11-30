#!/usr/bin/env python3
"""Closed-loop waypoint patrol driver for the 4-zone campus Gazebo quadruped simulation."""

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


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

        self.v_nom = self.get_parameter("linear_speed").value
        self.kp_ang = self.get_parameter("angular_kp").value
        self.w_max = self.get_parameter("max_angular").value
        self.tol = self.get_parameter("reach_tol").value
        self.wait_s = self.get_parameter("startup_wait_s").value

        self.pose = None
        self.t0 = None
        self.wp_idx = 0
        self.done = False

        qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.sub = self.create_subscription(Odometry, "/sim/ground_truth/odom", self._odom_cb, qos)
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.timer = self.create_timer(0.05, self._control_cb)

    def _odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.t0 is None:
            self.t0 = t
        self.pose = (t, p.x, p.y, _yaw_from_quat(q.x, q.y, q.z, q.w))

    def _control_cb(self):
        cmd = Twist()
        if self.pose is None or self.done:
            self.pub.publish(cmd)
            return

        t, x, y, yaw = self.pose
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
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
