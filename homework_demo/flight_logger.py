"""Provided ROS 2 logger: records vehicle pose, commanded velocity, and target waypoint to CSV.

Run it before your planner so it receives the first /planned_path message.
Logs are written to /ros2_ws/logs inside the container (workspace/logs on the host).
"""
import csv
import math
import os
from datetime import datetime

import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

FLIGHT_COLUMNS = [
    "t_s", "x_m", "y_m", "z_m", "speed_mps",
    "cmd_vx_mps", "cmd_vy_mps", "cmd_vz_mps",
    "target_x_m", "target_y_m", "target_z_m", "horiz_error_m",
    "pose_age_s",
]


class FlightLogger(Node):
    def __init__(self) -> None:
        super().__init__("flight_logger")
        self.declare_parameter("output_dir", "/ros2_ws/logs")
        self.declare_parameter("rate_hz", 10.0)
        self.declare_parameter("pose_topic", "/mavros/local_position/pose")
        self.declare_parameter("cmd_topic", "/vehicle/cmd_vel_enu")
        self.declare_parameter("path_topic", "/planned_path")
        self.declare_parameter("target_topic", "/vehicle/target_waypoint")

        out_dir = self.get_parameter("output_dir").value
        os.makedirs(out_dir, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.flight_path = os.path.join(out_dir, f"flight_log_{stamp}.csv")
        self.route_path = os.path.join(out_dir, f"planned_route_{stamp}.csv")

        self.flight_file = open(self.flight_path, "w", newline="")
        self.flight_writer = csv.writer(self.flight_file)
        self.flight_writer.writerow(FLIGHT_COLUMNS)

        self.pose = None
        self.pose_rx_time = None
        self.prev_xy_z = None
        self.cmd = None
        self.target = None
        self.t0 = self.get_clock().now()

        # MAVROS publishes pose with BEST_EFFORT QoS.
        self.create_subscription(
            PoseStamped, self.get_parameter("pose_topic").value,
            self.on_pose, qos_profile_sensor_data)
        self.create_subscription(
            TwistStamped, self.get_parameter("cmd_topic").value, self.on_cmd, 10)
        self.create_subscription(
            Path, self.get_parameter("path_topic").value, self.on_path, 10)
        self.create_subscription(
            PoseStamped, self.get_parameter("target_topic").value, self.on_target, 10)

        rate = float(self.get_parameter("rate_hz").value)
        self.create_timer(1.0 / rate, self.write_row)
        self.get_logger().info(f"Logging to {self.flight_path}")

    def now_s(self) -> float:
        return (self.get_clock().now() - self.t0).nanoseconds * 1e-9

    def on_pose(self, msg: PoseStamped) -> None:
        self.pose = msg.pose.position
        self.pose_rx_time = self.now_s()

    def on_cmd(self, msg: TwistStamped) -> None:
        self.cmd = msg.twist.linear

    def on_target(self, msg: PoseStamped) -> None:
        self.target = msg.pose.position

    def on_path(self, msg: Path) -> None:
        with open(self.route_path, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["index", "x_m", "y_m", "z_m"])
            for i, ps in enumerate(msg.poses):
                p = ps.pose.position
                writer.writerow([i, f"{p.x:.4f}", f"{p.y:.4f}", f"{p.z:.4f}"])
        self.get_logger().info(
            f"Saved {len(msg.poses)} planned waypoints to {self.route_path}")

    def write_row(self) -> None:
        if self.pose is None:
            return
        t = self.now_s()
        p = self.pose

        speed = ""
        if self.prev_xy_z is not None:
            t_prev, x_prev, y_prev, z_prev = self.prev_xy_z
            if t > t_prev:
                speed = f"{math.dist((p.x, p.y, p.z), (x_prev, y_prev, z_prev)) / (t - t_prev):.4f}"
        self.prev_xy_z = (t, p.x, p.y, p.z)

        cmd = ("", "", "") if self.cmd is None else (
            f"{self.cmd.x:.4f}", f"{self.cmd.y:.4f}", f"{self.cmd.z:.4f}")
        if self.target is None:
            target, error = ("", "", ""), ""
        else:
            g = self.target
            target = (f"{g.x:.4f}", f"{g.y:.4f}", f"{g.z:.4f}")
            error = f"{math.hypot(g.x - p.x, g.y - p.y):.4f}"

        self.flight_writer.writerow([
            f"{t:.3f}", f"{p.x:.4f}", f"{p.y:.4f}", f"{p.z:.4f}", speed,
            *cmd, *target, error, f"{t - self.pose_rx_time:.3f}",
        ])
        self.flight_file.flush()

    def close(self) -> None:
        self.flight_file.close()


def run_flight_logger() -> None:
    rclpy.init()
    node = FlightLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    run_flight_logger()
