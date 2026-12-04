"""Provided ROS 2 <-> pymavlink velocity adapter for ArduCopter SITL.

Subscribes to /vehicle/cmd_vel_enu (geometry_msgs/TwistStamped, ENU) and sends the velocity
to ArduPilot as SET_POSITION_TARGET_LOCAL_NED (NED) in GUIDED mode.

Safety behavior:
  * horizontal speed is clamped to max_speed_mps (default 0.7)
  * a command older than cmd_timeout_s (or no command at all) is replaced by zero velocity
  * commands are ignored during takeoff and landing, and after the stop service
  * a warning is logged if more than one node publishes the command topic

Instructor services (std_srvs/Trigger):
  /vehicle/takeoff   GUIDED -> arm -> takeoff to takeoff_alt_m
  /vehicle/land      LAND mode
  /vehicle/stop      latch zero velocity (hover) and ignore commands
  /vehicle/resume    release the stop latch

All MAVLink I/O happens in one timer callback, so pymavlink is never used from two threads.
"""
import math
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from pymavlink import mavutil
from rclpy.node import Node
from std_srvs.srv import Trigger

MAV_MODE_FLAG_SAFETY_ARMED = 128


def enu_to_ned_velocity(vx_e: float, vy_n: float, vz_u: float) -> tuple:
    """ENU (east, north, up) -> NED (north, east, down) velocity."""
    return vy_n, vx_e, -vz_u


class VehicleAdapter(Node):
    def __init__(self) -> None:
        super().__init__("vehicle_adapter")
        self.declare_parameter("connection", "udpin:0.0.0.0:14553")
        self.declare_parameter("cmd_topic", "/vehicle/cmd_vel_enu")
        self.declare_parameter("rate_hz", 10.0)
        self.declare_parameter("cmd_timeout_s", 0.5)
        self.declare_parameter("max_speed_mps", 0.7)
        self.declare_parameter("max_vertical_speed_mps", 0.5)
        self.declare_parameter("takeoff_alt_m", 2.0)
        self.cmd_topic = self.get_parameter("cmd_topic").value
        self.cmd_timeout = float(self.get_parameter("cmd_timeout_s").value)
        self.max_speed = float(self.get_parameter("max_speed_mps").value)
        self.max_vz = float(self.get_parameter("max_vertical_speed_mps").value)
        self.takeoff_alt = float(self.get_parameter("takeoff_alt_m").value)

        conn = self.get_parameter("connection").value
        self.get_logger().info(f"Connecting to {conn} (waiting for heartbeat)...")
        self.master = mavutil.mavlink_connection(conn, source_system=250)
        while rclpy.ok():
            hb = self.master.recv_match(type="HEARTBEAT", blocking=True, timeout=1.0)
            if hb is not None and hb.type != mavutil.mavlink.MAV_TYPE_GCS:
                break
        self.sys_id = self.master.target_system
        self.comp_id = self.master.target_component
        self.get_logger().info(f"Connected to system {self.sys_id}, component {self.comp_id}")
        self.modes = self.master.mode_mapping()

        self.start = time.monotonic()
        self.armed = False
        self.mode_id = None
        self.yaw_rad = None
        self.held_yaw = None
        self.alt_m = 0.0

        self.cmd = None  # (vn, ve, vd)
        self.cmd_time = 0.0
        self.stopped = False
        self.phase = "IDLE"  # IDLE | TAKEOFF | LANDING
        self.takeoff_stage = None
        self.phase_start = 0.0
        self.last_arm_try = 0.0
        self.last_heartbeat = 0.0
        self.last_pub_check = 0.0
        self.stale_warned = False

        self.request_message(30, 10.0)  # ATTITUDE
        self.request_message(32, 10.0)  # LOCAL_POSITION_NED

        self.create_subscription(TwistStamped, self.cmd_topic, self.on_cmd, 10)
        self.create_service(Trigger, "/vehicle/takeoff", self.srv_takeoff)
        self.create_service(Trigger, "/vehicle/land", self.srv_land)
        self.create_service(Trigger, "/vehicle/stop", self.srv_stop)
        self.create_service(Trigger, "/vehicle/resume", self.srv_resume)
        self.create_timer(1.0 / float(self.get_parameter("rate_hz").value), self.tick)

    # -- ROS callbacks ---------------------------------------------------
    def on_cmd(self, msg: TwistStamped) -> None:
        vn, ve, vd = enu_to_ned_velocity(
            msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z)
        horizontal = math.hypot(vn, ve)
        if horizontal > self.max_speed:
            vn *= self.max_speed / horizontal
            ve *= self.max_speed / horizontal
        vd = max(-self.max_vz, min(self.max_vz, vd))
        self.cmd = (vn, ve, vd)
        self.cmd_time = time.monotonic()

    def srv_takeoff(self, _req, res):
        if self.phase == "TAKEOFF":
            res.success, res.message = False, "takeoff already in progress"
        else:
            self.phase, self.takeoff_stage = "TAKEOFF", "mode"
            self.phase_start = time.monotonic()
            self.stopped = False
            self.held_yaw = None
            res.success, res.message = True, f"takeoff to {self.takeoff_alt:.1f} m requested"
        return res

    def srv_land(self, _req, res):
        self.phase = "LANDING"
        self.set_mode("LAND")
        res.success, res.message = True, "LAND mode requested"
        return res

    def srv_stop(self, _req, res):
        self.stopped = True
        res.success, res.message = True, "zero velocity latched; call /vehicle/resume to release"
        return res

    def srv_resume(self, _req, res):
        self.stopped = False
        res.success, res.message = True, "commands accepted again"
        return res

    # -- MAVLink helpers -------------------------------------------------
    def request_message(self, message_id: int, rate_hz: float) -> None:
        self.master.mav.command_long_send(
            self.sys_id, self.comp_id, mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
            message_id, int(1e6 / rate_hz), 0, 0, 0, 0, 0)

    def set_mode(self, name: str) -> None:
        self.master.set_mode(self.modes[name])

    def arm(self) -> None:
        self.master.mav.command_long_send(
            self.sys_id, self.comp_id, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
            1, 0, 0, 0, 0, 0, 0)

    def takeoff(self) -> None:
        self.master.mav.command_long_send(
            self.sys_id, self.comp_id, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0,
            0, 0, 0, 0, 0, 0, self.takeoff_alt)

    def send_velocity_ned(self, vn: float, ve: float, vd: float) -> None:
        if self.held_yaw is None and self.yaw_rad is not None:
            self.held_yaw = self.yaw_rad  # hold the heading so the vehicle does not turn
        ignore = (
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_X_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_Y_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_Z_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
        )
        if self.held_yaw is None:
            ignore |= mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE
        self.master.mav.set_position_target_local_ned_send(
            int((time.monotonic() - self.start) * 1000) & 0xFFFFFFFF,
            self.sys_id, self.comp_id,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED, ignore,
            0.0, 0.0, 0.0, vn, ve, vd, 0.0, 0.0, 0.0,
            self.held_yaw or 0.0, 0.0)

    def read_messages(self) -> None:
        while True:
            msg = self.master.recv_match(blocking=False)
            if msg is None:
                return
            kind = msg.get_type()
            if kind == "HEARTBEAT" and msg.get_srcSystem() == self.sys_id \
                    and msg.type != mavutil.mavlink.MAV_TYPE_GCS:
                self.armed = bool(msg.base_mode & MAV_MODE_FLAG_SAFETY_ARMED)
                self.mode_id = msg.custom_mode
            elif kind == "ATTITUDE":
                self.yaw_rad = msg.yaw
            elif kind == "LOCAL_POSITION_NED":
                self.alt_m = -msg.z

    # -- main loop -------------------------------------------------------
    def tick(self) -> None:
        now = time.monotonic()
        self.read_messages()

        if now - self.last_heartbeat > 1.0:
            self.master.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            self.last_heartbeat = now
        if now - self.last_pub_check > 2.0:
            self.last_pub_check = now
            count = self.count_publishers(self.cmd_topic)
            if count > 1:
                self.get_logger().warn(f"{count} nodes publish {self.cmd_topic}; expected 1")

        if self.phase == "TAKEOFF":
            self.run_takeoff(now)
            return
        if self.phase == "LANDING":
            if not self.armed:
                self.phase = "IDLE"
                self.get_logger().info("Landed and disarmed")
            return

        fresh = self.cmd is not None and (now - self.cmd_time) <= self.cmd_timeout
        if self.stopped or not fresh:
            if not fresh and not self.stopped and self.cmd is not None and not self.stale_warned:
                self.get_logger().warn(
                    f"No command for {self.cmd_timeout:.1f} s: sending zero velocity")
                self.stale_warned = True
            self.send_velocity_ned(0.0, 0.0, 0.0)
        else:
            self.stale_warned = False
            self.send_velocity_ned(*self.cmd)

    def run_takeoff(self, now: float) -> None:
        guided = self.modes["GUIDED"]
        if now - self.phase_start > 30.0:
            self.get_logger().error(f"Takeoff timed out in stage '{self.takeoff_stage}'")
            self.phase, self.takeoff_stage = "IDLE", None
        elif self.takeoff_stage == "mode":
            if self.mode_id == guided:
                self.takeoff_stage = "arm"
            else:
                self.set_mode("GUIDED")
        elif self.takeoff_stage == "arm":
            if self.armed:
                self.takeoff()
                self.takeoff_stage = "climb"
                self.get_logger().info("Armed; takeoff command sent")
            elif now - self.last_arm_try > 1.0:
                self.arm()  # retried until pre-arm checks pass
                self.last_arm_try = now
        elif self.takeoff_stage == "climb" and self.alt_m >= 0.95 * self.takeoff_alt:
            self.get_logger().info(f"Takeoff complete at {self.alt_m:.2f} m; accepting commands")
            self.phase, self.takeoff_stage = "IDLE", None


def run_vehicle_adapter() -> None:
    if not rclpy.ok():
        rclpy.init()
    node = VehicleAdapter()
    try:
        # node.set_mode("GUIDED")
        # time.sleep(3.0)
        # node.arm()
        # time.sleep(3.0)
        # node.takeoff()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
