import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import TwistStamped


def hypoteneuse(error):
    return (error[0]**2 + error[1]**2 + error[2] **2)**0.5

class PID_controller(Node):
    def __init__(self, stopping_dist, P, dt, vel_max, I = 0, D = 0 ):
        super().__init__("velo_publish")
        self.curr_pos = np.array([0,0,0])
        self.des_pos = np.array([0,0,0])
        self.des_positions = None
        self.next_pos = None
        self.got_first_msg = False
        self.no_start_yet = True
        self.node_i = 1
        self.velo_pub = self.create_publisher(
                        TwistStamped, "/vehicle/cmd_vel_enu", 10)
        self.path_sub = self.create_subscription(
                        Path, "/planned/path", self.path_parser, qos_profile_sensor_data)
        self.curr_pos_sub = self.create_subscription(
                        PoseStamped, "/mavros/local_position/pose", self.position_parse, qos_profile_sensor_data)
        self.P = P
        self.I = I
        self.D = D
        self.stopping_dist = stopping_dist
        self.dt = dt
        self.start_pos = 0
        self.vel_max = vel_max
        self.timer = self.create_timer(self.dt, self.run_controller)
    
    def path_parser(self, msg):
        if self.got_first_msg:
            return
        self.got_first_msg = True
        des_positions = []
        #print(1)
        for elem in msg.poses:
            des_positions.append(np.array([elem.pose.position.x, elem.pose.position.y, elem.pose.position.z]))
        self.des_positions = des_positions

        self.max_i = len(self.des_positions)
        #self.get_logger().info(f"Received path.")

        # Stop receiving further messages on this subscription
        #self.destroy_subscription(self.path_sub)
    
    def position_parse(self, msg):
        #print("Reading position!")
        if msg is None:
            self.next_pos = None
            return
        next_pos = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])
        self.get_logger().info("Position is" + str(next_pos))
        self.next_pos = next_pos
        if self.no_start_yet:
            self.curr_pos = next_pos.copy()
            self.prev_pos = next_pos.copy()
            self.start_pos = next_pos.copy()
            self.no_start_yet = False
    
    def velo_publisher(self):
        velo_message = TwistStamped()
        velo_message.twist.linear.x = float(self.velo_command[0])
        velo_message.twist.linear.y = float(self.velo_command[1])
        velo_message.twist.linear.z = float(self.velo_command[2])
        #self.get_logger().info("Velo" + str(self.velo_command))
        self.velo_pub.publish(velo_message)
    
    def run_controller(self):
        if self.next_pos is None or self.des_positions is None:
            self.velo_command = [0, 0, 0]
            self.velo_publisher()
            return
        self.prev_pos = self.curr_pos.copy()
        if self.next_pos is not None:
            self.curr_pos = self.next_pos.copy()
        if self.des_positions is not None and self.node_i <= self.max_i:
            self.des_pos = self.des_positions[self.node_i]
        
        error = self.des_pos - self.curr_pos
        error[0] += self.start_pos[0]
        error[1] += self.start_pos[1]
        prev_error = self.des_pos - self.prev_pos
        total_error = hypoteneuse(error)
        #self.get_logger().info("Start is" + str(total_error))
        if total_error >= self.stopping_dist and self.node_i <= self.max_i:
            proportional_control = self.P * error
            integral_control = self.I * (error-prev_error)*self.dt/2
            derivative_control = -self.D * (error-prev_error)/self.dt
            velo_command = np.clip(proportional_control + integral_control + derivative_control, 
                                   [-self.vel_max]*3, [self.vel_max]*3)
        else:
            velo_command = [0, 0, 0]
            self.node_i += 1
            self.get_logger().info("Reached final waypoint!")
        self.velo_command = velo_command
        self.velo_publisher()
        
def run_PID_pub(stopping_dist, P, dt, vel_max):
    rclpy.init()
    node = PID_controller(stopping_dist=stopping_dist, P=P, dt=dt, vel_max=vel_max)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()