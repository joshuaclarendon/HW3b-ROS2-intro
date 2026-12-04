"""Provided ROS 2 code: students run these nodes without editing them."""
import rclpy
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import TwistStamped

class PathPublisher(Node):
    def __init__(self, unedited_waypoints) ->None:
        super().__init__("path_publisher")
        self.got_first_msg = False
        self.path_message = None
        self.unedited_waypoints = unedited_waypoints
        self.position()
        self.path_pub = self.create_publisher(
                        Path, "/planned/path", 10)
        # self.pos_sub = self.create_subscription(
        #             PoseStamped, "/mavros/local_position/pose", self.position, qos_profile_sensor_data)
        self.timer = self.create_timer(2, self.post_path)
        
    def position(self):
        if self.got_first_msg:
            return
        self.got_first_msg = True
        new_message = Path()
        x_list = self.unedited_waypoints[0]
        y_list = self.unedited_waypoints[1]
        z_list = self.unedited_waypoints[2]
        for i in range(0, len(x_list)):
            message_i = PoseStamped()
            message_i.pose.position.x = x_list[i]
            message_i.pose.position.y = y_list[i]
            message_i.pose.position.z = - float(z_list[i])
            new_message.poses.append(message_i)
        self.path_message = new_message
        #self.destroy_subscription(self.pos_sub)
        
    def post_path(self):
        if self.path_message is not None:
            self.path_pub.publish(self.path_message)

class VelocityCommandNode(Node):
    def __init__(self, controller):
        super().__init__("velocity_node")
        self.controller = controller
        self.pos_subscription = self.create_subscription(PoseStamped, "/mavros/local_position/pose", self.position, qos_profile_sensor_data)
        self.path_subscription = self.create_subscription(Path, "/planned/path", self.path_finder, 10)
        self.velo_publisher = self.create_publisher(TwistStamped, '/vehicle/cmd_vel_enu', 10)
        self.create_timer(0.1,self.velo_publish_cmd)
        
    def position(self, message):
        self.controller.curr_pos = np.array([message.x, message.y, message.z])
    
    def path_finder(self, message):
        pose = message.poses[0]
        self.controller.des_pos = np.array([pose.position.x, pose.position.y, pose.position.z])
    
    def velo_publish_cmd(self):
        velo_command = self.controller.run_controller()
        velo_message = TwistStamped()
        velo_message.twist.linear.x = velo_command[0]
        velo_message.twist.linear.y = velo_command[1]
        velo_message.twist.linear.z = velo_command[2]
        self.velo_publisher.publish(velo_message)
             

def run(node_type: type[Node], input_message = ''):
    rclpy.init()

    if node_type == PathPublisher or node_type == VelocityCommandNode:
        node = node_type(input_message)
    else:
        node = node_type()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def run_path_pub(path_list):
    rclpy.init()
    node = PathPublisher(path_list)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    
def run_velo_command(controller):
    run(VelocityCommandNode, controller)