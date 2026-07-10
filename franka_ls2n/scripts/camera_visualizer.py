#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import math
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker
from scipy.spatial.transform import Rotation

class CameraVisualizer(Node):

    def __init__(self):
        super().__init__('camera_visualizer')
        
        # Geometry and calibration parameters
        self.cam_length = 0.0  # 25cm length
        self.alpha_y = math.radians(30.0)  # 30 degrees pitch down on Y axis
        
        # Precompute static local transformations using SciPy
        self.R_offset = Rotation.from_euler('y', 30.0, degrees=True)
        # Center of cylinder is at half its length along the rotated Z axis
        self.t_local = self.R_offset.apply([0.0, 0.0, self.cam_length / 2.0])

        # ROS Infrastructure
        self.sub_pose = self.create_subscription(
            PoseStamped,
            '/franka_tcp_pose',
            self.pose_callback,
            10)
            
        self.pub_marker = self.create_publisher(
            Marker,
            '/franka_ls2n/visualization/camera_cylinder',
            10)

    def pose_callback(self, msg):
        # Extract current robot end-effector state
        p_cur = [msg.pose.position.x, msg.pose.position.y, msg.pose.position.z]
        q_cur = [msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w]
        
        R_cur = Rotation.from_quat(q_cur)

        # Map local cylinder geometry into absolute world space coordinates
        p_cylinder = p_cur + R_cur.apply(self.t_local)
        R_cylinder = R_cur * self.R_offset
        q_cylinder = R_cylinder.as_quat()

        # Construct visualization marker message
        marker = Marker()
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.header.frame_id = msg.header.frame_id
        marker.ns = "laparoscopic_camera"
        marker.id = 0
        marker.type = Marker.CYLINDER
        marker.action = Marker.ADD

        marker.pose.position.x = p_cylinder[0]
        marker.pose.position.y = p_cylinder[1]
        marker.pose.position.z = p_cylinder[2]
        
        marker.pose.orientation.x = q_cylinder[0]
        marker.pose.orientation.y = q_cylinder[1]
        marker.pose.orientation.z = q_cylinder[2]
        marker.pose.orientation.w = q_cylinder[3]

        marker.scale.x = 0.02  # 2cm thickness specification
        marker.scale.y = 0.02
        marker.scale.z = self.cam_length

        # Semi-transparent medical cyan color
        marker.color.r = 0.0
        marker.color.g = 0.7
        marker.color.b = 1.0
        marker.color.a = 0.8

        self.pub_marker.publish(marker)

def main(args=None):
    rclpy.init(args=args)
    node = CameraVisualizer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()