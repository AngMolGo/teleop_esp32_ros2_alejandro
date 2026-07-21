#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import math
from geometry_msgs.msg import PoseStamped, PointStamped
from visualization_msgs.msg import Marker
from scipy.spatial.transform import Rotation

class CameraVisualizer(Node):

    def __init__(self):
        super().__init__('camera_visualizer')
        # Geometry and calibration parameters
        self.cam_length = 0.15  # camera length (m) — placeholder for bench testing
        self.alpha_y = math.radians(30.0)  # 30 degrees pitch down on Y axis
        # Precompute static local transformations using SciPy
        self.R_offset = Rotation.from_euler('y', 30.0, degrees=True)
        # Center of cylinder is at half its length along the rotated Z axis
        self.t_local = self.R_offset.apply([0.0, 0.0, self.cam_length / 2.0])

        # RCM marker appearance (a small floating sphere)
        self.rcm_radius = 0.01  # 1cm radius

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

        # RCM point subscriber and marker publisher
        self.sub_rcm = self.create_subscription(
            PointStamped,
            '/franka_rcm_position',
            self.rcm_callback,
            10)
        self.pub_rcm_marker = self.create_publisher(
            Marker,
            '/franka_ls2n/visualization/rcm_point',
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

    def rcm_callback(self, msg: PointStamped):
        # Floating sphere marking the fixed Remote Center of Motion
        marker = Marker()
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.header.frame_id = msg.header.frame_id
        marker.ns = "rcm_point"
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD

        marker.pose.position.x = msg.point.x
        marker.pose.position.y = msg.point.y
        marker.pose.position.z = msg.point.z
        marker.pose.orientation.w = 1.0

        marker.scale.x = self.rcm_radius * 2.0
        marker.scale.y = self.rcm_radius * 2.0
        marker.scale.z = self.rcm_radius * 2.0

        # Solid warning-red, to stand out from the cyan camera cylinder
        marker.color.r = 1.0
        marker.color.g = 0.1
        marker.color.b = 0.1
        marker.color.a = 0.9

        self.pub_rcm_marker.publish(marker)

def main(args=None):
    rclpy.init(args=args)
    node = CameraVisualizer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()