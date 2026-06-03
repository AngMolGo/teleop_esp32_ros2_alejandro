#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point, PoseStamped
from sensor_msgs.msg import Imu
import numpy as np

class ImuMarkerNode(Node):
    def __init__(self):
        super().__init__('imu_marker_node')

        # Subscriber
        self.imu_sub = self.create_subscription(
            Imu,
            '/imu',
            self.imu_callback,
            10)

        # Publisher
        self.marker_pub = self.create_publisher(
            Marker,
            '/frame_imu',
            2)

        # Initialize IMU data
        self.imu_data = Imu()

        # Initialize Marker
        self.marker = Marker()
        self.marker.header.frame_id = "world"
        self.marker.header.stamp = self.get_clock().now().to_msg()
        self.marker.ns = ""
        self.marker.type = 10  # Mesh resource type
        self.marker.id = 0
        self.marker.action = 0
        self.marker.mesh_resource = "package://dfrobot_imu_can/description/visual/DFROBOT_Gravity.dae"
        self.marker.mesh_use_embedded_materials = True
        self.marker.scale.x = 1.0
        self.marker.scale.y = 1.0
        self.marker.scale.z = 1.0

        # Timer for publishing
        self.timer = self.create_timer(1.0/120.0, self.publish_marker)

    def imu_callback(self, msg):
        self.imu_data = msg

    def publish_marker(self):
        self.marker.header.stamp = self.get_clock().now().to_msg()
        self.marker.pose.position.x = 0.0
        self.marker.pose.position.y = 0.0
        self.marker.pose.position.z = 0.0
        self.marker.pose.orientation.x = self.imu_data.orientation.x
        self.marker.pose.orientation.y = self.imu_data.orientation.y
        self.marker.pose.orientation.z = self.imu_data.orientation.z
        self.marker.pose.orientation.w = self.imu_data.orientation.w
        self.marker_pub.publish(self.marker)

def main(args=None):
    rclpy.init(args=args)
    node = ImuMarkerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()