#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker
import time
import math

class VirtualWallBridge(Node):
    """
    Simulates a haptic "wall" at a fixed height. When the tool tip crosses
    below that height, it publishes a resistive force (spring + damping)
    on /force_franka, which edu_interface_control.py turns into torque
    on the ODrive. Also draws the wall as an RViz marker.
    """

    def __init__(self):
        super().__init__('virtual_wall_bridge')

        self.publisher_ = self.create_publisher(Float64, '/force_franka', 10)
        self.rviz_wall_pub = self.create_publisher(Marker, '/virtual_wall_marker', 10)

        # Tracks the tool TIP's real pose (includes the camera offset),
        # not just the flange — the wall should react to whatever is
        # actually touching it.
        self.tip_pose_sub = self.create_subscription(
            PoseStamped, '/franka_tip_pose', self.tip_pose_callback, 10)

        # Height of the wall (world Z)
        self.z_wall_franka = 0.25

        # Spring-damper model for the wall
        self.K_stiffness = 250.0     # N/m — how stiff the wall feels
        self.B_damping = 4.0         # N/(m/s) — resists fast motion into the wall
        self.max_force = 7.0         # N — safety cap on the output force
        self.initial_force = 0.0     # extra force added right at first contact
        self.transition_zone = 0.005 # meters — how fast initial_force ramps in

        # Velocity estimate, used only for the damping term
        self.last_z = None
        self.last_time = None
        self.filtered_vel = 0.0
        self.alpha = 0.2  # low-pass filter strength (0-1, higher = less smoothing)

        # RViz marker showing the wall as a flat square
        self.wall_marker = Marker()
        self.wall_marker.header.frame_id = "world"
        self.wall_marker.ns = "haptic_wall"
        self.wall_marker.id = 99
        self.wall_marker.type = Marker.CUBE
        self.wall_marker.action = Marker.ADD
        self.wall_marker.scale.x = 0.6
        self.wall_marker.scale.y = 0.6
        self.wall_marker.scale.z = 0.002
        self.wall_marker.pose.position.x = 0.301
        self.wall_marker.pose.position.y = -0.002
        self.wall_marker.pose.position.z = self.z_wall_franka
        self.wall_marker.pose.orientation.w = 1.0

        self.get_logger().info(f'Virtual wall calibrated at tip Z: {self.z_wall_franka}m')

    def tip_pose_callback(self, msg: PoseStamped):
        current_z_tip = msg.pose.position.z
        current_time = time.time()

        # Estimate vertical velocity (needed for the damping term below)
        if self.last_z is not None and self.last_time is not None:
            dt = current_time - self.last_time
            if dt > 0.0:
                raw_velocity = (current_z_tip - self.last_z) / dt
                self.filtered_vel = (self.alpha * raw_velocity) + ((1.0 - self.alpha) * self.filtered_vel)

        self.last_z = current_z_tip
        self.last_time = current_time

        if current_z_tip < self.z_wall_franka:
            # Tip is past the wall — compute the resistive force
            penetration = self.z_wall_franka - current_z_tip
            smooth_factor = 1.0 - math.exp(-penetration / self.transition_zone)

            spring_force = (self.K_stiffness * penetration) + (self.initial_force * smooth_factor)

            # Damping only opposes motion further INTO the wall, not out of it
            damping_force = 0.0
            if self.filtered_vel < 0.0:
                damping_force = -self.B_damping * self.filtered_vel

            calculated_force = spring_force + damping_force
            calculated_force = max(0.0, min(calculated_force, self.max_force))

            msg_out = Float64()
            msg_out.data = float(calculated_force)
            self.publisher_.publish(msg_out)

            # Touching the wall: show it green
            self.wall_marker.color.r = 0.0
            self.wall_marker.color.g = 1.0
            self.wall_marker.color.b = 0.0
            self.wall_marker.color.a = 0.6

            self.get_logger().info(
                f'Tip Z: {current_z_tip:.4f}m | Penetration: {penetration:.4f}m | Force: {calculated_force:.2f} N',
                throttle_duration_sec=0.5
            )
        else:
            # Tip is clear of the wall — no force
            self.filtered_vel = 0.0

            msg_out = Float64()
            msg_out.data = 0.0
            self.publisher_.publish(msg_out)

            # Not touching the wall: show it white
            self.wall_marker.color.r = 1.0
            self.wall_marker.color.g = 1.0
            self.wall_marker.color.b = 1.0
            self.wall_marker.color.a = 0.3

        self.wall_marker.header.stamp = self.get_clock().now().to_msg()
        self.rviz_wall_pub.publish(self.wall_marker)

def main(args=None):
    rclpy.init(args=args)
    node = VirtualWallBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()