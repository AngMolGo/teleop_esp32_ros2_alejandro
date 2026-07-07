#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
from sensor_msgs.msg import JointState, Imu
from visualization_msgs.msg import Marker
import time
import math
import numpy as np
import tf_transformations

class VirtualWallBridge(Node):
    def __init__(self):
        super().__init__('virtual_wall_bridge')
        
        self.publisher_ = self.create_publisher(Float64, '/force_franka', 10)
        self.rviz_wall_pub = self.create_publisher(Marker, '/virtual_wall_marker', 10)
        
        # Subscribed to IMU to get orientation matrix
        self.imu_sub = self.create_subscription(
            Imu,
            'imu',
            self.imu_callback,
            10
        )
        
        # Subscribed to the virtual clutched state instead of the physical marker
        self.joint_sub = self.create_subscription(
            JointState,
            'interface_state',
            self.joint_state_callback,
            1
        )
        
        self.imu_data = Imu()
        self.imu_data.orientation.w = 1.0
        
        self.z_wall_franka = 0.55   
        self.offset_z = 0.45
        self.z_wall_interface = self.z_wall_franka - self.offset_z
        
        self.K_stiffness = 250.0      
        self.B_damping = 4.0          
        self.max_force = 7 
        self.initial_force = 0.0      
        self.transition_zone = 0.005
        
        self.last_z = None
        self.last_time = None
        self.filtered_vel = 0.0       
        self.alpha = 0.2              
        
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
        
        self.get_logger().info(f'Virtual Wall calibrated. Franka Target Z: {self.z_wall_franka}m')

    def imu_callback(self, msg: Imu):
        self.imu_data = msg

    def joint_state_callback(self, msg: JointState):
        current_virtual_joint = msg.position[0]
        current_time = time.time()
        
        # Reconstruct the tool Z position including clutch and IMU rotation
        z_local = 0.144 + current_virtual_joint
        
        pose1_matrix = tf_transformations.quaternion_matrix([
            self.imu_data.orientation.x,
            self.imu_data.orientation.y,
            self.imu_data.orientation.z,
            self.imu_data.orientation.w
        ])
        
        pose2_matrix = np.identity(4)
        pose2_matrix[1, 3] = z_local
        
        transformed_matrix = np.dot(pose1_matrix, pose2_matrix)
        current_z_interface = transformed_matrix[2, 3]
        current_z_franka = current_z_interface + self.offset_z
        
        if self.last_z is not None and self.last_time is not None:
            dt = current_time - self.last_time
            if dt > 0.0:
                raw_velocity = (current_z_interface - self.last_z) / dt
                self.filtered_vel = (self.alpha * raw_velocity) + ((1.0 - self.alpha) * self.filtered_vel)
                
        self.last_z = current_z_interface
        self.last_time = current_time
        
        if current_z_interface < self.z_wall_interface:
            penetration = self.z_wall_interface - current_z_interface
            smooth_factor = 1.0 - math.exp(-penetration / self.transition_zone)
            
            spring_force = (self.K_stiffness * penetration) + (self.initial_force * smooth_factor)
            
            damping_force = 0.0
            if self.filtered_vel < 0.0: 
                damping_force = -self.B_damping * self.filtered_vel
            
            calculated_force = spring_force + damping_force
            
            if calculated_force < 0.0:
                calculated_force = 0.0
            elif calculated_force > self.max_force:
                calculated_force = self.max_force
                
            msg_out = Float64()
            msg_out.data = float(calculated_force)
            self.publisher_.publish(msg_out)
            
            self.wall_marker.color.r = 1.0
            self.wall_marker.color.g = 0.0
            self.wall_marker.color.b = 0.0
            self.wall_marker.color.a = 0.6
            
            franka_penetration = self.z_wall_franka - current_z_franka
            self.get_logger().info(
                f'Franka Position Z: {current_z_franka:.4f}m | Penetration: {franka_penetration:.4f}m | Force: {calculated_force:.2f} N', 
                throttle_duration_sec=0.5
            )
        else:
            self.filtered_vel = 0.0
            
            msg_out = Float64()
            msg_out.data = 0.0
            self.publisher_.publish(msg_out)
            
            self.wall_marker.color.r = 0.0
            self.wall_marker.color.g = 1.0
            self.wall_marker.color.b = 0.0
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