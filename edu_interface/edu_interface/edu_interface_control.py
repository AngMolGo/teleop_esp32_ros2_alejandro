#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, Float64MultiArray, String
from sensor_msgs.msg import JointState
from controller_manager_msgs.srv import SwitchController
from math import pi

class EduInterfaceControl(Node):
    def __init__(self):
        super().__init__('edu_interface_control')

        # --- Variables de estado ---
        self.interface = 'OFF'
        self.force_franka = 0.0
        self.torque_value = 0.0
        
        # Variables de lectura del ODrive
        self.raw_pos = 0.0
        self.vel = 0.0
        self.effort = 0.0
        
        # Variables para el Homing Basado en Tiempo Real
        self.homing_done = False
        self.odrive_connected = False      
        self.pos_offset = 0.0
        self.last_pos_for_homing = 0.0
        
        self.homing_phase = 0          
        self.homing_start_time = 0.0   
        self.homing_stop_time = 0.0    

        self.max_travel = 0.135

        # --- Clientes de Servicios ---
        self.cli_switch = self.create_client(
            SwitchController, '/odrive/controller_manager/switch_controller')

        # --- Suscriptores ---
        self.force_franka_sub = self.create_subscription(
            Float64, 'force_franka', self.force_franka_callback, 10)
            
        self.interface_gui_sub = self.create_subscription(
            String, 'pub_gui', self.interface_gui_callback, 10)
            
        self.joint_state_sub = self.create_subscription(
            JointState, '/odrive/joint_states', self.joint_state_callback, 10)

        # --- Publicadores ---
        self.effort_cmd_pub = self.create_publisher(
            Float64MultiArray, '/odrive/effort_controller/commands', 10)
            
        self.sensor_msg_pub = self.create_publisher(
            JointState, 'interface_state', 10)

        # --- Despertar el controlador de ODrive de forma segura ---
        self.activate_odrive_controller()

        # --- Bucle de control principal (300 Hz) ---
        self.timer = self.create_timer(1.0 / 300.0, self.update_loop)
        self.get_logger().info('Waiting for ODrive...')

    def activate_odrive_controller(self):
        """Activa el effort_controller en ros2_control de forma asíncrona"""
        if not self.cli_switch.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('ODrive not responding!')
            return

        req = SwitchController.Request()
        req.activate_controllers = ['effort_controller']
        req.deactivate_controllers = []
        req.strictness = SwitchController.Request.STRICT
        self.cli_switch.call_async(req)

    def interface_gui_callback(self, msg: String):
        self.interface = msg.data

    def force_franka_callback(self, msg: Float64):
        self.force_franka = msg.data
        self.torque_value = 0.0285 * self.force_franka

    def joint_state_callback(self, msg):
        if "cart_axis" in msg.name:
            idx = msg.name.index("cart_axis")
            
            if idx < len(msg.position):
                self.raw_pos = msg.position[idx]
                self.odrive_connected = True 
                
            if idx < len(msg.velocity):
                self.vel = msg.velocity[idx]
                
            if idx < len(msg.effort):
                self.effort = msg.effort[idx]

    def publish_effort_command(self, torque: float):
        cmd_msg = Float64MultiArray()
        cmd_msg.data = [torque]
        self.effort_cmd_pub.publish(cmd_msg)

    def process_homing(self):
        """Máquina de estados de Homing basada en tiempo absoluto"""
        if not self.odrive_connected:
            return

        current_time = self.get_clock().now().nanoseconds / 1e9

        if self.homing_phase == 0:
            self.publish_effort_command(0.03) 
            self.homing_start_time = current_time
            self.homing_phase = 1
            self.get_logger().info('Starting motor at 0.03 Nm...')
            return

        if self.homing_phase == 1:
            self.publish_effort_command(0.03)
            if (current_time - self.homing_start_time) < 1.5:
                self.last_pos_for_homing = self.raw_pos
                return
            else:
                self.homing_phase = 2
                self.get_logger().info('Waiting for calibration...')
                return

        if self.homing_phase == 2:
            self.publish_effort_command(0.03)
            
            if abs(self.raw_pos - self.last_pos_for_homing) < 0.002:
                if self.homing_stop_time == 0.0:
                    self.homing_stop_time = current_time
                elif (current_time - self.homing_stop_time) > 0.5:
                    self.publish_effort_command(0.0) 
                    self.pos_offset = self.raw_pos   
                    self.homing_done = True
                    self.get_logger().info('Homing complete!')
            else:
                self.homing_stop_time = 0.0
                
            self.last_pos_for_homing = self.raw_pos

    def update_loop(self):
        if not self.homing_done:
            self.process_homing()
            return 

        raw_travel_m = ((self.raw_pos - self.pos_offset) * 28.5) / 1000.0
        current_pos_adjusted = self.max_travel + raw_travel_m

        if current_pos_adjusted < 0.0:
            current_pos_adjusted = 0.0
        elif current_pos_adjusted > self.max_travel:
            current_pos_adjusted = self.max_travel

        state_msg = JointState()
        state_msg.header.stamp = self.get_clock().now().to_msg() 
        state_msg.name = ["state"] 
        state_msg.position = [current_pos_adjusted]
        state_msg.velocity = [self.vel]
        state_msg.effort = [self.effort]
        
        if self.interface == 'ON':
            self.sensor_msg_pub.publish(state_msg)

            max_torque = 0.09

            if abs(self.torque_value) < max_torque:
                applied_torque = self.torque_value
            else:
                applied_torque = max_torque if self.torque_value > 0 else -max_torque
            self.publish_effort_command(applied_torque)
        else:
            self.publish_effort_command(0.0)

def main(args=None):
    rclpy.init(args=args)
    node = EduInterfaceControl()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.publish_effort_command(0.0)
            node.destroy_node()
            rclpy.shutdown()

if __name__ == '__main__':
    main()