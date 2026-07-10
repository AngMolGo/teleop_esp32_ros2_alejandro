#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, Float64MultiArray
from sensor_msgs.msg import JointState, Joy
from controller_manager_msgs.srv import SwitchController
import time

class EduInterfaceControl(Node):
    def __init__(self):
        super().__init__('edu_interface_control')

        self.interface = 'OFF'
        self.joystick_active = False
        self.force_franka = 0.0
        self.torque_value = 0.0
        
        self.raw_pos = 0.0
        self.vel = 0.0
        self.effort = 0.0
        
        self.homing_done = False
        self.odrive_connected = False      
        self.pos_offset = 0.0
        self.last_pos_for_homing = 0.0
        
        self.homing_phase = 0          
        self.homing_start_time = 0.0   
        self.homing_stop_time = 0.0    

        self.max_travel = 0.135
        self.last_button_b = 0

        self.current_pos_adjusted = 0.0
        self.virtual_pos = 0.0
        self.clutch_offset = 0.0
        self.clutch_engaged_now = False

        self.virtual_x = 0.0
        self.virtual_y = 0.0
        self.joy_v_x = 0.0
        self.joy_v_y = 0.0
        self.max_joy_velocity = 0.33
        self.last_time = time.time()

        self.hardware_active = False

        self.cli_switch = self.create_client(
            SwitchController, '/odrive/controller_manager/switch_controller')

        self.force_franka_sub = self.create_subscription(
            Float64, 'force_franka', self.force_franka_callback, 10)
            
        self.joy_sub = self.create_subscription(
            Joy, 'joy', self.joy_callback, 10)
            
        self.joint_state_sub = self.create_subscription(
            JointState, '/odrive/joint_states', self.joint_state_callback, 10)

        self.effort_cmd_pub = self.create_publisher(
            Float64MultiArray, '/odrive/effort_controller/commands', 10)
            
        self.franka_msg_pub = self.create_publisher(
            JointState, 'interface_state', 10)

        self.rviz_msg_pub = self.create_publisher(
            JointState, 'interface_physical_state', 10)

        self.timer = self.create_timer(1.0 / 300.0, self.update_loop)
        self.get_logger().info('Waiting for ODrive...')

    def set_hardware_controller(self, target_state: bool):
        if self.hardware_active == target_state:
            return
        if not self.cli_switch.service_is_ready():
            return
        req = SwitchController.Request()
        if target_state:
            req.activate_controllers = ['effort_controller']
            req.deactivate_controllers = []
        else:
            req.activate_controllers = []
            req.deactivate_controllers = ['effort_controller']
        req.strictness = SwitchController.Request.STRICT
        self.cli_switch.call_async(req)
        self.hardware_active = target_state

    def joy_callback(self, msg: Joy):
        # Continuous tracking for Button A (Z-Axis Transmission Control)
        if len(msg.buttons) > 0:
            current_button_a = msg.buttons[0]
            # 0 or 6 means pressed/holding -> Mute transmission
            if current_button_a in [0, 6]:
                if self.interface != 'OFF':
                    self.interface = 'OFF'
                    self.joy_v_x = 0.0
                    self.joy_v_y = 0.0
                    self.get_logger().info('Button A held: Z-axis transmission suspended.')
            # 8 or 1 means released -> Resume transmission
            else:
                if self.interface != 'ON':
                    self.interface = 'ON'
                    self.clutch_engaged_now = True
                    self.get_logger().info('Button A released: Z-axis transmission active.')

        # Continuous tracking for Button D (Joystick X/Y Mode Control)
        if len(msg.buttons) > 3:
            current_button_d = msg.buttons[3]
            # 0 or 6 means pressed/holding -> Enable Joystick movement
            if current_button_d in [0, 6]:
                if not self.joystick_active:
                    self.joystick_active = True
                    self.get_logger().info('Button D held: Joystick X/Y active.')
            # Released -> Disable Joystick movement
            else:
                if self.joystick_active:
                    self.joystick_active = False
                    self.joy_v_x = 0.0
                    self.joy_v_y = 0.0
                    self.get_logger().info('Button D released: Joystick X/Y disabled.')

        # Reset routine using Button B
        if len(msg.buttons) > 1:
            current_button_b = msg.buttons[1]
            if current_button_b == 1 and self.last_button_b == 0:
                self.get_logger().warn('Reset triggered.')
                
                self.joy_v_x = 0.0
                self.joy_v_y = 0.0
                self.virtual_x = 0.0
                self.virtual_y = 0.0
                self.virtual_pos = 0.0
                self.clutch_offset = 0.0
                
                reset_msg = JointState()
                reset_msg.header.stamp = self.get_clock().now().to_msg()
                reset_msg.name = ["RESET"]
                reset_msg.position = [self.virtual_pos, self.virtual_x, self.virtual_y]
                self.franka_msg_pub.publish(reset_msg)
                
                self.interface = 'OFF'
                self.joystick_active = False
            self.last_button_b = current_button_b

        # Process joystick inputs only when active
        if len(msg.axes) > 1 and self.joystick_active:
            norm_x = (msg.axes[0] - 128.0) / 127.0
            norm_y = (msg.axes[1] - 128.0) / 127.0

            deadzone = 0.06
            filtered_x = norm_x if abs(norm_x) > deadzone else 0.0
            filtered_y = norm_y if abs(norm_y) > deadzone else 0.0

            self.joy_v_x = filtered_y * self.max_joy_velocity
            self.joy_v_y = -filtered_x * self.max_joy_velocity
        elif not self.joystick_active:
            self.joy_v_x = 0.0
            self.joy_v_y = 0.0

    def force_franka_callback(self, msg: Float64):
        self.force_franka = msg.data
        self.torque_value = 0.025 * self.force_franka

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
        if not self.odrive_connected:
            return
        current_time = self.get_clock().now().nanoseconds / 1e9

        if self.homing_phase == 0:
            self.set_hardware_controller(True)
            self.publish_effort_command(0.06) 
            self.homing_start_time = current_time
            self.homing_phase = 1
            return
        if self.homing_phase == 1:
            if (current_time - self.homing_start_time) < 1.5:
                self.last_pos_for_homing = self.raw_pos
                return
            self.homing_phase = 2
            return
        if self.homing_phase == 2:
            if abs(self.raw_pos - self.last_pos_for_homing) < 0.002:
                if self.homing_stop_time == 0.0:
                    self.homing_stop_time = current_time
                elif (current_time - self.homing_stop_time) > 0.5:
                    self.publish_effort_command(0.0) 
                    self.pos_offset = self.raw_pos   
                    self.homing_done = True
                    self.set_hardware_controller(False)
                    self.get_logger().info('Homing complete! ODrive released.')
            else:
                self.homing_stop_time = 0.0
            self.last_pos_for_homing = self.raw_pos

    def update_loop(self):
        current_wall_time = time.time()
        dt = current_wall_time - self.last_time
        self.last_time = current_wall_time

        if not self.homing_done:
            self.process_homing()
            return 

        raw_travel_m = ((self.raw_pos - self.pos_offset) * 25) / 1000.0
        self.current_pos_adjusted = self.max_travel + raw_travel_m

        if self.current_pos_adjusted < 0.0:
            self.current_pos_adjusted = 0.0
        elif self.current_pos_adjusted > self.max_travel:
            self.current_pos_adjusted = self.max_travel

        if self.clutch_engaged_now:
            self.clutch_offset = self.virtual_pos - self.current_pos_adjusted
            self.clutch_engaged_now = False

        if self.interface == 'ON':
            self.virtual_pos = self.current_pos_adjusted + self.clutch_offset

        if self.joystick_active:
            self.virtual_x += self.joy_v_x * dt
            self.virtual_y += self.joy_v_y * dt

        rviz_msg = JointState()
        rviz_msg.header.stamp = self.get_clock().now().to_msg()
        rviz_msg.name = ["cart_axis"]
        rviz_msg.position = [self.current_pos_adjusted]
        rviz_msg.velocity = [self.vel]
        rviz_msg.effort = [self.effort]
        self.rviz_msg_pub.publish(rviz_msg)

        state_msg = JointState()
        state_msg.header.stamp = self.get_clock().now().to_msg() 
        state_msg.name = ["state"] 
        state_msg.position = [self.virtual_pos, self.virtual_x, self.virtual_y]
        state_msg.velocity = [self.vel, self.joy_v_x, self.joy_v_y]
        state_msg.effort = [self.effort, 0.0, 0.0]
            
        if self.interface == 'ON' or self.joystick_active:
            self.franka_msg_pub.publish(state_msg)

        need_haptics = (self.interface == 'ON' and abs(self.torque_value) > 0.001)
        self.set_hardware_controller(need_haptics)

        if need_haptics:
            max_torque = 0.18
            applied_torque = max(-max_torque, min(max_torque, self.torque_value))
            self.publish_effort_command(applied_torque)

def main(args=None):
    rclpy.init(args=args)
    node = EduInterfaceControl()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.set_hardware_controller(False)
            node.destroy_node()
            rclpy.shutdown()

if __name__ == '__main__':
    main()