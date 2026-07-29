#!/usr/bin/env python3

import math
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
        # Constant feedforward torque counteracting the rail's weight —
        # tune empirically (see update_loop). 0.0 = no compensation yet.
        self.gravity_comp_torque = 0.01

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
        self.last_button_c = 0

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

        # Software workspace limit (world XY plane), starting point derived from the
        # FR3 ISO 9283 certified workspace cube (0.4 x 0.4 x 0.4 m). Conservative
        # starting value — tune upward based on empirical tracking-error tests.
        self.max_xy_radius = 0.12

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

        # 1000 Hz — matches the controller's own control-loop rate, so the
        # joystick/ODrive data reaches the controller (and thus the haptic
        # wall) with less added latency than at 300 Hz.
        self.timer = self.create_timer(1.0 / 1000.0, self.update_loop)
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

    def clamp_xy_radius(self):
        # Clamp the combined (virtual_x, virtual_y) vector to a circular workspace
        # limit instead of clamping each axis independently, since a square clamp
        # would allow diagonal combinations that exceed the arm's real reach.
        dist = math.hypot(self.virtual_x, self.virtual_y)
        if dist > self.max_xy_radius:
            scale = self.max_xy_radius / dist
            self.virtual_x *= scale
            self.virtual_y *= scale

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

        # RCM Z recalibration using Button C (rising edge, one-shot):
        # touch the tip to the incision point, then press C.
        if len(msg.buttons) > 2:
            current_button_c = msg.buttons[2]
            if current_button_c == 1 and self.last_button_c == 0:
                self.get_logger().warn('RCM Z recalibration triggered.')
                rcm_msg = JointState()
                rcm_msg.header.stamp = self.get_clock().now().to_msg()
                rcm_msg.name = ["SET_RCM_Z"]
                self.franka_msg_pub.publish(rcm_msg)
            self.last_button_c = current_button_c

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
            # Enforce the ISO 9283 workspace-derived XY limit after integrating
            self.clamp_xy_radius()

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
        # effort[1] carries the Button D (joystick active) flag so the
        # controller can detect its release edge to freeze the RCM X,Y.
        state_msg.effort = [self.effort, 1.0 if self.joystick_active else 0.0, 0.0]

        # Published every cycle now (not gated by interface/joystick state)
        # so the controller always receives the current joystick_active
        # flag and never misses the release edge.
        self.franka_msg_pub.publish(state_msg)

        # Gravity compensation: since the trigger encoder added weight to
        # the tool tip, the rail now sags down under its own weight. A
        # constant feedforward torque (independent of any haptic force)
        # counteracts that pull. This requires the effort_controller to
        # stay permanently active — it can no longer be switched off when
        # idle, since without it the rail would just fall again.
        #
        # NOTE: sign and magnitude must be found empirically — start at 0.0
        # and increase in small steps (e.g. 0.01) while watching the rail:
        # too little -> still sags; too much -> rail creeps/drifts upward
        # on its own; correct value holds position roughly still at rest.
        # If it drifts UP instead of countering the sag, flip the sign.
        self.set_hardware_controller(True)

        max_torque = 0.18
        applied_torque = max(-max_torque, min(max_torque, self.torque_value + self.gravity_comp_torque))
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