#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, Float64MultiArray
from sensor_msgs.msg import JointState, Joy
from controller_manager_msgs.srv import SwitchController
import time

class EduInterfaceControl(Node):
    """
    Bridges the physical interface (joystick + ODrive linear rail) to the
    Franka teleoperation stack. Reads joystick/button input, tracks the
    rail's position, and sends torque commands back to the ODrive for
    haptic feedback and gravity compensation.
    """

    def __init__(self):
        super().__init__('edu_interface_control')

        # Z-axis transmission on/off (Button A) and joystick XY on/off (Button D)
        self.interface = 'OFF'
        self.joystick_active = False

        # Haptic force, as received from the wall/force source (Newtons),
        # and the resulting torque command sent to the ODrive.
        self.force_franka = 0.0
        self.torque_value = 0.0

        # Constant torque that holds the rail up against its own weight.
        # Needs to be tuned by hand — see update_loop() for how.
        self.gravity_comp_torque = 0.01

        # Raw ODrive readings for the rail's axis
        self.raw_pos = 0.0
        self.vel = 0.0
        self.effort = 0.0

        # Homing state: finds the rail's physical end-stop on startup
        self.homing_done = False
        self.odrive_connected = False
        self.pos_offset = 0.0
        self.last_pos_for_homing = 0.0
        self.homing_phase = 0
        self.homing_start_time = 0.0
        self.homing_stop_time = 0.0

        self.max_travel = 0.135  # rail length in meters

        # Button edge-detection (so a button only "fires" once per press)
        self.last_button_b = 0
        self.last_button_c = 0

        # Z position tracking, plus the "clutch" offset used when
        # re-engaging the Z axis so the tool doesn't jump
        self.current_pos_adjusted = 0.0
        self.virtual_pos = 0.0
        self.clutch_offset = 0.0
        self.clutch_engaged_now = False

        # Joystick-driven X/Y position (world frame)
        self.virtual_x = 0.0
        self.virtual_y = 0.0
        self.joy_v_x = 0.0
        self.joy_v_y = 0.0
        self.max_joy_velocity = 0.33
        self.last_time = time.time()

        # Max distance the joystick can move the tool from center, in meters.
        # Starting point based on the FR3's certified ISO 9283 workspace —
        # tune this up if tracking stays accurate further out.
        self.max_xy_radius = 0.12

        # Tracks whether the ODrive's effort_controller is currently active,
        # so we don't send redundant activate/deactivate requests.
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

        # 1000 Hz — matches the Franka controller's own loop rate, so
        # commands (and haptic feedback) reach it with minimal added delay.
        self.timer = self.create_timer(1.0 / 1000.0, self.update_loop)
        self.get_logger().info('Waiting for ODrive...')

    def set_hardware_controller(self, target_state: bool):
        """Activates or deactivates the ODrive's effort_controller."""
        if self.hardware_active == target_state:
            return  # already in the requested state, nothing to do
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
        """
        Keeps the joystick's (X, Y) position inside a circular workspace
        limit. A circle is used instead of a square limit on each axis,
        because a square would let diagonal moves reach further than the
        arm can actually go.
        """
        dist = math.hypot(self.virtual_x, self.virtual_y)
        if dist > self.max_xy_radius:
            scale = self.max_xy_radius / dist
            self.virtual_x *= scale
            self.virtual_y *= scale

    def joy_callback(self, msg: Joy):
        # Button A: hold to mute the Z axis (pause insertion/retraction)
        if len(msg.buttons) > 0:
            current_button_a = msg.buttons[0]
            if current_button_a in [0, 6]:  # held down
                if self.interface != 'OFF':
                    self.interface = 'OFF'
                    self.joy_v_x = 0.0
                    self.joy_v_y = 0.0
                    self.get_logger().info('Button A held: Z-axis transmission suspended.')
            else:  # released
                if self.interface != 'ON':
                    self.interface = 'ON'
                    self.clutch_engaged_now = True
                    self.get_logger().info('Button A released: Z-axis transmission active.')

        # Button D: hold to enable joystick X/Y movement
        if len(msg.buttons) > 3:
            current_button_d = msg.buttons[3]
            if current_button_d in [0, 6]:  # held down
                if not self.joystick_active:
                    self.joystick_active = True
                    self.get_logger().info('Button D held: Joystick X/Y active.')
            else:  # released
                if self.joystick_active:
                    self.joystick_active = False
                    self.joy_v_x = 0.0
                    self.joy_v_y = 0.0
                    self.get_logger().info('Button D released: Joystick X/Y disabled.')

        # Button B: press once to reset everything back to the start position
        if len(msg.buttons) > 1:
            current_button_b = msg.buttons[1]
            if current_button_b == 1 and self.last_button_b == 0:  # rising edge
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

        # Button C: press once to recalibrate the RCM height.
        # Touch the tool tip to the patient's incision point first, then
        # press this button — the current tip height becomes the new RCM Z.
        if len(msg.buttons) > 2:
            current_button_c = msg.buttons[2]
            if current_button_c == 1 and self.last_button_c == 0:  # rising edge
                self.get_logger().warn('RCM Z recalibration triggered.')
                rcm_msg = JointState()
                rcm_msg.header.stamp = self.get_clock().now().to_msg()
                rcm_msg.name = ["SET_RCM_Z"]
                self.franka_msg_pub.publish(rcm_msg)
            self.last_button_c = current_button_c

        # Joystick axes only move the tool while Button D is held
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
        """Converts the incoming haptic force (N) into a torque command."""
        self.force_franka = msg.data
        self.torque_value = 0.025 * self.force_franka

    def joint_state_callback(self, msg):
        """Reads the ODrive's live position/velocity/effort for our axis."""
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
        """Sends a torque command to the ODrive's effort_controller."""
        cmd_msg = Float64MultiArray()
        cmd_msg.data = [torque]
        self.effort_cmd_pub.publish(cmd_msg)

    def process_homing(self):
        """
        Finds the rail's physical end-stop by gently pushing against it
        and watching for the position to stop changing. Runs once at
        startup, before normal operation begins.
        """
        if not self.odrive_connected:
            return
        current_time = self.get_clock().now().nanoseconds / 1e9

        if self.homing_phase == 0:
            # Push gently toward the end-stop
            self.set_hardware_controller(True)
            self.publish_effort_command(0.06)
            self.homing_start_time = current_time
            self.homing_phase = 1
            return

        if self.homing_phase == 1:
            # Give it time to reach the end-stop before checking
            if (current_time - self.homing_start_time) < 1.5:
                self.last_pos_for_homing = self.raw_pos
                return
            self.homing_phase = 2
            return

        if self.homing_phase == 2:
            # Wait for the position to stay still (hit the end-stop)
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
                self.homing_stop_time = 0.0  # still moving, keep waiting
            self.last_pos_for_homing = self.raw_pos

    def update_loop(self):
        """Main loop, runs at 1000 Hz. Tracks position and sends torque."""
        current_wall_time = time.time()
        dt = current_wall_time - self.last_time
        self.last_time = current_wall_time

        if not self.homing_done:
            self.process_homing()
            return

        # Convert the raw ODrive reading into a Z position in meters
        raw_travel_m = ((self.raw_pos - self.pos_offset) * 25) / 1000.0
        self.current_pos_adjusted = self.max_travel + raw_travel_m

        # Keep Z within the rail's physical length
        if self.current_pos_adjusted < 0.0:
            self.current_pos_adjusted = 0.0
        elif self.current_pos_adjusted > self.max_travel:
            self.current_pos_adjusted = self.max_travel

        # When Z transmission is re-enabled (Button A released), avoid a
        # jump by remembering the offset between the rail and the tool.
        if self.clutch_engaged_now:
            self.clutch_offset = self.virtual_pos - self.current_pos_adjusted
            self.clutch_engaged_now = False

        if self.interface == 'ON':
            self.virtual_pos = self.current_pos_adjusted + self.clutch_offset

        if self.joystick_active:
            self.virtual_x += self.joy_v_x * dt
            self.virtual_y += self.joy_v_y * dt
            self.clamp_xy_radius()

        # Publish rail state for RViz visualization
        rviz_msg = JointState()
        rviz_msg.header.stamp = self.get_clock().now().to_msg()
        rviz_msg.name = ["cart_axis"]
        rviz_msg.position = [self.current_pos_adjusted]
        rviz_msg.velocity = [self.vel]
        rviz_msg.effort = [self.effort]
        self.rviz_msg_pub.publish(rviz_msg)

        # Publish the combined interface state (Z, X, Y + button flags) for
        # the Franka controller to consume every cycle.
        state_msg = JointState()
        state_msg.header.stamp = self.get_clock().now().to_msg()
        state_msg.name = ["state"]
        state_msg.position = [self.virtual_pos, self.virtual_x, self.virtual_y]
        state_msg.velocity = [self.vel, self.joy_v_x, self.joy_v_y]
        # effort[1] carries the Button D flag, so the Franka controller can
        # tell exactly when the joystick is released (used for the RCM).
        state_msg.effort = [self.effort, 1.0 if self.joystick_active else 0.0, 0.0]
        self.franka_msg_pub.publish(state_msg)


        # To tune gravity_comp_torque: start at 0.0 and raise it in small
        # steps (e.g. 0.01) while watching the rail at rest.
        #   - too low  -> rail still sags down
        #   - too high -> rail slowly rises on its own
        #   - correct  -> rail stays still with nothing touching it
        # If raising the value makes it rise instead of counteracting the
        # sag, the sign is backwards — try a negative value instead.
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