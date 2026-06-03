# Teleoperation ROS 2 Control Ecosystem

This repository integrates the control and teleoperation environment for a 4-DOF Franka Emika robot arm mounted on a linear rail driven by an ODrive motor, including CAN-based IMU sensor data acquisition.

---

## ODrive Calibration

Execute these configuration and calibration scripts via USB before running the ROS 2 network. Ensure the paths match the unified repository layout.

```bash
# 1. Initialize the CAN interface at 250000 bps
sudo ip link set can0 up type can bitrate 250000

# 2. Enumerate the ODrive device on the bus
python3 src/teleop_ros2_control/ODriveResources-master/examples/can_enumerate.py --channel can0 --save-config

# 3. Restore the device configuration parameters
python3 src/teleop_ros2_control/ODriveResources-master/examples/can_restore_config.py --channel can0 --node-id 0 --endpoints-json src/teleop_ros2_control/ODriveResources-master/examples/flat_endpoints.json --config src/teleop_ros2_control/ODriveResources-master/examples/config.json --save-config

# 4. Execute the motor calibration sequence
python3 src/teleop_ros2_control/ODriveResources-master/examples/can_calibrate.py --channel can0 --node-id 0 --save-config

# 5. Verify the CAN traffic status
sudo ip link set can0 up type can bitrate 250000
candump can0

Usage Instructions
1. Simulation and Core Controllers

Launch Gazebo, RViz, and the Cartesian Impedance controller (cart_imp_4dof) for the Franka arm:
Bash

ros2 launch franka_ls2n gazebo_cart_imp_4dof.launch.py

2. Teleoperation Interface

In a separate terminal, execute the core control loop interface. This node triggers the automatic time-delayed Homing sequence for the ODrive at 300 Hz and handles telemetry tracking:
Bash

ros2 launch edu_interface edu_interface.launch.py

Data Flow

The EDU interface processes hardware states and publishes joint transformations on /interface_state and inertial telemetry on /imu. The high-level impedance controller subscribes to these topics to drive the robot end-effector coordinates.
