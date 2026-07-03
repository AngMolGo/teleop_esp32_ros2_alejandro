# Teleoperation ROS 2 Control Ecosystem

This repository integrates the control and teleoperation environment for a 4-DOF Franka robot arm.

## Usage Instructions

### 1. Simulation and Core Controllers

Launch Gazebo, RViz, and the Cartesian Impedance controller (`cart_imp_4dof`) for the Franka arm:

```bash
ros2 launch franka_ls2n gazebo_cart_imp_4dof.launch.py
```

### 2. Teleoperation Interface

In a separate terminal, execute the core control loop interface. This node triggers the automatic time-delayed Homing sequence for the ODrive and handles telemetry tracking:

```bash
ros2 launch edu_interface edu_interface.launch.py
```

---
