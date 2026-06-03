# franka_ls2n

Cartesian impedance controller package for the **Franka FR3** robot, built on top of [franka_ros2](https://github.com/frankarobotics/franka_ros2) v2.2.0.

Developed at **LS2N** as part of the **PercuCob** project at Université de Nantes.

---

## Prerequisites

build the franka_ros2_ws and select the tag V2.2.0 of franka_ros2 package  

Install the franka_ros2 tag v2.2.0 dependencies 

---

## Setup

```bash
cd ~/ros2_ws/src
git clone https://gitlab.univ-nantes.fr/percucob_ls2n/franka_ls2n.git 
cd ~/ros2_ws
source ~/franka_ros2_ws/install/setup.bash
colcon build 
```

---


## Usage

### 4-DOF controller with EDU interface

Launches Gazebo + RViz + `CartImp4DoF` controller:

```bash
ros2 launch franka_ls2n gazebo_cart_imp_4dof.launch.py
```

In a second terminal, launch the EDU teleop interface:

```bash
ros2 launch edu_interface edu_interface.launch.py
```

The EDU interface publishes joint states on `/interface_state` and IMU data on `/imu`, which the controller use to move the end-effector.

---

### 6-DOF controller with interactive marker

Launches Gazebo + RViz (with interactive marker) + `CartImpKDL6DoF` controller:

```bash
ros2 launch franka_ls2n gazebo_cart_imp_coro_IM_6dof.launch.py
```

The `interactive_marker.py` node initialises the marker at the current TCP pose and publishes the desired pose to `/franka/pose`. Drag the 6-DOF marker in RViz to move the robot.

---

### Joint position example (reference)

Launches the standard `franka_example_controllers/JointPositionExampleController`:

```bash
ros2 launch franka_ls2n gazebo_joint_position_controller.launch.py
```

---
