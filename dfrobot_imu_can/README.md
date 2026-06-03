# dfrobot_imu_can

ROS2 package for acquiring orientation data from a DFROBOT BNO055 IMU sensor over a CAN bus, with a 3D RViz visualization.

---

## Overview

This package provides a complete pipeline for reading quaternion orientation from a BNO055 IMU connected via CAN through an ESP32 bridge, publishing it as a standard ROS2 `sensor_msgs/Imu` message, and visualizing the sensor orientation in RViz2 using a 3D mesh model.
---

## Hardware Requirements

| Component | Role |
|---|---|
| DFROBOT Gravity 10DOF (BNO055) | 9-axis IMU sensor (orientation via quaternion) |
| ESP32-S3 | Microcontroller — reads IMU over I2C, transmits over CAN |
| SN65HVD230 | CAN bus transceiver (3.3V compatible) |

Wiring details are in [hardware/Wiring_Diagram.pdf](hardware/Wiring_Diagram.pdf).

---


## CAN Protocol

The ESP32 firmware encodes the full quaternion across two 8-byte CAN frames because a single frame cannot hold four 32-bit floats.

| CAN ID | Contents | Bytes |
|---|---|---|
| `0x100` | Quaternion X, Y | `[qx: float32][qy: float32]` |
| `0x101` | Quaternion Z, W | `[qz: float32][qw: float32]` |

- **Baud rate:** 250 kbps
- **Node ID:** `0x08`
- **Frame format:** CANSimple protocol uses standard 11-bit message identifiers: `CAN ID = (NODE_ID << 5) | CMD`
    see Odrive CAN protocol for more details : "https://docs.odriverobotics.com/v/latest/manual/can-protocol.html#can-protocol" 

---

## Setup

### 1. Install system dependencies

```bash
sudo apt update
sudo apt install can-utils
```


### 3. Clone and build

```bash
cd ~/ros2_ws/src
git clone https://gitlab.univ-nantes.fr/percucob_ls2n/dfrobot_imu_can.git
cd ~/ros2_ws
colcon build --packages-select dfrobot_imu_can
source install/setup.bash
```

### 4. Flash the ESP32 firmware

Open `hardware/esp_bno055_can/esp_bno055_can.ino` in the Arduino IDE and upload it to the ESP32-S3, following the wiring described in [hardware/Wiring_Diagram.pdf](hardware/Wiring_Diagram.pdf).


## Usage

###  Bring up the CAN interface

Run this commands to initiate CAN serial 
```bash
sudo ip link set can0 up type can bitrate 250000
sudo ip link set can0 up
```

Verify the interface is active:

```bash
candump can0 
```

### Launch IMU receiver + RViz visualization

```bash
ros2 launch dfrobot_imu_can imu_rviz.launch.py
```


### Run the receiver node only (no visualization)

```bash
ros2 run dfrobot_imu_can can_imu_receiver_node
```

---

## Package Structure

```
dfrobot_imu_can/
├── src/
│   └── can_imu_node.cpp          # ROS2 node — reads CAN frames and publishes sensor_msgs/Imu
├── scripts/
│   └── imu_rviz.py               # Python script for RViz visualization
├── launch/
│   └── imu_rviz.launch.py        # Launch file: starts the receiver node + RViz2
├── rviz/
│   └── imu.rviz                  # RViz2 configuration for 3D IMU visualization
├── description/
│   └── visual/
│       └── DFROBOT_Gravity.dae   # visual mesh model displayed in RViz2
├── hardware/
│   ├── esp_bno055_can/
│   │   └── esp_bno055_can.ino    # Arduino firmware for ESP32-S3 (I2C → CAN bridge)
│   └── Wiring_Diagram.pdf        # Hardware wiring reference
├── CMakeLists.txt
└── package.xml
```

