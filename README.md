# edu_interface_4dof — Franka FR3 RCM Teleoperation Stack

Teleoperation stack for a Franka FR3 with a Cartesian impedance controller
constrained to a **Remote Center of Motion (RCM)**, driven by a physical
interface (joystick + ODrive linear rail + IMU + trigger) built for
laparoscopic-style teleoperation.

Developed at LS2N as part of the **PercuCob** project at Université de Nantes,
built on top of [franka_ros2](https://github.com/frankarobotics/franka_ros2) v2.2.0.

## Packages in this workspace

| Package | What it does |
|---|---|
| `franka_ls2n` | The Cartesian impedance controller (`CartImp6DoF`) that runs on the Franka FR3 — RCM constraint, verticalization, tool offset for a laparoscopic camera. |
| `edu_interface` | Bridges the physical interface (joystick + ODrive) to the Franka controller. Also includes the virtual haptic wall simulation. |
| `teleop_can_bridge` | ROS2 node + ESP32 firmware. Reads the IMU, joystick, and trigger over CAN and republishes them as ROS2 topics. |
| `ros_odrive` (`odrive_ros2_control`) | `ros2_control` hardware interface for the ODrive, used to drive the interface's linear rail. |

## 1. Prerequisites

### 1.1 franka_ros2 (required for the Franka controller)

```bash
cd ~/franka_ros2_ws
# build franka_ros2, tag v2.2.0
```

Follow franka_ros2's own instructions to build the workspace and install its
dependencies for tag `v2.2.0`. `franka_ls2n` depends on this workspace being
built and sourced first.

### 1.2 ODrive tools (required for the physical interface)

```bash
sudo apt update
sudo apt install can-utils
pip3 install python-can odrive
```

Motor and encoder calibration is done directly through the ODrive S1
platform (odrivetool / GUI), based on the real motor's datasheet values
(phase resistance, pole pairs, torque constant, KV, etc.) — this is a
one-time setup step done by whoever wires up the physical interface, not
something this repo automates.

### 1.3 ESP32 firmware dependencies (Arduino IDE / PlatformIO)

The firmware in `teleop_can_bridge/hardware/esp32_teleop_can/` needs these
libraries (already vendored in `teleop_can_bridge/hardware/libraries/`, or
installable via the Arduino Library Manager):

- `DFRobot_BNO055` — IMU
- `JoystickHandle` — I2C joystick module
- `ams_as5048b` (`AMS_AS5048B`) — magnetic encoder used as the trigger
- `Preferences` — built into the ESP32 Arduino core, no separate install needed

## 2. Workspace setup

```bash
mkdir -p ~/teleop_ws/src
cd ~/teleop_ws/src
git clone <this-repo-url> edu_interface_4dof
cd ~/teleop_ws
source /opt/ros/humble/setup.bash
source ~/franka_ros2_ws/install/setup.bash
colcon build --symlink-install
```

Every new terminal needs both of these sourced before running anything from
this workspace:

```bash
source /opt/ros/humble/setup.bash
source ~/franka_ros2_ws/install/setup.bash
source ~/teleop_ws/install/setup.bash
```

## 3. Hardware setup (one-time, or after re-flashing/re-calibrating)

### 3.1 ODrive calibration

With the ODrive connected via CAN, bring the CAN interface up:

```bash
sudo ip link set can0 up type can bitrate 250000
```

From there, calibrate the motor and encoder through `odrivetool` (or the
ODrive GUI), using the real motor's datasheet values as the starting point
for phase resistance, pole pairs, torque constant, etc. This is a manual,
one-time step tied to the specific motor in use.

If you ever run `odrv0.erase_configuration()` to reset the ODrive from
scratch, remember it wipes **both** the motor calibration and the
encoder-offset calibration — run a full calibration afterward:

```python
odrv0.axis0.requested_state = AxisState.FULL_CALIBRATION_SEQUENCE
```

### 3.2 ESP32 firmware

1. Open `teleop_can_bridge/hardware/esp32_teleop_can/esp32_teleop_can.ino` in
   the Arduino IDE.
2. Install the libraries listed in 1.3 above.
3. Wiring:
   - BNO055 IMU + AS5048B trigger encoder: share the `Wire` bus, SDA=GPIO8, SCL=GPIO9.
     AS5048B address `0x40` (verify with an I2C scanner if unsure).
   - Joystick: `Wire1` bus, SDA=GPIO5, SCL=GPIO6.
   - CAN transceiver (SN65HVD230): TX=GPIO17, RX=GPIO18, 250 kbps.
4. Flash it. On boot, it loads a saved trigger calibration from flash if one
   exists, otherwise falls back to defaults.

**Calibrating the trigger** (whenever it drifts — sensor reconnects, time,
mechanical movement): hold the trigger still (released) for about half a
second, then press-and-release it 3 times quickly within 2 seconds. The
board detects this gesture automatically, averages the 3 press peaks, and
saves the result to flash — no need to edit the firmware. Progress prints to
the Serial monitor at 115200 baud.

## 4. Running the stack

Each of these runs in its own terminal, sourced as in step 2. Start the
interface first, then the Franka simulation.

**Terminal 1 — Physical interface (joystick, ODrive, IMU bridge, RViz):**

```bash
ros2 launch edu_interface edu_interface.launch.py
```

**Terminal 2 — Franka simulation + controller:**

```bash
ros2 launch franka_ls2n gazebo_cart_imp_6dof.launch.py
```

**Terminal 3 (optional) — Virtual haptic wall:**

```bash
ros2 run edu_interface virtual_wall_bridge
```

**Terminal 4 (optional) — Watch the trigger value:**

```bash
ros2 topic echo /trigger
```

## 5. Controls (joystick buttons)

| Button | Color | Action |
|---|---|---|
| **A** | Yellow | Hold to mute the Z axis (pause insertion/retraction) |
| **B** | Red | Press once to reset everything back to the home (verticalized) pose |
| **C** | White | Press once to recalibrate the RCM's height — touch the tool tip to the patient's incision point *first*, then press |
| **D** | Blue | Hold to enable joystick X/Y positioning |
| Trigger | — | 0-100%, currently just published on `/trigger` — reserved for future gripper control on the Franka's hand |

## 6. How a session normally goes

1. Launch the interface (Terminal 1).
2. Launch the Franka controller (Terminal 2) and wait — it verticalizes the
   tool automatically (aligns the camera straight down) as soon as it
   initializes. No input needed for this step.
3. Hold **Button D** (blue) and use the joystick to position the camera over
   the intended insertion point. The camera stays vertical during this — the
   IMU is ignored while D is held.
4. Release **D**. This is now "RCM mode": the ODrive controls insertion
   depth along the tool's axis, and the IMU tilts/rotates the camera, pivoting
   around the RCM point. You can hold D again at any time to reposition X/Y
   before continuing.
5. Once the tip is physically touching the incision point, press **Button C**
   (white) to fine-calibrate the RCM's exact height.
6. Press **Button B** (red) at any time for a full reset back to the
   original verticalized pose.

## 7. Key topics

| Topic | Type | Description |
|---|---|---|
| `/interface_state` | `sensor_msgs/JointState` | Joystick/ODrive commands + button flags, sent to the Franka controller |
| `/imu` | `sensor_msgs/Imu` | IMU orientation |
| `/joy` | `sensor_msgs/Joy` | Joystick axes/buttons |
| `/trigger` | `std_msgs/Float64` | Trigger value, 0-100% |
| `/franka_tcp_pose` | `geometry_msgs/PoseStamped` | Real flange pose (measured) |
| `/franka_tip_pose` | `geometry_msgs/PoseStamped` | Real tool tip pose (measured, includes camera offset) |
| `/franka_rcm_position` | `geometry_msgs/PointStamped` | Current RCM point, for RViz |
| `/force_franka` | `std_msgs/Float64` | Haptic force command (from the virtual wall, or any future force source) |
| `/virtual_wall_marker` | `visualization_msgs/Marker` | RViz marker for the haptic wall |

## 8. Changing common settings

### Haptic wall height

Edit `z_wall_franka` in:

```
edu_interface/edu_interface/virtual_wall_bridge.py
```

This is the world Z height (in the tip frame) where the wall starts pushing
back. Only needs changing in this one file.

### Camera length / mounting angle

The laparoscopic camera's offset from the flange (length + tilt angle) is
used in two places, and **both must be updated together** or the RViz
visualization won't match what the controller actually does:

1. **The controller** (what actually drives the robot):
   ```
   franka_ls2n/include/franka_ls2n/cart_imp_6dof.hpp
   ```
   Edit `tool_length_` (meters) and `tool_angle_` (radians — currently
   `M_PI / 6.0` for 30°, tilted about the flange's local Y axis).

2. **The RViz visualization only** (doesn't affect the robot's motion):
   ```
   franka_ls2n/scripts/camera_visualizer.py
   ```
   Edit `self.cam_length` (meters) and the `30.0` degree value passed to
   `Rotation.from_euler('y', 30.0, degrees=True)`.

If you only change one of the two, the camera marker in RViz will be drawn
in the wrong place relative to where the tool tip actually is.

## 9. Troubleshooting

**IMU (or other CAN device) data isn't showing up on its topic:**

1. Confirm CAN is actually up before launching anything:
   ```bash
   sudo ip link set can0 up type can bitrate 250000
   ```
   This has to be done every time the machine reboots — it doesn't persist
   on its own. Launching the ROS2 nodes before this step will leave them
   with no data to read.

2. Check the raw CAN traffic directly, independent of ROS2, to see if the
   ESP32 is sending anything at all:
   ```bash
   candump can0
   ```
   If nothing appears here, the problem is on the ESP32/wiring side (check
   the CAN transceiver wiring, that the firmware is actually running, and
   that its `TWAI init OK` message printed over Serial). If frames *do*
   appear in `candump` but the ROS2 topic is still empty, the problem is in
   `teleop_can_bridge` (wrong CAN ID filter, or the node isn't running) —
   check with:
   ```bash
   ros2 node list
   ros2 topic list
   ```