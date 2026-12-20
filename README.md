# Vision-Based Gesture Control of a LeKiwi Robot

Final project for **ROB-GY 6003**, Fall 2026, NYU Tandon School of Engineering.

A wearable-free teleoperation interface: one external RGB camera observes the operator's hands,
MediaPipe extracts 21 landmarks per hand, and the two hands are assigned to two subsystems of a
LeKiwi mobile manipulator — the right hand drives the mobile base, the left hand drives the 6-DOF
SO-101 arm and gripper. Commands are streamed over ROS 2.

Team: Geraldine Pineda Vega, Jiali Lin, Jorge Chavez.

---

## What is in this repository

| Path | Contents |
|---|---|
| `ros_ws/src/base_control/` | Mobile-base controller: subscribes to a `geometry_msgs/Twist`, clamps and converts it, publishes the LeKiwi base command. Includes unit tests and a dry-run mode. |
| `ros_ws/src/arm_control/` | Arm controller: forward and inverse kinematics, IK/FK nodes, and the gesture-to-joint-target controller with joint limits, IK rejection and tracking-fault protection. |
| `ros_ws/src/lekiwi_ros/` | Hardware and simulation bridge nodes built on LeRobot (`robot_node`, `sim_node`, `leader_node`). |
| `gesture_control/` | Perception pipeline: MediaPipe gesture recognition, custom geometric gestures, gesture-to-command mapping, palm-height speed control, and a two-state Kalman filter. |
| `lekiwi_sim/` | MuJoCo simulation entry point and arm geometry used by the kinematics module. |
| `docs/LeKiwi_Gesture_Base_Runbook.md` | Terminal-by-terminal startup procedure, safety checks and troubleshooting. |

## What is **not** included

- `aruco_localization` and `aruco_interfaces` from Assignment 4. The final system does not use
  marker-based localisation, so those packages are not part of this deliverable.
- The course-provided `hello_ros` tutorial package.
- Hardware calibration files, ROS build artefacts (`build/`, `install/`, `log/`), and recorded data.
- The MediaPipe model file is included (`gesture_recognizer.task`, 8 MB).

---

## Requirements

- Ubuntu 24.04, ROS 2 Jazzy
- Python 3.12
- `lerobot` (Hugging Face) — imports `lerobot.robots.lekiwi`
- For perception: `mediapipe`, `opencv-python`, `numpy`
- A USB RGB camera; LeKiwi base and SO-101 arm for hardware runs

Two conda environments were used during development:

- `ros_mujoco` — ROS 2 packages and controllers
- `gesture_ros` — MediaPipe and OpenCV

Both must use the same `ROS_DOMAIN_ID`.

## Build

```bash
conda activate ros_mujoco
source /opt/ros/jazzy/setup.bash
cd ros_ws
colcon build --symlink-install
source install/setup.bash
```

## Run

Start the hardware node first, then the controllers, then perception. The full sequence, including
safety checks and expected log lines, is documented in `docs/LeKiwi_Gesture_Base_Runbook.md`.

Brief version:

```bash
# 1. hardware bridge (motors off first, verify feedback, then restart with motors on)
ros2 run lekiwi_ros robot_node --ros-args -p port:=/dev/ttyACM0 -p enable_motors:=false

# 2. base controller (dry-run by default)
ros2 run base_control base_controller

# 3. arm controller
ros2 run arm_control gesture_arm_controller

# 4. perception, in the gesture environment
conda activate gesture_ros
cd gesture_control
python gesture_test.py --headless
```

## Tests

```bash
python -m pytest ros_ws/src/base_control/test -q
```

## Topics

| Topic | Type | Direction |
|---|---|---|
| `/gesture_test/base_velocity` | `geometry_msgs/Twist` | perception → base controller |
| `/gesture_test/arm_command` | `std_msgs/String` | perception → arm controller |
| `/base_commands` | `std_msgs/Float64MultiArray` (3) | base controller → hardware |
| `/arm_commands` | `std_msgs/Float64MultiArray` (6) | arm controller → hardware |
| `/arm_state` | `std_msgs/Float64MultiArray` (6) | hardware → controllers |
| `/base_velocity` | `geometry_msgs/TwistStamped` | hardware → diagnostics |

## Results

Five integrated pick-and-place trials completed (5/5). Combined gesture accuracy 83.3% (100% on the
pretrained MediaPipe vocabulary, 66.7% on the two custom geometric gestures). IK solve time reduced
from 109.40 ms to 22.87 ms mean over 1,200 workspace poses. Kalman filtering reduced palm-position
jitter by 53.4% at a cost of roughly 100 ms of lag.

## Project website

https://nyutandonrobgy60032026fallteam2.netlify.app/
