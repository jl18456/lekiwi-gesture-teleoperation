# LeKiwi Gesture-to-Base Integration Runbook

**Owner:** Johnny (mobile base control)
**Robot:** LeKiwi (3-wheel omni base) + SO-101 arm
**Stack:** ROS 2 Jazzy, Ubuntu 24.04, conda
**Last updated:** 2026-12-05

---

## 1. Scope

This document covers **one link only**:

```
Geraldine's gesture node  ──►  /gesture_test/base_velocity  ──►  base_controller  ──►  /base_commands  ──►  robot_node  ──►  wheels
```

Out of scope: hand tracking, gesture classification, arm control, camera calibration.

**Rule:** do not modify files under `~/gesture_control/`. If the gesture side misbehaves, describe the symptom and report it to Geraldine.

---

## 2. Interfaces

### 2.1 Input (from the gesture pipeline)

| Item | Value |
|---|---|
| Topic | `/gesture_test/base_velocity` |
| Type | `geometry_msgs/msg/Twist` |
| `linear.x` | m/s, positive = forward, range ±0.20 |
| `angular.z` | rad/s, positive = counter-clockwise, range ±0.50 |
| Rate | 8–20 Hz (camera frame rate) |

### 2.2 Output (to the LeKiwi hardware node)

| Item | Value |
|---|---|
| Topic | `/base_commands` |
| Type | `std_msgs/msg/Float64MultiArray` |
| Length | **exactly 3** |
| Layout | `[forward m/s, left m/s, turn deg/s]` |
| Unit warning | turn is **degrees per second**, not radians |

### 2.3 Read-only reference topics

| Topic | Type | Meaning |
|---|---|---|
| `/base_velocity` | `geometry_msgs/msg/TwistStamped` | measured wheel velocity (for metrics only) |
| `/odom` | `nav_msgs/msg/Odometry` | integrated odometry |
| `/arm_commands` | `std_msgs/msg/Float64MultiArray` | arm joint targets (Jorge) |

### 2.4 Controller parameters

| Parameter | Default | Notes |
|---|---|---|
| `dry_run` | `true` | true = log only, no publisher created |
| `max_linear` | `0.15` m/s | hardware-safe cap; gesture side may request up to 0.20 |
| `max_angular_rad` | `0.50` rad/s | matches the gesture side |
| `watchdog` | `0.30` s | zero output if no Twist received |
| `accel` | `0.30` m/s² | slew-rate limit on linear velocity |
| `turn_accel_deg` | `90.0` deg/s² | slew-rate limit on angular velocity |
| `forward_sign` | `1.0` | verified on hardware |
| `turn_sign` | `1.0` | verified on hardware |

---

## 3. Terminal layout

Six terminals, each dedicated to one role.

| Terminal | Role | Environment |
|---|---|---|
| T1 | `base_controller` (Johnny) | `ros_mujoco` |
| T2 | gesture node (Geraldine) | `gesture_ros` |
| T3 | monitoring | `ros_mujoco` |
| T4 | `robot_node` (live mode only) | `ros_mujoco` |
| T5 | emergency stop (idle) | any |
| T0 | one-off checks / builds | `ros_mujoco` |

Only **T1** and **T2** are needed for dry-run.

### 3.1 Environment setup (once per terminal)

`~/env.sh`:

```bash
cat > ~/env.sh << 'EOF'
conda activate ros_mujoco
source /opt/ros/jazzy/setup.bash
cd ~/FOR26/ros_ws && source install/setup.bash
EOF
```

Every terminal that runs Johnny's code starts with:

```bash
source ~/env.sh
```

Terminals running the gesture code start with:

```bash
conda activate gesture_ros
cd ~/gesture_control
```

---

## 4. Pre-flight checks (T0, 30 seconds)

```bash
ls /dev/video0              # camera present
ls /dev/ttyACM0             # base controller present

sudo lsof /dev/video0       # nothing else may hold the camera
pgrep -af "ros2 topic pub"  # no stale publisher (must be empty)
pgrep -af "gesture_test|base_controller|robot_node"   # no stale nodes
```

If anything is stale:

```bash
pkill -f gesture_test
pkill -f base_controller
pkill -f "ros2 topic pub"
```

---

## 5. Mode A — Dry run (motors disabled)

Use this **after every code change**, and before the first live run of the day. Nothing reaches the motors.

### T1 — controller

```bash
source ~/env.sh
ros2 run base_control base_controller
```

Expected first line:

```
[INFO] [base_controller]: DRY RUN (nothing reaches the motors) | in=/gesture_test/base_velocity out=/base_commands | max_linear=0.15 m/s max_angular=0.5 rad/s watchdog=0.3 s
```

### T2 — gesture node

```bash
conda activate gesture_ros
cd ~/gesture_control
python gesture_test.py --headless
```

Expected:

```
Width: 1280.0
Height: 720.0
FPS: 30.0
Gesture recognition started
Publishing to: /gesture_test
Headless mode enabled
```

`--headless` suppresses the preview window only; the camera is still used.

### T3 — monitoring (optional)

```bash
source ~/env.sh
ros2 topic hz /gesture_test/base_velocity
```

Healthy: **8–20 Hz**. Below 5 Hz the control loop will feel laggy.

### 5.1 Acceptance table

Right hand only; the left hand must be out of frame.

| Gesture | Expected in T1 |
|---|---|
| Thumb up | `DRY cmd=(+0.xxx, +0.000) -> [0.xxx, 0.0, 0.0]` |
| Thumb down | `DRY cmd=(-0.xxx, +0.000) -> [-0.xxx, 0.0, 0.0]` |
| Victory | `DRY cmd=(+0.000, +0.xxx) -> [0.0, 0.0, +xx.x]` |
| Pointing up | `DRY cmd=(+0.000, -0.xxx) -> [0.0, 0.0, -xx.x]` |
| Open palm | `DRY cmd=(+0.000, +0.000) -> [0.0, 0.0, 0.0]` |
| Hand leaves frame | `... -> [0.0, 0.0, 0.0]  [WATCHDOG]` |

**Unit check:** an `angular.z` of `0.25` must appear as `14.32` on the output. Seeing `0.25` means the rad→deg conversion is broken.

**Saturation check:** `angular.z` of `0.50` must clamp to `28.65`, and `linear.x` of `1.0` must clamp to `0.15`.

If all rows pass, proceed to Mode B.

---

## 6. Mode B — Live (motors enabled)

**Start order matters:** robot → controller → gesture. T5 stays idle.

### T4 — robot node (start first)

```bash
source ~/env.sh
ros2 run lekiwi_ros robot_node --ros-args \
  -p port:=/dev/ttyACM0 \
  -p enable_motors:=true \
  -p rate_hz:=20.0
```

Required line:

```
[WARN] [robot_node]: MOTORS ARE ON. The arm follows arm_commands. Keep a hand on the power switch.
```

If it prints `Read-only: publishing arm_state, motors off`, the motors are disabled — stop and restart. The arm becomes stiff and holds its pose; keep hands clear of the joints.

### T1 — controller, live

Restart T1 (Ctrl-C the dry-run instance first):

```bash
source ~/env.sh
ros2 run base_control base_controller --ros-args -p dry_run:=false
```

Required line:

```
[INFO] [base_controller]: LIVE | in=/gesture_test/base_velocity out=/base_commands | ...
```

### T2 — gesture node

```bash
conda activate gesture_ros
cd ~/gesture_control
python gesture_test.py --headless
```

### T3 — monitor

```bash
source ~/env.sh
ros2 topic echo /base_commands
```

Expected: a steady 20 Hz stream; `data: [0.0, 0.0, 0.0]` at rest.

### T5 — emergency stop (keep idle)

```bash
pkill -f "ros2 topic pub"     # stale publisher
pkill -f base_controller      # your node
# last resort: physical power switch
```

### 6.1 Safety checklist before the first command

- [ ] Clear floor, 1 m ahead of the robot
- [ ] Hand on the power switch
- [ ] Hands clear of the arm joints
- [ ] First test at `0.05` m/s or lower
- [ ] On any anomaly: cut power, do not read logs first

---

## 7. Shutdown order

Wrong order leaves motors energised.

```
1. T2  (gesture)      Ctrl-C
2. T1  (controller)   Ctrl-C
3. T4  (robot_node)   Ctrl-C    ← last; it disconnects the bus and releases the arm
```

Verify nothing survives:

```bash
pgrep -af "gesture_test|base_controller|robot_node"
```

---

## 8. Code change workflow

`colcon` copies sources into `install/`; running without rebuilding executes the old code.

```bash
source ~/env.sh
cd ~/FOR26/ros_ws
colcon build --packages-select base_control
source install/setup.bash
python -m pytest src/base_control/test/test_base_mapping.py -q     # expect 9 passed
```

Then restart T1.

---

## 9. Troubleshooting

| Symptom | First check | Fix |
|---|---|---|
| T1 receives nothing | `ros2 topic hz /gesture_test/base_velocity` | 0 Hz → gesture node down, or `ROS_DOMAIN_ID` mismatch |
| Data arrives, wheels idle | T4 shows `MOTORS ARE ON`? | Restart `robot_node` with `enable_motors:=true` |
| Wheels move the wrong way | sign of `data` in T3 | Record it; report to the gesture side |
| Motion is jerky | `ros2 topic hz /gesture_test/base_velocity` | Below 8 Hz → lower camera resolution to 640×480 |
| `Could not open camera` | `sudo lsof /dev/video0` | Kill the process holding the camera |
| `No module named 'rclpy'` | `which python` | `source ~/env.sh` |
| `No module named 'lerobot'` | `which python` | Wrong conda environment |
| `Package 'base_control' not found` | — | `source install/setup.bash` |
| Robot keeps driving after Ctrl-C | `pgrep -af "ros2 topic pub"` | `pkill -f "ros2 topic pub"` |
| Two publishers on `/base_commands` | `ros2 topic info -v /base_commands` | `pkill -f "ros2 topic pub"` |

---

## 10. Quick reference card

```
PRE-FLIGHT   ls /dev/video0 ; ls /dev/ttyACM0 ; pgrep -af "ros2 topic pub"

DRY RUN      T1: ros2 run base_control base_controller
             T2: python gesture_test.py --headless
             T3: ros2 topic hz /gesture_test/base_velocity

LIVE         T4: ros2 run lekiwi_ros robot_node --ros-args -p port:=/dev/ttyACM0 \
                    -p enable_motors:=true -p rate_hz:=20.0
             T1: ros2 run base_control base_controller --ros-args -p dry_run:=false
             T2: python gesture_test.py --headless
             T3: ros2 topic echo /base_commands
             T5: pkill -f base_controller

SHUTDOWN     T2 → T1 → T4

REBUILD      colcon build --packages-select base_control && source install/setup.bash

UNITS        input  angular.z [rad/s]  →  output turn [deg/s]   (×57.3)
```

---

## 11. Verified behaviour (2026-12-05)

| Check | Result |
|---|---|
| Forward / backward direction | correct |
| Left / right rotation direction | correct |
| rad/s → deg/s conversion | correct (0.25 → 14.32) |
| Clamping | correct (1.0 → 0.15, 9.0 → 28.65) |
| NaN / inf handling | zero output |
| Watchdog (0.3 s) | correct |
| `robot_node` fallback (0.5 s) | correct |
| Gesture → base, live | working (thumb up/down, victory, pointing up) |
| Open palm → stop | working |
