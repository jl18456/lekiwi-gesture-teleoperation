# Project Jester — Gesture-based LeKiwi teleoperation

Team: Geraldine (vision), Johnny (base), Jorge (arm and Kalman filter).

This is a source-only consolidation of the supplied archives. Original Python and ROS source files are unchanged. ROS build/install/log folders, caches, unrelated assignment packages and recordings are excluded. Simulation models and meshes are retained. Original archives remain the backups.

## Setup (Ubuntu 24.04 / ROS 2 Jazzy)
Use the existing `ros_mujoco` and `gesture_ros` environments from the runbook. In a fresh terminal, from this project root:

```bash
conda activate ros_mujoco
source /opt/ros/jazzy/setup.bash
python -m pip install -e .
cd ros_ws
colcon build --symlink-install
source install/setup.bash
ros2 pkg executables arm_control
ros2 pkg executables base_control
ros2 pkg executables lekiwi_ros
```

These are proposed setup steps, not tested here. Verify Python/ROS compatibility and existing dependencies before running nodes. The original runbook uses the old FOR26 path; substitute this workspace path. Do not source both workspaces in the same terminal. Keep motors disabled for initial checks. Calibration files and installed environments are not included.

## Next work
- Implement standalone Kalman filter and offline tests; coordinate vision integration with Geraldine.
- Implement arm controller in ros_ws/src/arm_control/arm_control and register its entry point.
- Test with simulation, then verify hardware calibration and safety limits before live tests.
- Store experimental measurements in data/raw and data/processed; plots in results.

No new controller or filter has been implemented yet. Existing code has not been executed or built in this environment.
