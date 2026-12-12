import time
import numpy as np
import rclpy

from rclpy.node import Node
from std_msgs.msg import String, Float64MultiArray

from arm_control.kinematics import (
    forward_kinematics,
    inverse_kinematics
)

from lekiwi_sim.arm_model import JOINT_POINTS

class GestureArmController(Node):

    def __init__(self):
        super().__init__("gesture_arm_controller")

        # Controller configuration
        self.control_rate = 20.0
        self.command_timeout = 0.3
        self.feedback_timeout = 0.3
        self.gripper_speed = 30.0  # Percent per second
        self.rotation_speed = 20.0  # Degrees per second
        self.wrist_flex_speed = 20.0  # Degrees per second
        self.wrist_roll_speed = 20.0  # Degrees per second

        self.cartesian_speed = 0.025  # m/s
        self.max_ik_error = 0.0005   # m
        self.shoulder_origin = JOINT_POINTS[0].copy()

        # Joint tracking protection
        self.max_tracking_error = 5.0  # Degrees
        self.tracking_timeout = 0.5    # Seconds
        self.tracking_error_since = None
        self.tracking_fault = False

        # Joint position limits
        self.lower_limits = np.array([
            -115.0, -100.0, -90.0,
            -100.0, -100.0, 0.0
        ])

        self.upper_limits = np.array([
            115.0, 90.0, 95.0,
            100.0, 160.0, 100.0
        ])

        # Controller state
        self.current_state = None
        self.target_state = None

        self.command = "HOLD"
        self.last_command_time = None
        self.last_feedback_time = None
        self.last_update_time = time.monotonic()

        # ROS subscribers
        self.create_subscription(
            String,
            "/gesture_test/arm_command",
            self.on_gesture,
            10
        )

        self.create_subscription(
            Float64MultiArray,
            "/arm_state",
            self.on_arm_state,
            10
        )

        self.create_subscription(
            Float64MultiArray,
            "/sim_reset",
            self.on_sim_reset,
            10
        )

        self.reset_until = 0.0

        # ROS publisher
        self.arm_publisher = self.create_publisher(
            Float64MultiArray,
            "/arm_commands",
            10
        )

        # Control loop
        self.create_timer(
            1.0 / self.control_rate,
            self.control_loop
        )

        self.get_logger().info(
            "Gesture arm controller V1 initialized."
        )

    def on_sim_reset(self, msg):

        if self.tracking_fault:
            return

        if len(msg.data) != 6:
            return

        state = np.array(msg.data, dtype=float)

        if not np.all(np.isfinite(state)):
            return

        self.target_state = state.copy()
        self.command = "HOLD"
        self.last_command_time = None
        self.last_update_time = time.monotonic()

        self.reset_until = time.monotonic() + 1.0

        self.get_logger().info(
            "Arm controller synchronized with simulation reset."
        )

    def on_arm_state(self, msg):

        if len(msg.data) != 6:
            return

        state = np.array(msg.data, dtype=float)

        if not np.all(np.isfinite(state)):
            return

        self.current_state = state
        self.last_feedback_time = time.monotonic()

        if self.tracking_fault:
            return

        # Initialize from measured joint positions
        if self.target_state is None:

            self.target_state = state.copy()

            self.get_logger().info(
                "Arm feedback received. Controller ready."
            )

    def on_gesture(self, msg):

        if self.tracking_fault:
            return

        if time.monotonic() < self.reset_until:
            return

        command = msg.data.strip().upper()

        if command not in (
            "OPEN_GRIPPER",
            "CLOSE_GRIPPER",
            "ROTATE_LEFT",
            "ROTATE_RIGHT",
            "EXTEND",
            "RETRACT",
            "LIFT",
            "LOWER",
            "WRIST_UP",
            "WRIST_DOWN",
            "WRIST_CW",
            "WRIST_CCW",
            "HOLD"
        ):
            command = "HOLD"

        if command != self.command:
            self.get_logger().info(
                f"Arm command: {command}"
            )

        self.command = command
        self.last_command_time = time.monotonic()

    def check_tracking(self):

        if self.tracking_fault:
            return False

        if self.current_state is None:
            return False

        error = np.abs(
            self.target_state[:5] -
            self.current_state[:5]
        )

        max_error = float(np.max(error))
        now = time.monotonic()

        if max_error <= self.max_tracking_error:
            self.tracking_error_since = None
            return True

        if self.tracking_error_since is None:

            self.tracking_error_since = now

            self.get_logger().warning(
                f"Tracking paused: "
                f"joint {np.argmax(error) + 1}, "
                f"error = {max_error:.2f} deg"
            )

        elif (
            now - self.tracking_error_since
            >= self.tracking_timeout
        ):

            self.tracking_fault = True
            self.command = "HOLD"

            self.get_logger().error(
                f"Tracking fault: "
                f"joint {np.argmax(error) + 1}, "
                f"error = {max_error:.2f} deg. "
                f"Restart required after inspection."
            )

        return False

    def move_cartesian(self, command, dt):

        # Calculate the current commanded fingertip pose
        angles = self.target_state[:5].copy()

        position, direction = forward_kinematics(angles)

        target_position = position.copy()

        # Displacement for this control cycle
        step = self.cartesian_speed * dt

        # Horizontal vector from shoulder pan axis
        radial = (
            position[:2] - self.shoulder_origin[:2]
        )

        radius = np.linalg.norm(radial)

        # Calculate desired Cartesian displacement
        if command in ("EXTEND", "RETRACT"):

            if radius < 1e-6:
                return

            radial_direction = radial / radius

            if command == "EXTEND":

                target_position[:2] += (
                    step * radial_direction
                )

            elif command == "RETRACT":

                target_position[:2] -= (
                    min(step, radius) * radial_direction
                )

        elif command == "LIFT":

            target_position[2] += step

        elif command == "LOWER":

            target_position[2] -= step

        # Solve inverse kinematics
        new_angles, error = inverse_kinematics(
            target_position,
            direction,
            angles,
            iterations=20
        )

        # Reject invalid or unreachable solutions
        if not np.all(np.isfinite(new_angles)):
            return

        if not np.isfinite(error):
            return

        if error > self.max_ik_error:
            return

        # Reject excessive joint changes
        if np.max(np.abs(new_angles - angles)) > 5.0:
            return

        # Update arm joints without changing the gripper
        self.target_state[:5] = new_angles

    def control_loop(self):

        if time.monotonic() < self.reset_until:
            return

        now = time.monotonic()

        dt = min(
            now - self.last_update_time,
            0.1
        )

        self.last_update_time = now

        # Wait for initial arm feedback
        if self.target_state is None:
            return

        # Feedback watchdog
        if (
            self.last_feedback_time is None
            or now - self.last_feedback_time
            > self.feedback_timeout
        ):
            if not self.tracking_fault:
                self.get_logger().error(
                    "Arm feedback lost. Restart required after inspection."
                )

            self.tracking_fault = True
            self.command = "HOLD"
            self.last_command_time = None
            return

        # Gesture communication watchdog
        if (
            self.last_command_time is None
            or now - self.last_command_time
            > self.command_timeout
        ):
            self.command = "HOLD"

        # Verify physical joint tracking
        tracking_ok = self.check_tracking()

        if not tracking_ok:
            pass

        # Incremental gripper control
        elif self.command == "OPEN_GRIPPER":

            self.target_state[5] = min(
                self.target_state[5] + self.gripper_speed * dt,
                60.0
            )

        elif self.command == "CLOSE_GRIPPER":

            self.target_state[5] -= (
                self.gripper_speed * dt
            )

        elif self.command == "ROTATE_LEFT":

            self.target_state[0] -= (
                self.rotation_speed * dt
            )

        elif self.command == "ROTATE_RIGHT":

            self.target_state[0] += (
                self.rotation_speed * dt
            )

        elif self.command == "WRIST_UP":

            self.target_state[3] -= (
                self.wrist_flex_speed * dt
            )

        elif self.command == "WRIST_DOWN":

            self.target_state[3] += (
                self.wrist_flex_speed * dt
            )

        elif self.command == "WRIST_CW":

            self.target_state[4] += (
                self.wrist_roll_speed * dt
            )

        elif self.command == "WRIST_CCW":

            self.target_state[4] -= (
                self.wrist_roll_speed * dt
            )

        elif self.command in (
            "EXTEND",
            "RETRACT",
            "LIFT",
            "LOWER"
        ):

            self.move_cartesian(
                self.command,
                dt
            )

        # HOLD preserves the existing target

        # Enforce position limits
        self.target_state = np.clip(
            self.target_state,
            self.lower_limits,
            self.upper_limits
        )

        # Publish all six position targets
        msg = Float64MultiArray()
        msg.data = self.target_state.tolist()

        self.arm_publisher.publish(msg)


def main(args=None):

    rclpy.init(args=args)
    node = GestureArmController()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
