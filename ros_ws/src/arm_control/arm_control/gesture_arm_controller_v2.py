import time
import numpy as np
import rclpy

from rclpy.node import Node
from std_msgs.msg import String, Float64MultiArray


class GestureArmController(Node):

    def __init__(self):
        super().__init__("gesture_arm_controller")

        # Controller configuration
        self.control_rate = 20.0
        self.command_timeout = 0.3
        self.feedback_timeout = 0.3
        self.gripper_speed = 100.0  # Percent per second
        self.rotation_speed = 20.0  # Degrees per second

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

    def on_arm_state(self, msg):

        if len(msg.data) != 6:
            return

        state = np.array(msg.data, dtype=float)

        if not np.all(np.isfinite(state)):
            return

        self.current_state = state
        self.last_feedback_time = time.monotonic()

        # Initialize from measured joint positions
        if self.target_state is None:

            self.target_state = state.copy()

            self.get_logger().info(
                "Arm feedback received. Controller ready."
            )

    def on_gesture(self, msg):

        command = msg.data.strip().upper()

        if command not in (
            "OPEN_GRIPPER",
            "CLOSE_GRIPPER",
            "ROTATE_LEFT",
            "ROTATE_RIGHT",
            "HOLD"
        ):
            command = "HOLD"

        if command != self.command:
            self.get_logger().info(
                f"Arm command: {command}"
            )

        self.command = command
        self.last_command_time = time.monotonic()

    def control_loop(self):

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
            self.target_state = None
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

        # Incremental gripper control
        if self.command == "OPEN_GRIPPER":

            self.target_state[5] += (
                self.gripper_speed * dt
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
