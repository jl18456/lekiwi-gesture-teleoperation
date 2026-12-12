
import rclpy

from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist


# ==========================================
# 1. ROS 2 PUBLISHER CLASS
# ==========================================

class GesturePublisher(Node):

    def __init__(self, namespace="/gesture_test"):

        # Initialize the ROS 2 node
        super().__init__("gesture_publisher")

        # Create publisher for the base command
        self.base_command_publisher = self.create_publisher(
            String,
            f"{namespace}/base_command",
            10
        )

        # Create publisher for the base velocity
        self.base_velocity_publisher = self.create_publisher(
            Twist,
            f"{namespace}/base_velocity",
            10
        )

        # Create publisher for the arm command
        self.arm_command_publisher = self.create_publisher(
            String,
            f"{namespace}/arm_command",
            10
        )

        self.get_logger().info(
            "Gesture publisher initialized"
        )


    # ==========================================
    # 2. PUBLISH BASE COMMAND
    # ==========================================

    def publish_base_command(self, command):

        # Create a String message
        msg = String()

        # Assign the gesture command
        msg.data = command

        # Publish the message
        self.base_command_publisher.publish(msg)


    # ==========================================
    # 3. PUBLISH BASE VELOCITY
    # ==========================================

    def publish_base_velocity(self, linear_x, angular_z):

        # Create a Twist message
        msg = Twist()

        # Assign linear velocities
        msg.linear.x = float(linear_x)
        msg.linear.y = 0.0
        msg.linear.z = 0.0

        # Assign angular velocities
        msg.angular.x = 0.0
        msg.angular.y = 0.0
        msg.angular.z = float(angular_z)

        # Publish the velocity message
        self.base_velocity_publisher.publish(msg)


    # ==========================================
    # 4. PUBLISH ARM COMMAND
    # ==========================================

    def publish_arm_command(self, command):

        # Create a String message
        msg = String()

        # Assign the arm command
        msg.data = command

        # Publish the message
        self.arm_command_publisher.publish(msg)


    # ==========================================
    # 5. PUBLISH ALL COMMANDS
    # ==========================================

    def publish_commands(
        self,
        base_command,
        arm_command,
        linear_x,
        angular_z
    ):

        # Force zero velocity for STOP
        if base_command == "STOP":

            linear_x = 0.0
            angular_z = 0.0

        # Publish all three messages
        self.publish_base_command(base_command)

        self.publish_base_velocity(
            linear_x,
            angular_z
        )

        self.publish_arm_command(arm_command)


    # ==========================================
    # 6. SAFE STOP COMMAND
    # ==========================================

    def stop_robot(self):

        # Stop the mobile base
        # Hold the robotic arm
        self.publish_commands(
            "STOP",
            "HOLD",
            0.0,
            0.0
        )

