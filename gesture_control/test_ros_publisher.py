
import rclpy
import time

from ros_publisher import GesturePublisher


def main():

    # Initialize ROS 2
    rclpy.init()

    # Create the gesture publisher
    publisher = GesturePublisher(
        namespace="/gesture_test"
    )

    try:

        while rclpy.ok():

            # Simulate gesture recognition outputs
            base_command = "FORWARD"
            arm_command = "HOLD"

            linear_x = 0.10
            angular_z = 0.0

            # Publish simulated commands
            publisher.publish_commands(
                base_command,
                arm_command,
                linear_x,
                angular_z
            )

            print(
                f"Base: {base_command} | "
                f"Arm: {arm_command} | "
                f"Linear: {linear_x} | "
                f"Angular: {angular_z}"
            )

            # Process ROS 2 callbacks
            rclpy.spin_once(
                publisher,
                timeout_sec=0.0
            )

            # Publish approximately 10 times per second
            time.sleep(0.1)

    except KeyboardInterrupt:

        print("\nStopping publisher")

    finally:

        # Attempt to publish safe stop commands
        if rclpy.ok():

            publisher.stop_robot()

        # Clean up the node
        publisher.destroy_node()

        if rclpy.ok():

            rclpy.shutdown()


if __name__ == "__main__":

    main()

