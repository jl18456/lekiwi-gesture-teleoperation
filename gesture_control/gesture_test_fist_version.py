
import cv2
import mediapipe as mp
import time
import argparse
import rclpy

from custom_gestures import is_pointing_down
from command_mapping import get_base_command, get_arm_command
from speed_control import calculate_velocity
from ros_publisher import GesturePublisher
from kalman_filter import KalmanFilter

from wrist_control import (
    get_hand_orientation,
    get_wrist_command,
)

import numpy as np

# ==========================================
# 1. CONFIGURATION
# ==========================================

CAMERA_ID = 0
MODEL_PATH = "gesture_recognizer.task"

# Keep commands isolated from physical controllers
ROS_NAMESPACE = "/gesture_test"

# Number of consecutive frames required
# before accepting a movement command
STABLE_FRAMES = 3

# Terminal output interval in seconds
PRINT_INTERVAL = 0.5


# ==========================================
# 2. COMMAND-LINE ARGUMENTS
# ==========================================

parser = argparse.ArgumentParser()

parser.add_argument(
    "--headless",
    action="store_true",
    help="Run without opening the camera window"
)

args = parser.parse_args()


# ==========================================
# 3. COMMAND STABILITY CHECK
# ==========================================

class CommandStabilizer:

    def __init__(self, safe_command):

        self.safe_command = safe_command
        self.previous_command = safe_command
        self.frame_count = 0

    def update(self, command):

        # STOP and HOLD take effect immediately
        if command == self.safe_command:

            self.previous_command = self.safe_command
            self.frame_count = 0

            return self.safe_command

        # Count consecutive matching commands
        if command == self.previous_command:

            self.frame_count += 1

        else:

            self.previous_command = command
            self.frame_count = 1

        # Accept movement only after enough frames
        if self.frame_count >= STABLE_FRAMES:

            return command

        # Otherwise remain stationary
        return self.safe_command


base_stabilizer = CommandStabilizer("STOP")
arm_stabilizer = CommandStabilizer("HOLD")


# ==========================================
# 4. MEDIAPIPE INITIALIZATION
# ==========================================

BaseOptions = mp.tasks.BaseOptions
GestureRecognizer = mp.tasks.vision.GestureRecognizer
GestureRecognizerOptions = mp.tasks.vision.GestureRecognizerOptions
RunningMode = mp.tasks.vision.RunningMode

options = GestureRecognizerOptions(
    base_options=BaseOptions(
        model_asset_path=MODEL_PATH
    ),
    running_mode=RunningMode.VIDEO,
    num_hands=2,
    min_hand_detection_confidence=0.7,
    min_hand_presence_confidence=0.7,
    min_tracking_confidence=0.7
)


# ==========================================
# 5. INITIALIZE RESOURCES
# ==========================================

recognizer = None
cap = None
publisher = None

try:

    # Initialize MediaPipe
    recognizer = GestureRecognizer.create_from_options(
        options
    )

    # Initialize camera
    cap = cv2.VideoCapture(
        CAMERA_ID,
        cv2.CAP_V4L2
    )

    if not cap.isOpened():

        raise RuntimeError("Could not open camera")

    cap.set(
        cv2.CAP_PROP_FOURCC,
        cv2.VideoWriter_fourcc(*"MJPG")
    )

    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    cap.set(cv2.CAP_PROP_FPS, 30)

    print("Width:", cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    print("Height:", cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    print("FPS:", cap.get(cv2.CAP_PROP_FPS))


    # ==========================================
    # 6. ROS 2 INITIALIZATION
    # ==========================================

    rclpy.init(args=[])

    publisher = GesturePublisher(
        namespace=ROS_NAMESPACE
    )

    # Start with stationary commands
    publisher.stop_robot()

    start_time = time.monotonic()
    previous_timestamp = -1

    neutral_fist_since = None
    NEUTRAL_FIST_DWELL = 0.3

    # Project Jester: Kalman filter configuration
    USE_KALMAN = True

    kalman = KalmanFilter(
        process_noise=0.005,
        measurement_noise=0.0001
    )

    last_kalman_time = None

    last_print_time = 0.0

    print("Gesture recognition started")
    print("Publishing to:", ROS_NAMESPACE)

    if args.headless:

        print("Headless mode enabled")
        print("Press Ctrl+C to exit")

    else:

        print("Press Q to exit")


    # ==========================================
    # 7. MAIN VIDEO LOOP
    # ==========================================

    while rclpy.ok():

        # Capture camera frame
        ret, frame = cap.read()

        if not ret:

            print("Failed to capture frame")
            break

        height, width, channels = frame.shape

        # Convert BGR image to RGB
        rgb_frame = cv2.cvtColor(
            frame,
            cv2.COLOR_BGR2RGB
        )

        # Create MediaPipe image
        mp_image = mp.Image(
            image_format=mp.ImageFormat.SRGB,
            data=rgb_frame
        )

        # Generate increasing timestamp
        timestamp_ms = int(
            (time.monotonic() - start_time) * 1000
        )

        timestamp_ms = max(
            timestamp_ms,
            previous_timestamp + 1
        )

        previous_timestamp = timestamp_ms

        # Perform gesture recognition
        result = recognizer.recognize_for_video(
            mp_image,
            timestamp_ms
        )


        # ==========================================
        # 8. RESET HAND STATES
        # ==========================================

        left_gesture = "Not detected"
        right_gesture = "Not detected"

        left_confidence = 0.0
        right_confidence = 0.0

        left_y = None
        right_y = None

        left_pointing_down = False
        left_wrist_mode = False
        left_orientation = None

        # ==========================================
        # 9. PROCESS DETECTED HANDS
        # ==========================================

        for i in range(len(result.hand_landmarks)):

            if not result.handedness[i]:

                continue

            # Identify left or right hand
            hand = result.handedness[i][0].category_name

            # Extract gesture and confidence
            if result.gestures[i]:

                gesture = result.gestures[i][0].category_name
                confidence = result.gestures[i][0].score

            else:

                gesture = "None"
                confidence = 0.0

            # Extract landmarks
            landmarks = result.hand_landmarks[i]
            world_landmarks = result.hand_world_landmarks[i]

            wrist = landmarks[0]
            middle_base = landmarks[9]

            # Calculate vertical palm position
            hand_y = (wrist.y + middle_base.y) / 2


            # ==========================================
            # 10. SEPARATE LEFT AND RIGHT HANDS
            # ==========================================

            if hand == "Left":

                left_gesture = gesture
                left_confidence = confidence
                left_y = hand_y

                # Detect wrist-control activation pose
                left_wrist_mode = (
                    left_gesture == "Closed_Fist"
                    and left_confidence >= 0.60
                )

                if left_wrist_mode:

                    left_orientation = get_hand_orientation(
                        world_landmarks
                    )

                # Detect custom pointing-down gesture
                left_pointing_down = is_pointing_down(
                    landmarks,
                    world_landmarks,
                    width,
                    height
                )

                color = (255, 150, 0)

            elif hand == "Right":

                right_gesture = gesture
                right_confidence = confidence
                right_y = hand_y

                color = (0, 255, 0)

            else:

                continue


            # ==========================================
            # 11. DRAW HAND LANDMARKS
            # ==========================================

            if not args.headless:

                for landmark in landmarks:

                    x = int(landmark.x * width)
                    y = int(landmark.y * height)

                    cv2.circle(
                        frame,
                        (x, y),
                        4,
                        color,
                        -1
                    )

                center_x = int(
                    ((wrist.x + middle_base.x) / 2)
                    * width
                )

                center_y = int(hand_y * height)

                cv2.circle(
                    frame,
                    (center_x, center_y),
                    8,
                    (0, 0, 255),
                    -1
                )


        # ==========================================
        # 12. GENERATE ROBOT COMMANDS
        # ==========================================

        raw_base_command = get_base_command(
            right_gesture,
            right_confidence
        )

        if left_wrist_mode:

            if left_orientation is not None:

                pitch, roll = left_orientation

                wrist_command = get_wrist_command(
                    pitch, roll
                )

                if wrist_command == "HOLD":

                    now_fist = time.monotonic()

                    if neutral_fist_since is None:
                        neutral_fist_since = now_fist

                    if now_fist - neutral_fist_since >= NEUTRAL_FIST_DWELL:
                        raw_arm_command = "CLOSE_GRIPPER"
                    else:
                        raw_arm_command = "HOLD"

                else:

                    neutral_fist_since = None
                    raw_arm_command = wrist_command

            else:

                neutral_fist_since = None
                raw_arm_command = "HOLD"

        else:

            neutral_fist_since = None

            raw_arm_command = get_arm_command(
                left_gesture,
                left_confidence,
                # Preserve any additional existing arguments here
            )

            # Closing requires a valid neutral fist
            if raw_arm_command == "CLOSE_GRIPPER":
                raw_arm_command = "HOLD"

        # Validate consecutive gesture detections
        base_command = base_stabilizer.update(
            raw_base_command
        )

        arm_command = arm_stabilizer.update(
            raw_arm_command
        )


        # ==========================================
        # 13. KALMAN FILTER AND BASE VELOCITIES
        # ==========================================

        kalman_time = time.monotonic()
        filtered_right_y = right_y

        if (
            right_y is None
            or not np.isfinite(right_y)
            or base_command == "STOP"
        ):
            # Discard stale estimates and preserve stopping
            kalman.reset()
            last_kalman_time = None
            filtered_right_y = None

        elif USE_KALMAN:

            if last_kalman_time is None:
                dt = 1.0 / 30.0
            else:
                dt = kalman_time - last_kalman_time

            # Reset after an unusually long processing gap
            if dt > 0.3:
                kalman.reset()
                dt = 1.0 / 30.0

            filtered_right_y = kalman.update(
                right_y,
                max(dt, 0.001)
            )

            last_kalman_time = kalman_time

        linear_x, angular_z = calculate_velocity(
            base_command,
            filtered_right_y
        )

        # ==========================================
        # 14. PUBLISH ROS 2 COMMANDS
        # ==========================================

        publisher.publish_commands(
            base_command,
            arm_command,
            linear_x,
            angular_z
        )

        rclpy.spin_once(
            publisher,
            timeout_sec=0.0
        )


        # ==========================================
        # 15. TERMINAL OUTPUT
        # ==========================================

        current_time = time.monotonic()

        if current_time - last_print_time >= PRINT_INTERVAL:

            print(
                f"Base: {base_command} | "
                f"Arm: {arm_command} | "
                f"Linear X: {linear_x:.3f} m/s | "
                f"Angular Z: {angular_z:.3f} rad/s"
            )

            last_print_time = current_time


        # ==========================================
        # 16. DISPLAY CAMERA WINDOW
        # ==========================================

        if not args.headless:

            frame = cv2.flip(frame, 1)

            if left_pointing_down:

                left_text = "Left: Pointing_Down (Custom)"

            else:

                left_text = (
                    f"Left: {left_gesture} "
                    f"({left_confidence:.2f})"
                )

            right_text = (
                f"Right: {right_gesture} "
                f"({right_confidence:.2f})"
            )

            cv2.putText(
                frame, left_text, (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6, (255, 150, 0), 2
            )

            cv2.putText(
                frame, right_text, (10, 60),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6, (0, 255, 0), 2
            )

            if right_y is not None:

                cv2.putText(
                    frame,
                    f"Right hand Y: {right_y:.3f}",
                    (10, 90),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6, (0, 255, 0), 2
                )

            cv2.putText(
                frame,
                f"Base Command: {base_command}",
                (10, 120),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7, (0, 255, 0), 2
            )

            cv2.putText(
                frame,
                f"Arm Command: {arm_command}",
                (10, 150),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7, (255, 150, 0), 2
            )

            cv2.putText(
                frame,
                f"Linear X: {linear_x:.3f} m/s",
                (10, 180),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7, (0, 255, 255), 2
            )

            cv2.putText(
                frame,
                f"Angular Z: {angular_z:.3f} rad/s",
                (10, 210),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7, (0, 255, 255), 2
            )

            cv2.putText(
                frame,
                "ROS 2: Publishing (TEST)",
                (10, 240),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7, (0, 255, 0), 2
            )

            cv2.imshow(
                "LeKiwi Gesture Control",
                frame
            )

            if cv2.waitKey(1) & 0xFF == ord("q"):

                break


# ==========================================
# 17. CLEANUP
# ==========================================

except KeyboardInterrupt:

    print("\nStopping gesture recognition")


finally:

    # Attempt to send stationary commands
    if publisher is not None:

        if rclpy.ok():

            try:

                publisher.stop_robot()

            except Exception as error:

                print("Stop publication failed:", error)

        publisher.destroy_node()

    # Shut down ROS 2
    if rclpy.ok():

        rclpy.shutdown()

    # Release camera
    if cap is not None:

        cap.release()

    # Close MediaPipe
    if recognizer is not None:

        recognizer.close()

    # Close graphical windows if enabled
    if not args.headless:

        cv2.destroyAllWindows()

    print("Gesture recognition stopped")

