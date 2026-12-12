
import cv2
import mediapipe as mp
import time

from custom_gestures import is_pointing_down
from command_mapping import get_base_command, get_arm_command
from speed_control import calculate_velocity


# ==========================================
# 1. CONFIGURATION
# ==========================================

CAMERA_ID = 0
MODEL_PATH = "gesture_recognizer.task"


# ==========================================
# 2. MEDIAPIPE INITIALIZATION
# ==========================================

BaseOptions = mp.tasks.BaseOptions
GestureRecognizer = mp.tasks.vision.GestureRecognizer
GestureRecognizerOptions = mp.tasks.vision.GestureRecognizerOptions
RunningMode = mp.tasks.vision.RunningMode

options = GestureRecognizerOptions(
    base_options=BaseOptions(model_asset_path=MODEL_PATH),
    running_mode=RunningMode.VIDEO,
    num_hands=2,
    min_hand_detection_confidence=0.7,
    min_hand_presence_confidence=0.7,
    min_tracking_confidence=0.7
)

recognizer = GestureRecognizer.create_from_options(options)


# ==========================================
# 3. CAMERA INITIALIZATION
# ==========================================

cap = cv2.VideoCapture(CAMERA_ID, cv2.CAP_V4L2)

if not cap.isOpened():
    recognizer.close()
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

start_time = time.monotonic()
previous_timestamp = -1

print("Gesture recognition started")
print("Press Q to exit")


# ==========================================
# 4. MAIN VIDEO LOOP
# ==========================================

try:

    while True:

        # Capture a frame from the camera
        ret, frame = cap.read()

        if not ret:
            print("Failed to capture frame")
            break

        height, width, channels = frame.shape

        # Convert the image from BGR to RGB
        rgb_frame = cv2.cvtColor(
            frame, cv2.COLOR_BGR2RGB
        )

        # Convert the frame into a MediaPipe image
        mp_image = mp.Image(
            image_format=mp.ImageFormat.SRGB,
            data=rgb_frame
        )

        # Generate an increasing timestamp
        timestamp_ms = int(
            (time.monotonic() - start_time) * 1000
        )

        timestamp_ms = max(
            timestamp_ms, previous_timestamp + 1
        )

        previous_timestamp = timestamp_ms

        # Perform gesture recognition
        result = recognizer.recognize_for_video(
            mp_image, timestamp_ms
        )


        # ==========================================
        # 5. RESET HAND STATES
        # ==========================================

        left_gesture = "Not detected"
        right_gesture = "Not detected"

        left_confidence = 0.0
        right_confidence = 0.0

        left_y = None
        right_y = None

        left_pointing_down = False


        # ==========================================
        # 6. PROCESS DETECTED HANDS
        # ==========================================

        for i in range(len(result.hand_landmarks)):

            if not result.handedness[i]:
                continue

            # Determine whether the hand is left or right
            hand = result.handedness[i][0].category_name

            # Extract the recognized gesture
            if result.gestures[i]:

                gesture = result.gestures[i][0].category_name
                confidence = result.gestures[i][0].score

            else:

                gesture = "None"
                confidence = 0.0

            # Extract image and world landmarks
            landmarks = result.hand_landmarks[i]
            world_landmarks = result.hand_world_landmarks[i]

            # Landmark 0: wrist
            wrist = landmarks[0]

            # Landmark 9: middle finger base
            middle_base = landmarks[9]

            # Calculate vertical palm position
            hand_y = (wrist.y + middle_base.y) / 2


            # ==========================================
            # 7. SEPARATE LEFT AND RIGHT HANDS
            # ==========================================

            if hand == "Left":

                left_gesture = gesture
                left_confidence = confidence
                left_y = hand_y

                # Check for custom pointing-down gesture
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
            # 8. DRAW HAND LANDMARKS
            # ==========================================

            for landmark in landmarks:

                x = int(landmark.x * width)
                y = int(landmark.y * height)

                cv2.circle(frame, (x, y), 4, color, -1)

            # Calculate palm center in pixels
            center_x = int(
                ((wrist.x + middle_base.x) / 2) * width
            )

            center_y = int(hand_y * height)

            # Draw palm center
            cv2.circle(
                frame,
                (center_x, center_y),
                8,
                (0, 0, 255),
                -1
            )


        # ==========================================
        # 9. GENERATE ROBOT COMMANDS
        # ==========================================

        base_command = get_base_command(
            right_gesture,
            right_confidence
        )

        arm_command = get_arm_command(
            left_gesture,
            left_confidence,
            left_pointing_down
        )


        # ==========================================
        # 10. CALCULATE BASE VELOCITIES (NEW)
        # ==========================================

        # Convert the base command and hand position
        # into linear and angular velocities

        linear_x, angular_z = calculate_velocity(
            base_command,
            right_y
        )


        # ==========================================
        # 11. DISPLAY RECOGNITION RESULTS
        # ==========================================

        # Mirror the camera feed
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

        # Display left-hand gesture
        cv2.putText(
            frame, left_text, (10, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6, (255, 150, 0), 2
        )

        # Display right-hand gesture
        cv2.putText(
            frame, right_text, (10, 60),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6, (0, 255, 0), 2
        )

        # Display vertical hand position
        if right_y is not None:

            cv2.putText(
                frame,
                f"Right hand Y: {right_y:.3f}",
                (10, 90),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6, (0, 255, 0), 2
            )

        # Display mobile base command
        cv2.putText(
            frame,
            f"Base Command: {base_command}",
            (10, 120),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7, (0, 255, 0), 2
        )

        # Display robotic arm command
        cv2.putText(
            frame,
            f"Arm Command: {arm_command}",
            (10, 150),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7, (255, 150, 0), 2
        )

        # Display linear velocity (NEW)
        cv2.putText(
            frame,
            f"Linear X: {linear_x:.3f} m/s",
            (10, 180),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7, (0, 255, 255), 2
        )

        # Display angular velocity (NEW)
        cv2.putText(
            frame,
            f"Angular Z: {angular_z:.3f} rad/s",
            (10, 210),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7, (0, 255, 255), 2
        )

        # Display the camera feed
        cv2.imshow("LeKiwi Gesture Control", frame)

        # Press Q to exit
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break


# ==========================================
# 12. CLEANUP
# ==========================================

finally:

    cap.release()
    recognizer.close()
    cv2.destroyAllWindows()

    print("Gesture recognition stopped")

