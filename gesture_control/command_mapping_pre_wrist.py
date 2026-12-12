# ==========================================
# 1. CONFIDENCE THRESHOLDS
# ==========================================

BASE_CONFIDENCE = 0.80
ARM_CONFIDENCE = 0.60
THUMB_UP_CONFIDENCE = 0.50


# ==========================================
# 2. RIGHT-HAND COMMAND MAPPING
# ==========================================

RIGHT_HAND_COMMANDS = {
    "Thumb_Up": "FORWARD",
    "Thumb_Down": "BACKWARD",
    "Victory": "ROTATE_LEFT",
    "Pointing_Up": "ROTATE_RIGHT",
    "Open_Palm": "STOP"
}


# ==========================================
# 3. LEFT-HAND COMMAND MAPPING
# ==========================================

LEFT_HAND_COMMANDS = {
    "Thumb_Up": "EXTEND",
    "Thumb_Down": "RETRACT",
    "Victory": "ROTATE_LEFT",
    "ILoveYou": "ROTATE_RIGHT",
    "Open_Palm": "OPEN_GRIPPER",
    "Closed_Fist": "CLOSE_GRIPPER",
    "Pointing_Up": "LIFT",
    "Pointing_Down": "LOWER"
}


# ==========================================
# 4. MOBILE BASE COMMAND FUNCTION
# ==========================================

def get_base_command(gesture, confidence):

    # Use a lower confidence threshold for thumbs up
    if gesture == "Thumb_Up":
        threshold = THUMB_UP_CONFIDENCE

    # Use the default threshold for other gestures
    else:
        threshold = BASE_CONFIDENCE

    # Stop the base if confidence is too low
    if confidence < threshold:
        return "STOP"

    # Return the corresponding base command
    # Unrecognized gestures default to STOP
    return RIGHT_HAND_COMMANDS.get(gesture, "STOP")


# ==========================================
# 5. ROBOTIC ARM COMMAND FUNCTION
# ==========================================

def get_arm_command(gesture, confidence, pointing_down=False):

    # Check the custom pointing-down gesture first
    if pointing_down:
        return "LOWER"

    # Hold the arm if confidence is too low
    if confidence < ARM_CONFIDENCE:
        return "HOLD"

    # Pointing down must pass the custom geometric check
    if gesture == "Pointing_Down":
        return "HOLD"

    # Return the corresponding arm command
    # Unrecognized gestures default to HOLD
    return LEFT_HAND_COMMANDS.get(gesture, "HOLD")
