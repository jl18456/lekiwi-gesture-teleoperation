# ==========================================
# 1. HAND POSITION CALIBRATION
# ==========================================

Y_MIN = 0.250  # Highest hand position
Y_MAX = 0.850  # Lowest hand position

MAX_LINEAR_SPEED = 0.05  # m/s
MAX_ANGULAR_SPEED = 0.25  # rad/s


# ==========================================
# 2. NORMALIZE HAND POSITION
# ==========================================

def normalize_hand_position(hand_y):

    # Return zero if no hand is detected
    if hand_y is None:
        return 0.0

    # Convert hand position into a value between 0 and 1
    normalized = (Y_MAX - hand_y) / (Y_MAX - Y_MIN)

    # Clamp the normalized value between 0 and 1
    normalized = max(0.0, min(1.0, normalized))

    return normalized


# ==========================================
# 3. CALCULATE ROBOT VELOCITY
# ==========================================

def calculate_velocity(command, hand_y):

    # Stop immediately if no valid command or hand
    if command == "STOP" or hand_y is None:
        return 0.0, 0.0

    # Calculate normalized speed
    scale = normalize_hand_position(hand_y)

    # Initialize linear and angular velocities
    linear_x = 0.0
    angular_z = 0.0

    # Forward movement
    if command == "FORWARD":
        linear_x = scale * MAX_LINEAR_SPEED

    # Backward movement
    elif command == "BACKWARD":
        linear_x = -scale * MAX_LINEAR_SPEED

    # Left rotation
    elif command == "ROTATE_LEFT":
        angular_z = scale * MAX_ANGULAR_SPEED

    # Right rotation
    elif command == "ROTATE_RIGHT":
        angular_z = -scale * MAX_ANGULAR_SPEED

    return linear_x, angular_z
