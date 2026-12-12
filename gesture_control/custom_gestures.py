#====================================================
#file is responsible for detecting our custom gestures
#so that we are able to point up or down to lift arm
#====================================================




# Import NumPy for vector mathematics
import numpy as np


# Calculate the angle ABC between three landmarks
def joint_angle(a, b, c):

    # Vector from joint B to joint A
    u = np.array([
        a.x - b.x,
        a.y - b.y,
        a.z - b.z
    ])

    # Vector from joint B to joint C
    v = np.array([
        c.x - b.x,
        c.y - b.y,
        c.z - b.z
    ])

    # Calculate the product of the vector magnitudes
    denominator = np.linalg.norm(u) * np.linalg.norm(v)

    # Prevent division by zero
    if denominator < 1e-8:
        return None

    # Calculate the cosine of the angle
    cosine = np.dot(u, v) / denominator

    # Prevent floating-point errors
    cosine = np.clip(cosine, -1.0, 1.0)

    # Return the angle in degrees
    return np.degrees(np.arccos(cosine))


# Detect a downward-pointing index finger
def is_pointing_down(landmarks, world_landmarks, width, height):

    # Calculate the index finger angle
    index_angle = joint_angle(
        world_landmarks[5],
        world_landmarks[6],
        world_landmarks[8]
    )

    # Calculate the middle finger angle
    middle_angle = joint_angle(
        world_landmarks[9],
        world_landmarks[10],
        world_landmarks[12]
    )

    # Calculate the ring finger angle
    ring_angle = joint_angle(
        world_landmarks[13],
        world_landmarks[14],
        world_landmarks[16]
    )

    # Calculate the pinky finger angle
    pinky_angle = joint_angle(
        world_landmarks[17],
        world_landmarks[18],
        world_landmarks[20]
    )

    # Reject invalid angle calculations
    if any(angle is None for angle in [
        index_angle,
        middle_angle,
        ring_angle,
        pinky_angle
    ]):
        return False

    # Check whether the index finger is straight
    index_extended = index_angle > 135

    # Check whether the other fingers are curled
    middle_curled = middle_angle < 120
    ring_curled = ring_angle < 120
    pinky_curled = pinky_angle < 120

    # Calculate horizontal index finger displacement
    dx = (landmarks[8].x - landmarks[5].x) * width

    # Calculate vertical index finger displacement
    dy = (landmarks[8].y - landmarks[5].y) * height

    # Calculate palm length for scale normalization
    palm_length = np.hypot(
        (landmarks[9].x - landmarks[0].x) * width,
        (landmarks[9].y - landmarks[0].y) * height
    )

    # Check whether the finger is pointing downward
    pointing_down = (
        palm_length > 1
        and dy > 0.5 * palm_length
        and dy > abs(dx)
    )
    # Display measured finger angles
    print(
        f"Index: {index_angle:.1f} | "
        f"Middle: {middle_angle:.1f} | "
        f"Ring: {ring_angle:.1f} | "
        f"Pinky: {pinky_angle:.1f}"
        )

    # Display whether each condition passed
    print(
        f"Extended: {index_extended} | "
        f"Middle curled: {middle_curled} | "
        f"Ring curled: {ring_curled} | "
        f"Pinky curled: {pinky_curled} | "
        f"Downward: {pointing_down}"
        )

    # Display directional measurements
    print(
        f"dx: {dx:.1f} | "
        f"dy: {dy:.1f} | "
        f"Palm length: {palm_length:.1f}"
        )

    # Return True only if all conditions are satisfied
    return (
        index_extended
        and middle_curled
        and ring_curled
        and pinky_curled
        and pointing_down
    )
