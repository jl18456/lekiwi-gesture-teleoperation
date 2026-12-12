import numpy as np


def get_hand_orientation(world_landmarks):

    if world_landmarks is None or len(world_landmarks) < 21:
        return None

    points = np.array([
        [lm.x, lm.y, lm.z]
        for lm in world_landmarks
    ], dtype=float)

    if not np.all(np.isfinite(points)):
        return None

    # Palm longitudinal axis
    palm_up = points[9] - points[0]

    # Palm lateral axis
    palm_side = points[5] - points[17]

    up_norm = np.linalg.norm(palm_up)
    side_norm = np.linalg.norm(palm_side)

    if up_norm < 1e-6 or side_norm < 1e-6:
        return None

    palm_up /= up_norm
    palm_side /= side_norm

    # Palm normal vector
    palm_normal = np.cross(palm_side, palm_up)

    normal_norm = np.linalg.norm(palm_normal)

    if normal_norm < 1e-6:
        return None

    palm_normal /= normal_norm

    # Estimate pitch and roll relative to upright hand
    pitch = np.degrees(np.arctan2(
        palm_up[2],
        np.hypot(palm_up[0], palm_up[1])
    ))

    roll = np.degrees(np.arctan2(
        palm_up[0],
        -palm_up[1]
    ))

    return float(pitch), float(roll)


def get_wrist_command(pitch, roll, deadzone=20.0):

    if not np.all(np.isfinite([pitch, roll])):
        return "HOLD"

    if abs(pitch) < deadzone and abs(roll) < deadzone:
        return "HOLD"

    # Only activate the dominant axis
    if abs(pitch) >= abs(roll):

        if pitch > 0:
            return "WRIST_DOWN"

        return "WRIST_UP"

    else:

        if roll > 0:
            return "WRIST_CW"

        return "WRIST_CCW"

def is_wrist_mode(world_landmarks):

    if world_landmarks is None or len(world_landmarks) < 21:
        return False

    points = np.array([
        [lm.x, lm.y, lm.z]
        for lm in world_landmarks
    ], dtype=float)

    if not np.all(np.isfinite(points)):
        return False

    palm_length = np.linalg.norm(points[9] - points[0])

    if palm_length < 1e-6:
        return False

    # Distance between thumb and index fingertips
    pinch_distance = np.linalg.norm(points[4] - points[8])

    # Normalize distance to hand size
    pinch_ratio = pinch_distance / palm_length

    # Check that the remaining three fingers are extended
    extended = all(
        np.linalg.norm(points[tip] - points[0]) >
        1.15 * np.linalg.norm(points[pip] - points[0])
        for tip, pip in [(12, 10), (16, 14), (20, 18)]
    )

    return pinch_ratio < 0.25 and extended
