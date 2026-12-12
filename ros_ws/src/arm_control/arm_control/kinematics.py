"""Forward and inverse kinematics of the LeKiwi arm.

All positions are in the robot's base frame (x forward, y left, z up), in metres.
All joint angles are in degrees, in the order of lekiwi_sim.arm_model.JOINT_NAMES.
The end effector is the tip of the gripper's fixed finger.
"""
import numpy as np

from lekiwi_sim.arm_model import (HOME_FINGER_DIRECTION, HOME_FINGERTIP, JOINT_AXES, JOINT_LIMITS_DEG,
                                  JOINT_POINTS)


def rotate(vector, axis, angle_rad):
    """Rotate `vector` about the unit vector `axis` by `angle_rad` (Rodrigues' rotation formula)."""
    vector, axis = np.asarray(vector, float), np.asarray(axis, float)
    return (vector * np.cos(angle_rad) + np.cross(axis, vector) * np.sin(angle_rad)
            + axis * (axis @ vector) * (1.0 - np.cos(angle_rad)))


def forward_kinematics(angles_deg):
    """Where is the fingertip, and which way does the finger point, for the given joint angles?

    Args:
        angles_deg: the five arm joint angles in degrees (a sixth value, the gripper, is ignored).
    Returns:
        (position, direction): the fingertip's position and the finger's unit direction vector.
    """
    angles = np.radians(np.asarray(angles_deg, float)[:5])
    position = HOME_FINGERTIP.copy()
    direction = HOME_FINGER_DIRECTION.copy()
    # TODO (forward kinematics): apply the five joint rotations to `position` and `direction`.
    # Use rotate(), JOINT_POINTS and JOINT_AXES. See Assignment3/Kinematics/01_forward_kinematics.md.
    for i in range(4,-1,-1):
        #joint_points[i] is where the physical joint is on the robot
        #joint_axes[i] is which axis the joint is rotating around 
        #angles[i] how much the link will rotate by 
        #position is the same as p_new in the documentation
        position = JOINT_POINTS[i] + rotate(position - JOINT_POINTS[i], JOINT_AXES[i],angles[i])
        direction = rotate(direction, JOINT_AXES[i],angles[i])
    
    return position, direction


def inverse_kinematics(target_position, target_direction, start_angles_deg, iterations=200,
                       direction_weight=0.05, damping=0.001, epsilon=0.01):
    """Find joint angles that put the fingertip at `target_position`, pointing along `target_direction`.

    Solved numerically with damped least squares, starting from `start_angles_deg`. Only the first
    four joints are changed; wrist_roll keeps its starting value, because rolling the wrist does
    not change which way the finger points.

    Returns:
        (angles_deg, position_error): five joint angles, and how far the fingertip still is from
        the target in metres. Check the error: a target the arm cannot reach gives a large one.
    """
    target_position = np.asarray(target_position, float)
    target_direction = np.asarray(target_direction, float) / np.linalg.norm(target_direction)
    angles = np.asarray(start_angles_deg, float)[:5].copy()
    # TODO (inverse kinematics): change angles[:4] step by step until forward_kinematics(angles)
    # matches the target position and direction. See Assignment3/Kinematics/02_inverse_kinematics.md.
    
    goal = np.concatenate((target_position,direction_weight * target_direction))
    
    def task(test_angles):
        position,direction = forward_kinematics(test_angles)
        return np.concatenate((position,direction_weight * direction))
    
    for i in range(iterations): #improves joint angles
        #step 1 : calculate our error
        current_task = task(angles)
        error = goal - current_task
        
        #step 5: finish once the solution produces a tiny error, this is our stopping condition
            #for checking if the error satisfies our window
        if np.linalg.norm(error) < 1e-4:
            break
        
        #step 2: make the empty jacobian matrix
        J = np.zeros((6,4)) #array with 6 rows and 4 columns 
        for j in range(4): #calculate how the change in angle effects end position per column
            nudged = angles.copy() #create a copy of the current angles
            nudged[j] += epsilon      #for each column, increase the value by 0.01 
            J[:, j] = (task(nudged) - current_task) / epsilon #fill in the matrix with the new values
            
        #step 3: least squares: formula in the documention
        change = J.T @ np.linalg.solve(J @ J.T + damping**2 * np.eye(6), error)
        change = np.clip(change,-10,10) #limiting to 10 degrees of diff 
        
        #step 4: need to update the angles, so the fk function can be recalled on these new angles
            #np.clip(array,start,stop)
        angles[:4] = np.clip(angles[:4] + change, JOINT_LIMITS_DEG[:4,0], JOINT_LIMITS_DEG[:4,1])

    position_error = float(np.linalg.norm(target_position - forward_kinematics(angles)[0]))
    return angles, position_error

