"""KeyboardTyper node: presses a key when it is told a letter.

Subscribes:
    key           std_msgs/String: one letter out of KEY_POSITIONS, for example "a"
    arm_state     std_msgs/Float64MultiArray: where the arm is now
Publishes:
    arm_commands  std_msgs/Float64MultiArray, 6 values: 5 joint angles (deg) and the gripper (%)

For each letter the fingertip moves to a point above the key, down onto it, and back up.
"""
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, String

from arm_control.kinematics import inverse_kinematics

# Where the top of each key is, in the robot's base frame (metres). These values are for the
# SIMULATED keyboard. For a real keyboard, measure your own and replace them.
KEY_POSITIONS = {
   #"a": [0.300, 0.070, -0.012], #sim value
   #"s": [0.300, 0.000, -0.012],    #sim value
   #"d": [0.300, -0.070, -0.012],   #sim value
   "a": [0.2195,0.0975,-0.0365], #real value
   "s": [0.2125,0.0742,-0.0402],   #real value
   "d": [0.2175,0.0512,-0.0412]    #real value
}

HOME_POSITION = [0.2167,0.0852,0.0243]
HOVER_HEIGHT = 0.04   # metres above the key before and after pressing
PRESS_DEPTH = 0.008   # metres below the key's top to aim for when pressing, original val = 0.008
MOVE_TIME = 5.0     # seconds for each of the three moves (orginal is 1.5)
RATE_HZ = 20.0
FINGER_DOWN = [0.0, 0.0, -1.0]
GRIPPER_CLOSED = 0.0
HOVER_ERROR = 0.005 #a small error margin, remember each key is 2.5cm away from each other

class KeyboardTyper(Node):
    def __init__(self):
        super().__init__("keyboard_typer")
        self.arm_state = None
        self.waypoints = []      # joint-angle targets still to visit, each a list of 6 numbers
        self.start = None        # where the current move started
        self.steps_done = 0
        # TODO 1: create the publisher for "arm_commands" (self.publisher), subscribe to "key" (String,
        # self.on_key) and "arm_state" (Float64MultiArray, self.on_arm_state), and create a timer that
        # calls self.on_timer RATE_HZ times per second.
        self.get_logger().info(f"KeyboardTyper started. Keys: {sorted(KEY_POSITIONS)}")
        self.publisher = self.create_publisher(Float64MultiArray,"arm_commands",10)
        self.subscribe = self.create_subscription(String,"key",self.on_key,10)
        self.subscribe = self.create_subscription(Float64MultiArray,"arm_state",self.on_arm_state,10)
        self.create_timer( 1.0 / RATE_HZ, self.on_timer) #1 sec

    def on_arm_state(self, msg):
        self.arm_state = list(msg.data)

    def on_key(self, msg):
        letter = msg.data.strip().lower()
        if letter not in KEY_POSITIONS:
            self.get_logger().warn(f"Unknown key {letter!r}. Known keys: {sorted(KEY_POSITIONS)}")
            return
        if self.waypoints:
            self.get_logger().warn("Still busy with the previous key. Ignored.")
            return
        if self.arm_state is None:
            self.get_logger().warn("No arm_state received yet.")
            return
        # TODO 2: build the plan for this key. Compute three fingertip targets (above the key, pressed,
        # above again), solve inverse kinematics for each, starting each solve from the previous result,
        # and store the three results (5 angles + GRIPPER_CLOSED each) in self.waypoints. Also set
        # self.start to the current arm_state and self.steps_done to 0.
        '''plan follows these motions: hover -> press -> hover, where hover is a height robot can return to in between key presses'''
        self.start = list(self.arm_state)
        self.steps_done = 0

        #save the coordinates of the key depending on which key is being requested 
        x,y,z = KEY_POSITIONS[letter]
        #update the hover & pressure depth values of the requested key 
        hover_position = [x,y,z + HOVER_HEIGHT]
        press_position = [x,y,z - PRESS_DEPTH]

        '''call inverse kinematics on each different action : hover -> press -> return to hover'''
      
        #inverse_kinematics(target_position, target_direction,start_angles_deg)
        hover_angles,hover_error = inverse_kinematics(hover_position,FINGER_DOWN,self.arm_state)
        if hover_error > HOVER_ERROR:
            self.get_logger().warn("Hover position could not be reached")
            return
        hover_angles_w_gripper = hover_angles.tolist()
        hover_angles_w_gripper.append(GRIPPER_CLOSED)
    


        #pressed 
        pressed_angles,pressed_error = inverse_kinematics(press_position,FINGER_DOWN,hover_angles)
        if pressed_error > HOVER_ERROR:
            self.get_logger().warn("Press position could not be reached")
            return
        pressed_angles_w_gripper = pressed_angles.tolist()
        pressed_angles_w_gripper.append(GRIPPER_CLOSED)
       

        #return to hovering after doing pressing motion, so back to hover
        return_hover_angles,return_hover_error =  inverse_kinematics(hover_position,FINGER_DOWN,pressed_angles)
        if return_hover_error > HOVER_ERROR:
            self.get_logger().warn("Returning from press action could not be reached")
            return
        return_hover_angles_w_gripper = return_hover_angles.tolist()
        return_hover_angles_w_gripper.append(GRIPPER_CLOSED)
        

        self.waypoints = [hover_angles_w_gripper,pressed_angles_w_gripper,return_hover_angles_w_gripper]
    

    def on_timer(self):
        if not self.waypoints:
            return
        # TODO 3: publish one command that lies between self.start and self.waypoints[0], so that the
        # move takes MOVE_TIME seconds. When the waypoint is reached, remove it from the list and make
        # it the new self.start.
        
        '''for on_key(), we have self.waypoint, which is a nested list that stores the angle positions of our desired end effector positions
           we must iterate through each nested list slowly interpolating through each angle to eventually reach the desired angle so the robot can move smoothly'''
       
       #calculate the total steps needed for one movement : move time * rate = 1.5 * 20 = 30 steps total
        total_steps = int(MOVE_TIME * RATE_HZ)
       #increment steps done
        self.steps_done += 1 
       #calculate alpha = steps done / total steps 
        alpha = self.steps_done / total_steps
       #grab the first waypoint from self.waypoints
        command_angles = []
        current_list = self.waypoints[0]
        for i in range(len(current_list)):
            #interpolate all six angles between self.start and the first waypoin, where self.start contains the starting angles for the robot
            interpolated_angle =  self.start[i] + alpha * ((current_list[i]) - self.start[i]) #calculate the new angle
            command_angles.append(interpolated_angle)

        
        #create a Float64MultiArrayMessage
        command_to_publish = Float64MultiArray()
        #publish the interpolated joint commands
        command_to_publish.data = command_angles
        self.publisher.publish(command_to_publish)
       
        #if movement has reached final step 
        if self.steps_done == total_steps:
            #remove the completed waypoint & save as new starting position, to preserve those angles
            self.start = self.waypoints.pop(0)
            #reset steps_done to 0
            self.steps_done = 0

def main():
    rclpy.init()
    node = KeyboardTyper()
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
