'''EEControl Node : Allows the user to publish desired end effector xyz coordinates at a time so it can call inverse kinematics
                     and have the robot perform keyboard typing movements

Subscribes: 
    /ee_target :  geometry_msgs/PoseStamped: where the fingertip should go, in the robot's base
                  frame. The finger is always made to point straight down.
    /arm_state : std_msgs/Float64MultiArray: where the arm is now (the starting point of the solve)

Publishes:
    /arm_commands : std_msgs/Float64MultiArray, 6 values: 5 joint angles (deg) and the gripper (%)

'''
import rclpy
from geometry_msgs.msg import PoseStamped #message type for the xyz coordinates
from rclpy.node import Node                 
from std_msgs.msg import Float64MultiArray  #message type for the joint angles
from arm_control.kinematics import inverse_kinematics

FINGER_DOWN = [0.0, 0.0, -1.0]
MAX_ERROR = 0.005   # metres. A solution further than this from the target is not sent.


class EEControl(Node):                       # 1. a class based on Node
    def __init__(self):
        super().__init__("ee_control")       # 2. the node's name
        self.declare_parameter("gripper", 0.0)
        # 3. create publishers, subscriptions and timers here
        #/ee_target contains target xyz coordinates : subscriber, /arm_state contains current joint angles : subscriber ,
        self.arm_state = None
        self.publisher = self.create_publisher(Float64MultiArray,"arm_commands",10)
        self.target_coordinates = self.create_subscription(PoseStamped,"ee_target",self.on_ee_target,10)
        self.current_arm_state = self.create_subscription(Float64MultiArray,"arm_state",self.on_arm_state,10)

    # 4. functions that ROS calls when a message arrives or a timer fires

    def on_arm_state(self,msg):
        self.arm_state = list(msg.data)

    def on_ee_target(self,msg):
        #make sure it has received angles to work with first
        if self.arm_state is None:
            self.get_logger().warn("No arm_state received yet, cannot solve.")
            return
        target_position =  [msg.pose.position.x, msg.pose.position.y, msg.pose.position.z]
        # TODO 2: call inverse_kinematics(target, FINGER_DOWN, self.arm_state). If the returned error
        # is larger than MAX_ERROR, warn and return. Otherwise publish the five angles followed by the
        # gripper parameter on arm_commands.
        angles,error = inverse_kinematics(target_position,FINGER_DOWN,self.arm_state)
        if(error > MAX_ERROR):
            self.get_logger().warn("IK solution has a large error deviation")
            return 
        else:
            #grabbing the value of the gripper 
            gripper_angle = self.get_parameter("gripper").value
            #converting the numpy array into a list
            numpy_to_list_angles = angles.tolist()
            #appending the value of the gripper to the lists
            numpy_to_list_angles.append(float(gripper_angle))
                   
            #arm commands publisher expects a Float64MultiArray mssg
            command = Float64MultiArray()
            command.data = numpy_to_list_angles
            self.publisher.publish(command)


def main():
    rclpy.init()                          # start ROS
    node = EEControl()
    try:
        rclpy.spin(node)                      # wait and handle messages and timers, until Ctrl+C
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
if __name__ == "__main__":
    main()