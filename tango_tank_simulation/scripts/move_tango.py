#!/usr/bin/env python

import argparse
import rospy
import math
import numpy as np

from gazebo_msgs.srv import SetModelState
from gazebo_msgs.msg import ModelState, ModelStates
from geometry_msgs.msg import Pose, Quaternion, Twist
from tf.transformations import euler_from_quaternion, quaternion_from_euler

# Initialize the dictionary of focus point
focus_point = {'left': {'x': 2.100000, 'y': 1.800000, 'z': 0.120000},
               'middle': {'x': 2.100000, 'y': 1.200000, 'z': 0.120000},
               'right': {'x': 2.100000, 'y': 0.600000, 'z': 0.120000},
               }

# Initialize the dictionary of positional data
position_data = {
    '1-1': {'x': 0.300000, 'y': 2.100000, 'z': 0.019204},
    '1-2': {'x': 0.300000, 'y': 1.650000, 'z': 0.019204},
    '1-3': {'x': 0.300000, 'y': 1.200000, 'z': 0.019204},
    '1-4': {'x': 0.300000, 'y': 0.750000, 'z': 0.019204},
    '1-5': {'x': 0.300000, 'y': 0.300000, 'z': 0.019204},
    '2-1': {'x': 0.900000, 'y': 2.100000, 'z': 0.019204},
    '2-2': {'x': 0.900000, 'y': 1.650000, 'z': 0.019204},
    '2-3': {'x': 0.900000, 'y': 1.200000, 'z': 0.019204},
    '2-4': {'x': 0.900000, 'y': 0.750000, 'z': 0.019204},
    '2-5': {'x': 0.900000, 'y': 0.300000, 'z': 0.019204},
    '3-1': {'x': 1.500000, 'y': 2.100000, 'z': 0.019204},
    '3-5': {'x': 1.500000, 'y': 0.300000, 'z': 0.019204}
    }

# Global variables to store the current yaw and flag
current_yaw = None
yaw_received = False
direction = None

def compute_rotation_angle(x_r, y_r, yaw_r):
    # Focus point
    x_f = focus_point[direction]['x']
    y_f = focus_point[direction]['y']

    # Relative position vector in the horizontal plane
    V_xy = np.array([x_f - x_r, y_f - y_r])

    # Compute the yaw angle in radians
    desired_yaw = math.atan2(V_xy[1], V_xy[0])

    # Compute the required change in yaw
    delta_yaw = desired_yaw - yaw_r

    # Normalize the yaw angle to the range [-pi, pi]
    delta_yaw_radians = (delta_yaw + np.pi) % (2 * np.pi) - np.pi

    return delta_yaw_radians

def callback(data):
    global current_yaw, yaw_received

    try:
        # Robot model
        robot_index = data.name.index('robot')

        # Get orientation quaternion of robot
        orientation_q = data.pose[robot_index].orientation
        orientation_list = [orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w]
        
        # Convert the quaternion to Euler angles
        (roll, pitch, yaw) = euler_from_quaternion(orientation_list)

        current_yaw = yaw
        yaw_received = True

    except ValueError:
        rospy.logerr("Robot model name not found in ModelStates topic.")

def move_robot(target_position):
    global current_yaw, yaw_received

    # Initialize the ROS node
    rospy.init_node('move_robot_node', anonymous=True)
    
    publisher_ = rospy.Publisher('/cmd_vel', Twist, queue_size=1)

    rospy.Subscriber('/gazebo/model_states', ModelStates, callback)

    # Wait for the service to become available
    rospy.wait_for_service('/gazebo/set_model_state')

    try:
        set_model_state = rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)
        
        while not yaw_received:
            rospy.sleep(0.1)

        # Assign the target position to the x, y, z and yaw
        x = position_data[target_position]['x']
        y = position_data[target_position]['y']
        z = position_data[target_position]['z']
        yaw = 0

        # Define the new pose for the robot
        new_pose = Pose()
        new_pose.position.x = x
        new_pose.position.y = y
        new_pose.position.z = z
        
        # Create a quaternion from the yaw angle
        quaternion = Quaternion(*quaternion_from_euler(0, 0, yaw))
        new_pose.orientation = quaternion

        # Create a ModelState object with the new pose
        state_msg = ModelState()
        state_msg.model_name = 'robot'
        state_msg.pose = new_pose

        # Call the service to set the new state (movement)
        move = set_model_state(state_msg)

        rospy.loginfo(f"Moved robot to target position: pos: {target_position}, x: {x}, y: {y}, z: {z}, yaw: {yaw}")
        rospy.sleep(0.5)

        # Rotate the robot to face the focus point
        delta_yaw = compute_rotation_angle(x, y, current_yaw)
        final_orientation = Quaternion(*quaternion_from_euler(0, 0, current_yaw + delta_yaw))
        state_msg.pose.orientation = final_orientation

        # Call the service to set the new state (rotation)
        rotate = set_model_state(state_msg)
        
        vel_msg = Twist()
        
        vel_msg.linear.x = 0.0
        
        vel_msg.angular.z = 0.0
        
        publisher_.publish(vel_msg)
        
        rospy.loginfo(f"Rotated robot to face focus point: x: {focus_point[direction]['x']}, y: {focus_point[direction]['y']}")

    except rospy.ServiceException as e:
        rospy.logerr("Service call failed: %s" % e)

if __name__ == '__main__':
    # Get the target position from the argparse
    parser = argparse.ArgumentParser(description='Move robot to a predefined position.')
    parser.add_argument('target_position', 
                        type=str, 
                        choices=['1-1', '1-2', '1-3', '1-4', '1-5',
                                '2-1', '2-2', '2-3', '2-4', '2-5',
                                '3-1', '3-5'],  
                        help="Target position to move the model.")
    parser.add_argument('direction',
                        type=str,
                        choices=['left', 'middle', 'right'],
                        help="Select direction for the robot to be facing.")
    args = parser.parse_args()
    target_position = args.target_position
    direction = args.direction
    print(target_position)

    try:
        move_robot(target_position)
    except rospy.ROSInterruptException:
        pass
