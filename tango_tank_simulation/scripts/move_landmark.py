#!/usr/bin/env python

import argparse
import rospy

from gazebo_msgs.srv import SetModelState
from gazebo_msgs.msg import ModelState
from geometry_msgs.msg import Pose


def move_landmark(target_position):
    # Initialize the ROS node
    rospy.init_node('move_landmark_node', anonymous=True)

    # Wait for the service to become available
    rospy.wait_for_service('/gazebo/set_model_state')

    try:
        set_model_state = rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)


        # Define the positions
        left_position = Pose()
        right_position = Pose()

        # Set the desired positions
        # DO NOT CHANGE THEM
        left_position.position.x = 1.950000
        left_position.position.y = 2.250000
        left_position.position.z = 0.119999
        
        right_position.position.x = 1.950000
        right_position.position.y = 0.150000
        right_position.position.z = 0.119999
        
        # Choose the target position
        if target_position == 'left':
            target_pose = left_position
        elif target_position == 'right':
            target_pose = right_position
        else:
            rospy.logerr("Invalid target position. Please specifiy 'left' or 'right'.")
            return
        
        # Create a ModelState object with the new pose
        state_msg = ModelState()
        state_msg.model_name = 'landmark' 
        state_msg.pose = target_pose
        
         # Call the service to set the new state
        move = set_model_state(state_msg)

        rospy.loginfo(f"Moved landmark to target position: {target_position}")
        rospy.sleep(0.5)

    except rospy.ServiceException as e:
        rospy.logerr("Service call failed: %s" % e)
        
if __name__ == '__main__':
    # Get the target position from the argparse
    parser = argparse.ArgumentParser(description='Move landmark to a predefined position.')
    parser.add_argument('target_position', type=str, choices=['left', 'right'],
                    help="Target position to move the model: 'left' or 'right'")
    args = parser.parse_args()
    target_position = args.target_position
    # print(target_position)
 
    try:
        move_landmark(target_position)
    except rospy.ROSInterruptException:
        pass