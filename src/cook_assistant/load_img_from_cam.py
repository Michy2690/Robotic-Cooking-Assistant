#!/usr/bin/env python3

import rospy
import cv2
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image
import moveit_commander
import moveit_msgs.msg
import geometry_msgs.msg
import actionlib
import sys
from prepare_breakfast import move_predefined_pose

class LoadImage(object):
    def __init__(self):
        self.image_sub = rospy.Subscriber("/camera/image_raw", Image, self.camera_callback)
        self.bridge_object = CvBridge()
    
    def camera_callback(self, data):
        try:
            cv_image = self.bridge_object.imgmsg_to_cv2(data, desired_encoding ="bgr8")
        except CvBridgeError as e:
            print(e)
        
        path = "/home/michael/project/src/cook_assistant/imoutput/"
        camera_image = cv2.imwrite(path + 'camera_image.png', cv_image)
        print("Image taken")
    
    def stop(self):
        self.image_sub.unregister()

def move_robot():
    moveit_commander.roscpp_initialize(sys.argv)
    robot_group = moveit_commander.MoveGroupCommander("arm_group")
    
    robot_group.set_pose_reference_frame("world")
    robot_client = actionlib.SimpleActionClient('execute_trajectory', moveit_msgs.msg.ExecuteTrajectoryAction)
    robot_client.wait_for_server()
    
    move_predefined_pose("take_photo", robot_group, robot_client)
    moveit_commander.roscpp_shutdown()

if __name__ == '__main__':
    rospy.init_node('load_image_node', anonymous=True)
    move_robot()

    load_image_object = LoadImage()
    
    try:
        rospy.spin()
    except KeyboardInterrupt:
        print("Shutting down")
    cv2.destroyAllWindows()
