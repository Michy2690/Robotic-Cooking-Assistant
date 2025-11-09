#!/usr/bin/env python3
import sys
import copy
import rospy
import moveit_commander
import moveit_msgs.msg
import geometry_msgs.msg
import actionlib
from gazebo_ros_link_attacher.srv import Attach, AttachRequest
import tf
import numpy as np
import utils as u
#from load_img_from_cam import LoadImage

available_positions = [[1.32, -0.6, 0.72],[1.32, -0.3, 0.72],[1.32, 0.0, 0.72],[1.32, 0.3, 0.72],[1.32, 0.6, 0.72]]

def simple_pick_place(robot_group, robot_client, recipe):
    ## First initialize `moveit_commander`_ and a `rospy`_ node:
    
    
    #--------------HOME--------------#
    move_predefined_pose("p0", robot_group, robot_client)

    #TAKE PHOTO OF THE SHELF
    #load_image_object = LoadImage()
    #load_image_object.stop()

    for i, item in enumerate(recipe):
        item_name = item.split('/')[-1].split('.')[0]
        #print("current orientation: ", robot_group.get_current_pose().pose.orientation)
        #--------------P1--------------#
        move_predefined_pose("p1", robot_group, robot_client)

        #--------------FIND AND PICK ITEM ON THE SHELF--------------#
        """
        forw_kinem = np.array([[-6.1232340e-17, -6.1232340e-17, 1.0000000e+00, 1.2700000e+00],
                            [-6.1232340e-17, 1.0000000e+00, 6.1232340e-17, 1.2246468e-18],
                            [-1.0000000e+00, -6.1232340e-17, -6.1232340e-17,  1.5700000e+00],
                            [0.0000000e+00,  0.0000000e+00,  0.0000000e+00,  1.0000000e+00]])"""
        print("Picking up ", item_name)
        grab_l, grab_r, h, angle = u.searchObjectInImageTM(item)
        print("angle: ", angle)
        print("h: ", h)
        #print(grab_l, grab_r)
        if angle >= 0:
            offset_x = 0.1
            offset_y = 0.05
        else:
            offset_x = 0.15
            offset_y = 0.075

        central_point = np.array([[(grab_l[0][0]+grab_r[0][0]) / 2], [grab_l[1][0]], [grab_l[2][0]], [grab_l[3][0]]])
        print("central_point: ", central_point)
        grasp_end_effector = central_point #forw_kinem @ central_point
        #print("grasp_point: ", grasp_end_effector) #-0.36y
        position = (grasp_end_effector[0][0] + np.tan(angle) * offset_x, grasp_end_effector[1][0] - 0.2 + offset_y * abs(np.tan(angle)), grasp_end_effector[2][0])
        position_front = (grasp_end_effector[0][0] + np.tan(angle) * 0.16, grasp_end_effector[1][0] - 0.36, grasp_end_effector[2][0])
        orientation = axis_angle_to_quaternions(angle)
        move_targeted_pose(robot_group, robot_client, ([position_front, position]), orientation)
        #move_targeted_pose(robot_group, robot_client, position, orientation)
        
        #rospy.sleep(0.5)
        print(robot_group.get_current_pose())
        attach("4600_arm_urdf", "link06_rev6", item_name, item_name+"_link")
        #rospy.sleep(0.5)
        print("Picked up ", item_name)

        #move_targeted_pose(robot_group, robot_client, [position_front], orientation)

        #--------------P1--------------#
        position_behind = (position_front[0], position_front[1] / 1.5, position_front[2])
        move_targeted_pose(robot_group, robot_client, [position_front, position_behind], orientation)
        #move_predefined_pose("p1", robot_group, robot_client)
        #rospy.sleep(0.5)

        #--------------HOME--------------#

        move_predefined_pose("p0", robot_group, robot_client)

        #--------------Place the item on the table--------------#
        position = available_positions[0]
        position[2] = position[2] + h + 0.1
        position_up = [available_positions[0][0], available_positions[0][1], available_positions[0][2] + h + 0.12]

        curr_orientation = copy.deepcopy(robot_group.get_current_pose())
        orientation = (curr_orientation.pose.orientation.x, curr_orientation.pose.orientation.y, curr_orientation.pose.orientation.z, curr_orientation.pose.orientation.w)
        move_targeted_pose(robot_group, robot_client, [position_up, position], orientation)
        #rospy.sleep(0.5)
        detach("4600_arm_urdf", "link06_rev6", item_name, item_name+"_link")
        #rospy.sleep(0.5)
        print("Placed ", item_name)

        move_targeted_pose(robot_group, robot_client, [position_up], orientation)

        #--------------HOME--------------#

        move_predefined_pose("p0", robot_group, robot_client)
        available_positions.pop(0)

        

        ## When finished shut down moveit_commander.
    

def add_obstacle(scene, box_name, x, y, z, orientation_w, size_x, size_y, size_z):
    obstacle_pose = geometry_msgs.msg.PoseStamped()
    obstacle_pose.header.frame_id = "world"  # or your robot's reference frame
    obstacle_pose.pose.position.x = x
    obstacle_pose.pose.position.y = y
    obstacle_pose.pose.position.z = z
    obstacle_pose.pose.orientation.w = orientation_w

    scene.add_box(box_name, obstacle_pose, size=(size_x, size_y, size_z))

def axis_angle_to_quaternions(angle):
    rot = np.array([[np.cos(angle), 0, np.sin(angle)], [0, 1, 0], [-np.sin(angle), 0, np.cos(angle)]])
    rot_e_o = np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1]])
    rot_w_o = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])
    rot_final = rot_w_o @ rot @ rot_e_o
    w = 0.5 * np.sqrt(1+rot_final[0,0]+rot_final[1,1]+rot_final[2,2])
    x = 1/(4*w) * (rot_final[2,1] - rot_final[1,2])
    y = 1/(4*w) * (rot_final[0,2] - rot_final[2,0])
    z = 1/(4*w) * (rot_final[1,0] - rot_final[0,1])

    return (x, y, z, w)

def move_targeted_pose(robot_group, robot_client, position, orientation):
    waypoints = []
    # start with the current pose
    current_pose = robot_group.get_current_pose()
    rospy.sleep(0.5)
    current_pose = robot_group.get_current_pose()
    current_orientation = current_pose.pose.orientation
    new_eef_pose = geometry_msgs.msg.Pose()
    new_eef_pose.position.x = current_pose.pose.position.x + 0.01
    new_eef_pose.position.y = current_pose.pose.position.y - 0.01
    new_eef_pose.position.z = current_pose.pose.position.z
    new_eef_pose.orientation.x = orientation[0]
    new_eef_pose.orientation.y = orientation[1]
    new_eef_pose.orientation.z = orientation[2]
    new_eef_pose.orientation.w = orientation[3]
    #new_eef_pose.orientation = copy.deepcopy(current_pose.pose.orientation)
    #waypoints.append(new_eef_pose)
    #print(current_pose)
    for p in position:
        
        grasp_eef_pose = geometry_msgs.msg.Pose()
        #new_eef_pose.position = current_pose.pose.position
        

        grasp_eef_pose.position.x = p[0]
        grasp_eef_pose.position.y = p[1]
        grasp_eef_pose.position.z = p[2]
        
        grasp_eef_pose.orientation.x = orientation[0]
        grasp_eef_pose.orientation.y = orientation[1]
        grasp_eef_pose.orientation.z = orientation[2]
        grasp_eef_pose.orientation.w = orientation[3]
        
        #grasp_eef_pose.orientation = current_orientation

        # Retain orientation of the current pose.
        
        waypoints.append(grasp_eef_pose)

    #print("waypoints: ", waypoints)
    fraction = 0.0
    plan_top = None
    fraction_top = 0.0
    for count_cartesian_path in range(0,6):
        (plan_cartesian, fraction) = robot_group.compute_cartesian_path(
        waypoints, # waypoints to follow
        0.1, # eef_step
        0.0) # jump_threshold
        if fraction > fraction_top:
            fraction_top = fraction
            plan_top = plan_cartesian
        if fraction == 1.0:
            break
    print("Fraction: ", fraction)
    robot_goal = moveit_msgs.msg.ExecuteTrajectoryGoal()
    robot_goal.trajectory = plan_top
    robot_client.send_goal(robot_goal)
    robot_client.wait_for_result()

def move_predefined_pose(target_pose, robot_group, robot_client):
    robot_group.set_named_target(target_pose)
    #robot_plan_home = robot_group.plan()
    plan_success, robot_plan_home, planning_time, error_code = robot_group.plan()
    ## Create a goal message object for the action server.
    robot_goal = moveit_msgs.msg.ExecuteTrajectoryGoal()
    ## Update the trajectory in the goal message.
    robot_goal.trajectory = robot_plan_home
    ## Send the goal to the action server.
    robot_client.send_goal(robot_goal)
    robot_client.wait_for_result()

def attach(parent_model, parent_link, child_model, child_link):
    ## First initialize `moveit_commander`_ and a `rospy`_ node:
    ## rospy.init_node('demo_attach_links1')
    rospy.loginfo("Creating ServiceProxy to /link_attacher_node/attach")
    attach_srv = rospy.ServiceProxy('/link_attacher_node/attach', Attach)
    attach_srv.wait_for_service()
    rospy.loginfo("Created ServiceProxy to /link_attacher_node/attach")
    # Link them
    #rospy.loginfo("Attaching cube1 and cube2")
    req = AttachRequest()
    req.model_name_1 = parent_model
    req.link_name_1 = parent_link
    req.model_name_2 = child_model
    req.link_name_2 = child_link
    attach_srv.call(req)

def detach(parent_model, parent_link, child_model, child_link):
    ## First initialize `moveit_commander`_ and a `rospy`_ node:
    ## rospy.init_node('demo_detach_links1')
    rospy.loginfo("Creating ServiceProxy to /link_attacher_node/detach")
    attach_srv = rospy.ServiceProxy('/link_attacher_node/detach', Attach)
    attach_srv.wait_for_service()
    rospy.loginfo("Created ServiceProxy to /link_attacher_node/detach")
    # Link them
    #rospy.loginfo("Detaching cube1 and cube2")
    req = AttachRequest()
    req.model_name_1 = parent_model
    req.link_name_1 = parent_link
    req.model_name_2 = child_model
    req.link_name_2 = child_link
    attach_srv.call(req)

if __name__=='__main__':
    
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node('simple_pick_place', anonymous=True)
    robot_group = moveit_commander.MoveGroupCommander("arm_group")
    scene = moveit_commander.PlanningSceneInterface()
    
    add_obstacle(scene, "camera", 0, -0.5, 1.2, 1.0, 0.1, 0.1, 0.1)
    add_obstacle(scene, "table", 1.707080, -0.012648, 0.379245, 1.0, 0.65, 2.21, 0.78)
    
    robot_group.set_pose_reference_frame("world")
    robot_client = actionlib.SimpleActionClient('execute_trajectory', moveit_msgs.msg.ExecuteTrajectoryAction)
    robot_client.wait_for_server()
    rospy.loginfo('Execute trajectory server is available for the robot')

    recipes = {'Bread': [u.FLOUR_PATH, u.OIL_PATH, u.WATER_PATH], 'Milk and Honey': [u.HONEY_PATH, u.MILK_PATH]}
    while(True):
        i = input("AVAILABLE RECIPES: {} -> Choose one: ".format(recipes.keys()))

        if i == 'Exit':
            break

        if i not in recipes.keys():
            print('Recipe not found')
            continue
        
        try:
            simple_pick_place(robot_group, robot_client, recipes[i])
        except rospy.ROSInterruptException:
            pass

        del recipes[i]
    moveit_commander.roscpp_shutdown()
