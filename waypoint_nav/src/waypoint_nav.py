#!/usr/bin/env python3
import rospy
import actionlib
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from geometry_msgs.msg import Pose, Point, Quaternion

def move_to_goal(x, y, w):
    client = actionlib.SimpleActionClient('move_base', MoveBaseAction)
    client.wait_for_server()

    goal = MoveBaseGoal()
    goal.target_pose.header.frame_id = 'map'
    goal.target_pose.header.stamp = rospy.Time.now()
    goal.target_pose.pose = Pose(Point(x, y, 0.0), Quaternion(0.0, 0.0, w, 1.0))

    client.send_goal(goal)
    client.wait_for_result()
    return client.get_result()

if __name__ == '__main__':
    rospy.init_node('waypoint_nav')

    # Define your 4 waypoints (x, y, w)
    waypoints = [
        (2.67, -5.56, 1.0),   # Example: Waypoint 1
        (-1.1, -4.57, 1.0),  # Example: Waypoint 2
        (1.46, -0.214, 1.0), # Example: Waypoint 3
        (-0.561, -2.02, 1.0)  # Example: Waypoint 4
    ]
    
    # Navigate through waypoints
    for i, (x, y, w) in enumerate(waypoints):
        rospy.loginfo(f"Navigating to waypoint {i+1}: ({x:.2f}, {y:.2f})")
        result = move_to_goal(x, y, w)
        if result:
            rospy.loginfo(f"Reached waypoint {i+1}")
        else:
            rospy.logwarn(f"Failed to reach waypoint {i+1}")

    rospy.loginfo("All waypoints completed.")