#!/usr/bin/env python3

import rospy
import tf2_ros
import tf2_geometry_msgs
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float64
from geometry_msgs.msg import PointStamped
import message_filters
import math

class PathErrorLogger:
    def __init__(self):
        rospy.init_node("path_error_logger")

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        # Publisher for Euclidean error
        self.error_pub = rospy.Publisher("/ekf_error", PointStamped, queue_size=10)

        # Sync subscribers
        ekf_sub = message_filters.Subscriber("/path_base_link", Path)
        mocap_sub = message_filters.Subscriber("/path_mocap_base_link", Path)

        ats = message_filters.ApproximateTimeSynchronizer(
            [ekf_sub, mocap_sub], 
            queue_size=10, 
            slop=0.05   # 50ms tolerance
        )
        ats.registerCallback(self.synced_callback)

    def synced_callback(self, ekf_msg, mocap_msg):
        if len(ekf_msg.poses) == 0 or len(mocap_msg.poses) == 0:
            return

        ekf_pose = ekf_msg.poses[-1]
        mocap_pose = mocap_msg.poses[-1]

        try:
            # Transform EKF pose into mocap frame
            transform = self.tf_buffer.lookup_transform(
                mocap_pose.header.frame_id,  # target
                ekf_pose.header.frame_id,    # source
                rospy.Time(0),
                rospy.Duration(0.5)
            )
            ekf_in_mocap = tf2_geometry_msgs.do_transform_pose(ekf_pose, transform)

            # Compute error
            dx = ekf_in_mocap.pose.position.x - mocap_pose.pose.position.x
            dy = ekf_in_mocap.pose.position.y - mocap_pose.pose.position.y
            dz = ekf_in_mocap.pose.position.z - mocap_pose.pose.position.z
            err = math.sqrt(dx**2 + dy**2 + dz**2)

            # Publish error
            # Publish error with timestamp
            err_msg = PointStamped()
            err_msg.header.stamp = rospy.Time.now()
            err_msg.header.frame_id = "mocap"   # or "map", whatever frame you want
            err_msg.point.x = dx
            err_msg.point.y = dy
            err_msg.point.z = dz
            self.error_pub.publish(err_msg)

            rospy.loginfo(f"[ERROR] dx={dx:.3f}, dy={dy:.3f}, dz={dz:.3f}, |err|={err:.3f}")

        except Exception as e:
            rospy.logwarn_throttle(5, f"TF lookup failed: {e}")


if __name__ == "__main__":
    node = PathErrorLogger()
    rospy.loginfo("ekf_error_position node started, waiting for data...")
    try:
        rospy.spin()
    except KeyboardInterrupt:
        rospy.loginfo("Shutting down ekf_error_position node")