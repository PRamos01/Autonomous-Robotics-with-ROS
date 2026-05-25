#!/usr/bin/env python3
import rospy, tf2_ros
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped

def true_base_link_path():
    rospy.init_node("mocap_base_link_pub")

    pub_path = rospy.Publisher("/path_mocap_base_link", Path, queue_size=10)
    pub_pose = rospy.Publisher("/ground_truth", PoseWithCovarianceStamped, queue_size=10)

    tfBuffer = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(tfBuffer)

    path = Path()
    path.header.frame_id = "map"

    def publish_path(event):
        try:
            trans = tfBuffer.lookup_transform("map", "mocap_base_link", rospy.Time(0), rospy.Duration(0.1))

            mocap_base_link_in_map = PoseStamped()
            mocap_base_link_in_map.header.stamp = rospy.Time.now()
            mocap_base_link_in_map.header.frame_id = "map"
            mocap_base_link_in_map.pose.position = trans.transform.translation
            mocap_base_link_in_map.pose.orientation = trans.transform.rotation

            path.poses.append(mocap_base_link_in_map)
            path.header.stamp = rospy.Time.now()
            pub_path.publish(path)

        except Exception as e:
            rospy.logwarn_throttle(5, f"Transform failed (path): {e}")

    def publish_pose_gt(event):
        try:
            trans = tfBuffer.lookup_transform("map", "mocap_base_link", rospy.Time(0), rospy.Duration(0.1))

            pose_gt = PoseWithCovarianceStamped()
            pose_gt.header.stamp = rospy.Time.now()
            pose_gt.header.frame_id = "map"
            pose_gt.pose.pose.position = trans.transform.translation
            pose_gt.pose.pose.orientation = trans.transform.rotation
            pose_gt.pose.covariance = [0.0] * 36

            pub_pose.publish(pose_gt)

        except Exception as e:
            rospy.logwarn_throttle(5, f"Transform failed (pose_gt): {e}")

    # Timers with independent frequencies
    rospy.Timer(rospy.Duration(0.1), publish_path)   # 10Hz
    rospy.Timer(rospy.Duration(5), publish_pose_gt)  # 1Hz

    rospy.spin()


if __name__ == "__main__":
    try:
        true_base_link_path()
    except rospy.ROSInterruptException:
        pass