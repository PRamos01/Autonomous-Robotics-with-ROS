#!/usr/bin/env python
import rospy, tf2_ros, tf2_geometry_msgs
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped

def base_link_path():
    rospy.init_node("base_link_path_publisher")
    pub = rospy.Publisher("/path_base_link", Path, queue_size=10)
    tfBuffer = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(tfBuffer)
    rate = rospy.Rate(10)

    path = Path()
    path.header.frame_id = "map"

    while not rospy.is_shutdown():
        try:
            trans = tfBuffer.lookup_transform("map", "base_link", rospy.Time(0), rospy.Duration(1.0))
            
            base_link_in_map = PoseStamped()
            base_link_in_map.header.stamp = rospy.Time.now()
            base_link_in_map.header.frame_id = "map"
           
            base_link_in_map.pose.position = trans.transform.translation
            base_link_in_map.pose.orientation = trans.transform.rotation
                   
            path.poses.append(base_link_in_map)
            path.header.stamp = rospy.Time.now()
            
            pub.publish(path)
        except Exception as e:
            rospy.logwarn_throttle(5, f"Transform failed: {e}")
        rate.sleep()

if __name__ == "__main__":
    try:
        base_link_path()
    except rospy.ROSInterruptException:
        pass