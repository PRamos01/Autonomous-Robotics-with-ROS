#!/usr/bin/env python  
import rospy
import tf2_ros
import tf2_msgs.msg
import geometry_msgs.msg


class FixedTFBroadcaster:

    def __init__(self):
        self.pub_tf = rospy.Publisher("/tf", tf2_msgs.msg.TFMessage, queue_size=1)
        tfBuffer = tf2_ros.Buffer()
        listener = tf2_ros.TransformListener(tfBuffer)
        rate = rospy.Rate(10)

        while not rospy.is_shutdown():
            try:
                trans = tfBuffer.lookup_transform("base_scan", "base_link", rospy.Time(0), rospy.Duration(1.0))

                # Create equivalent transform for mocap frames
                t = geometry_msgs.msg.TransformStamped()
                t.header.stamp = rospy.Time.now()
                t.header.frame_id = "mocap_laser_link"     # parent (like base_scan)
                t.child_frame_id = "mocap_base_link"       # child (like base_link)
                t.transform.translation = trans.transform.translation
                t.transform.rotation = trans.transform.rotation

                # Publish as TF message
                tfm = tf2_msgs.msg.TFMessage([t])
                self.pub_tf.publish(tfm)

            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
                rospy.logwarn("Transform lookup failed, retrying...")

            rate.sleep()


if __name__ == '__main__':
    try:
        rospy.init_node('fixed_tf2_broadcaster')
        tfb = FixedTFBroadcaster()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass