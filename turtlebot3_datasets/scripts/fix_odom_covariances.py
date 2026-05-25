#!/usr/bin/env python3
import rosbag
from nav_msgs.msg import Odometry

# Hard-coded paths to your bags
input_bag = '/home/bernardo/catkin_ws/src/turtlebot3_datasets/data/fixed_slam_easy.bag'   # replace with your path
output_bag = '/home/bernardo/catkin_ws/src/turtlebot3_datasets/data/cov_fixed_slam_easy.bag'     # replace with your desired output

# TurtleBot3 Waffle Pi realistic covariances (encoder-based odometry)
pose_cov = [
    0.02, 0,    0,    0,    0,    0,
    0,    0.02, 0,    0,    0,    0,
    0,    0,    0.01,0,    0,    0,
    0,    0,    0,    0.01,0,    0,
    0,    0,    0,    0,    0.01,0,
    0,    0,    0,    0,    0,    0.03
]

twist_cov = [
    0.1, 0,    0,    0,    0,    0,
    0,    0.1, 0,    0,    0,    0,
    0,    0,    0.001,0,    0,    0,
    0,    0,    0,    0.001,0,    0,
    0,    0,    0,    0,    0.001,0,
    0,    0,    0,    0,    0,    0.07
]

# Open the input bag and create the output bag
with rosbag.Bag(output_bag, 'w') as outbag:
    for topic, msg, t in rosbag.Bag(input_bag).read_messages():
        if topic == "/odom":
            msg.pose.covariance = pose_cov
            msg.twist.covariance = twist_cov
        outbag.write(topic, msg, t)

print(f"Finished writing {output_bag} with updated /odom covariances.")
