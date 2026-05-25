#!/usr/bin/env python3
import rospy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import numpy as np

times = []
errors = []
uncertainties = []

latest_cov = None
latest_dx = latest_dy = latest_dz = 0.0

def ekf_error_callback(msg):
    global latest_dx, latest_dy, latest_dz
    t = msg.header.stamp.to_sec()

    # Take dx, dy from message
    latest_dx = msg.point.x
    latest_dy = msg.point.y
    latest_dz = 0.0

    # Compute magnitude properly
    e = np.sqrt(latest_dx**2 + latest_dy**2 + latest_dz**2)

    times.append(t)
    errors.append(e)

    # Compute uncertainty if we have covariance
    if latest_cov is not None and e > 1e-9:
        Sigma = np.array([
            [latest_cov[0],  latest_cov[1],  latest_cov[2]],
            [latest_cov[6],  latest_cov[7],  latest_cov[8]],
            [latest_cov[12], latest_cov[13], latest_cov[14]]
        ])

        J = np.array([latest_dx, latest_dy, latest_dz]) / e  # normalized error vector

        sigma2 = J @ Sigma @ J.T
        sigma = np.sqrt(abs(sigma2))
    else:
        sigma = 0.0

    uncertainties.append(sigma)

def odom_callback(msg):
    global latest_cov
    latest_cov = msg.pose.covariance

def update(frame):
    plt.cla()

    # Ensure same length arrays to avoid ValueError
    min_len = min(len(times), len(errors), len(uncertainties))
    if min_len == 0:
        return

    t = np.array(times[:min_len])
    e = np.array(errors[:min_len])
    u = np.array(uncertainties[:min_len])
    

    t = t - t[0]

    plt.errorbar(
        t, e, yerr=u,
        fmt='b.-', ecolor='red', elinewidth=1, capsize=3,
        label="EKF Error ± σ"
    )
    plt.xlabel("Time [s]")
    plt.ylabel("Error [m]")
    plt.title("Real-time EKF Error with Uncertainty")
    plt.legend()
    plt.grid(True)

if __name__ == "__main__":
    rospy.init_node("ekf_error_plotter")

    rospy.Subscriber("/ekf_error", PointStamped, ekf_error_callback)
    rospy.Subscriber("/odometry/filtered", Odometry, odom_callback)

    fig = plt.figure()
    ani = FuncAnimation(fig, update, interval=200)

    rospy.loginfo("ekf_error_plotter started. Listening to /ekf_error and /odometry/filtered...")
    plt.show()

