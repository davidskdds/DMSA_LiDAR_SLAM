#!/usr/bin/env python3
# Record nav_msgs/Odometry (FAST-LIO /Odometry, IMU body frame) to a TUM file.
import sys, rospy
from nav_msgs.msg import Odometry
f = open(sys.argv[1], "w")
def cb(m):
    p, q = m.pose.pose.position, m.pose.pose.orientation
    f.write("%.6f %.5f %.5f %.5f %.6f %.6f %.6f %.6f\n" % (m.header.stamp.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w)); f.flush()
rospy.init_node("odom_to_tum")
rospy.Subscriber("/Odometry", Odometry, cb, queue_size=1000)
rospy.spin()
