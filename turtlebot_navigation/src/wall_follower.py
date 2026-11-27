#!/usr/bin/env python3

import rospy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist

def lidar_cb(scan):
    front_ranges = scan.ranges[330:360] + scan.ranges[0:30]
    right_side_ranges = scan.ranges[0:35]

    front_distance = min(front_ranges)
    right_distance = min(right_side_ranges)

    error = tgt_dist - right_distance
    ang_vel = kp * error

    if abs(ang_vel) > 0.2:
        ang_vel = 0.2 if ang_vel > 0 else -0.2

    if front_distance < 0.5:
        vel.linear.x = 0.1
        vel.angular.z = 0.5
    else:
        vel.linear.x = 0.2
        vel.angular.z = ang_vel

    vel_pub.publish(vel)

if __name__ == '__main__':
    try:
        rospy.init_node('wall_follower')
        vel_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
        vel = Twist()
        tgt_dist = 1.0
        kp = 0.03
        rospy.Subscriber('/scan', LaserScan, lidar_cb)
        rospy.spin()
    except rospy.ROSInterruptException:
        pass

