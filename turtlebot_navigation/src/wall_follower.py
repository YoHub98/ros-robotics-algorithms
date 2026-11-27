#!/usr/bin/env python3
"""Reactive wall follower (TurtleBot3, Stage 2 world).

Proportional control on the distance to the wall on the robot's left
(scan indices 0-35, i.e. the front-left quadrant); turn left when something
is directly ahead.
"""
import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan

TARGET_DIST = 1.0   # desired wall distance [m]
KP = 0.03           # steering gain
FRONT_STOP = 0.5    # obstacle ahead -> turn [m]


def lidar_cb(scan):
    front = min(scan.ranges[330:360] + scan.ranges[0:30])
    side = min(scan.ranges[0:35])
    cmd = Twist()
    if front < FRONT_STOP:
        cmd.linear.x, cmd.angular.z = 0.1, 0.5
    else:
        cmd.linear.x = 0.2
        cmd.angular.z = max(-0.2, min(0.2, KP * (TARGET_DIST - side)))
    pub.publish(cmd)


if __name__ == "__main__":
    rospy.init_node("wall_follower")
    pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
    rospy.Subscriber("/scan", LaserScan, lidar_cb, queue_size=1)
    rospy.spin()
