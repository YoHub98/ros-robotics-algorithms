#!/usr/bin/env python3
"""Goal seeking, part 1: rotate-then-drive with proportional control.

Reads goal points from goals.txt (one "x y" pair per line) and visits them in order:
turn in place until the heading error is below 0.05 rad, then drive straight with a
speed proportional to the remaining distance (clamped to 0.05-0.25 m/s).
"""
import math
import os

import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion


class GoalSeeker:
    def __init__(self):
        self.x = self.y = self.th = 0.0
        self.have_odom = False
        self.tol = rospy.get_param("~tolerance", 0.05)
        self.pause = rospy.get_param("~pause", 2.0)
        self.pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
        rospy.Subscriber("/odom", Odometry, self.odom_cb)

    def odom_cb(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.x, self.y = p.x, p.y
        _, _, self.th = euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.have_odom = True

    def go_to(self, gx, gy):
        rate = rospy.Rate(10)
        cmd = Twist()
        while not rospy.is_shutdown():
            dx, dy = gx - self.x, gy - self.y
            dist = math.hypot(dx, dy)
            err = math.atan2(math.sin(math.atan2(dy, dx) - self.th), math.cos(math.atan2(dy, dx) - self.th))
            if dist < self.tol:
                break
            if abs(err) > 0.05:
                cmd.linear.x, cmd.angular.z = 0.0, max(min(1.8 * err, 0.5), -0.5)
            else:
                cmd.linear.x, cmd.angular.z = max(min(0.7 * dist, 0.25), 0.05), 0.0
            self.pub.publish(cmd)
            rate.sleep()
        self.pub.publish(Twist())
        rospy.loginfo("reached (%.2f, %.2f), now at (%.2f, %.2f)", gx, gy, self.x, self.y)
        rospy.sleep(self.pause)


def load_goals():
    path = rospy.get_param("~goals_file", os.path.join(os.path.dirname(os.path.abspath(__file__)), "goals.txt"))
    with open(path) as fh:
        return [tuple(map(float, line.split())) for line in fh if line.strip()]


if __name__ == "__main__":
    rospy.init_node("goal_seek_part1")
    seeker = GoalSeeker()
    while not seeker.have_odom and not rospy.is_shutdown():
        rospy.sleep(0.1)
    for gx, gy in load_goals():
        rospy.loginfo("heading to (%.2f, %.2f)", gx, gy)
        seeker.go_to(gx, gy)
    rospy.loginfo("all goals reached")
