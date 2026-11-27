#!/usr/bin/env python3
"""Goal seeking, part 2: simultaneous heading and distance PID control.

Unlike part 1 (turn, then drive), this node steers and drives at the same time:
  angular.z = PID(heading error)
  linear.x  = PID(distance) scaled by cos(heading error), so the robot slows down
              while it is still facing the wrong way and never reverses.
Integral terms are clamped (anti-windup) and reset at every new goal.
"""
import math
import os

import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion


class PID:
    def __init__(self, kp, ki, kd, i_limit):
        self.kp, self.ki, self.kd, self.i_limit = kp, ki, kd, i_limit
        self.reset()

    def reset(self):
        self.integral, self.prev = 0.0, None

    def __call__(self, err, dt):
        self.integral = max(-self.i_limit, min(self.i_limit, self.integral + err * dt))
        deriv = 0.0 if self.prev is None else (err - self.prev) / dt
        self.prev = err
        return self.kp * err + self.ki * self.integral + self.kd * deriv


class PIDGoalSeeker:
    def __init__(self):
        self.x = self.y = self.th = 0.0
        self.have_odom = False
        g = lambda name, d: rospy.get_param("~" + name, d)
        self.lin = PID(g("kp_lin", 0.6), g("ki_lin", 0.02), g("kd_lin", 0.05), 1.0)
        self.ang = PID(g("kp_ang", 2.0), g("ki_ang", 0.05), g("kd_ang", 0.15), 0.5)
        self.v_max, self.w_max = g("v_max", 0.22), g("w_max", 1.5)
        self.tol = g("tolerance", 0.05)
        self.pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
        rospy.Subscriber("/odom", Odometry, self.odom_cb)

    def odom_cb(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.x, self.y = p.x, p.y
        _, _, self.th = euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.have_odom = True

    def go_to(self, gx, gy):
        self.lin.reset()
        self.ang.reset()
        rate, dt = rospy.Rate(20), 0.05
        cmd = Twist()
        while not rospy.is_shutdown():
            dx, dy = gx - self.x, gy - self.y
            dist = math.hypot(dx, dy)
            if dist < self.tol:
                break
            err = math.atan2(math.sin(math.atan2(dy, dx) - self.th), math.cos(math.atan2(dy, dx) - self.th))
            w = max(-self.w_max, min(self.w_max, self.ang(err, dt)))
            v = max(0.0, min(self.v_max, self.lin(dist, dt))) * max(0.0, math.cos(err)) ** 2
            cmd.linear.x, cmd.angular.z = v, w
            self.pub.publish(cmd)
            rate.sleep()
        self.pub.publish(Twist())
        rospy.loginfo("reached (%.2f, %.2f), final error %.3f m", gx, gy, math.hypot(gx - self.x, gy - self.y))
        rospy.sleep(1.0)


if __name__ == "__main__":
    rospy.init_node("goal_seek_part2")
    path = rospy.get_param("~goals_file", os.path.join(os.path.dirname(os.path.abspath(__file__)), "goals.txt"))
    with open(path) as fh:
        goals = [tuple(map(float, l.split())) for l in fh if l.strip()]
    seeker = PIDGoalSeeker()
    while not seeker.have_odom and not rospy.is_shutdown():
        rospy.sleep(0.1)
    for gx, gy in goals:
        rospy.loginfo("heading to (%.2f, %.2f)", gx, gy)
        seeker.go_to(gx, gy)
    rospy.loginfo("all goals reached")
