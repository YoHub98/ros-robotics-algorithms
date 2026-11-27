#!/usr/bin/env python3
"""Bug2 navigation for a TurtleBot3: goal seeking + wall following, switched on the m-line.

GO_TO_TARGET : steer toward the goal along the m-line (start -> goal).
WALL_FOLLOW  : entered when an obstacle is closer than block_dist in front; the robot keeps
               the obstacle on its left side and circles it.
Leave the wall when the robot is back on the m-line, closer to the goal than where it hit
the obstacle, and at least min_leave_dist away from that hit point.

LDS-01 scan indexing: 0 = front, 90 = left, 180 = back, 270 = right (1 degree per index).
"""
import math

import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf.transformations import euler_from_quaternion

# Tuned gains/thresholds from the original submission
TARGET_DIST = 0.2      # goal reached [m]
BLOCK_DIST = 0.3       # obstacle in front -> start wall following [m]
WALL_DIST = 0.9        # desired distance to the wall [m]
TURN_DIST = 0.5        # obstacle this close in front while following -> turn away [m]
MIN_LEAVE_DIST = 0.8   # must travel this far from the hit point before leaving the wall [m]


class Bug2:
    def __init__(self, goal):
        self.gx, self.gy = goal
        self.m_line_tol = rospy.get_param("~m_line_tolerance", 0.15)
        self.x = self.y = self.yaw = 0.0
        self.start = None          # first odometry pose: start of the m-line
        self.hit = None            # where we last met an obstacle
        self.hit_dist = math.inf   # distance to goal at that hit point
        self.mode = "GO_TO_TARGET"
        self.sectors = {"front": math.inf, "left": math.inf, "right": math.inf}
        self.pub = rospy.Publisher("/cmd_vel", Twist, queue_size=10)
        rospy.Subscriber("/scan", LaserScan, self.scan_cb, queue_size=1)
        rospy.Subscriber("/odom", Odometry, self.odom_cb, queue_size=1)

    # ---------------------------------------------------------------- sensors
    def scan_cb(self, msg):
        r = msg.ranges
        self.sectors = {
            "front": min(r[0:40] + r[320:360]),
            "left": min(r[60:100]),
            "right": min(r[260:300]),
        }

    def odom_cb(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.x, self.y = p.x, p.y
        _, _, self.yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
        if self.start is None:
            self.start = (self.x, self.y)
            rospy.loginfo("m-line from (%.2f, %.2f) to (%.2f, %.2f)", self.x, self.y, self.gx, self.gy)

    # --------------------------------------------------------------- geometry
    def dist_to_goal(self):
        return math.hypot(self.gx - self.x, self.gy - self.y)

    def on_m_line(self):
        sx, sy = self.start
        lx, ly = self.gx - sx, self.gy - sy
        length = math.hypot(lx, ly) or 1e-9
        return abs(lx * (self.y - sy) - ly * (self.x - sx)) / length < self.m_line_tol

    def heading_error(self):
        target = math.atan2(self.gy - self.y, self.gx - self.x)
        return math.atan2(math.sin(target - self.yaw), math.cos(target - self.yaw))

    # -------------------------------------------------------------- behaviors
    def go_to_target(self):
        cmd = Twist()
        cmd.linear.x = 0.1
        cmd.angular.z = 0.12 * self.heading_error()
        return cmd

    def follow_wall(self):
        cmd = Twist()
        s = self.sectors
        if s["front"] < TURN_DIST:
            cmd.angular.z = -0.55                 # blocked: turn right, wall stays on the left
        elif s["left"] < WALL_DIST - 0.07:
            cmd.linear.x, cmd.angular.z = 0.05, 0.1
        elif s["left"] > WALL_DIST + 0.1:
            cmd.linear.x, cmd.angular.z = 0.05, -0.3
        else:
            cmd.linear.x = 0.05
        return cmd

    def should_leave_wall(self):
        return (self.hit is not None
                and self.on_m_line()
                and self.dist_to_goal() < self.hit_dist
                and math.hypot(self.x - self.hit[0], self.y - self.hit[1]) > MIN_LEAVE_DIST)

    def align_to_goal(self):
        cmd = Twist()
        while abs(self.heading_error()) > 0.02 and not rospy.is_shutdown():
            cmd.angular.z = 0.1 if self.heading_error() > 0 else -0.1
            self.pub.publish(cmd)
            rospy.sleep(0.1)
        self.pub.publish(Twist())

    # ------------------------------------------------------------------- loop
    def run(self):
        rate = rospy.Rate(10)
        while self.start is None and not rospy.is_shutdown():
            rate.sleep()
        while not rospy.is_shutdown():
            if self.dist_to_goal() < TARGET_DIST:
                self.pub.publish(Twist())
                rospy.loginfo("goal reached at (%.2f, %.2f)", self.x, self.y)
                return
            if self.mode == "GO_TO_TARGET":
                if self.sectors["front"] < BLOCK_DIST:
                    self.hit, self.hit_dist = (self.x, self.y), self.dist_to_goal()
                    self.mode = "WALL_FOLLOW"
                    rospy.loginfo("obstacle hit at (%.2f, %.2f) -> WALL_FOLLOW", self.x, self.y)
                    cmd = self.follow_wall()
                else:
                    cmd = self.go_to_target()
            else:
                if self.should_leave_wall():
                    rospy.loginfo("back on m-line at (%.2f, %.2f) -> GO_TO_TARGET", self.x, self.y)
                    self.pub.publish(Twist())
                    self.align_to_goal()
                    self.mode = "GO_TO_TARGET"
                    cmd = self.go_to_target()
                else:
                    cmd = self.follow_wall()
            self.pub.publish(cmd)
            rate.sleep()


if __name__ == "__main__":
    rospy.init_node("bug2_node")
    goal = rospy.get_param("/goal_position")
    rospy.loginfo("goal: (%.2f, %.2f)", goal[0], goal[1])
    Bug2(goal).run()
