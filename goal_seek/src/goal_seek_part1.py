#!/usr/bin/env python3
import rospy
import math as m
from geometry_msgs.msg import Twist, PoseArray
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion

class GoalSeeker:
    def __init__(self):
        rospy.init_node('goal_seek_node', anonymous=True)

        self.x = 0.0
        self.y = 0.0
        self.th = 0.0

        self.waypoints = []

        self.cmd_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
        rospy.Subscriber('/odom', Odometry, self._odom_cb)
        rospy.Subscriber('/rrt_path', PoseArray, self._path_cb)

        rospy.spin()

    def _odom_cb(self, msg):
        try:
            p = msg.pose.pose.position
            o = msg.pose.pose.orientation
            _, _, self.th = euler_from_quaternion([o.x, o.y, o.z, o.w])
            self.x, self.y = p.x, p.y
        except Exception as e:
            rospy.logerr(f"[GOAL_SEEK] odom_cb error: {e}")

    def _path_cb(self, msg):
        try:
            self.waypoints = [(p.position.x, p.position.y) for p in msg.poses]
            self._follow_path()
        except Exception as e:
            rospy.logerr(f"[GOAL_SEEK] path_cb error: {e}")

    def _follow_path(self):
        tol = 0.02
        rate = rospy.Rate(10)
        for gx, gy in self.waypoints:
            while not rospy.is_shutdown():
                dx, dy = gx - self.x, gy - self.y
                dist = m.hypot(dx, dy)
                target_yaw = m.atan2(dy, dx)
                err = m.atan2(m.sin(target_yaw - self.th), m.cos(target_yaw - self.th))

                cmd = Twist()
                if abs(err) > 0.05:
                    cmd.angular.z = max(min(1.8 * err, 0.5), -0.5)
                else:
                    if dist > tol:
                        cmd.linear.x = max(min(0.7 * dist, 0.25), 0.05)
                    else:
                        break

                self.cmd_pub.publish(cmd)
                rate.sleep()

            self.cmd_pub.publish(Twist())
            rospy.sleep(0.5)

        self.cmd_pub.publish(Twist())

if __name__ == '__main__':
    try:
        GoalSeeker()
    except rospy.ROSInterruptException:
        pass
