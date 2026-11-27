#!/usr/bin/env python3
import rospy, math
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDrive

class PursuitCore:
    def __init__(self):
        rospy.init_node('purepursuit_node', anonymous=True)
        self._pts = rospy.get_param('goals')
        self._i = 0
        self._wb = 0.324
        self._v = 2.3
        self._thresh = 0.6
        self._sgn = -1.0
        self._px = self._py = self._yaw = None
        self._out = rospy.Publisher('/car_1/command', AckermannDrive, queue_size=1)
        rospy.Subscriber('/car_1/odom', Odometry, self._cb)
        rospy.on_shutdown(self._end)

    def _y(self, x, y, z, w):
        return math.atan2(2*(w*z + x*y), 1 - 2*(y**2 + z**2))

    def _cb(self, m):
        p = m.pose.pose.position
        o = m.pose.pose.orientation
        self._px = p.x
        self._py = p.y
        self._yaw = self._y(o.x, o.y, o.z, o.w)
        self._run()

    def _run(self):
        if self._i >= len(self._pts):
            return
        gx, gy = self._pts[self._i]
        dx, dy = gx - self._px, gy - self._py
        d = math.hypot(dx, dy)
        if d < self._thresh:
            self._i += 1
            if self._i >= len(self._pts):
                self._end()
            return
        t = math.atan2(dy, dx)
        a = (t - self._yaw + math.pi) % (2 * math.pi) - math.pi
        Ld = max(d, 1e-3)
        delta = self._sgn * math.atan2(2 * self._wb * math.sin(a), Ld)
        c = AckermannDrive()
        c.steering_angle = delta
        c.speed = self._v
        self._out.publish(c)

    def _end(self):
        self._out.publish(AckermannDrive(speed=0.0))

if __name__ == '__main__':
    PursuitCore()
    rospy.spin()
