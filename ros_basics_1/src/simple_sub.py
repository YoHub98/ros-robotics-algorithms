#!/usr/bin/env python3

import rospy
from std_msgs.msg import Int32


def count_callback(msg):
    rospy.loginfo(f"Received count: {msg.data}")


def count_subscriber():
    rospy.init_node('activity2_sub', anonymous=True)
    rospy.Subscriber('/count', Int32, count_callback)
    rospy.spin()


if __name__ == '__main__':
    try:
        count_subscriber()
    except rospy.ROSInterruptException:
        pass
