#!/usr/bin/env python3

import rospy
from std_msgs.msg import Int32


def sub_cb(data):
    rospy.loginfo(f"Received: {data.data}")
    squared = data.data ** 2
    rospy.loginfo(f"Publishing: {squared}")
    
    msg = Int32()
    msg.data = squared
    squared_publisher.publish(msg)



rospy.init_node('activity2_repub')


squared_publisher = rospy.Publisher('/squared_count', Int32, queue_size=1)

subscriber = rospy.Subscriber('/count', Int32, sub_cb)

rospy.spin()
