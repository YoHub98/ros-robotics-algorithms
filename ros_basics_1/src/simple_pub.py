#!/usr/bin/env python3

import rospy
from std_msgs.msg import Int32


rospy.init_node('activity2_pub', anonymous=True)


publisher = rospy.Publisher('/count', Int32, queue_size=1)

counter = 0
rate = rospy.Rate(10) 


while not rospy.is_shutdown():
    msg = Int32()
    msg.data = counter
    publisher.publish(msg)
    rospy.loginfo(f"Published: {counter}")  
    counter += 1
    rate.sleep()  
