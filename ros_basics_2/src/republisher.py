#! /usr/bin/env python3

import rospy
from ros_basics_2.msg import control_msg
from geometry_msgs.msg import Twist

if __name__ == "__main__":
	
	# Your code goes here.

    rospy.init_node('cmd_repub')
    republisher = rospy.Publisher('/turtle1/cmd_vel', Twist, queue_size=1)

    def sub_cb(data):
        msg = Twist()
        msg.linear.x = data.linear_x
        msg.angular.z = data.angular_z
        republisher.publish(msg)

 
    rospy.Subscriber('/velocity', control_msg, callback=sub_cb)

    rospy.spin()
    
