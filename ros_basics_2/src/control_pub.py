#! /usr/bin/env python3

import rospy
from ros_basics_2.msg import control_msg

if __name__ == "__main__":

	rospy.init_node('controller', anonymous=True)
	
	pub = rospy.Publisher('/velocity', control_msg, queue_size=10)
	rate = rospy.Rate(10) # 10hz
	msg = control_msg()
	msg.linear_x = 1.5
	msg.angular_z = 0.75
	while not rospy.is_shutdown():

		pub.publish(msg)
		rate.sleep()	