#!/usr/bin/env python3

import rospy
import math
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion
from geometry_msgs.msg import Twist, PointStamped

x, y, yaw = 0.0, 0.0, 0.0
px, py = 0.0, 0.0
gx, gy = None, None

def evader_odom(msg):
    global x, y, yaw
    x = msg.pose.pose.position.x
    y = msg.pose.pose.position.y
    roll, pitch, yaw = euler_from_quaternion([msg.pose.pose.orientation.x, 
                                      msg.pose.pose.orientation.y, 
                                      msg.pose.pose.orientation.z, 
                                      msg.pose.pose.orientation.w])

def pursuer_odom(msg):
    global px, py
    px = msg.pose.pose.position.x
    py = msg.pose.pose.position.y

def goal_cb(msg):
    global gx, gy
    gx = msg.point.x
    gy = msg.point.y

def dist(x1, y1, x2, y2):
    return math.sqrt((x2 - x1)**2 + (y2 - y1)**2)

def evade():
    pub = rospy.Publisher('/turtle1/cmd_vel', Twist, queue_size=1)
    rate = rospy.Rate(10)
    
    max_speed = 0.5
    base_speed = 0.25
    turn_gain = 1.2

    while not rospy.is_shutdown():
        if gx is None:
            pub.publish(Twist())
            rate.sleep()
            continue

        goal_dist = dist(x, y, gx, gy)
        pursuer_dist = dist(x, y, px, py)
        
        rospy.loginfo(f"Pursuer Distance: {pursuer_dist:.2f} m")
        rospy.loginfo(f"Goal Distance: {goal_dist:.2f} m")
        
        if goal_dist < 0.1:
            pub.publish(Twist())
            rate.sleep()
            continue

        goal_angle = math.atan2(gy - y, gx - x)
        angle_err = math.atan2(math.sin(goal_angle - yaw), 
                              math.cos(goal_angle - yaw))

        speed = base_speed
        
        if pursuer_dist < 5.0:
            speed_boost = max(0, 1.0 - pursuer_dist/5.0)
            speed = base_speed + (max_speed - base_speed) * speed_boost
        
        speed = min(speed, goal_dist)
        
        turn_speed = angle_err * turn_gain
        
        if pursuer_dist < 5.0:
            turn_boost = 1.0 + max(0, 1.0 - pursuer_dist/5.0) * 0.5
            turn_speed = angle_err * (turn_gain * turn_boost)
        
        turn_speed = max(min(turn_speed, 1.0), -1.0)
        
        cmd = Twist()
        cmd.linear.x = speed
        cmd.angular.z = turn_speed
        pub.publish(cmd)
        
        rate.sleep()

if __name__ == '__main__':
    rospy.init_node('evader_node', anonymous=True)
    rospy.Subscriber('/turtle1/odom', Odometry, evader_odom)
    rospy.Subscriber('/turtle2/odom', Odometry, pursuer_odom)
    rospy.Subscriber('/clicked_point', PointStamped, goal_cb)
    
    try:
        evade()
    except rospy.ROSInterruptException:
        pass
