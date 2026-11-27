#!/usr/bin/env python3

import rospy
import math
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion
from geometry_msgs.msg import Twist, PointStamped

px, py, pyaw = 0.0, 0.0, 0.0
ex, ey = 0.0, 0.0

def pursuer_odom(msg):
    global px, py, pyaw
    px = msg.pose.pose.position.x
    py = msg.pose.pose.position.y
    roll, pitch, pyaw = euler_from_quaternion([msg.pose.pose.orientation.x, 
                                       msg.pose.pose.orientation.y, 
                                       msg.pose.pose.orientation.z, 
                                       msg.pose.pose.orientation.w])

def evader_odom(msg):
    global ex, ey
    ex = msg.pose.pose.position.x
    ey = msg.pose.pose.position.y

def dist(x1, y1, x2, y2):
    return math.sqrt((x2 - x1)**2 + (y2 - y1)**2)

def pursue():
    pub = rospy.Publisher('/turtle2/cmd_vel', Twist, queue_size=1)
    rate = rospy.Rate(10)
    
    max_speed = 0.8
    max_turn = 1.5
    base_speed = 0.3
    turn_gain = 2.0


    while not rospy.is_shutdown():
        d = dist(px, py, ex, ey)
        
        rospy.loginfo(f"Dist from Evader to Pursuer: {d:.2f} m")        
        
        target_angle = math.atan2(ey - py, ex - px)
        angle_err = math.atan2(math.sin(target_angle - pyaw), 
                              math.cos(target_angle - pyaw))
        
        speed_up = d > 5.0
        
        speed = base_speed
        
        if speed_up:
            extra_dist = d - 5.0
            boost = 1.0 + min(1.5, extra_dist / 4.0)
            speed = base_speed * boost
        
        speed = min(speed, max_speed)
        
        turn_speed = angle_err * turn_gain
        
        if speed_up:
            extra_dist = d - 5.0
            boost = 1.0 + min(1.5, extra_dist / 4.0)
            turn_speed = angle_err * (turn_gain * boost)
        
        turn_speed = max(min(turn_speed, max_turn), -max_turn)
        
        if d > 5.0:
            pred = min(0.5, (d - 5.0) / 10.0)
            adj_angle = target_angle + pred * angle_err
            angle_err = math.atan2(math.sin(adj_angle - pyaw), 
                                  math.cos(adj_angle - pyaw))
            
            turn_speed = angle_err * turn_gain
        
        cmd = Twist()
        cmd.linear.x = speed
        cmd.angular.z = turn_speed
        pub.publish(cmd)
        
        rate.sleep()

if __name__ == '__main__':
    rospy.init_node('pursuer_node', anonymous=True)
    rospy.Subscriber('/turtle2/odom', Odometry, pursuer_odom)
    rospy.Subscriber('/turtle1/odom', Odometry, evader_odom)
    
    try:
        pursue()
    except rospy.ROSInterruptException:
        pass
