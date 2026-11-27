#!/usr/bin/env python3

import rospy
import math
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion

# Global variables
vel_pub = None
target_x = 0.0
target_y = 0.0
pos_x = 0.0
pos_y = 0.0
angle = 0.0
mode = "GO_TO_TARGET"
target_dist = 0.2
block_dist = 0.34
wall_dist = 0.9
turn_dist = 0.6
line_dist = 0.1
sensor_data = {"front": float('inf'), "right": float('inf'), "left": float('inf')}
start_x = None
start_y = None
min_dist = float('inf')
move_cmd = Twist()

def odom_callback(msg):
    global pos_x, pos_y, angle
    pos_x = msg.pose.pose.position.x
    pos_y = msg.pose.pose.position.y
    o_q = msg.pose.pose.orientation
    roll, pitch, yaw = euler_from_quaternion([o_q.x, o_q.y, o_q.z, o_q.w])
    angle = yaw  # Use yaw for the robot's orientation

    # Display current location of the robot
    rospy.loginfo(f"Current location: ({pos_x:.2f}, {pos_y:.2f})")

def lidar_callback(msg):
    global sensor_data
    sensor_data = {
        "front": min(min(msg.ranges[0:40] + msg.ranges[320:360]), float('inf')),
        "right": min(min(msg.ranges[60:100]), float('inf')),
        "left": min(min(msg.ranges[260:300]), float('inf'))
    }

def go_to_target():
    global move_cmd
    move_cmd = Twist()
    move_cmd.linear.x = 0.1
    target_angle = math.atan2(target_y - pos_y, target_x - pos_x)
    angle_diff = normalize(target_angle - angle)
    move_cmd.angular.z = 0.12 * angle_diff

def align_to_target():
    global move_cmd
    target_angle = math.atan2(target_y - pos_y, target_x - pos_x)
    angle_diff = normalize(target_angle - angle)
    move_cmd = Twist()
    while abs(angle_diff) > 0.02 and not rospy.is_shutdown():
        move_cmd.angular.z = 0.1 if angle_diff > 0 else -0.1
        vel_pub.publish(move_cmd)
        rospy.sleep(0.1)
        target_angle = math.atan2(target_y - pos_y, target_x - pos_x)
        angle_diff = normalize(target_angle - angle)
    stop_bot()

def follow_wall():
    global move_cmd
    move_cmd = Twist()
    if sensor_data["front"] < turn_dist:
        move_cmd.linear.x = 0.0
        move_cmd.angular.z = 0.55
    elif sensor_data["right"] < wall_dist - 0.07:
        move_cmd.linear.x = 0.05
        move_cmd.angular.z = -0.1
    elif sensor_data["right"] > wall_dist + 0.1:
        move_cmd.linear.x = 0.05
        move_cmd.angular.z = -0.3
    else:
        move_cmd.linear.x = 0.05
        move_cmd.angular.z = 0.0

def should_switch():
    if not start_x or not start_y:
        return False
    if not on_line():
        return False
    if dist_to_target() >= min_dist:
        return False
    if dist(pos_x, pos_y, start_x, start_y) < 0.5:
        return False
    return True

def on_line():
    target_slope = (target_y - 0) / (target_x - 0)
    current_slope = (pos_y - 0) / (pos_x - 0) if pos_x != 0 else float('inf')
    return abs(target_slope - current_slope) < line_dist

def normalize(angle):
    return math.atan2(math.sin(angle), math.cos(angle))

def at_target():
    return dist_to_target() < target_dist

def stop_bot():
    global move_cmd
    move_cmd = Twist()
    vel_pub.publish(move_cmd)

def dist_to_target():
    return dist(target_x, target_y, pos_x, pos_y)

def dist(x1, y1, x2, y2):
    return math.sqrt((x1 - x2) ** 2 + (y1 - y2) ** 2)

def main_loop():
    global mode, start_x, start_y, min_dist
    rate = rospy.Rate(10)
    while not rospy.is_shutdown():
        if at_target():
            stop_bot()
            break

        if mode == "GO_TO_TARGET":
            if sensor_data["front"] < block_dist:
                start_x, start_y = pos_x, pos_y
                min_dist = dist_to_target()
                mode = "WALL_FOLLOW"
            else:
                go_to_target()

        elif mode == "WALL_FOLLOW":
            if should_switch():
                stop_bot()
                rospy.sleep(1.5)
                align_to_target()
                mode = "GO_TO_TARGET"
            else:
                follow_wall()

        vel_pub.publish(move_cmd)
        rate.sleep()

if __name__ == "__main__":
    rospy.init_node("bug2_node")

    # Load goal position from YAML file
    goal_pos = rospy.get_param('/goal_position')
    target_x, target_y = goal_pos

    # Display goal location
    rospy.loginfo(f"Goal location to reach: ({target_x}, {target_y})")

    # Initialize publishers and subscribers
    vel_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
    scan_sub = rospy.Subscriber('/scan', LaserScan, lidar_callback)
    odom_sub = rospy.Subscriber('/odom', Odometry, odom_callback)

    # Start the main loop
    main_loop()
