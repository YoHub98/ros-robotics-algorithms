#!/usr/bin/env python3

import os, yaml, rospy
from sensor_msgs.msg import LaserScan

def load_params():
    param_file = os.path.expanduser("~/catkin_ws/src/laser_processing/params.yaml")
    with open(param_file, "r") as file:
        parameters = yaml.safe_load(file)
    
    return float(parameters["crop_angle_min"]), float(parameters["crop_angle_max"]), float(parameters["crop_distance_min"]), float(parameters["crop_distance_max"])

def lidarscan(scan_data):
    global min_angle, max_angle, min_distance, max_distance, pub
    
    angle_increment = scan_data.angle_increment
    initial_angle = scan_data.angle_min
    start_index = int((min_angle - initial_angle) / angle_increment)
    end_index = int((max_angle - initial_angle) / angle_increment)

    ranges = [
        dist if min_distance <= dist <= max_distance else 0.0
        for dist in scan_data.ranges[start_index:end_index]
    ]

    msg = LaserScan()
    msg.header = scan_data.header
    msg.angle_min = initial_angle + start_index * angle_increment
    msg.angle_max = initial_angle + end_index * angle_increment
    msg.angle_increment = angle_increment
    msg.range_min = scan_data.range_min
    msg.range_max = scan_data.range_max
    msg.ranges = ranges

    pub.publish(msg)

if __name__ == "__main__":
    rospy.init_node("laser_scan_processor", anonymous=True)
    min_angle, max_angle, min_distance, max_distance = load_params()
    pub = rospy.Publisher("/cropped_scan", LaserScan, queue_size=1)
    rospy.Subscriber("/scan", LaserScan, lidarscan)
    rospy.spin()
