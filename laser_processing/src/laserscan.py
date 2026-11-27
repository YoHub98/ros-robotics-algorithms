#!/usr/bin/env python3
"""Crop a TurtleBot3 LaserScan by angle and range and republish it on /cropped_scan.

Parameters (loaded from params.yaml by the launch file):
  crop_angle_min, crop_angle_max       [rad]  angular window to keep (0 = straight ahead, CCW positive)
  crop_distance_min, crop_distance_max [m]    readings outside this band become "no return" (inf)
"""
import math

import rospy
from sensor_msgs.msg import LaserScan


class LaserCropper:
    def __init__(self):
        self.a_min = float(rospy.get_param("~crop_angle_min", 0.0))
        self.a_max = float(rospy.get_param("~crop_angle_max", 2 * math.pi))
        self.d_min = float(rospy.get_param("~crop_distance_min", 0.12))
        self.d_max = float(rospy.get_param("~crop_distance_max", 3.5))
        self.pub = rospy.Publisher("/cropped_scan", LaserScan, queue_size=1)
        rospy.Subscriber("/scan", LaserScan, self.callback, queue_size=1)
        rospy.loginfo("cropping scan to [%.2f, %.2f] rad and [%.2f, %.2f] m",
                      self.a_min, self.a_max, self.d_min, self.d_max)

    def callback(self, scan):
        n = len(scan.ranges)
        start = max(0, int(math.ceil((self.a_min - scan.angle_min) / scan.angle_increment)))
        end = min(n, int(math.floor((self.a_max - scan.angle_min) / scan.angle_increment)) + 1)
        if end <= start:
            return

        out = LaserScan()
        out.header = scan.header
        out.angle_min = scan.angle_min + start * scan.angle_increment
        out.angle_max = scan.angle_min + (end - 1) * scan.angle_increment
        out.angle_increment = scan.angle_increment
        out.time_increment = scan.time_increment
        out.scan_time = scan.scan_time
        out.range_min = max(scan.range_min, self.d_min)
        out.range_max = min(scan.range_max, self.d_max)
        out.ranges = [r if self.d_min <= r <= self.d_max else float("inf") for r in scan.ranges[start:end]]
        if scan.intensities:
            out.intensities = scan.intensities[start:end]
        self.pub.publish(out)


if __name__ == "__main__":
    rospy.init_node("laser_scan_processor")
    LaserCropper()
    rospy.spin()
