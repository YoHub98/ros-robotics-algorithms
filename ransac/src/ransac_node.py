#!/usr/bin/env python3
import rospy
import math
import random
from visualization_msgs.msg import Marker
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Point

class RANSACNode:
    def __init__(self):
        rospy.init_node('ransac_node')
        
        self.viz_topic = rospy.get_param("viz_topic")
        self.trials = rospy.get_param("trials")
        self.distance_threshold = rospy.get_param("distance_threshold")
        self.remain_ratio = rospy.get_param("remain_ratio")
        self.marker_pub = rospy.Publisher(self.viz_topic, Marker, queue_size=1)
        self.scan_sub = rospy.Subscriber('/scan', LaserScan, self.scan_callback)
    
    def scan_callback(self, msg):
        self.frame_id = msg.header.frame_id  # points are in the LiDAR frame, not map
        laser_chunks = self.split_laser_scans(msg)
        final_line_list = []
        
        for chunk in laser_chunks:
            points_in_chunk = chunk
            original_chunk_length = len(points_in_chunk)
            
            while len(points_in_chunk) > self.remain_ratio * original_chunk_length:
                best_inliers = []
                
                for i in range(self.trials):
                    if len(points_in_chunk) < 2:
                        break
                    
                    p1, p2 = random.sample(points_in_chunk, 2)
                    inliers = []
                    
                    for p in points_in_chunk:
                        if self.distance_to_line(p, p1, p2) < self.distance_threshold:
                            inliers.append(p)
                    
                    if len(inliers) > len(best_inliers):
                        best_inliers = inliers
                
                if len(best_inliers) >= 2:
                    pa, pb = self.select_best_points(best_inliers)
                    points_in_chunk = list(set(points_in_chunk) - set(best_inliers))
                    final_line_list.append((pa, pb))
                else:
                    break
        
        self.publish_lines(final_line_list)
    
    def split_laser_scans(self, msg):
        points_all = []
        
        for i in range(len(msg.ranges)):
            r = msg.ranges[i]
            if r >= msg.range_min and r <= msg.range_max:
                angle = msg.angle_min + i * msg.angle_increment
                x = r * math.cos(angle)
                y = r * math.sin(angle)
                points_all.append((x, y))
        
        num_chunks = 4 
        if len(points_all) == 0:
            return []
            
        chunks = []
        chunk_size = len(points_all) // num_chunks
        
        for i in range(num_chunks):
            start_idx = i * chunk_size
            end_idx = (i + 1) * chunk_size if i < num_chunks - 1 else len(points_all)
            chunks.append(points_all[start_idx:end_idx])
        
        return chunks
    
    def distance_to_line(self, p, p1, p2):
        numerator = abs((p2[0] - p1[0]) * (p1[1] - p[1]) - (p1[0] - p[0]) * (p2[1] - p1[1]))
        denominator = math.sqrt((p2[0] - p1[0])**2 + (p2[1] - p1[1])**2)
        
        if denominator == 0:
            denominator = 1.0
            
        return numerator / denominator
    
    def select_best_points(self, inliers):
        if len(inliers) <= 2:
            return inliers[0], inliers[-1]
        
        max_distance = 0
        pa, pb = inliers[0], inliers[0]
        
        for i in range(len(inliers)):
            for j in range(i+1, len(inliers)):
                p1, p2 = inliers[i], inliers[j]
                dist = math.sqrt((p2[0] - p1[0])**2 + (p2[1] - p1[1])**2)
                
                if dist > max_distance:
                    max_distance = dist
                    pa, pb = p1, p2
        
        return pa, pb
    
    def publish_lines(self, lines):
        marker = Marker()
        
        marker.header.frame_id = getattr(self, "frame_id", "base_scan")
        marker.header.stamp = rospy.Time.now()
        
        marker.ns = "ransac_lines"
        marker.id = 0
        marker.type = Marker.LINE_LIST
        marker.action = Marker.ADD
        
        marker.pose.orientation.w = 1.0
        
        marker.scale.x = 0.04
        
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 1.0
        
        for line in lines:
            p1 = Point()
            p1.x = line[0][0]
            p1.y = line[0][1]
            p1.z = 0.0
            
            p2 = Point()
            p2.x = line[1][0]
            p2.y = line[1][1]
            p2.z = 0.0
            
            marker.points.append(p1)
            marker.points.append(p2)
        
        self.marker_pub.publish(marker)

if __name__ == '__main__':
    node = RANSACNode()
    
    rospy.spin()
