#!/usr/bin/env python3
import rospy
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point

class MarkerPublisher:
    def __init__(self):
        self.marker_topc = rospy.get_param("viz_topic", "/marker") # get the topic name from the parameter server, if not found use the second value
        self.line_list = rospy.get_param("line_list", []) # default is an empty list if parameter not found
        self.marker_pub = rospy.Publisher(self.marker_topc, Marker, queue_size=10)

    def publish_marker(self):
        marker = Marker()
        marker.header.frame_id = "map" # frame_id is not the same as the topic name. rviz defaults to map frame
        marker.header.stamp = rospy.Time.now()
        marker.ns = "line"
        marker.id = 0
        marker.type = Marker.LINE_LIST # LINE_LIST is used to draw multiple lines
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.1 # line width

        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0 
        marker.color.a = 1.0

        # self.line_list is of the form [[5,5,10,10],[-5,-5,-10,-10],[5,-5,10,-10],[-5,5,-10,10],[-2,2,2,2],[2,2,2,-2],[2,-2,-2,-2],[-2,-2,-2,2]]
        for line in self.line_list:
            # lines are drawn between consecutive pairs of points
            p1 = Point()
            p1.x = line[0]
            p1.y = line[1]
            marker.points.append(p1)

            p2 = Point()
            p2.x = line[2]
            p2.y = line[3]
            marker.points.append(p2)

        self.marker_pub.publish(marker)

if __name__ == "__main__":
    rospy.init_node("marker_publisher")
    mp = MarkerPublisher()
    rate = rospy.Rate(10)
    while not rospy.is_shutdown():
        mp.publish_marker()
        rate.sleep()