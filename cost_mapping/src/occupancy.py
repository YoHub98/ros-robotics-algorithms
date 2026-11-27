#!/usr/bin/env python3
import rospy
import numpy as np
from cost_mapping import cost_map
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Header

def generate_occupancy_grid(costmap, resolution, threshold):
    height, width = costmap.shape
    data = []
    for row in range(height):
        for col in range(width):
            data.append(100 if costmap[row][col] > threshold else 0)

    grid = OccupancyGrid()
    grid.header = Header()
    grid.header.stamp = rospy.Time.now()
    grid.header.frame_id = 'map'

    grid.info.height = height
    grid.info.resolution = resolution
    grid.info.width = width
    
    # Center the map
    grid.info.origin.position.x = - (width * resolution) / 2.0
    grid.info.origin.position.y = - (height * resolution) / 2.0
    grid.info.origin.position.z = 0.0
    grid.info.origin.orientation.w = 1.0

    grid.data = data
    return grid

def main():
    rospy.init_node('occupancy')

    #  Load params via rosparam
    topic_name = rospy.get_param('~occupancy_topic',)
    resolution = 0.1
    threshold = rospy.get_param('~cost_thres', )

    publisher = rospy.Publisher(topic_name, OccupancyGrid, queue_size=1)
    rate = rospy.Rate(1)

    while not rospy.is_shutdown():
        costmap = cost_map()
        msg = generate_occupancy_grid(costmap, resolution, threshold)
        publisher.publish(msg)
        rate.sleep()

if __name__ == '__main__':
    main()
