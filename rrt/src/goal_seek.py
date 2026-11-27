#!/usr/bin/env python3
import os
import math
import time
import yaml
import rospy
import numpy as np
import cv2
import rospkg
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from rrt import (
    grow_tree,
    build_route,
    dist,
    RES,
    ORIGIN,
)

pose = [0.0, 0.0, 0.0]
start = None

def load_config():
    rp = rospkg.RosPack()
    pkg_dir = rp.get_path('rrt')
    cfg_file = os.path.join(pkg_dir, 'config', 'params.yaml')
    with open(cfg_file, 'r') as f:
        cfg = yaml.safe_load(f)
    grid_name = cfg['grid']
    goal = cfg['goal_position']
    map_path = os.path.join(pkg_dir, 'map', grid_name)
    return pkg_dir, map_path, tuple(goal)

def save_plot(E, route, grid, path):
    """Save the tree and path as an image instead of blocking on plt.show()."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    h, w = grid.shape
    extent = [ORIGIN[0], ORIGIN[0] + w * RES, ORIGIN[1] - h * RES, ORIGIN[1]]
    fig, ax = plt.subplots(figsize=(5, 5))
    ax.imshow(grid, cmap="gray_r", origin="upper", extent=extent)
    for a, b in E:
        ax.plot([a[0], b[0]], [a[1], b[1]], color="#9ab", lw=0.8)
    ax.plot([p[0] for p in route], [p[1] for p in route], color="#e4572e", lw=2.5, marker="o", ms=4)
    ax.set_title("RRT tree and path")
    fig.savefig(path, dpi=120, bbox_inches="tight")
    plt.close(fig)
    rospy.loginfo("saved tree plot to %s", path)


def odom_start_cb(msg):
    global start
    if start is None:
        p = msg.pose.pose.position
        start = (p.x, p.y)

def odom_update_cb(msg):
    p = msg.pose.pose.position
    o = msg.pose.pose.orientation
    _, _, yaw = __import__('tf').transformations.euler_from_quaternion(
        [o.x, o.y, o.z, o.w]
    )
    pose[0], pose[1], pose[2] = p.x, p.y, yaw

def follow_route(route):
    pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
    rate = rospy.Rate(10)
    tol = 0.02
    for gx, gy in route:
        while not rospy.is_shutdown():
            dx, dy = gx - pose[0], gy - pose[1]
            d = math.hypot(dx, dy)
            heading = math.atan2(dy, dx)
            err = math.atan2(math.sin(heading - pose[2]),
                             math.cos(heading - pose[2]))
            cmd = Twist()
            if abs(err) > 0.1:
                cmd.angular.z = max(min(0.2 * err, 0.2), -0.2)
            elif d > tol:
                cmd.linear.x = max(min(0.5 * d, 0.25), 0.02)
            else:
                break
            pub.publish(cmd)
            rate.sleep()
        pub.publish(Twist())
        time.sleep(0.3)
    pub.publish(Twist())

if __name__ == "__main__":
    rospy.init_node('goal_seek_node', anonymous=True)

    pkg_dir, map_path, goal = load_config()

    grid = cv2.dilate(np.load(map_path).astype(np.uint8),
                      np.ones((5,5), np.uint8))
    margin = int(0.3/RES)
    grid[:margin,:] = 1; grid[-margin:,:] = 1
    grid[:,:margin] = 1; grid[:,-margin:] = 1

    rospy.Subscriber('/odom', Odometry, odom_start_cb)
    while not rospy.is_shutdown() and start is None:
        rospy.sleep(0.1)

    cfg = yaml.safe_load(open(os.path.join(pkg_dir,'config','params.yaml')))
    step   = cfg.get('step_size', 0.6)
    bias   = cfg.get('goal_bias', 0.12)
    iters  = cfg.get('max_iters', 4500)
    
    V, E   = grow_tree(start, goal, grid, step, iters, bias)
    route  = build_route(E, goal)

    rospy.Subscriber('/odom', Odometry, odom_update_cb)
    rospy.sleep(0.5)

    if len(route) < 2 or dist(route[0], start) > 1e-6:
        rospy.logerr("RRT found no path to %s in %d iterations", goal, iters)
    else:
        rospy.loginfo("RRT path with %d waypoints, %d tree nodes", len(route), len(V))
        save_plot(E, route, grid, os.path.join(os.path.expanduser("~"), ".ros", "rrt_tree.png"))
        follow_route(route)
        rospy.loginfo("goal reached")
    rospy.spin()
