#!/usr/bin/env python3
import os
import random
import rospy
import numpy as np
import cv2
import rospkg

from geometry_msgs.msg import PoseArray, Pose
from nav_msgs.msg import Odometry

RES    = 0.05
ORIGIN = (-3.0, +3.0)
start  = None

# shapes = {
#     #'circle': (30, 30, 5),
#     #'rect':   (64, 64, 80, 70, 2),
# }

# def draw_shapes_cv2(grid, shapes):
#     for shape_type, params in shapes.items():
#         if shape_type == 'circle':
#             x, y, r = params
#             cv2.circle(grid, (x, y), r, color=1, thickness=-1)
#         elif shape_type == 'rect':
#             tx, ty, bx, by, thickness = params
#             cv2.line(grid, (tx, ty), (bx, by), color=1, thickness=thickness)
#     return grid

def load_params():
    grid_file  = rospy.get_param('~grid')
    goal_list  = rospy.get_param('~goal_position')
    goal       = list(map(float, goal_list))
    pkg_path   = rospkg.RosPack().get_path('rrt')
    return pkg_path, grid_file, goal

def load_grid(full_path):
    grid = np.load(full_path).astype(np.uint8)
    kernel = np.ones((5,5), np.uint8)
    grid = cv2.dilate(grid, kernel)
    m = int(0.3 / RES)
    grid[:m, :]   = 1
    grid[-m:, :]  = 1
    grid[:, :m]   = 1
    grid[:, -m:]  = 1
    return grid

def idx_to_xy(idx):
    r, c = idx
    x = ORIGIN[0] + (c + 0.5) * RES
    y = ORIGIN[1] - (r + 0.5) * RES
    return np.array([x, y], float)

def dist(a, b):
    return float(np.hypot(*(np.array(a) - np.array(b))))

def line_free(grid, p0, p1):
    d = dist(p0, p1)
    steps = max(1, int(d / 0.02))
    for i in range(steps + 1):
        t = i / steps
        pt = p0 + (p1 - p0) * t
        r = int(round((ORIGIN[1] - pt[1]) / RES - 0.5))
        c = int(round((pt[0] - ORIGIN[0]) / RES - 0.5))
        if not (0 <= r < grid.shape[0] and 0 <= c < grid.shape[1]):
            return False
        if grid[r, c]:
            return False
    return True

def grow_tree(x_init, x_goal, grid, step, n, bias):
    V, E = [np.array(x_init)], []
    for _ in range(n):
        if random.random() < bias:
            x_rand = np.array(x_goal)
        else:
            r = random.randrange(grid.shape[0])
            c = random.randrange(grid.shape[1])
            x_rand = idx_to_xy((r, c))

        idxn = int(np.argmin([np.sum((v - x_rand)**2) for v in V]))
        x_near = V[idxn]
        disp   = x_rand - x_near
        d      = np.linalg.norm(disp)
        x_new  = x_rand if d <= step else x_near + (disp / d) * step

        if line_free(grid, x_near, x_new):
            V.append(x_new)
            E.append((x_near, x_new))

            if dist(x_new, x_goal) < step and line_free(grid, x_new, x_goal):
                V.append(np.array(x_goal))
                E.append((x_new, np.array(x_goal)))
                return V, E
    return V, E

def build_route(E, goal):
    parent = {tuple(child): tuple(parent) for parent, child in E}
    route  = [tuple(goal)]
    while True:
        p = parent.get(route[-1])
        if p is None:
            break
        route.append(p)
    return [np.array(pt) for pt in reversed(route)]

def publish_path(route):
    pub = rospy.Publisher('/rrt_path', PoseArray, latch=True, queue_size=1)
    pa = PoseArray()
    pa.header.stamp    = rospy.Time.now()
    pa.header.frame_id = 'map'
    for pt in route:
        pose = Pose()
        pose.position.x    = float(pt[0])
        pose.position.y    = float(pt[1])
        pose.orientation.w = 1.0
        pa.poses.append(pose)
    pub.publish(pa)

def plot_all(E, route, grid):
    import matplotlib.pyplot as plt
    h, w = grid.shape
    extent = [ORIGIN[0], ORIGIN[0] + w * RES,
              ORIGIN[1] - h * RES, ORIGIN[1]]
    fig, ax = plt.subplots(figsize=(4, 4))
    ax.imshow(grid, cmap='gray_r', origin='upper', extent=extent)
    for a, b in E:
        ax.plot([a[0], b[0]], [a[1], b[1]], color='lightgray', linewidth=1)
    for i, pt in enumerate(route):
        col = 'red' if i in (0, len(route) - 1) else 'green'
        ax.scatter(pt[0], pt[1], c=col, marker='+', s=90)
    plt.show()

def odom_init(msg):
    global start
    if start is None:
        p = msg.pose.pose.position
        start = [p.x, p.y]

if __name__ == '__main__':
    rospy.init_node('rrt_node')
    pkg, grid_f, goal = load_params()
    full = grid_f if os.path.isabs(grid_f) else os.path.join(pkg, 'map', grid_f)

    grid = load_grid(full)

    #grid = draw_shapes_cv2(grid, shapes)
    

    step, bias, iters = 0.6, 0.12, 4500

    rospy.Subscriber('/odom', Odometry, odom_init)
    while start is None and not rospy.is_shutdown():
        rospy.sleep(0.1)

    V, E     = grow_tree(start, goal, grid, step, iters, bias)
    route    = build_route(E, goal)
    publish_path(route)
    rospy.spin()
