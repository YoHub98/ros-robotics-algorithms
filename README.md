# Robotics Algorithms with ROS Noetic & TurtleBot3

My coursework for **CSE 468/568 – Robotics Algorithms**, University at Buffalo (Spring 2025).
Author: **Yogeshwar Gopal**.

Thirteen ROS 1 (Noetic) packages and two stand-alone Python assignments: ROS basics, LiDAR
processing, reactive control, Bug2 navigation, a two-robot pursuit game, RANSAC line fitting,
RRT planning, Bayes filtering, a hand-written car URDF, pure pursuit, ICP point-cloud
registration and cost mapping. Most of it runs on a simulated TurtleBot3 Burger in Gazebo 11.

> **About this repository.** The `main` branch holds the code exactly as it was in my course
> workspace (`~/catkin_ws/src` on the course VM). Nothing was edited, only course-provided media
> and assignment write-ups were left out. A review found a few bugs. Fixes for them are kept
> separately on the [`fixes`](../../tree/fixes) branch so the original submissions stay intact.
> The videos below were recorded in Gazebo by running the `main`-branch code unchanged.

## Demos (recorded in Gazebo/RViz, Nov 2026)

| | Package | What you see | Result of running the code as submitted |
|---|---|---|---|
| [![](media/wall_follow.jpg)](media/wall_follow.mp4) | `turtlebot_navigation` – wall follower | TurtleBot3 in the Stage 2 arena | ✅ follows the outer wall all the way around |
| [![](media/ransac.jpg)](media/ransac.mp4) | `ransac` | red line markers fitted to the live LiDAR scan | ✅ recovers the 4 walls and the pillar faces |
| [![](media/rrt_plan.jpg)](media/rrt_plan.mp4) | `rrt` | RRT tree and path from (−0.7, 0) to (2, 0) in the Stage 4 map | ✅ finds a collision-free path · ⚠️ the follower then turns in place and does not drive it (see below) |
| [![](media/pursuer_evader.jpg)](media/pursuer_evader.mp4) | `pursuer_evader` | two TurtleBot3s in RViz: pursuer (red) vs evader (green) | ✅ pursuer closes the ~20 m gap and ends up right next to the evader |
| [![](media/car_urdf.jpg)](media/car_urdf.mp4) | `car_urdf` | hand-written 4-wheel car URDF driven by `diff_drive_controller` | ✅ spawns, drives under `/cmd_vel` |
| [![](media/turtlesim.jpg)](media/turtlesim.mp4) | `ros_basics_2` | custom `control_msg` republished as `Twist` | ✅ turtle drives the commanded circle |
| [![](media/bug2_goal_2_0.jpg)](media/bug2_goal_2_0.mp4) | `turtlebot_navigation` – Bug2, goal (2, 0) | Stage 4 maze | ⚠️ leaves the m-line correctly, but ends up circling a wall segment |
| [![](media/bug2_goal_1p5.jpg)](media/bug2_goal_1p5.mp4) | Bug2, goal (1.5, 1.5) | Stage 4 maze | ⚠️ gets within ~0.8 m of the goal while wall-following, does not finish in ~95 s of sim time |

Clips are sped up 3–4× (the VM ran Gazebo at roughly 0.3–0.5× real time). They were captured from
the VM display, so Gazebo is shown from its default top-down camera.

## Packages

| Folder | Topic | Simulator / data |
|---|---|---|
| `ros_basics_1` | publisher, subscriber, republisher (`/count` → `/squared_count`) | – |
| `ros_basics_2` | custom message → `geometry_msgs/Twist` for turtlesim | turtlesim |
| `laser_processing` | crop a `LaserScan` by angle and range → `/cropped_scan` | Gazebo Stage 2 |
| `goal_seek` | see note below | Gazebo empty world |
| `turtlebot_navigation` | wall follower (Stage 2) and Bug2 (Stage 4) | Gazebo |
| `pursuer_evader` | multi-robot launch; evader goes to an RViz-clicked point, pursuer chases with a lead term | Gazebo + RViz |
| `ransac` | split the scan into chunks, fit lines with RANSAC, publish `LINE_LIST` markers | Gazebo + RViz |
| `rrt` | RRT on a dilated occupancy grid of Stage 4, then waypoint following | Gazebo |
| `graph_planning` | 8-connected grid graph, BFS/DFS forward search | stand-alone Python |
| `bayesian_estimation` | 2D grid Bayes filter (action and observation updates) | ROS + matplotlib |
| `car_urdf` | car built from scratch in URDF (box chassis, 4 wheels, STL seat) | Gazebo |
| `car_purepursuit` | pure-pursuit steering with `AckermannDrive` for the F1TENTH-style car | course Unity simulator |
| `pointcloud_registration` | FPFH + RANSAC global registration refined with point-to-plane ICP (Open3D) | Stanford bunny |
| `feature_matching` | ORB features + RANSAC homography to align Prokudin-Gorskii color channels | images |
| `cost_mapping` | slope-based cost map from a FAST-LIO2 point cloud → `OccupancyGrid` | point cloud |

## Running

Ubuntu 20.04, ROS Noetic, Gazebo 11 and the TurtleBot3 simulation packages:

```bash
mkdir -p ~/catkin_ws/src && cd ~/catkin_ws/src
git clone https://github.com/YoHub98/ros-robotics-algorithms.git
cd .. && catkin build && source devel/setup.bash
export TURTLEBOT3_MODEL=burger

roslaunch turtlebot_navigation wall_follow.launch
roslaunch turtlebot_navigation bug2.launch          # goal in turtlebot_navigation/config/params.yaml
roslaunch ransac ransac.launch
roslaunch rrt rrt.launch                            # close the plot window to start driving
roslaunch pursuer_evader multi_bot.launch           # then pursuer.launch and evader.launch,
                                                    # and click a goal with RViz "Publish Point"
roslaunch car_urdf diffdrive.launch
roslaunch ros_basics_2 ros_basics_2.launch
```

`car_purepursuit` needs the course's `audubon_unity` package and simulator, which are not included.
The 3D-vision assignments need `open3d` and the course data sets (not included because of size).

## Known issues found while recording (fixed on the `fixes` branch)

- **`goal_seek`**: in the course workspace, `goal_seek_part1.py` had been overwritten by the RRT
  path follower and `goal_seek_part2.py` by an early Bug2 draft, so neither launch file performs
  goal seeking. The original part-1 controller survived in a backup and is restored on `fixes`,
  together with a PID part 2.
- **Bug2**: the m-line test compares slopes measured from the origin (it assumes the robot starts
  at (0, 0) and divides by zero for goals on x = 0), and `if not start_x` treats a hit point at
  x = 0 as "no hit point". The LiDAR sector named `right` (indices 60–100) is actually the left side.
- **RRT follower**: the first waypoint is the start pose itself with a 2 cm tolerance, so the robot
  turns in place chasing odometry noise. It also blocks on `plt.show()` until the plot window is closed.
- **RANSAC**: markers are published in `map`, but the points are in the LiDAR frame and the TurtleBot3
  simulation has no `map` frame, so RViz shows nothing unless a `map → odom` transform is provided
  (the demo above used `rosrun tf static_transform_publisher 0 0 0 0 0 0 map odom 100`).
- **Bayes filter**: probability that would move off the grid is dropped and the belief is rounded to
  three decimals each step, instead of piling up on the edge cell as the assignment specifies.
- **Laser processing**: the parameter file is read from a hard-coded `~/catkin_ws/...` path.

Assignment specifications, starter code templates and the simulator setup belong to the CSE 468/568
course staff; the implementations are mine.
