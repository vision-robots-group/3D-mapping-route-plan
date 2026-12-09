# UVG rover 2D and 3D Mapping &amp; Route Planning

## 2D LiDAR mapping - `mapping_2d_pkg`


### Terminal 1: Install, build, and launch the mapper

```bash
cd ~/3D-mapping-route-plan
sudo apt update
sudo apt install python3-colcon-common-extensions python3-yaml ros-humble-ament-cmake \
  ros-humble-slam-toolbox ros-humble-nav2-map-server ros-humble-rosbag2-storage-mcap
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select mapping_2d_pkg
source install/setup.bash
export ROS_LOCALHOST_ONLY=1
ros2 launch mapping_2d_pkg mapping.launch.py
```

### Terminal 2: Replay the LiDAR and transforms

```bash
cd ~/3D-mapping-route-plan
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1
ros2 run mapping_2d_pkg mapping_bag.py replay
```


### Terminal 3: Save the map and its visualization

After playback finishes, give SLAM Toolbox a few seconds to publish the final grid then run the save command 

```bash
cd ~/3D-mapping-route-plan
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1
ros2 run mapping_2d_pkg mapping_bag.py save
```


## Navigating the saved map - `navigation_2d_pkg`

RViz sends the goals and Nav2 drives the rover. The recorder saves a PNG overlay of Nav2's global plans and the AMCL-estimated trajectory, plus a CSV of the map-frame coordinates and timestamps.


### Terminal 1: Starting Nav2 in the rover container


```bash
cd ~/3D-mapping-route-plan
EXP=$(python3 -c 'import yaml; print(yaml.safe_load(open("config.yaml"))["experiments"]["exp_name"])')
ssh -p 23 "root@$ROVER_IP" 'mkdir -p /home/ws/ugv_ws/session1_navigation/maps/2D'
scp -P 23 config.yaml \
  src/2d_navigation_pkg/launch/navigation.launch.py \
  src/2d_navigation_pkg/params/nav2_params.yaml \
  "root@$ROVER_IP:/home/ws/ugv_ws/session1_navigation/"
scp -P 23 -r "maps/2D/$EXP" \
  "root@$ROVER_IP:/home/ws/ugv_ws/session1_navigation/maps/2D/"
ssh -p 23 "root@$ROVER_IP"
```

In the rover container
```bash
source /opt/ros/humble/setup.bash
source /home/ws/ugv_ws/install/setup.bash
read -rp 'Rover ROS domain: ' ROS_DOMAIN_ID
export ROS_DOMAIN_ID ROS_LOCALHOST_ONLY=0 UGV_MODEL=ugv_rover LDLIDAR_MODEL=ld19
cd /home/ws/ugv_ws/session1_navigation
ros2 launch "$PWD/navigation.launch.py"
```

### Terminal 2: Build and run the path recorder on the laptop

```bash
cd ~/3D-mapping-route-plan
sudo apt update
sudo apt install python3-colcon-common-extensions ros-humble-ament-cmake \
  python3-pil python3-yaml ros-humble-rviz2 ros-humble-nav2-msgs ros-humble-tf2-ros-py
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select navigation_2d_pkg
source install/setup.bash
read -rp 'Rover ROS domain: ' ROS_DOMAIN_ID
export ROS_DOMAIN_ID ROS_LOCALHOST_ONLY=0
timeout 15s ros2 topic echo /map --once --field info --qos-durability transient_local
ros2 run navigation_2d_pkg record_path.py
```


### Terminal 3: Sending navigation goals with RViz on the laptop

```bash
source /opt/ros/humble/setup.bash
read -rp 'Rover ROS domain: ' ROS_DOMAIN_ID
export ROS_DOMAIN_ID ROS_LOCALHOST_ONLY=0
rviz2
```

### Plan and follow a smoothed Dijkstra route on the rover

The planner reads the saved `maze.png` and its metadata from `route_planning.map` in `config.yaml`. It marks every cell outside `route_planning.maze_bounds` as occupied in a derived map and plans inside that boundary. The original rosbag map stays available. Edit `route_planning.start` and `route_planning.goal` as `[x, y]` in map-frame metres. The start is `[0.645, -0.125]`, one 5 cm cell below the red marker to meet the configured clearance. The goal remains `[1.0, 3.8]`. Place the rover at the planned start shown in RViz.

**Laptop terminal 1 — Plan offline**

```bash
cd ~/3D-mapping-route-plan
sudo apt update
sudo apt install python3-colcon-common-extensions ros-humble-ament-cmake \
  python3-numpy python3-scipy python3-pil python3-yaml \
  ros-humble-nav2-msgs ros-humble-tf2-ros-py ros-humble-rviz2
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select route_planning_pkg navigation_2d_pkg
source install/setup.bash
ros2 run route_planning_pkg plan_route.py
```

This saves `planned_route.yaml`, `maze_bounded.yaml`, and `maze_bounded.png` beside the original map. Nav2 uses the bounded map in both the planner and local collision costmaps. Run the planning command again after changing the map or any route-planning setting. Keep this terminal for preview and execution.

**Laptop terminal 2 — Start the course container**

Connect the laptop and rover to the same network and stop any rosbag playback on the rover's ROS domain. Log into the Jetson.

```bash
read -rp 'Rover IP: ' ROVER_IP
ssh "jetson@$ROVER_IP"
```

On the Jetson, run the following and leave the container running.

```bash
source ~/ugv_ws/ros2_humble.sh
```

**Laptop terminal 3 — Copy the map and start Nav2**

```bash
cd ~/3D-mapping-route-plan
read -rp 'Rover IP: ' ROVER_IP
REMOTE=/home/ws/ugv_ws/session1_navigation
MAP_DIR=maps/2D/maze_path_comparison
ssh -p 23 "root@$ROVER_IP" "mkdir -p '$REMOTE/$MAP_DIR'"
scp -P 23 config.yaml src/2d_navigation_pkg/launch/navigation.launch.py \
  src/2d_navigation_pkg/params/{nav2_params.yaml,fastdds_udp.xml} \
  src/2d_navigation_pkg/scripts/follow_path.py "root@$ROVER_IP:$REMOTE/"
scp -P 23 "$MAP_DIR"/{maze.yaml,maze.png,maze_bounded.yaml,maze_bounded.png,planned_route.yaml} \
  "root@$ROVER_IP:$REMOTE/$MAP_DIR/"
ssh -p 23 "root@$ROVER_IP"
```

Inside the rover container, enter the ROS domain ID from the rover's label.

```bash
source /opt/ros/humble/setup.bash
source /home/ws/ugv_ws/install/setup.bash
read -rp 'Rover ROS domain: ' ROS_DOMAIN_ID
export ROS_DOMAIN_ID ROS_LOCALHOST_ONLY=0 UGV_MODEL=ugv_rover LDLIDAR_MODEL=ld19
cd /home/ws/ugv_ws/session1_navigation
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/fastdds_udp.xml"
ros2 daemon stop
ros2 launch "$PWD/navigation.launch.py" planning_thresholds:=true
```

The Fast DDS profile uses UDP so Fast DDS does not try to open the shared-memory port. Apply the profile before launching ROS processes on both hosts. Recopy the generated map and restart Nav2 if the boundary or source map changes.

**Laptop terminal 1 — Preview the planned route**

Enter the same ROS domain ID and check that `/follow_path` has an action server.

```bash
read -rp 'Rover ROS domain: ' ROS_DOMAIN_ID
export ROS_DOMAIN_ID ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/src/2d_navigation_pkg/params/fastdds_udp.xml"
ros2 daemon stop
ros2 action info /follow_path
ros2 run navigation_2d_pkg follow_path.py
```

**Laptop terminal 4 — Localize in RViz**

```bash
cd ~/3D-mapping-route-plan
source /opt/ros/humble/setup.bash
read -rp 'Rover ROS domain: ' ROS_DOMAIN_ID
export ROS_DOMAIN_ID ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/src/2d_navigation_pkg/params/fastdds_udp.xml"
rviz2
```

Set the fixed frame to `map`. Add **Map** on `/map` and **Path** on `/planned_route` with **Transient Local** durability. Add **LaserScan** on `/scan` with **Best Effort** reliability. Place the rover at the physical start, facing the first route segment. Set **2D Pose Estimate** at that pose and verify that the live scan lines up with the maze walls and the displayed route has room for the rover.

#### If the sender reports a discovery or TF error

Run these in a fresh shell in the rover container with the same ROS environment, domain and UDP profile as the Nav2 launch. Press Ctrl+C after each `tf2_echo` check reports a live transform.

```bash
ros2 action info /follow_path
ros2 lifecycle get /amcl
ros2 topic hz /scan
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_ros tf2_echo map base_footprint
```

If rover-side discovery works and the laptop cannot see the action or scan, check the laptop's domain and WSL networking. If `odom → base_footprint` is missing on the rover, check rover bringup and odometry. If `map → odom` is missing, verify AMCL is active and receiving live scans, then send **2D Pose Estimate** again. If the TF exists but the sender reports an out-of-range timestamp, compare `date -u +%s` on both hosts. A sender running on the rover uses the same system clock as Nav2.

Once the rover is localized and the route has been checked, you can execute from that same container shell if the laptop DDS link or clock is unreliable. The transfer above supplies the Python sender, its config, and the saved route. For start or goal changes, recopy the config and route before using this command again.

```bash
cd /home/ws/ugv_ws/session1_navigation
python3 follow_path.py --execute
```

**Laptop terminal 1 — Execute**

Stop the preview with Ctrl+C and run the execution command with the rover's stop control ready.

```bash
ros2 run navigation_2d_pkg follow_path.py --execute
```

The sender checks the map and planning settings against the saved route, then checks that AMCL places the rover within 8 cm of the start. Nav2's `/follow_path` action tracks the supplied path. Ctrl+C requests cancellation. In RViz, **2D Goal Pose** starts a separate navigation task that computes its own path.

To record the drive, open another laptop terminal in the repo, source ROS and the workspace, and set the same ROS domain. Start the recorder before execution and press Ctrl+C after the run. It writes `maze_path.png` and `maze_path.csv` in the experiment directory.

```bash
ros2 run navigation_2d_pkg record_path.py --ros-args -r /plan:=/planned_route
```

## Route planning and Nav2 comparison


- **Plain Dijkstra** searches the free cells with equal-cost four-neighbour moves.
- **Clearance Dijkstra** excludes cell centres within `robot_width_m / 2 + clearance_m` of blocked cell squares or the map boundary, then uses the same search.
- **Soft-cost clearance Dijkstra** uses that mask and charges `step_length × (1 + soft_cost_weight × cell_cost / 252)`, with the raw Nav2 destination cell cost capped at `252`.
- **Smoothed soft-cost Dijkstra** collapses groups of grid steps into direct segments when the shortcut stays within the clearance mask. It then rounds the remaining bends with quadratic Bézier curves. `smoothing_trim_m` limits both shortcut deviation and corner trim. A curve that crosses an excluded cell is retried with a smaller trim.
- **NavFn Dijkstra** plans on Nav2's Static and Inflation layers using the same circular rover radius `robot_width_m / 2`.


### Terminal 1: Install, build, and start the servers

```bash
cd ~/3D-mapping-route-plan
sudo apt update
sudo apt install python3-colcon-common-extensions python3-matplotlib python3-numpy python3-scipy python3-yaml \
  ros-humble-ament-cmake ros-humble-nav2-map-server ros-humble-nav2-costmap-2d \
  ros-humble-nav2-planner ros-humble-nav2-navfn-planner ros-humble-nav2-msgs \
  ros-humble-tf2-ros
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select route_planning_pkg
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=78
ros2 launch route_planning_pkg route_planning.launch.py
```

### Terminal 2: Activate the servers and run the comparison

```bash
cd ~/3D-mapping-route-plan
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=78
ros2 lifecycle set /map_server configure
ros2 lifecycle set /map_server activate
ros2 lifecycle set /planner_server configure
ros2 lifecycle set /planner_server activate
ros2 run route_planning_pkg nav_planning_routes.py
```

