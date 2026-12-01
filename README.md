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
  python3-pil python3-yaml ros-humble-rviz2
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

