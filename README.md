# UVG rover 2D and 3D Mapping &amp; Route Planning


## 2D LiDAR mapping - `mapping_2d_pkg`

Lidar data + SLAM Toolbox

### Terminal 1: Install, build, and launch the mapper

```bash
cd ~/3D-mapping-route-plan
sudo apt update
sudo apt install python3-colcon-common-extensions ros-humble-ament-cmake \
  ros-humble-slam-toolbox ros-humble-nav2-map-server ros-humble-rosbag2-storage-mcap
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select mapping_2d_pkg
source install/setup.bash
export ROS_LOCALHOST_ONLY=1
ros2 launch mapping_2d_pkg mapping.launch.py
```

### Terminal 2: Replay the LiDAR and transforms

```bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1
BAG='rosbag_path.mcap'
ros2 bag play -s mcap "$BAG" --clock --rate 0.5 --read-ahead-queue-size 200 \
  --topics /scan /tf /tf_static
```


### Terminal 3: Save the map and its visualization

After playback finishes, give SLAM Toolbox a few seconds to publish the final grid then run the save command 

```bash
cd ~/3D-mapping-route-plan
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1
mkdir -p maps/2D
ros2 run nav2_map_server map_saver_cli -t /map -f maps/2D/maze --fmt png
ls -lh maps/2D/maze.yaml maps/2D/maze.png
```

Output: `maps/2D/maze.png` is the map. `maps/2D/maze.yaml` stores the resolution, origin, thresholds, and the relative path to `maze.png`

## Navigating the saved map - `navigation_2d_pkg`

RViz sends the goals and Nav2 drives the rover. The recorder saves a PNG overlay of Nav2's global plans and the AMCL-estimated trajectory, plus a CSV of the map-frame coordinates and timestamps.


### Terminal 1: Starting Nav2 in the rover container


```bash
ssh -p 23 "root@$ROVER_IP" 'mkdir -p /home/ws/ugv_ws/session1_navigation'
scp -P 23 maps/2D/maze.yaml maps/2D/maze.png \
  src/2d_navigation_pkg/launch/navigation.launch.py \
  "root@$ROVER_IP:/home/ws/ugv_ws/session1_navigation/"
ssh -p 23 "root@$ROVER_IP"
```

In the rover container, run the launch using the installed packages.

```bash
source /opt/ros/humble/setup.bash
source /home/ws/ugv_ws/install/setup.bash
read -rp 'Rover ROS domain: ' ROS_DOMAIN_ID
export ROS_DOMAIN_ID ROS_LOCALHOST_ONLY=0 UGV_MODEL=ugv_rover LDLIDAR_MODEL=ld19
cd /home/ws/ugv_ws/session1_navigation
ros2 launch "$PWD/navigation.launch.py" map:="$PWD/maze.yaml"
```

### Terminal 2: Build and run the path recorder on the laptop

```bash
cd ~/3D-mapping-route-plan
sudo apt update
sudo apt install python3-colcon-common-extensions ros-humble-ament-cmake \
  python3-pil ros-humble-rviz2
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

1. Set **Fixed Frame** to `map`. Add a **Map** display on `/map` with **Transient Local** durability, a **LaserScan** display on `/scan` with **Best Effort** reliability, and a **Path** display on `/plan`.
2. Use **2D Pose Estimate** to mark the rover's actual position and heading. Wait for the live scan to line up with the walls.
3. Use **2D Goal Pose** in free space to send a nearby goal. After the rover reaches it, send the next goal farther through the maze. Nav2 handles planning and driving for each goal.
4. After the run, press **Ctrl+C** in Terminal 2 to save `maps/2D/maze_path.png` and `maps/2D/maze_path.csv`. Open the PNG to compare the blue Nav2 plans with the orange AMCL estimate. The map pair remains the input for subsequent runs. Then stop Nav2 in Terminal 1.

