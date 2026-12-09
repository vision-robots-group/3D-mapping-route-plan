# Quick run: follow the planned route on the rover

Assumes everything is installed and built, the map is saved, and `config.yaml`, `navigation.launch.py`, `nav2_params.yaml` and the map are already on the rover. See README.md for setup.

Every laptop terminal starts with:

```bash
cd ~/3D-mapping-route-plan
source /opt/ros/humble/setup.bash
source install/setup.bash
read -rp 'Rover ROS domain: ' ROS_DOMAIN_ID
export ROS_DOMAIN_ID ROS_LOCALHOST_ONLY=0
```

## 1. Start the rover container (Jetson)

```bash
ssh jetson@10.0.80.18
source ~/ugv_ws/ros2_humble.sh
```

Leave it running.

## 2. Start Nav2 (rover container)

```bash
ssh -p 23 root@10.0.80.18
source /opt/ros/humble/setup.bash
source /home/ws/ugv_ws/install/setup.bash
read -rp 'Rover ROS domain: ' ROS_DOMAIN_ID
export ROS_DOMAIN_ID ROS_LOCALHOST_ONLY=0 UGV_MODEL=ugv_rover LDLIDAR_MODEL=ld19
cd /home/ws/ugv_ws/session1_navigation
ros2 launch "$PWD/navigation.launch.py" planning_thresholds:=true
```

## 3. RViz: set the initial pose (laptop)

```bash
rviz2
```

Fixed frame `map`. Add **Map** on `/map`, **Path** on `/planned_route` (Transient Local), **LaserScan** on `/scan` (Best Effort). Put the rover at the start, facing the first segment, and click **2D Pose Estimate** there. Check that the scan lines up with the walls.

Nav2 no longer sets a start pose itself: this step is required.

## 4. Record the drive (laptop, optional)

```bash
ros2 run navigation_2d_pkg record_path.py --ros-args -r /plan:=/planned_route
```

Ctrl+C after the run. Writes `maze_path.png` and `maze_path.csv` in the experiment folder.

## 5. Follow the route (laptop)

```bash
ros2 run navigation_2d_pkg follow_path.py            # preview only, Ctrl+C to stop
ros2 run navigation_2d_pkg follow_path.py --execute  # drive; keep the stop control ready
```

`--execute` fails if AMCL places the rover more than 8 cm from the route start.

## Only when something changed

- Changed start/goal or planning settings in `config.yaml`: `ros2 run route_planning_pkg plan_route.py`, then copy `config.yaml` to the rover and restart step 2.
- Changed `nav2_params.yaml`, `navigation.launch.py` or the map: copy them to the rover and restart step 2:

```bash
scp -P 23 config.yaml src/2d_navigation_pkg/launch/navigation.launch.py \
  src/2d_navigation_pkg/params/nav2_params.yaml root@10.0.80.18:/home/ws/ugv_ws/session1_navigation/
```
