# Survey Obstacle Planner — ROS 2 Package (`survey_obstacle_planner_ros`)

Standard ROS 2 `ament_python` wrapper package around [`survey-obstacle-planner`](https://pypi.org/project/survey-obstacle-planner/) for PX4 / ArduPilot / MAVROS / Nav2 workflows.

Plans with the **[Ökmen Algorithm](https://github.com/flavves/survey-obstacle-web/blob/main/ALGORITHM.md)** by Batuhan Ökmen.

- **Zero algorithm duplication** — delegates all CSG obstacle avoidance, Visibility Graph + Dijkstra routing, 2-Opt reordering, and automatic optimal angle search directly to `survey-obstacle-planner`.
- **REP-103 ENU `nav_msgs/Path`** — converts WGS84 survey waypoints to local East-North-Up poses with heading quaternions.
- **Optional `mavros_msgs/WaypointList`** — automatically publishes MAVROS mission items (`NAV_WAYPOINT`, `DO_SET_CAM_TRIGG_DIST`, `NAV_RETURN_TO_LAUNCH`) when `mavros_msgs` is installed.

## Install & Build (ROS 2 Humble / Iron / Jazzy)

```bash
pip install survey-obstacle-planner

mkdir -p ~/ros2_ws/src
ln -s /path/to/survey-obstacle-web/ros2/survey_obstacle_planner_ros ~/ros2_ws/src/
cd ~/ros2_ws
colcon build --packages-select survey_obstacle_planner_ros
source install/setup.bash
```

## Launch

```bash
ros2 launch survey_obstacle_planner_ros planner.launch.py auto_optimize:=true frame_id:=map
```

## Topics

| Topic | Type | Direction | Description |
| --- | --- | --- | --- |
| `~/mission_request` | `std_msgs/msg/String` | Sub | JSON mission input (`survey_polygon`, `obstacles`, `options`, or raw `content` in `.plan`/`.kml`/`.geojson`) |
| `~/path` | `nav_msgs/msg/Path` | Pub | Collision-free flight path in local ENU (`frame_id`) |
| `~/mission_response` | `std_msgs/msg/String` | Pub | JSON response with stats, optimal angle, ENU poses, MAVROS items, and optional exported text |
| `~/mavros_waypoints` | `mavros_msgs/msg/WaypointList` | Pub | Optional MAVROS mission list (published when `mavros_msgs` is available) |

## Quick Test Publish

```bash
ros2 topic pub --once /survey_obstacle_planner/mission_request std_msgs/msg/String \
  '{data: "{\"survey_polygon\": [[37.9512, 32.5648], [37.9514, 32.5675], [37.9498, 32.5677], [37.9496, 32.5650]], \"obstacles\": [{\"type\": \"circle\", \"center\": [37.9505, 32.5663], \"radius\": 18.0}], \"options\": {\"spacing\": 18.0, \"clearance\": 2.0, \"auto_optimize\": true}}"}'
```
