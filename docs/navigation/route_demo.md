# Route Server demo (simulation, simulated Quest)

The default scene is now the top floor of the 2 December Quest 3S capture
(`scene:=quest3s_top`, see [Top floor of the 2 December capture](#top-floor-of-the-2-december-capture-default)).
The ground floor of the 1 December scan is `scene:=quest3s`; the procedural house with the
ramp and the car is `scene:=house_1` (the sections after the Quest 3S ones describe it).
To walk a route by hand with the Quest instead, see [live_route.md](live_route.md).

Package: `src/aplc_navigation`. Answers two questions about predefined-route navigation:

1. **Does the robot detect obstacles in real time?** Obstacles come only from a depth
   camera at headset height, feeding Nav2's costmaps live; nothing about them is in any map.
2. **Is route following rigid vertex-to-vertex driving?** No. The Route Server turns the
   graph into a path, and the MPPI controller follows it loosely: it leaves the path to
   pass an obstacle beside the lane, and when a lane is blocked the Route Server picks
   another lane.

The Meta Quest is not needed: `fake_quest` publishes what `aplc_scene_ros`'s
`quest_bridge` would, from Gazebo's ground truth plus a Quest-like error model.

## Top floor of the 2 December capture (default)

`maps/captures/quest-20261202T231147Z-y02edufi`, floor-03 (z = 0.27 m, this capture's
origin floor): the couch room (`room_a`, 81 m²) and the room with 16 tables in rows
(`room_b`, 75 m²), joined by one doorway (`door_ab`, 0.80 m wide). The graph has a node
per room, the doorway, aisle nodes along the centre lines of the free space between the
tables that the APLC fits through (0.30 m clearance: narrowest aisle 0.62 m; two gaps of
0.45 and 0.49 m are too narrow and left out) and `podium` at (22.12, −1.73), in front of
the screen on the NE wall next to the big table.

```bash
ros2 launch aplc_navigation route_demo.launch.py          # robot in the couch room
ros2 run aplc_navigation route_demo --goal podium
```

Regenerate (world, map, both graphs; `LIVE_CLEARANCE` makes the live view's graph):

```bash
LIVE_CLEARANCE=0.18 src/aplc_navigation/scripts/gen_scan_scene.sh \
  maps/captures/quest-20261202T231147Z-y02edufi/quest.scene.json floor-03 quest3s_20261202_top \
  --node podium,22.12,-1.75
```

Not driven in Gazebo yet (the live route view was tested instead, see live_route.md). The
doorway neck is tight for the APLC: walking it with the live view, its controller stopped
for "collision ahead" there.

## Ground floor of the 1 December scan (`scene:=quest3s`)

The ground floor ("floor-01", z = 0) of Van's Quest 3S capture
`maps/quest3s_20261201T005435.scene.json`: four rooms of 73 to 93 m² joined by three
doorways, in the capture's own coordinates (map frame = Gazebo world frame). The building
is turned about 20° against the axes, so its walls are diagonal in the map.

![Floor 1: free space, Gazebo walls, route graph and the tracks of the test drives](results/quest3s_floor1_routes.png)

### Run it

```bash
cd ~/APLC-sensing-and-nav
colcon build --symlink-install && source install/setup.bash
export DISPLAY=:0 XAUTHORITY=$(ls /run/user/$(id -u)/.mutter-Xwaylandauth.* | head -1)

G=$(ros2 pkg prefix aplc_navigation)/share/aplc_navigation/graphs/quest3s_floor1_route.geojson
ros2 launch aplc_navigation route_demo.launch.py scene:=quest3s   # Gazebo + RViz; robot in room_b
ros2 run aplc_navigation route_demo --graph $G --goal room_a      # second terminal: through door_ab
ros2 run aplc_navigation route_demo --graph $G --goal room_c     # through door_bc
ros2 run aplc_navigation route_demo --graph $G --goal room_d     # through door_ab and the narrow door_ad
ros2 run aplc_navigation obstacles box --x 3.75 --y -7.0  # box 0.6 m beside the room_b -> door_ab edge
```

`DISPLAY` is needed even with `gui:=false`: the depth camera renders with Ogre, and without
a display Gazebo aborts while loading the render engine.

Nodes: `room_a` .. `room_d` (largest room first) and `door_ab`, `door_ad`, `door_bc` (the
doorway between two rooms). Without `--yaw`, `route_demo` ends facing along the last graph
edge into the goal.

### What the scene is made of

| File | Made by | Contents |
| --- | --- | --- |
| `build/nav2-maps/quest3s_20261201T005435/` (not committed) | `aplc-scene occupancy` with `maps/quest3s_20261201T005435.nav2.json` (Van) | one Nav2 map per floor + `manifest.json` (rooms, doorway points) |
| `src/aplc_navigation/maps/quest3s_floor1.{yaml,pgm}` | copy of `floor-01` | static map for `map_server` (0.05 m cells) |
| `src/aplc_gazebo/worlds/quest3s_floor1.sdf` | `aplc-scene occupancy-world` | static wall boxes, 2.5 m high, on a floor plane at the floor's elevation |
| `src/aplc_navigation/graphs/quest3s_floor1_route.geojson` | `scripts/gen_scene_route_graph.py` | Route Server graph |

All four are generated; regenerate them together (needs numpy, scipy and shapely:
`sudo apt install python3-shapely`):

```bash
src/aplc_navigation/scripts/gen_scan_scene.sh      # defaults: this scan, floor-01, quest3s_floor1
colcon build --symlink-install
```

- **World**: the mesh export (`aplc-scene gazebo`) reproduces the scanned surfaces, but the
  Quest's wall planes have no holes at doorways, so the robot could not leave its room.
  `occupancy-world` works from the occupancy map instead, where the floorplan step has
  already opened the passages. Occupied cells become walls, and so do unknown cells next to
  free space, so the robot cannot drive off the scanned area. Wall cells are merged into
  rectangles (8738 cells into 1573 boxes; the diagonal walls make staircases).
- **Static map**: with `map:=` set (the scan scenes' default), the launch starts `map_server`
  under its own lifecycle manager and puts a `static_layer` under the global costmap's voxel
  and inflation layers (a copy of `nav2_route_demo.yaml` is written at launch; the global
  costmap takes the map's size, and unknown cells stay unknown). The local costmap is
  unchanged: obstacles still come only from the headset camera.
- **Route graph**: one node per room where the room is most open (the free cell inside the
  room's floor polygon farthest from anything non-free), one node per doorway at the
  passage point the floorplan step found, edges room ↔ doorway in both directions. Every
  edge is checked cell by cell for 0.30 m clearance (robot half width 0.27 m); an edge that
  fails is replaced by a clear grid path with corner nodes (none were needed here). A
  doorway with less clearance is reported as too narrow and left out. Doorway clearances:
  `door_ab` 0.88 m, `door_bc` 1.59 m, `door_ad` **0.39 m** (a 0.78 m passage for a 0.54 m
  robot).

### Results (headless, seed 1, 2 December 2026)

| Scenario | Start | Result | Time (sim) | Reroutes | Largest distance from route | Localization error mean / max | Final error |
| --- | --- | --- | --- | --- | --- | --- | --- |
| room_b → room_a (door_ab) | spawn | reached | 48.7 s¹ | 0 | 0.11 m | 1.5 cm median / 4.2 m¹ | 0.25 m |
| room_a → room_d (door_ad, 0.78 m wide) | room_a | reached | 39.8 s | 0 | 0.24 m | 2.2 cm / 5.0 cm | 0.25 m |
| room_b → room_c (door_bc) | spawn | reached | 48.3 s | 0 | 0.09 m | 1.8 cm / 4.5 cm | 0.24 m |
| room_b → room_a, 0.4 m box 0.6 m beside the edge | spawn | reached, passed the box with 0.21 m to spare | 23.5 s | 0 | 0.14 m | 1.3 cm / 3.0 cm | 0.26 m |
| room_c → room_a, 0.4 m box 0.35 m beside the edge | room_c | **failed**: stopped 0.76 m before the box | 90 s | 0 | 0.17 m | 1.6 cm / 4.1 cm | 7.2 m |

¹ The wheel controllers came up about 60 s late in that launch (a stale spawner lock left by
an earlier, crashed run), so the first attempt timed out at the start and the localization
error jumped once while the controllers started; excluding that, the drive matches the
others.

What this shows:

- All three doorways are passable, including `door_ad` with 12 cm on each side of the robot.
  The robot follows the graph closely (largest distance from the route 0.09 to 0.24 m) and
  arrives within the goal checker's 0.25 m.
- **A box the robot can pass beside is passed**; a box that overlaps the robot's swept
  width (0.35 m off the edge, so 0.12 m of overlap) stops it, as on house_1: MPPI will not
  commit to a side, and there is no other lane, because the scan has only one route into
  room_a. After the failure, the remembered box made the Route Server mark that edge as in
  collision ("no valid route", error 405) until the global costmap was cleared.
- **Restarting in the middle of an edge fails**: after clearing the costmap, the Route Server
  dropped the start node (the robot was 2 m past room_b, more than
  `min_prune_dist_from_start`), so the path began at door_ab, 3.4 m ahead, outside MPPI's
  5 m local window, and the controller rejected it ("invalid path", error 103). Starting
  from a node works.


### Limitations of the scan scene

- **One floor at a time.** The scan's second floor (`floor-02`, z = 8.1 m, one room) has a
  map but no world, graph or stairs, and the 8.1 m between the floors is not modelled.
  Nav2 maps and route graphs are 2D; another floor means another map, world and graph
  (`gen_scan_scene.sh <capture> <floor> <name>`).
- **Walls are 2.5 m boxes on the room outlines**: no ceilings, door leaves, windows or
  furniture except what the scan marked as blocking (tables, couch, storage). Unknown space
  beyond the scan is walled off, so the robot cannot reach anything the scan did not cover.
- **The building is large** (26 × 42 m). Gazebo runs at about 0.45 × real time on the VM
  with the camera on, so the routes take a few minutes of wall time.
- **Spawner lock**: if a previous run was killed, the controller spawner can wait about a
  minute for a stale lock before it loads the wheel controllers; Nav2 then waits (seen once).
- **One route into each room**: the scan's doorways form a tree (c - b - a - d), so a
  blocked doorway or edge cannot be rerouted, and a box overlapping the robot's path is
  not passed (see results). Edges along a wider room could be doubled to give MPPI a lane
  choice, as on house_1.
- **Goals from mid-edge** need the start node kept (or a path joined to the robot's pose)
  when the first node is more than 2.5 m ahead (see results).
- `fake_quest` keeps its default error model (4 mm noise, drift up to 10 cm); real numbers
  come from measuring the headset.

## Procedural house scene (`scene:=house_1`)

### Run it

```bash
cd ~/APLC-sensing-and-nav
colcon build --symlink-install && source install/setup.bash
export DISPLAY=:0 XAUTHORITY=$(ls /run/user/$(id -u)/.mutter-Xwaylandauth.* | head -1)

G=$(ros2 pkg prefix aplc_navigation)/share/aplc_navigation/graphs/house_route.geojson
ros2 launch aplc_navigation route_demo.launch.py scene:=house_1   # Gazebo + RViz; robot on the landing
ros2 run aplc_navigation route_demo --graph $G --goal trunk       # second terminal: drive the route
ros2 run aplc_navigation route_demo --graph $G --goal landing     # and back up the ramp
```

Obstacles (any time, from another terminal; positions in the map frame = Gazebo world):

```bash
ros2 run aplc_navigation obstacles box --y -2.3   # box beside lane A's centerline: drives around it
ros2 run aplc_navigation obstacles box            # box dead-center on lane A
ros2 run aplc_navigation obstacles block --lane a # wall across lane A: reroute through lane B
ros2 run aplc_navigation obstacles walker         # person pacing across the driveway (Ctrl+C ends)
ros2 run aplc_navigation obstacles clear
```

Faster checks: start on the apron with `x:=1.4 y:=-3.4 z:=0.05 yaw:=0`, and run headless
with `gui:=false rviz:=false`. Other launch arguments: `headset_height` (1.0 m),
`headset_pitch` (0.6 rad down), `quest_noise`, `quest_drift_max`, `quest_dropout_period`,
`camera_width/height/rate` (424 x 240 at 15 Hz), `seed`.

`route_demo` prints the route as graph node names, `REROUTE` when it changes, and a
summary scored against Gazebo's true pose (time, reroutes, largest distance from the route
path, localization error, final error). `--csv FILE` saves the true and estimated track.

In RViz (`rviz/route_demo.rviz`):

- **Route graph (named)**: `route_graph_viz` draws the graph from the same GeoJSON with node
  names, at floor height (landing 0.45 m, ramp sloped). Edges are grey; the edges of the
  current route are orange, so a reroute shows as the orange line jumping from lane A to
  lane B. The Route Server's own `/route_graph` (small dots with node ids, at z = 0) is in
  the list but off.
- **Route path** (cyan, `/plan`): the dense path the Route Server built from the route.
- **MPPI optimal** (yellow): the trajectory MPPI chose this cycle; **MPPI samples** (off) are
  the candidate rollouts.
- Local and global costmaps, the headset's point cloud (faint, colored by height), the
  Quest pose and the robot model.

## How it fits together

```
Gazebo ── /ground_truth/odom ──> fake_quest ── /quest/pose, TF map -> odom
   │                                  ^
   ├─ wheels, IMU ──> EKF ── /odometry/filtered, TF odom -> base_footprint
   └─ depth camera (headset mount) ──> /camera/camera/depth/color/points
                                           │
                               local + global costmaps (voxel layer)
                                           │
bt_navigator (behavior_trees/navigate_on_route.xml)
   1. ComputeRoute  -> route_server: graph path from robot to goal, skipping edges the
                       global costmap marks blocked (CostmapScorer)
   2. FollowPath    -> controller_server (MPPI) -> /diff_drive_controller/cmd_vel
   3. on failure: wait 3 s, go to 1 (the new route avoids the blocked lane)
```

- **Route graph** `graphs/house_route.geojson`, generated by `scripts/gen_route_graph.py`
  (edit the node list there, regenerate with `-o house_route.geojson`, never hand-edit):
  inside → landing → ramp top → ramp bottom → apron → lane A or lane B → trunk.
  Lane A is 0.26 m shorter, so it is the default.
- **fake_quest** error model: 4 mm and 0.23° white noise, a random-walk drift up to 10 cm
  and 2° that is mostly removed every 20 s (an anchor re-alignment, seen as a small jump),
  optional tracking loss. It publishes `/quest/pose`, `/quest/status` (same JSON key as
  `quest_bridge`), `map -> quest_world -> quest_headset`, and `map -> odom`, so the EKF's
  drift is corrected the same way AMCL or SLAM would correct it.
- **Headset camera**: the existing RealSense model moved to the headset mount (0.15 m
  forward, 1.0 m above the ground, tilted 0.6 rad down).
- **Rerouting** happens when the controller cannot make progress (0.3 m in 12 s) and the
  new route is computed once per attempt, not continuously, so an obstacle the robot can
  pass does not trigger a reroute. Nav2 also offers `ComputeAndTrackRoute` (continuous
  tracking with route operations); this demo does not use it.

## house_1 results (headless, seed 7, 17 to 18 November 2026)

| Scenario | Start | Result | Time (sim) | Reroutes | Largest distance from route |
| --- | --- | --- | --- | --- | --- |
| No obstacles, Quest tracking lost 1 s in every 8 s | landing | reached trunk | 59 s | 0 | 0.8 m (swing at the apron turn) |
| Box beside lane A (y −2.3) | landing | reached trunk | 37 s | 0 | 0.8 m (same turn) |
| Box beside lane A (y −2.3) | apron | reached trunk | 14 s | 0 | 0.34 m |
| Walker crossing lane A | apron | reached trunk, paused ~2 s | 19 s | 0 | 0.33 m |
| Wall across lane A | apron | reached trunk via lane B | 63 s | 1 | 0.7 m |
| Box dead-center on lane A | apron | reached trunk via lane B | 62 s | 1 | 0.7 m |

Localization error (Quest + EKF against ground truth): mean 1.5 to 2 cm, max under 8 cm;
11 cm with the tracking losses (the EKF carries the robot through each 1 s gap).
The largest distances from the route are at the apron, where MPPI swings wide through the
sharp turn from the ramp bottom toward the lane, not at the obstacles.
Final error at the trunk: 0.22 to 0.25 m (the goal checker's tolerance is 0.25 m).

## Known limitations (found on house_1; the controller ones apply to both scenes)

- **Box dead-center on the path**: MPPI stops in front of it instead of picking a side
  (left and right cost the same, and their average is straight ahead). The robot still
  arrives, through the behavior tree's reroute, but it takes a 12 s stall to get there.
  A box off-center by 0.3 m is passed without stopping.
- **Ramp and the 2D EKF**: the EKF has no pitch, so at the top and bottom of the ramp the
  flat ground ahead appears raised by up to 0.18 m at 2.2 m. The costmaps therefore ignore
  points below 0.30 m and beyond 2.2 m: obstacles lower than 30 cm are not seen. A 3D EKF
  or a pitch-corrected cloud would remove this limit.
- **Local costmap in the map frame**, not odom: the odom frame turns with the gyro bias, and
  remembered obstacles smeared into a wedge that closed the ramp. The Quest's map frame does
  not drift. The demo also uses a 0.1°/s gyro bias (calibrated) instead of
  `world.launch.py`'s 1°/s default.
- **Ramp clearance** is tight (1.2 m wide, robot 0.54 m), so MPPI checks a circle rather
  than the full footprint; a footprint check made it creep at 1 cm/s.
- **CPU**: tuned for the 4-core VM (MPPI at 10 Hz, 800 samples; camera 424 x 240 at 15 Hz;
  `/wheel_encoders` off). Nav2's lifecycle heartbeat is off (`bond_timeout:=0`) because the
  controller can stall more than 10 s under full load.
- Scripts installed with `RENAME` in CMake (`fake_quest`, `obstacles`, `route_demo`, and
  `aplc_gazebo`'s scripts) are **copied, not symlinked**, even with `--symlink-install`:
  rebuild after editing them.
