# Live route view: walk the robot's route with the Quest

Move the Quest headset (or a chair carrying it) through the scanned building and RViz shows
what the robot would do from there:
- the route the robot's Route Server plans to a goal;
- how far along it you are;
- the command the robot's controller would give at this moment.

You act as the motors: nothing drives.

It is an add-on to Van's live Quest view ([LiveQuest.md](../LiveQuest.md)). That view runs
unchanged, and this launch only listens to its topics:
- `/quest/pose` and `/quest/status`;
- `/scene/markers` and `/quest/occupancy/markers`.

Package: `src/aplc_navigation` (`launch/live_route.launch.py`, `scripts/live_route.py`,
`scripts/quest_base.py`).

## Prerequisites

- Van's live setup works: `ros2 launch aplc_scene_ros view.launch.py live:=true` shows the
  headset moving in the scanned rooms (status `live`), USB or Wi-Fi as in LiveQuest.md.
- The Quest localizes **the same saved scan** that the route graph was made from. Each
  session can have a different origin and heading. The planner registers the saved graph
  to the downloaded scene using shared window-frame and wall-art anchors. The
  default scene is the top floor of the 2 December capture
  `maps/captures/quest-20261202T231147Z-y02edufi`: the couch room and the room with the
  tables in rows. For another scan, see [New capture](#new-capture).
- Built and sourced:
  ```bash
  cd ~/APLC-sensing-and-nav
  colcon build --symlink-install && source install/setup.bash
  export DISPLAY=:0 XAUTHORITY=$(ls /run/user/$(id -u)/.mutter-Xwaylandauth.* | head -1)
  ```

## Run it

```bash
ros2 launch aplc_scene_ros view.launch.py live:=true    # terminal 1: Van's bridge and windows
ros2 launch aplc_navigation live_route.launch.py        # terminal 2: route view, goal "podium"
```

`quest:=true` starts the bridge from the second launch. Add `quest_views:=true` to open
the overview, headset POV and occupancy windows with the route view. Other arguments:

| Argument | Default | Meaning |
| --- | --- | --- |
| `goal` | `podium` | goal graph node; empty = pick one in RViz |
| `scene` | `quest3s_20261202_top` | `graphs/<scene>_live_route.geojson` (else `<scene>_route.geojson`) |
| `floor_map` | downloaded Quest floor | optional saved YAML override for both clearance checks and the controller costmap |
| `controller` | `rpp` | `rpp` (Regulated Pure Pursuit), `mppi` (the robot's MPPI), `none` (built-in pure pursuit) |
| `footprint`, `inflation_radius` | 0.35 × 0.30 m, 0.15 m | demo robot size, see below |
| `headset_to_base_x` | 0 | robot centre relative to the headset along its heading (m) |
| `rviz` | true | open `rviz/live_route.rviz` |

The RViz window follows the headset (Target Frame `base_footprint`). Set Target Frame to
`map` in the Views panel to see the whole floor.

**Pick a goal**: the **2D Goal Pose** tool in the toolbar. Click near a graph node and it
snaps to the nearest node. Goals:
- `podium`, at (22.12, −1.73): in front of the screen on the NE wall of the tables room,
  next to the big table;
- `room_a`, the couch room;
- `room_b`, the tables room;
- `door_ab`;
- any `aisle_b*` node.

**Heading**: the controller uses the headset's yaw as the robot's heading. For a chair,
mount or hold the headset facing the chair's forward direction.

## What you see

| Display | Meaning |
| --- | --- |
| Live Quest floor | the downloaded map (`/quest/occupancy/map`), also used for clearance checks and the controller costmap |
| Route graph | all nodes and edges, with names; the edges of the current plan are orange |
| Planned route (cyan) | the global plan from where you were when it was planned to the goal |
| Green line | the part of the plan already done |
| Green spheres | route nodes reached |
| Yellow ring | the next node |
| Green cylinder | the goal |
| Blue disc and arrow | you (the headset projected to the floor), facing direction |
| Magenta sphere | the controller's look-ahead point on the path |
| Magenta arrow and arc | the command: the direction it drives and the arc it would follow for the next 2 s; a short sideways arrow = turn in place |
| Orange line (Controller local plan) | the part of the path the controller is following |
| Text above you | instruction ("forward 0.50 m/s, bear left 12 deg", "turn in place right (120 deg to go)"), progress ("6.1 of 20.5 m (30%) to podium, next door_ab"), distance off the route, "re-planned via aisle_bN" |
| Quest on floor / Quest trail | Van's headset marker and trail |

**Re-planning**: the plan stays fixed while you follow it. It is planned again from where
you are when either of these happens:
- you are more than 0.7 m off it for 1 s (`off_route_replan`, `off_route_time`);
- for 1.5 s the nearest graph edge in sight is not on the route and is nearer than the route
  (`other_edge_time`). This is what happens when you take a different aisle.

A new plan starts at the nearest node in a straight line through free space, never one
behind a table row. The status then says which aisle it now goes through. Taking a side
aisle that is a dead end, or longer than going back, gives a plan that turns you around.
That is what the robot would do too.

**When the controller stops**: in a tight spot the controller can refuse to move ("robot
would stop: collision ahead or no safe command"). The text says so, the arrow then shows
the built-in pure-pursuit direction along the path, and the controller is asked again every
second. The command is on `/live_route/cmd_vel_suggested`. The built-in guide is always on
`/live_route/cmd_vel_guide`.

## Demo robot size

The live view assumes a smaller robot than the APLC's 0.42 × 0.54 m: **0.35 × 0.30 m**, with
0.15 m inflation. At that size every aisle between the tables is passable, including the two
gaps the APLC does not fit (0.45 m near (16.3, 1.0) and 0.49 m near (17.2, −0.7)). The
matching graph is `graphs/quest3s_20261202_top_live_route.geojson`, built with 0.18 m
clearance (half width plus 3 cm).

The route demo in simulation (`route_demo.launch.py`) keeps the APLC's size and its own
graph, `quest3s_20261202_top_route.geojson` (0.30 m clearance). In that graph the
narrowest aisle is 0.62 m, and the two gaps are left out.

To use another size, change the following together:
- `footprint:=` and `inflation_radius:=` on the launch;
- the live graph's clearance (`LIVE_CLEARANCE` below).

## Record a bag

```bash
ros2 bag record -o live_route_$(date +%Y%m%d_%H%M%S) \
  /quest/pose /quest/status /tf /tf_static /odom \
  /live_route/path /live_route/status /live_route/events /live_route/markers \
  /live_route/cmd_vel_suggested /live_route/cmd_vel_guide /lookahead_point /local_plan
```

`/live_route/events` has one JSON line per event:
- `plan`, `replan` (with the reason and `via`);
- `node_reached`, `arrived`;
- `controller_stopped`, `controller_resumed`;
- `scene_check`.

`/live_route/status` (10 Hz) has the state, progress, distance off the route, command and
instruction.

## New capture

The Quest bridge saves every scene it receives under `maps/captures/<id>/`. To make a scene
from one:

```bash
LIVE_CLEARANCE=0.18 src/aplc_navigation/scripts/gen_scan_scene.sh \
  maps/captures/<id>/quest.scene.json floor-03 <scene name> --node podium,X,Y
colcon build --symlink-install
ros2 launch aplc_navigation live_route.launch.py scene:=<scene name> goal:=podium
```

- **Floor:** the second argument is the floor map from `aplc-scene occupancy`, lowest first.
  The script prints each floor's rooms and doorways. Check
  `build/nav2-maps/<id>/manifest.json` for the elevations.
- **Output:** the script writes `maps/<scene>.{yaml,pgm}`, `graphs/<scene>_route.geojson` (the
  APLC's size) and `graphs/<scene>_live_route.geojson` (the demo size), plus a Gazebo world.
- **Report:** it also prints the aisle widths and every gap too narrow for the robot.
- **Named goals:** `--node name,x,y` adds a named goal node, moved to the nearest spot where
  the robot fits.
- **Overrides:** a `maps/*.nav2.json` overrides file whose `source_map_id` matches the scan
  is used automatically.

## Without the headset

`quest_walk` plays the Quest. It sends a scene and a walking headset pose to the bridge:

```bash
ros2 launch aplc_navigation live_route.launch.py quest:=true pose_port:=15105 alignment_port:=15106 \
  capture_dir:=/tmp/quest_captures
ros2 run aplc_navigation quest_walk --pose-port 15105 --alignment-port 15106 --obey --yaw 0
```

- **Following the command:** `--obey` moves the way the controller says. Without it, the
  pose walks `--waypoints "x,y x,y ..."`.
- **Detours:** `--detour "T,D,H"` leaves the command for D seconds from T, heading H degrees.
- **Captures:** `capture_dir` keeps the bridge from saving these fake scenes into `maps/captures`.

Tested this way on 2 December, with the default scene and the demo size:
- **Straight to the podium:** couch room → podium following the controller, 20.5 m in 42 s,
  no re-plans. The controller paused twice for about 0.1 s where the clearance is 0.21 to
  0.25 m.
- **Different aisle:** followed the plan to aisle_b19, took the side aisle up (re-planned
  back via aisle_b21 and aisle_b24, the shorter way from there), then cut through the gap
  into the aisle_b11 aisle. It re-planned forward via aisle_b11 → aisle_b12 → podium and
  arrived.
- **Scene check:** 6 landmarks, 0.0 cm and 0.0° offset.

## Troubleshooting

| Text in RViz | Cause and fix |
| --- | --- |
| `Quest not live (waiting_scene / alignment_disconnected / ...)` | the bridge has no live pose; check Van's view (LiveQuest.md): app running, both ports connected, Spatial Data allowed |
| `scene mismatch` | fewer than three shared landmarks, or a landmark fit over 15 cm RMS. Load the scan the graph was made from on the Quest, or make a graph from the new capture (above). The fit is reported in `/live_route/events` and works with RViz labels hidden |
| `waiting for the downloaded floor map` or `the route graph is on another floor` | the Quest needs to localize on the floor covered by the graph. Check the live occupancy window |
| `no goal: use 2D Goal Pose in RViz` | `goal:=` was empty |
| `Route Server not ready` / `planning` for long | `route_server` is not active: check the launch output for the lifecycle manager |
| "waiting for the controller" | `controller_server` stopped answering; it waits for the headset's TF from `quest_base`, so it activates only after the first live pose |
| RViz shows nothing around you | Target Frame `base_footprint` exists only while the Quest is live; switch to `map` |

Limits:
- one floor at a time;
- the heading is the headset's yaw;
- the map is static, so people and moved chairs are not obstacles to the controller;
- the demo robot is smaller than the APLC.
