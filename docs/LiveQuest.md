# Live Quest position in RViz

The `aplc_scene_ros/quest_bridge` node receives poses on port 5005 and the
startup room map and anchor alignment on port 5006. With the startup-capable APK,
the Quest sends the saved room scene it localizes when the app starts. The
bridge publishes the geometry and live headset pose in the same `map` frame.
Open the app in a room saved in Quest Space Setup and grant Spatial Data access.

## Run with Docker

From the APLC repository root:

```bash
bash scripts/docker-dev.sh run --rm dev bash -c 'source /opt/ros/jazzy/setup.bash; colcon build --symlink-install --packages-select aplc_scene_ros'

# USB: headset connected and authorized; restarts the app and restores forwards.
python3 scripts/quest-network.py usb --restart
bash scripts/docker-rviz.sh --live
```

`--live` starts the bridge and exposes both TCP ports automatically. Only one
receiver can own these ports. Stop diagnostic/other pose receivers before starting.
Use `--renderer software` if needed. Close the launch with Ctrl+C in its terminal.
Static-only RViz remains available without `--live`.

Wi-Fi uses the same bridge and launch command:

```bash
python3 scripts/quest-network.py wifi --host YOUR_COMPUTER_LAN_IP --restart
bash scripts/docker-rviz.sh --live
```

ADB is used for initial mode selection; USB can then be disconnected in Wi-Fi
mode. See [transport setup](QuestNetworking.md). If USB reconnects and forwarding
is lost, rerun the USB setup command or restore both `adb reverse` rules.

Native ROS Jazzy:

```bash
source install/setup.bash
ros2 launch aplc_scene_ros view.launch.py live:=true
# Or headless:
ros2 launch aplc_scene_ros view.launch.py live:=true rviz:=false
```

Live mode waits for the Quest's map by default. Each new Quest app session
supplies a fresh map and clears the previous pose trail. The Quest resends its
current map after a reconnect. To use a fixed portable map, launch with
`map:=/path/to/reference.scene.json` and configure the same reference on the
Quest. A custom `frame_id` also requires changing RViz's Fixed Frame.
`bind_address`, `pose_port`, and `alignment_port` default to 0.0.0.0, 5005 and
5006. For direct node use, set `map_file` only for fixed maps. Optional
`pose_timeout` defaults to 0.5 seconds and `path_limit` to 15000 poses. Keep
`use_sim_time` false for hardware testing.

### Saved Quest captures

When launched from the repository root, the receiver saves each accepted
startup map in a timestamped directory under `maps/captures/`. This directory
persists on the Docker host and is ignored by Git. Set
`capture_dir:=/path/to/captures` to use another writable directory. In Docker,
choose a path under `/ws` to keep the exports on the host. Reconnects to the
same app session reuse its capture while the receiver is running.

Each capture contains `quest.snapshot.json` with the original room and anchor
data, and `quest.scene.json` for offline RViz or the scene converter.

### Live occupancy view

Live launch opens a top-down occupancy window alongside the overview and headset
POV. When a new Quest scene arrives, the receiver builds grids for its floors
in the background. The top-down view selects the mapped floor surface near or
beneath the aligned headset's XY position. A cyan arrow marks
the projected headset pose and follows it across floor changes. The marker clears
when tracking is unavailable or the pose falls outside the captured floors.
The green trail shows previous headset positions on the active floor. A floor
change or tracking gap starts a new segment. Returning to a floor shows its
earlier segments. The trail uses the same point limit as the 3D trail and
clears when a new headset session starts.

`headset_height:=0.0` uses automatic surface selection, including low mounts
and poses within 10 cm below the mapped surface. A positive value selects the
floor using that fixed mount height in meters. `occupancy_resolution:=0.05` controls the grid cell
size in meters, and `occupancy:=false` skips this window and its generation.
The grids describe the captured geometry. Use the separate occupancy exporter
for saved Nav2 map files and site-specific doorway and hazard overrides.

## Output

| Topic / TF | Meaning |
| --- | --- |
| `/scene/markers` (`MarkerArray`) | Room geometry, retained for late RViz subscribers |
| `/quest/pose` (`PoseStamped`) | Headset position/orientation in the portable map frame |
| `/quest/path` (`Path`) | Current continuous trail segment, published up to 5 Hz |
| `/quest/trail` (`MarkerArray`) | Retained segmented history, up to 15,000 points total |
| `/quest/markers` (`MarkerArray`) | Cyan headset arrow; non-live status replaces it when unavailable |
| `/quest/status` (`String`, JSON) | Live/waiting/stale/rejection status, map/session ID, counters |
| `/quest/occupancy/map` (`OccupancyGrid`) | Retained grid for the active floor |
| `/quest/occupancy/markers` (`MarkerArray`) | Headset arrow projected onto the active grid |
| `/quest/occupancy/trail` (`MarkerArray`) | Retained trail projected onto the active grid |
| `map -> quest_world` | Current anchor alignment (actual parent is the map frame ID) |
| `quest_world -> quest_headset` | Incoming headset pose |

These topics describe the headset pose and scene. Robot navigation still needs
its own `map -> odom` transform and mount calibration.

## Validation and stale data

The core verifies protocol version, numeric values, normalized quaternions,
sequence ordering, session, map/frame identity and >=3 reported inlier IDs.
The Unreal app performs anchor localization/consensus; ROS does not infer a new
alignment from raw geometry. The transform is applied exactly once:
`p_map = R_alignment * p_quest + t_alignment`.

A valid alignment must arrive with TTL <=2 seconds. Pose freshness defaults to
0.5 seconds. Both receipt age and capture age relative to the best observed
clock offset are checked. Device monotonic timestamps are never treated as ROS
wall timestamps. A relative clock-offset estimate is learned from both streams;
ROS pose/TF stamps are estimated capture times on the ROS clock. This detects
buffering relative to the best observed delay, but cannot establish absolute
one-way latency without clock synchronization.

Both connections must have the same source IP. In startup-map mode, the scene,
alignment and pose messages must also have the same app session ID. Session changes clear previous
pose/trail state. Temporary interruptions preserve historical trail segments. Sequence reset/replay invalidates alignment; a new app session
is needed after a pose sequence reset. Invalid messages, disconnects, stale
streams, invalid alignment and map mismatches stop pose/TF publication and hide
the live arrow. Historical trail segments remain visible. The arrow also has a short lifetime. Previously sent TF
samples remain in ROS TF's historical cache; they are not fresh localization.
Consumers must check `/quest/status` and timestamps rather than extrapolate old TF.

Sockets are nonblocking with one active client per port. A startup map message
can be up to 8 MiB. Pose and alignment updates are limited to 16 KiB.

## Tests

After building and sourcing the workspace:

```bash
python3 -m unittest discover -s src/aplc_scene_ros/test -v
APLC_TEST_MAP=/ws/maps/quest_20261104.scene.json python3 src/aplc_scene_ros/test/check_live_bridge.py
python3 src/aplc_scene_ros/test/check_startup_scene.py maps/20261201T005435.json
```

The integration test uses isolated ports 15005/15006, real TCP, and actual ROS
subscriptions to check a known rotated/translated pose, TF, trail, stale handling
and map-ID rejection. It does not require the Quest.

See [validation results](../src/aplc_scene_ros/VALIDATION.md) and
[recorded ROS observations](validation/quest_bridge/recovery-observation.json).

## Camera controls

The saved RViz configuration includes Move Camera, Interact, Select, Focus Camera
and a Views panel. Select **Move Camera** in the toolbar, then left-drag to orbit,
middle-drag to pan, and use the wheel to zoom. The Views panel selects Orbit or
other camera types. If an older saved configuration has no camera tools, reload
`src/aplc_scene_ros/rviz/scene.rviz` or restart the launcher.

The Quest was subsequently switched to Wi-Fi at receiver 192.168.1.158 and the
live ROS bridge reached `live` without USB forwarding. USB remains selectable
with the transport setup helper. The camera-tool configuration omission was
corrected and the updated RViz instance launched without plugin-load errors.

### Stabilizing versus stale

`alignment_stabilizing` means the app most recently reported a candidate that
has not passed the temporal stability check. This status now expires after the
alignment TTL (at most two seconds), just like a valid alignment. With no fresh
updates the display changes to `alignment_stale`. `/quest/status` includes
`pose_age_seconds` and `alignment_age_seconds` to distinguish these cases.
A paused/stalled Quest app can leave TCP connections open without sending data;
wear/unlock the headset, foreground APLC, or restart it if updates do not resume.
Wi-Fi settings survive an app restart.

## Overview and headset POV windows

The live launcher opens the overview, headset POV, and occupancy windows.

```bash
bash scripts/docker-rviz.sh --live
```

The original Orbit view remains adjustable. The second window uses the
`aplc_scene_ros/QuestPOV` camera and follows `quest_headset` translation and full
orientation, including roll, with zero positional offset and a 5 cm near clip. Its default vertical field of
view is 75 degrees, adjustable under Views > Current View > Vertical FOV
(30–140 degrees).
It renders the saved scene, not passthrough video. Ceilings follow the existing
publisher setting and are hidden by default. The headset arrow, trail and grid
are hidden in the POV window to avoid obstructing its camera.

The custom camera is necessary because RViz Jazzy's stock FPS target-frame
tracking only updates position. The plugin inherits the FPS camera's ROS
X-forward/Z-up to Ogre camera basis, then applies the target's full orientation.
Mouse inputs do not offset the POV; use the overview window for free navigation.

To open only the original overview, pass `pov:=false`:

```bash
bash scripts/docker-rviz.sh --live pov:=false
```

The second RViz is a subscriber only: there is still one bridge and one scene
publisher. If tracking/alignment is unavailable, the POV may remain at the last
available TF pose. Check the overview's Quest status and `/quest/status`; a
stationary POV by itself does not prove live tracking.

Validation: plugin compiled and loaded in RViz using NVIDIA OpenGL 4.6 without
plugin errors. ROS introspection confirmed the POV window and overview both
subscribe to the scene. No Quest app, pose sampling, trail limit, or network
protocol changes were made for these views.

## Trail retention

The bridge now defaults to 15,000 points at the unchanged incoming pose rate
(about 12–13 minutes at 20 Hz). There is no time-based history expiration:
when full, only the oldest points are dropped. Brief tracking, alignment or
network interruptions preserve already recorded geometry. Recovery starts a new
line segment to avoid drawing a false straight line through an unobserved gap.
A new Quest app session or bridge restart clears in-memory history.

RViz's Quest trail display uses `/quest/trail`, a transient-local MarkerArray
with no marker lifetime, so reopening a viewer retains the existing bridge's
trail. `/quest/path` contains only the latest uninterrupted segment because a
single Path cannot represent breaks. The status JSON reports `history_points`
and `history_limit`. No sampling-rate reduction was introduced.

## Recovery after battery loss / headset reboot

The bridge closes a TCP connection after five seconds without a successfully
parsed protocol message (`connection_timeout`, configurable on the bridge).
This frees each receiver port even if the headset lost power without sending a
TCP close. A replacement connection can then be accepted. Normal brief pauses
still gate live pose publication immediately through the stricter freshness
checks; their recorded history remains visible.

A new app session resets the device-clock offset and sequence baseline and
requires a new valid map alignment. Test coverage includes leaving old sockets
open, reconnecting with sequence zero and a much smaller monotonic timestamp,
and recovering mapped ROS poses without restarting the bridge or RViz.
`/quest/status` also reports connected_streams and connection_idle_seconds.
The Quest app must be running and connected to Wi-Fi at the configured receiver
address. A new session still clears previous in-memory history by policy.
