# Recording a live Quest demo

`scripts/quest_demo_record.sh` records a live Quest demo with one command:
- a screen video of the live windows;
- the Quest and route data as a rosbag.

Start it, put the headset on and walk. It needs no one at the laptop.

## What it does

1. **Starts the APLC app** on the headset over USB: keep-awake, then
   `quest-network.py usb --restart`.
2. **Starts Van's live view** (`aplc_scene_ros view.launch.py live:=true pov:=false`)
   and the **route planner** (`aplc_navigation live_route.launch.py`, goal `podium`).
3. **Waits** until `/quest/status` is `live`.
   - If it is not live after `--wait-live` seconds, it records anyway.
   - The views then show the estimated headset pose, and `/quest/pose_sample` still has it.
4. **Arranges the windows** with `wmctrl`, in the usable screen area (below the top bar,
   right of the dock):

   ```
   +--------------+-------------+
   |              |   3D view   |
   |    Route     |             |
   |   planner    +-------------+
   |              |  Floor map  |
   |              |             |
   +--------------+-------------+
   ```

   With `--no-route`, the 3D view takes the left half and the floor map the right half.
5. **Counts down** (`--countdown`, 10 s by default) so you can put the headset on.
6. **Records** the windows' area to `screen.mp4` (30 fps, no mouse pointer) and the topics
   to `bag/`.
7. **Stops** after `--minutes N`, or on Ctrl+C, and closes everything cleanly.

While it records, the screen is kept from blanking or locking, and notification pop-ups
are turned off. Both are restored afterwards.

## Run it

You need:
- the repository built: `colcon build --symlink-install`;
- `ffmpeg`;
- `wmctrl` (`sudo apt install wmctrl`). Without it, the script asks you to arrange the
  windows during the countdown.

Run it from a terminal on the laptop's desktop:

```bash
bash scripts/quest_demo_record.sh --minutes 3                 # USB cable in, headset in the scanned area
bash scripts/quest_demo_record.sh --attach --minutes 3        # the live view is already running
bash scripts/quest_demo_record.sh --no-adb --minutes 3        # the app already runs (e.g. over Wi-Fi)
```

| Option | Meaning |
|---|---|
| `--minutes N` | stop after N minutes (otherwise Ctrl+C) |
| `--goal NAME` | route planner goal (default `podium`; also `room_a`, `room_b`, `door_ab`, `aisle_b*`) |
| `--no-route` | do not start the route planner |
| `--attach` | use a live view that is already running. The route planner is still started if it is not running yet. |
| `--no-adb` | do not restart the app over USB |
| `--countdown S` | seconds before recording starts (default 10) |
| `--wait-live S` | how long to wait for `live` before recording anyway (default 180) |

The script removes conda from `PATH` for everything it starts. In a terminal where conda's
`base` is active, ROS's Python nodes would fail with `No module named 'yaml'`. The route
planner's `live_route`, `route_graph_viz` and `quest_base` are among them.

## Output

Each run writes to `demo_recordings/<date>_<time>/` (gitignored):

| File | Content |
|---|---|
| `screen.mp4` | the arranged windows (or the whole screen without `wmctrl`) |
| `bag/` | rosbag (mcap). Quest topics: `/quest/pose`, `/quest/pose_sample`, `/quest/status`, `/tf`, `/tf_static`, `/scene/markers`, the Quest trail and occupancy topics. Route planner topics: path, status, events, markers, suggested command, look-ahead point, local plan. |
| `*_launch.log`, `ffmpeg.log`, `bag.log` | logs, for when something does not start |

Replay the data with `ros2 bag play demo_recordings/<date>_<time>/bag`. Have
`view.launch.py` (without `live:=true`) or RViz running to see it.

## Notes

- The route planner only plans when the headset has localized the scan its graph was made
  from (by default, the 2 December capture). Otherwise its window shows "scene mismatch"
  (see [live_route.md](live_route.md)). The other windows still record.
- Only one Quest bridge can own ports 5005/5006. Without `--attach`, the script stops if
  another bridge is running.
