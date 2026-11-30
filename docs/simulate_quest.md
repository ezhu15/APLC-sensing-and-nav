# Simulated Quest and map-frame EKF (EKF 2)

The robot drives in a Gazebo copy of the Quest-captured building. A simulated Quest
supplies a noisy, delayed pose in the map frame. A second EKF fuses that pose with
the wheels and the IMU, which keeps the robot localized in the map.

- **Without the Quest**, the wheel + IMU estimate (EKF 1) drifts. How fast depends
  on the gyro bias.
- **With the Quest**, EKF 2 stays within a few centimetres of the truth.
- **During a Quest dropout**, EKF 2 drifts like EKF 1, then snaps back when the
  Quest returns.

Results: [simulate_quest_results.md](simulate_quest_results.md).

## How it fits together

```
Gazebo ──/ground_truth/odom──► simulate_quest ──/quest/robot_pose (map, 20 Hz)──┐
   │                          (delay + noise)                                    │
   ├─ wheels ─/diff_drive_controller/odom─┬──► EKF 1  (ekf_filter_node) ──► odom -> base_footprint
   └─ IMU ────/imu────────────────────────┤     wheels vx, vy + gyro vyaw, 2D
                                          └──► EKF 2  (ekf_map) ◄────────────────┘
                                                wheels + gyro + Quest x y z roll pitch yaw, 3D
                                                ──► map -> odom, /odometry/map
```

- **TF chain:** `map → odom` (EKF 2) → `base_footprint` (EKF 1) → robot links.
- **Frames:** Gazebo's world frame is the map frame of the captured scene, so the
  true pose needs no conversion.
- **EKF 1** (`aplc_localization/config/ekf.yaml`) is unchanged. See
  [localization/ekf.md](localization/ekf.md).
- **Ground truth** feeds only `simulate_quest` (as a stand-in for the real
  headset) and the evaluation. Neither EKF reads it.

## Running it

```bash
colcon build --symlink-install && source install/setup.bash
ros2 launch aplc_bringup quest_sim.launch.py
```

This starts everything:
- Gazebo with world `quest_20261104.sdf`, with no camera and no parked car
- EKF 1
- `simulate_quest` and EKF 2
- the captured scene as RViz markers, with ceilings hidden
- the three trails
- RViz (`aplc_bringup/rviz/quest_sim.rviz`, fixed frame `map`)

Drive with the Drive APLC panel in Gazebo.

### Launch arguments (`quest_sim.launch.py`)

| Argument | Default | Meaning |
|---|---|---|
| `quest` | `true` | Run `simulate_quest` and EKF 2. `false`: EKF 1 only, with a static `map → odom` at the spawn pose. In both modes `map → odom` has exactly one publisher. |
| `imu_gyro_bias` | `0.0` | Simulated gyro bias per axis (rad/s). 0 assumes a startup calibration. `0.001745` = 0.1 °/s (realistic), `0.017453` = 1 °/s (uncalibrated). |
| `seed` | empty | Gazebo random seed: the IMU noise and the sign of the gyro bias. Empty = random on each launch. |
| `quest_seed` | `-1` | Noise seed of `simulate_quest`; -1 = random. |
| `x`, `y`, `yaw` | `-2.89`, `1.07`, `0.0` | Spawn pose in the map (m, rad). The default is in room 8120258E on the top storey. |
| `floor_z` | `3.2` | Floor height of the spawn room (m). The robot is dropped from 5 cm above it. EKF 2 starts at this height, and the static `map → odom` uses it. |
| `gui`, `rviz` | `true` | Open the Gazebo GUI and RViz. |

**World notes:**
- `worlds/quest_20261104.sdf` has its regeneration steps in its header.
- The converter doesn't cut doors into walls, so the robot stays in the room it
  spawns in.
- Ceilings are removed (`aplc_gazebo/scripts/remove_ceilings.py`), so the robot
  is visible from above.

## simulate_quest

Node `simulate_quest` in `aplc_localization`. It reads `/ground_truth/odom` and
publishes `geometry_msgs/PoseWithCovarianceStamped` on `/quest/robot_pose`, frame
`map`. All parameters can be changed at run time with `ros2 param set
/simulate_quest <name> <value>`.

| Parameter | Default | What it does |
|---|---|---|
| `rate` | 20.0 Hz | Publish rate. |
| `noise_xy` | 0.03 m | Standard deviation of Gaussian noise on x and y. |
| `noise_yaw` | 1.0 deg | Standard deviation of Gaussian noise on the heading. |
| `delay` | 0.05 s | Each tick publishes the newest true pose at least this old, **stamped with the time it was taken**. The message arrives about 56 ms after its stamp, like a clock-synced Quest stream. |
| `enabled` | true | `false` stops publishing until it is set back to `true`. |
| `seed` | -1 | Noise seed; -1 = random. Set it to repeat a run exactly. |

- **Covariance:** the message covariance is the noise variance for x, y and yaw.
- **z:** the true floor height, with a 0.01 m standard deviation. Roll and pitch
  are 0 with a 0.01 rad standard deviation (flat floors).
- **Dropout:** the service `~/dropout` (type `aplc_localization/srv/QuestDropout`)
  stops publishing for N seconds of sim time. A new call replaces a running
  dropout, and 0 ends it now:

```bash
ros2 service call /simulate_quest/dropout aplc_localization/srv/QuestDropout "{seconds: 10.0}"
```

## EKF 2 (`aplc_localization/config/ekf_map.yaml`)

`robot_localization` `ekf_node`, node name `ekf_map`, `world_frame: map`.
`quest_sim.launch.py` starts it with `quest:=true`, and remaps its output to
`/odometry/map` and its `set_pose` to `/ekf_map/set_pose`.

- **Inputs:**
  - wheel odometry vx, vy (as EKF 1)
  - gyro vyaw (as EKF 1)
  - the Quest pose: x, y, z, roll, pitch, yaw
  - Wheel vyaw stays out: on the skid-steer base it reads about 1.49 × the true
    turn rate (see `ekf.yaml`).
- **3D mode (`two_d_mode: false`):** `two_d_mode` would pin z, and with it the
  robot's height in the map, to 0. The captured floors are at their real heights
  (the spawn room is at 3.20 m). The Quest's z, roll and pitch keep the estimate
  on the floor and level.
- **Delayed measurements:** `smooth_lagged_data: true` with `history_length: 1.0`.
  When a Quest pose arrives late, the filter rewinds to its timestamp, applies it
  there and replays the later measurements. Without this, it would drop the pose
  as too old or apply it as if it were current.
- **`map → odom`:** published by EKF 2, computed from its map pose and EKF 1's
  `odom → base_footprint`. `print_diagnostics: true` reports on `/diagnostics`.
- **Start:** `initial_state` is the spawn pose from the launch arguments. Its
  initial covariance (x, y 0.5 m standard deviation, yaw 18°) lets the first
  Quest poses correct a wrong spawn argument.

## RViz: three paths in the map

| Path | Topic | Style |
|---|---|---|
| Truth (Gazebo) | `/paths/ground_truth` | wide translucent red band |
| EKF 2 (with Quest) | `/paths/ekf2` | thin solid green line on top of the band |
| EKF 1 only | `/paths/ekf1` | 1-pixel blue line with a heading arrow every 0.2 m |

`/paths/ekf1` is EKF 1's odom pose placed in the map with only the fixed spawn
offset (`odom_path` with `offset_*`), not through `map → odom`. It shows what the
wheels and IMU alone would give.

**What you should see:**
- **Quest on:** the green line stays inside the red band. The blue line slowly
  peels away. Within seconds at `imu_gyro_bias:=0.017453`, it curls off to one
  side.
- **During a dropout:** the green line leaves the band and bends the same way as
  the blue one, but more slowly, because it starts from a corrected pose.
- **When the Quest returns:** the green line steps back onto the band. The robot
  model jumps with it, because `map → odom` jumps. The blue line never jumps.

## Evaluation cases

All cases use the same setup:
- **Fresh launch** of `quest_sim.launch.py` per case, so each starts from zero
  error.
- **Same seeds:** Gazebo seed 1 (same IMU noise and the same bias sign) and Quest
  noise seed 1.
- **Same scripted drive:** `ekf_eval_drive loop`, two laps of a rounded square,
  27.3 m in 99 s, starting at map (−2.95, −0.9). The drive is open loop, so the
  true path is the same every time. The robot body stays at least 0.73 m from
  every wall.

| Case | Gyro bias (rad/s) | Quest | Dropout |
|---|---|---|---|
| a | 0 | on | – |
| b | 0.001745 (0.1 °/s) | off | – |
| c | 0.001745 | on | – |
| d | 0.001745 | on | 10 s, 45 s into the drive |
| e | 0.017453 (1 °/s) | off | – |
| f | 0.017453 | on | – |
| g | 0.017453 | on | 10 s, 45 s into the drive |

Run all cases (about 3 min each), or re-analyze the recorded bags:

```bash
ros2 run aplc_localization ekf_eval quest-run                 # all of a-g, then analyze
ros2 run aplc_localization ekf_eval quest-run --cases dg --overwrite
ros2 run aplc_localization ekf_eval quest-analyze             # bags already in eval_bags/quest/
```

- **Options:** `--seed`, `--dropout-at` (default 45 s), `--dropout-seconds`
  (default 10 s).
- **Outputs:** bags go to `eval_bags/quest/` (gitignored). The results go to
  `docs/simulate_quest_results.md` and `docs/simulate_quest_results/case_*.png`.
- **Copied scripts:** the scripts are installed as copies, so rebuild
  `aplc_localization` after editing them.

To run one case by hand, for example g:

```bash
ros2 launch aplc_bringup quest_sim.launch.py x:=-2.95 y:=-0.9 seed:=1 quest_seed:=1 \
    imu_gyro_bias:=0.017453 quest:=true
# second terminal:
ros2 run aplc_localization ekf_eval_drive loop --laps 2 --dropout-at 45 --dropout-seconds 10
```

**What is measured:** EKF 1 (placed in the map with the spawn offset) and EKF 2,
against ground truth in the map frame.
- **Total error:** the error vs truth at each moment, as mean, max and final.
- **Change during the run:** the final error minus the error at the start.
- **Heading:** the heading error is never wrapped at 180°.
- **For the dropout cases:**
  - the max error during the dropout
  - the time until the error is below 0.1 m and stays there for 1 s
  - the `map → odom` jump and the resulting jump in the robot's map position,
    from just before the Quest returns to 1 s after

## Results summary

Full tables and plots: [simulate_quest_results.md](simulate_quest_results.md).

| Case | EKF 1 only: final position / heading error | EKF 2: mean / max position error |
|---|---|---|
| a (bias 0, Quest on) | 0.00 m / +0.1° | 0.03 / 0.09 m |
| b (0.1 °/s, Quest off) | **0.31 m / −10.3°** (slow drift) | – |
| c (0.1 °/s, Quest on) | 0.30 m / −10.4° | **0.03 / 0.09 m** |
| d (0.1 °/s, dropout) | 0.31 m / −10.1° | 0.03 / 0.11 m |
| e (1 °/s, Quest off) | **3.17 m / −101.3°** (fast drift) | – |
| f (1 °/s, Quest on) | 3.15 m / −103.1° | 0.03 / 0.09 m |
| g (1 °/s, dropout) | 3.16 m / −101.0° | 0.03 / 0.19 m |

- **With the Quest, EKF 2 stays at about 0.03 m mean error** whatever the gyro
  bias. EKF 1 drifts at a rate set by the bias. In b, c and d it shows the same
  numbers, because the seed is the same and EKF 1 never sees the Quest.
- **Dropouts:**

  | Case | Max error during | Back below 0.1 m | Robot position jump on recovery |
  |---|---|---|---|
  | d | 0.11 m | 0.04 s after the Quest returns | 0.12 m |
  | g | 0.19 m, 11.9° | 0.06 s after the Quest returns | 0.25 m |

- **EKF 2 follows the Quest noise closely:** about ±0.05 m and ±2° of jitter. Its
  process noise is high next to the Quest covariance. Lowering it would smooth the
  output but make corrections and recovery slower. It is not tuned yet.

### Stopped-robot check (gyro bias)

With the robot standing still for 60 s at `imu_gyro_bias:=0.017453`:
- the true pose and the wheel odometry don't move
- EKF 1's heading turns **60° in 60 s**, exactly the bias, because the gyro is
  EKF 1's only turn-rate input
- EKF 2 stays within 0.08 m and 2.5° of the truth

At the default bias of 0, EKF 1 turns 0.08° in 60 s (gyro noise only).

Keep **total error since launch** separate from **change during a test**. An
earlier informal report gave EKF 1 "176° in 60 s": that was the total heading error
since launch, after about 3 minutes with the bias on. The change during those 60 s
was 60°. The evaluation reports both, labelled.

## Notes for hardware and for navigation

- **The headset is not the base.** `simulate_quest` publishes the pose of the
  robot's base (`base_footprint`) directly. The real Quest reports the pose of the
  headset, mounted somewhere on the robot. On hardware:
  - measure the fixed mount transform `base_link → quest_headset`
  - convert each headset pose to the base pose before EKF 2 fuses it, as
    `T_map_base = T_map_headset · (T_base_headset)⁻¹`
  - or publish the mount as a static TF and let EKF 2 use the headset frame
  - The covariance must be rotated accordingly. If the mount offset is left out,
    every turn shows up as a position error.
- **`map → odom` jumps when the Quest returns after a dropout.** EKF 2 accepts the
  first Quest poses almost at once. In the dropout tests, the robot's map position
  jumped 0.12 m (0.1 °/s bias) and 0.25 m (1 °/s) within a fraction of a second.
  - A route follower or controller working in `map` must limit how it reacts to
    sudden pose jumps, for example by rate-limiting its corrections or by
    re-planning from the new pose instead of steering hard toward the old path.
  - Anything that only needs smooth local motion should use `odom`, which never
    jumps.

## Files

| File | Purpose |
|---|---|
| `aplc_bringup/launch/quest_sim.launch.py` | One-command simulation: world, EKF 1, simulated Quest, EKF 2, scene, trails, RViz |
| `aplc_bringup/rviz/quest_sim.rviz` | RViz view, fixed frame `map` |
| `aplc_bringup/scripts/odom_path.py` | Odometry → `nav_msgs/Path` trails, with an optional fixed offset |
| `aplc_localization/scripts/simulate_quest.py` | Simulated Quest pose |
| `aplc_localization/srv/QuestDropout.srv` | Dropout service type |
| `aplc_localization/config/ekf_map.yaml` | EKF 2 configuration |
| `aplc_localization/scripts/ekf_eval.py` | `quest-run` / `quest-analyze` (cases a–g) |
| `aplc_localization/scripts/ekf_eval_drive.py` | `loop` drive, with an optional dropout call |
| `aplc_gazebo/worlds/quest_20261104.sdf`, `models/aplc_rooms/` | Gazebo world from `maps/quest_20261104.scene.json` |
| `aplc_gazebo/scripts/remove_ceilings.py` | Removes ceilings from a `scene_converter` export |
