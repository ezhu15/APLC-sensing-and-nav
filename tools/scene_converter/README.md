# APLC scene converter

Deterministic Python 3.10+ conversion, with no runtime dependencies on ROS,
Unreal, MRUK, AI, or a connected headset. Run from this directory, or install
with `python3 -m pip install .` to obtain the `aplc-scene` command.

```bash
python3 -m aplc_scene import-quest /path/to/quest-snapshot.json --output building.scene.json
python3 -m aplc_scene validate building.scene.json
python3 -m aplc_scene gazebo building.scene.json --output /path/to/new-gazebo-export
python3 -m unittest discover -s tests -v
```

Input to `import-quest` is the custom APLC schema-1 room JSON, **not** the
unmodified `.mruk.json`. Gazebo export accepts only the portable map; it never
reinterprets its coordinates as Unreal units. Existing files/directories are
refused to protect previous exports and annotations.

## Portable map v1

`format: aplc.scene`, `schema_version: 1`. Geometry uses meters in one
right-handed capture frame: X forward, Y left, Z up. `frame_id` defaults to `map`
and is configurable with `--frame-id`. That name does not establish alignment
with an existing ROS map. `alignment.status: unresolved` explicitly records this.

- `map_id`: SHA-256 identity of the imported source snapshot, not a survey ID or
  a checksum of later operator annotations. Version annotated files separately.
- `provenance`: source hash, adapter name, original capture/tracking metadata,
  and basis conversion. Metadata is explicitly source-native; geometry is SI.
- `rooms`: UUID, optional human name, optional floor ID, room pose, anchor IDs.
  A room is not automatically a building floor. Null names/floor IDs await annotation.
- `anchors`: UUID, all room memberships, labels, position/orientation/scale,
  transformed plane boundary and unit normal, chosen rendering geometry.
- `geometry`: null, a plane boundary in world meters, or eight transformed box
  corners in the adapter's stable X/Y/Z min/max enumeration order. A volume's
  original plane is preserved separately when present. Scale has already been
  applied to geometry and must not be applied again by consumers.
- `annotations`: reserved `floors` and `connections` lists. No automatic stair
  pairing, floor grouping, or stair shape inference is performed in this version.

The adapter reflects Unreal Y and divides by `world_to_meters`; quaternion
conversion is `(-qx, qy, -qz, qw)`. Anchor world transforms are applied exactly
once; room transforms are not multiplied into them. Empty-geometry anchors are
retained, and identical shared anchors retain all room memberships. Conflicting
UUIDs are rejected. Separate sessions are not merged or aligned.

## Nav2 occupancy maps

From the repository root, install the optional floorplan dependencies and export
one map per floor from a portable scene.

```bash
python3 -m venv build/scene-tools
build/scene-tools/bin/pip install './tools/scene_converter[floorplan]'
build/scene-tools/bin/aplc-scene occupancy maps/quest3s_20261201T005435.scene.json \
  --overrides maps/quest3s_20261201T005435.nav2.json \
  --output build/nav2-maps/quest3s_20261201T005435
```

The exporter writes `floor-01.pgm` and `floor-01.yaml`, with additional pairs in
elevation order. `manifest.json` records each floor ID, elevation, room UUIDs,
connections, grid origin, and source map ID and frame. The default resolution
is 0.05 m per cell. Every floor keeps the capture's XY coordinates. A cell is
free when the floor or an accepted passage covers it, occupied when it touches
a blocker, and unknown elsewhere. Nav2 handles inflation using the robot footprint.

Explicit room `floor_id` values take precedence. The exporter groups remaining
rooms by floor elevation within `--floor-tolerance` (0.30 m by default).
`--min-passage-width` sets the required clear width (0.60 m by default), and
`--max-gap` limits general doorway seam repair (0.30 m by default).

An optional JSON file with `source_map_id` applies overrides to that capture.

- `room_floors` maps room UUIDs to floor IDs, which also lets operators name or
  correct automatically inferred floors.
- `passages` lists a pair of `room_uuids`, the associated `anchor_uuids`, and a
  per-pair `max_gap_m`. The geometry must still show a floor-level opening with
  sufficient clearance. The Quest 3S example raises the gap limit for one
  doorway where the room polygons are about 0.48 m apart.
- `blocked_regions` lists a `floor_id` and a `boundary_m` array of XY vertices
  per polygon. Use these for known stairs, drop-offs, or other permanent
  hazards that the floor scan does not delineate.

### View floors in Docker

From a graphical desktop terminal, rebuild the project image to include the
map server, then pass a floor YAML from the workspace to the RViz launcher.

```bash
bash scripts/docker-dev.sh build dev
bash scripts/docker-rviz.sh --occupancy build/nav2-maps/quest3s_20261201T005435/floor-01.yaml
```

Add `--detach` to return to the terminal while the window stays open. The
launcher reads the floor manifest alongside the chosen YAML and opens on the
selected floor. To switch floors, expand **Floor occupancy** in the RViz
**Displays** panel and use its **Topic** dropdown. For the Quest 3S capture,
`/floors/floor_01` is the lower floor and `/floors/floor_02` is the upper floor.

Closing RViz stops the map servers and removes the viewer container.

### View floors in a native ROS Jazzy installation

Select a floor using its YAML path. With RViz2 and `nav2_map_server` installed,
start the map server and activate it in a second terminal.

```bash
ros2 run nav2_map_server map_server --ros-args \
  -p yaml_filename:="$PWD/build/nav2-maps/quest3s_20261201T005435/floor-01.yaml" \
  -p frame_id:=map
```

```bash
ros2 lifecycle set /map_server configure
ros2 lifecycle set /map_server activate
```

Open the occupancy display in RViz2 from the repository root. It subscribes to
`/map` and opens in a top-down view. Use the mouse wheel to zoom.

```bash
rviz2 -d src/aplc_scene_ros/rviz/occupancy.rviz
```

To view the other floor in the same window, load its YAML into the active server.

```bash
ros2 service call /map_server/load_map nav2_msgs/srv/LoadMap \
  "{map_url: '$PWD/build/nav2-maps/quest3s_20261201T005435/floor-02.yaml'}"
```

Enable **Captured scene** in the Displays panel if `/scene/markers` is running
with the matching Quest scene. The grids preserve the scene's XY coordinates.

Set the global costmap's static layer to consume `/map`, preserve unknown space,
and configure the planner to avoid unknown cells. With a custom capture frame,
set `frame_id` to the value in the manifest and use matching navigation TF.
Verify the selected floor and review inferred passages and hazards in RViz
before navigating a real robot.

## Gazebo output

`world.sdf`, `<name>/model.sdf`, `model.config`, OBJ meshes with flat normals,
`anchors.json`, and `source_map.json`. Model defaults to `aplc_rooms`.

Planes receive an assumed centered 0.02 m thickness, configurable with
`--plane-thickness`. Volume boxes retain their measured bounds. WALL_ART,
WINDOW_FRAME, DOOR_FRAME and OPENING have visual geometry but no collision;
other solid labels use the existing converter collision policy. No artificial
stairs are generated from landmark labels. Parent walls/floors remain solid:
door openings and stair holes are not cut. Review before robot navigation.

Use the existing repository Docker image for headless validation:

```bash
docker run --rm --user "$(id -u):$(id -g)" \
  -v /absolute/export:/scene:ro \
  -e GZ_SIM_RESOURCE_PATH=/scene -e SDF_PATH=/scene aplc-dev:jazzy \
  bash -c 'source /opt/ros/jazzy/setup.bash; gz sdf -k /scene/world.sdf && gz sim -s -r --iterations 20 /scene/world.sdf'
```

The portable scene can also be loaded directly by the ROS scene publisher.
