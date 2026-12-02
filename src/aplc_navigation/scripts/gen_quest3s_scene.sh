#!/usr/bin/env bash
# Regenerate everything the quest3s route demo loads from the Quest 3S scan
# maps/quest3s_20261201T005435.scene.json (ground floor, "floor-01"):
#
#   build/nav2-maps/quest3s_20261201T005435/   per-floor Nav2 maps + manifest (Van's exporter)
#   src/aplc_navigation/maps/quest3s_floor1.{yaml,pgm}       static map for map_server
#   src/aplc_gazebo/worlds/quest3s_floor1.sdf                walls extruded from that map
#   src/aplc_navigation/graphs/quest3s_floor1_route.geojson  Route Server graph
#
# Generated files: never edit them by hand, change the inputs and rerun this.
# Needs numpy, scipy and shapely (sudo apt install python3-shapely python3-scipy, or
# the floorplan extra of tools/scene_converter in a venv). Run from anywhere:
#   src/aplc_navigation/scripts/gen_quest3s_scene.sh
set -euo pipefail
REPO="$(cd "$(dirname "$0")/../../.." && pwd)"
cd "$REPO"
CAPTURE=quest3s_20261201T005435
FLOOR=floor-01
OUT=build/nav2-maps/$CAPTURE
export PYTHONPATH="$REPO/tools/scene_converter${PYTHONPATH:+:$PYTHONPATH}"

rm -rf "$OUT"
python3 -m aplc_scene occupancy "maps/$CAPTURE.scene.json" \
  --overrides "maps/$CAPTURE.nav2.json" --output "$OUT"

mkdir -p src/aplc_navigation/maps
cp "$OUT/$FLOOR.pgm" src/aplc_navigation/maps/quest3s_floor1.pgm
sed "s/^image: .*/image: quest3s_floor1.pgm/" "$OUT/$FLOOR.yaml" > src/aplc_navigation/maps/quest3s_floor1.yaml

rm -f src/aplc_gazebo/worlds/quest3s_floor1.sdf
python3 -m aplc_scene occupancy-world "$OUT/$FLOOR.yaml" --output src/aplc_gazebo/worlds/quest3s_floor1.sdf

python3 src/aplc_navigation/scripts/gen_scene_route_graph.py --maps "$OUT" --floor "$FLOOR.yaml" \
  --scene "maps/$CAPTURE.scene.json" -o quest3s_floor1_route.geojson
