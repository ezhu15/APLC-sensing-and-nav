#!/usr/bin/env bash
# Regenerate everything the route demo and the live route view load for one floor of a
# Quest scan:
#
#   build/nav2-maps/<capture>/                     per-floor Nav2 maps + manifest (Van's exporter)
#   src/aplc_navigation/maps/<name>.{yaml,pgm}     static map for map_server
#   src/aplc_gazebo/worlds/<name>.sdf              walls extruded from that map (simulation)
#   src/aplc_navigation/graphs/<name>_route.geojson  Route Server graph
#
# Usage (from anywhere):
#   src/aplc_navigation/scripts/gen_scan_scene.sh [capture] [floor] [name] [graph options]
#     capture  maps/<capture>.scene.json, a raw Quest snapshot maps/<capture>.json, or a
#              path to either (a raw snapshot is imported with aplc-scene import-quest
#              first), e.g. maps/captures/<id>/quest.scene.json as the Quest bridge saves it
#              default quest3s_20261201T005435
#     floor    floor map from the manifest, e.g. floor-01 (lowest) or floor-02; default floor-01
#     name     scene name used for the output files and by the launch files
#              (scene:=<name>); default quest3s_floor1
# Overrides (floor, passage and blocked-region fixes, maps/*.nav2.json) are used when one
# names this scan's map ID in its source_map_id.
#
#   src/aplc_navigation/scripts/gen_scan_scene.sh my_new_scan floor-01 newscan_floor1
#   colcon build --symlink-install
#   ros2 launch aplc_navigation live_route.launch.py scene:=newscan_floor1
#
# LIVE_CLEARANCE=0.18 also writes graphs/<name>_live_route.geojson for the live route view's
# smaller demo robot (live_route.launch.py uses it when present).
#
# Generated files: never edit them by hand, change the inputs and rerun this.
# Needs numpy, scipy and shapely (sudo apt install python3-shapely python3-scipy).
set -euo pipefail
REPO="$(cd "$(dirname "$0")/../../.." && pwd)"
cd "$REPO"
CAPTURE=${1:-quest3s_20261201T005435}
FLOOR=${2:-floor-01}
NAME=${3:-quest3s_floor1}
shift $(( $# < 3 ? $# : 3 ))   # anything after the name goes to gen_scene_route_graph.py (e.g. --node podium,22.1,-1.8)
export PYTHONPATH="$REPO/tools/scene_converter${PYTHONPATH:+:$PYTHONPATH}"

if [[ -f "$CAPTURE" ]]; then
  SRC="$CAPTURE"; CAPTURE=$(basename "$CAPTURE" .json); CAPTURE=${CAPTURE%.scene}
  # Captures saved by the Quest bridge: maps/captures/<capture id>/quest.scene.json
  [[ "$CAPTURE" == quest || "$CAPTURE" == quest.snapshot ]] && CAPTURE=$(basename "$(dirname "$SRC")")
elif [[ -f "maps/$CAPTURE.scene.json" ]]; then SRC="maps/$CAPTURE.scene.json"
elif [[ -f "maps/$CAPTURE.json" ]]; then SRC="maps/$CAPTURE.json"
else echo "no maps/$CAPTURE.scene.json or maps/$CAPTURE.json" >&2; exit 1; fi
SCENE="maps/$CAPTURE.scene.json"
if [[ "$SRC" != *.scene.json ]]; then
  echo "importing raw Quest snapshot $SRC -> $SCENE"
  [[ -e "$SCENE" ]] && { echo "$SCENE exists; remove it to re-import" >&2; exit 1; }
  python3 -m aplc_scene import-quest "$SRC" --output "$SCENE"
elif [[ "$SRC" != "$SCENE" ]]; then SCENE="$SRC"; fi

OUT=build/nav2-maps/$CAPTURE
OVERRIDES=()
MATCH=$(python3 - "$SCENE" <<'PY'
import glob, json, sys
map_id = json.load(open(sys.argv[1]))['map_id']
print(next((f for f in sorted(glob.glob('maps/*.nav2.json')) if json.load(open(f)).get('source_map_id') == map_id), ''))
PY
)
if [[ -n "$MATCH" ]]; then echo "overrides: $MATCH"; OVERRIDES=(--overrides "$MATCH"); else echo "overrides: none for this scan"; fi
rm -rf "$OUT"
python3 -m aplc_scene occupancy "$SCENE" "${OVERRIDES[@]}" --output "$OUT"

mkdir -p src/aplc_navigation/maps
cp "$OUT/$FLOOR.pgm" "src/aplc_navigation/maps/$NAME.pgm"
sed "s/^image: .*/image: $NAME.pgm/" "$OUT/$FLOOR.yaml" > "src/aplc_navigation/maps/$NAME.yaml"

rm -f "src/aplc_gazebo/worlds/$NAME.sdf"
python3 -m aplc_scene occupancy-world "$OUT/$FLOOR.yaml" --output "src/aplc_gazebo/worlds/$NAME.sdf"

python3 src/aplc_navigation/scripts/gen_scene_route_graph.py --maps "$OUT" --floor "$FLOOR.yaml" \
  --scene "$SCENE" -o "${NAME}_route.geojson" "$@"

# A second graph for the live route view (live_route.launch.py), which assumes a smaller
# robot than the APLC: LIVE_CLEARANCE is its half width plus a margin (m). Unset = none.
if [[ -n "${LIVE_CLEARANCE:-}" ]]; then
  echo "live route graph, clearance $LIVE_CLEARANCE m:"
  python3 src/aplc_navigation/scripts/gen_scene_route_graph.py --maps "$OUT" --floor "$FLOOR.yaml" \
    --scene "$SCENE" -o "${NAME}_live_route.geojson" --clearance "$LIVE_CLEARANCE" "$@"
fi
