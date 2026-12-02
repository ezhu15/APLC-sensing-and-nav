#!/usr/bin/env bash
set -euo pipefail
repo_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
renderer=auto
quest_network=false
live=false
occupancy_map=
detach=false
while [[ $# -gt 0 ]]; do
  case "$1" in
    --renderer) renderer="${2:?Provide auto, software, mesa, or nvidia}"; shift 2 ;;
    --quest-network) quest_network=true; shift ;;
    --live) live=true; quest_network=true; shift ;;
    --occupancy) occupancy_map="${2:?Provide a Nav2 floor YAML path}"; shift 2 ;;
    --detach) detach=true; shift ;;
    --help|-h)
      echo "Usage: $0 [--renderer auto|software|mesa|nvidia] [--quest-network | --live | --occupancy FLOOR.yaml [--detach]] [ROS launch arguments]"
      echo "--quest-network publishes receiver TCP ports 5005/5006; a receiver must also be running."
      echo "--live starts the ROS Quest bridge and publishes both receiver ports."
      echo "--occupancy starts the map server and RViz for a floor YAML in this workspace."
      echo "--detach leaves the occupancy viewer running in Docker."
      exit 0 ;;
    *) break ;;
  esac
done
if [[ -n "$occupancy_map" ]]; then
  if [[ "$quest_network" == true ]]; then
    echo 'Choose either the Quest viewer or the occupancy viewer.' >&2
    exit 1
  fi
  map_file="$(realpath -e -- "$occupancy_map")"
  if [[ "$map_file" != "$repo_dir/"* || ! -f "$map_file" ||
        ( "$map_file" != *.yaml && "$map_file" != *.yml ) ]]; then
    echo 'Select a Nav2 floor YAML file inside the repository.' >&2
    exit 1
  fi
  export APLC_DOCKER_RUN_NAME=aplc-occupancy-rviz APLC_DOCKER_RUN_DETACH="$detach"
  exec bash "$repo_dir/scripts/docker-gazebo.sh" --renderer "$renderer" \
    bash -c 'set -e; source /opt/ros/jazzy/setup.bash; exec ros2 launch /ws/src/aplc_scene_ros/launch/occupancy_view.launch.py "$@"' \
    bash "map:=/ws/${map_file#"$repo_dir/"}" "$@"
fi
if [[ "$detach" == true ]]; then
  echo 'Use --detach with --occupancy.' >&2
  exit 1
fi
if [[ "$quest_network" == true ]]; then
  if [[ -n "${APLC_GAZEBO_COMPOSE_OVERRIDE:-}" ]]; then
    echo 'Unset APLC_GAZEBO_COMPOSE_OVERRIDE before using --quest-network.' >&2
    exit 1
  fi
  export APLC_GAZEBO_COMPOSE_OVERRIDE="$repo_dir/docker/compose.quest-network.yml"
  export APLC_DOCKER_SERVICE_PORTS=true
fi
if [[ "$live" == true ]]; then set -- "$@" live:=true; fi
exec bash "$repo_dir/scripts/docker-gazebo.sh" --renderer "$renderer" \
  bash -c 'set -e; source /ws/install/setup.bash; exec ros2 launch aplc_scene_ros view.launch.py "$@"' bash "$@"
