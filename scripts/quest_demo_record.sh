#!/usr/bin/env bash
# Record a live Quest tracking demo: screen video (every window) + ROS data, in one command.
#
#   bash scripts/quest_demo_record.sh [--minutes N] [--goal NAME] [--no-route] [--no-adb] [--countdown S] [--attach]
#
# --attach: the live view already runs (you started it yourself); skip steps 1-2 and just record
#           (the route planner is still started if it is not running yet).
#
# 1. starts the APLC app on the headset (USB: adb, keep awake, quest-network.py usb --restart)
# 2. starts the live view (view.launch.py live:=true pov:=false) and the route planner
#    (live_route.launch.py, goal --goal, default podium; --no-route leaves it out)
# 3. waits until /quest/status is "live" (or records the estimated pose after --wait-live seconds)
# 4. arranges the windows (wmctrl): route planner left half, 3D view top right, floor map bottom
#    right (with --no-route: 3D view left, floor map right); then counts down --countdown seconds
#    to put the headset on
# 5. records the whole screen (screen.mp4) and the Quest topics (rosbag) together
# 6. stops after --minutes N, or when you press Ctrl+C; everything is closed cleanly
# While recording, the screen is kept from blanking or locking and notification pop-ups are off;
# both are restored afterwards. The mouse pointer is not recorded; with the windows arranged, only
# their area is recorded (no dock or top bar).
#
# Output: demo_recordings/<date>_<time>/ in this repository (gitignored): screen.mp4, bag/, logs.
# Uses this repository's build (colcon build --symlink-install first); $APLC_WS selects another.
# Needs ffmpeg; wmctrl arranges the windows (sudo apt install wmctrl), else arrange them by hand.
# See docs/navigation/demo_recording.md.

set -u
WS="${APLC_WS:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
MINUTES=""
ROUTE=true
GOAL=podium
ADB=true
ATTACH=false
COUNTDOWN=10
WAIT_LIVE=180
# For testing only: another ffmpeg input instead of the screen, e.g. "-f lavfi -i testsrc".
VIDEO_SOURCE="${VIDEO_SOURCE:-}"

say()  { printf '\n==> %s\n' "$*"; }
fail() { printf '\nSTOP: %s\n' "$*" >&2; cleanup; exit 1; }

while [ $# -gt 0 ]; do
    case "$1" in
        --minutes)    MINUTES="$2"; shift 2 ;;
        --route)      ROUTE=true; shift ;;
        --no-route)   ROUTE=false; shift ;;
        --goal)       GOAL="$2"; shift 2 ;;
        --no-adb)     ADB=false; shift ;;
        --attach)     ATTACH=true; ADB=false; shift ;;
        --countdown)  COUNTDOWN="$2"; shift 2 ;;
        --wait-live)  WAIT_LIVE="$2"; shift 2 ;;
        -h|--help)    sed -n 2,25p "$0"; exit 0 ;;
        *) echo "Unknown option $1 (see --help)"; exit 1 ;;
    esac
done

OUT="$WS/demo_recordings/$(date +%Y%m%d_%H%M%S)"
VIEW_PID=""; ROUTE_PID=""; VIDEO_PID=""; BAG_PID=""; INHIBIT_PID=""; BANNERS=""; REGION=""

stop_group() {   # SIGINT a process group, wait up to $2 s, then SIGTERM/SIGKILL
    local pid="$1" wait_s="$2"
    [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null || return 0
    kill -INT -- "-$pid" 2>/dev/null
    for _ in $(seq $((wait_s * 2))); do kill -0 "$pid" 2>/dev/null || return 0; sleep 0.5; done
    kill -TERM -- "-$pid" 2>/dev/null; sleep 2; kill -KILL -- "-$pid" 2>/dev/null
}

cleanup() {
    trap - INT TERM
    if [ -n "$VIDEO_PID$BAG_PID" ]; then say "Stopping the recording ..."; fi
    stop_group "$VIDEO_PID" 10      # ffmpeg finishes the mp4 on SIGINT
    [ -n "$INHIBIT_PID" ] && kill "$INHIBIT_PID" 2>/dev/null
    [ -n "$BANNERS" ] && gsettings set org.gnome.desktop.notifications show-banners "$BANNERS" 2>/dev/null
    INHIBIT_PID=""; BANNERS=""
    stop_group "$BAG_PID" 15
    if [ -n "$VIEW_PID$ROUTE_PID" ]; then say "Stopping the views this script started ..."; fi
    stop_group "$ROUTE_PID" 15
    stop_group "$VIEW_PID" 15
    if [ -n "$VIDEO_PID$BAG_PID" ]; then
        echo "Saved in $OUT:"
        [ -f "$OUT/screen.mp4" ] && echo "  screen.mp4  $(du -h "$OUT/screen.mp4" | cut -f1)"
        [ -f "$OUT/bag/metadata.yaml" ] && echo "  bag/        $(du -sh "$OUT/bag" | cut -f1)  (replay: ros2 bag play $OUT/bag)"
    fi
}
trap 'cleanup; exit 0' INT TERM

# --------------------------------------------------------------------------- environment
[ -f "$WS/install/setup.bash" ] || fail "no build in $WS. Build it first: cd $WS && colcon build --symlink-install"
PATH="$(printf '%s' "$PATH" | tr ':' '\n' | grep -v -e miniforge -e anaconda -e conda | paste -sd:)"
set +u; source /opt/ros/jazzy/setup.bash; source "$WS/install/setup.bash"; set -u
[ -n "${DISPLAY:-}" ] || [ -n "$VIDEO_SOURCE" ] || fail "no display: run this in a terminal on the laptop's desktop."
$ATTACH || for port in 5005 5006; do
    ss -ltn 2>/dev/null | grep -qE "[:.]$port\s" && fail "port $port is in use: another Quest bridge is running. Close it (Ctrl+C in its terminal)."
done
mkdir -p "$OUT"

# --------------------------------------------------------------------------- 1. headset app
if $ADB; then
    say "Starting the APLC app on the headset (USB)"
    N=$(adb devices 2>/dev/null | tail -n +2 | grep -c $'\tdevice$' || true)
    adb devices 2>/dev/null | grep -q unauthorized && fail "the headset has not allowed USB debugging: put it on and accept the prompt."
    [ "$N" -eq 1 ] || fail "need exactly one headset on USB (found $N). Check the cable and USB debugging, or use --no-adb if the app already runs."
    adb shell am broadcast -a com.oculus.vrpowermanager.prox_close >/dev/null 2>&1 && echo "Keep-awake set (until the headset reboots)."
    python3 "$WS/scripts/quest-network.py" usb --restart >/dev/null || fail "could not restart the APLC app (is it installed?)."
    echo "App restarted. Put the headset on inside the scanned area; allow Spatial Data if asked."
fi

# --------------------------------------------------------------------------- 2. live view
if ! $ATTACH; then
    say "Starting the live view (3D view and floor map)"
    set -m
    ros2 launch aplc_scene_ros view.launch.py live:=true pov:=false > "$OUT/view_launch.log" 2>&1 &
    VIEW_PID=$!
    set +m
    sleep 3
    kill -0 "$VIEW_PID" 2>/dev/null || fail "the live view did not start; see $OUT/view_launch.log"
else
    say "Using the live view that is already running (--attach)"
fi
if $ROUTE; then
    if pgrep -u "$USER" -f "aplc_navigation live_route.launch.py" >/dev/null; then
        echo "The route planner is already running; using it."
    else
        say "Starting the route planner (goal: $GOAL)"
        set -m
        ros2 launch aplc_navigation live_route.launch.py goal:="$GOAL" > "$OUT/live_route_launch.log" 2>&1 &
        ROUTE_PID=$!
        set +m
        sleep 3
        kill -0 "$ROUTE_PID" 2>/dev/null || fail "the route planner did not start; see $OUT/live_route_launch.log"
    fi
fi

# --------------------------------------------------------------------------- 3. wait for live
say "Waiting for the headset to be live (up to $WAIT_LIVE s; Ctrl+C to give up)"
START=$SECONDS; LAST=""; STATUS=""
while [ $((SECONDS - START)) -lt "$WAIT_LIVE" ]; do
    RAW="$(timeout 5 ros2 topic echo --once /quest/status std_msgs/msg/String --field data 2>/dev/null)"
    STATUS="$(printf '%s' "$RAW" | tr -d '\\' | grep -oE '"status": *"[a-z_]+"' | head -1 | sed -E 's/.*"([a-z_]+)"$/\1/')"
    if [ -n "$STATUS" ] && [ "$STATUS" != "$LAST" ]; then
        printf '  %3d s  %s\n' $((SECONDS - START)) "$STATUS"; LAST="$STATUS"
    fi
    [ "$STATUS" = "live" ] && break
    sleep 1
done
if [ "$STATUS" != "live" ]; then
    echo "Not live after $WAIT_LIVE s (status: ${STATUS:-no status}). Recording anyway: the view shows the estimated"
    echo "(amber) headset pose if poses arrive, and /quest/pose_sample records it."
fi

# --------------------------------------------------------------------------- 4. windows + countdown
wait_window() {   # wait up to $2 s for a window whose title contains $1
    for _ in $(seq "$2"); do wmctrl -l 2>/dev/null | grep -qiF "$1" && return 0; sleep 1; done; return 1
}
place() {         # place the window titled *$1* at x y w h, unmaximized
    wmctrl -r "$1" -b remove,maximized_vert,maximized_horz 2>/dev/null
    wmctrl -r "$1" -b remove,fullscreen 2>/dev/null
    wmctrl -r "$1" -e "0,$2,$3,$4,$5" 2>/dev/null
}
if command -v wmctrl >/dev/null && [ -z "$VIDEO_SOURCE" ]; then
    say "Arranging the windows"
    # Usable area below GNOME's top bar, from the current desktop's work area.
    WA="$(wmctrl -d | awk '$2=="*"{for(i=1;i<=NF;i++) if($i=="WA:"){print $(i+1), $(i+2)}}')"
    AX="${WA%%,*}"; AY="$(echo "$WA" | cut -d' ' -f1 | cut -d, -f2)"
    AW="$(echo "$WA" | cut -d' ' -f2 | cut -dx -f1)"; AH="$(echo "$WA" | cut -d' ' -f2 | cut -dx -f2)"
    : "${AX:=0}" "${AY:=0}" "${AW:=1920}" "${AH:=1200}"
    HALF=$((AW / 2))
    WINDOWS=(scene.rviz occupancy_live.rviz); $ROUTE && WINDOWS+=(live_route.rviz)
    for w in "${WINDOWS[@]}"; do wait_window "$w" 40 || echo "  window '$w' did not appear (skipped)"; done
    sleep 2   # let RViz finish laying out its own window first
    if $ROUTE; then   # route planner big on the left; 3D view top right, floor map bottom right
        place live_route.rviz "$AX" "$AY" "$HALF" "$AH"
        place scene.rviz $((AX + HALF)) "$AY" $((AW - HALF)) $((AH / 2))
        place occupancy_live.rviz $((AX + HALF)) $((AY + AH / 2)) $((AW - HALF)) $((AH - AH / 2))
    else
        place scene.rviz "$AX" "$AY" "$HALF" "$AH"
        place occupancy_live.rviz $((AX + HALF)) "$AY" $((AW - HALF)) "$AH"
    fi
    for w in "${WINDOWS[@]}"; do wmctrl -a "$w" 2>/dev/null; done   # raise them above this terminal
    echo "  ${WINDOWS[*]} arranged"
    # Record just this area (the windows), not the dock or top bar; even size for the video encoder.
    REGION="$((AW / 2 * 2))x$((AH / 2 * 2))+${AX},${AY}"
    MSG="Recording starts in $COUNTDOWN s: put the headset on"
else
    [ -z "$VIDEO_SOURCE" ] && echo "(wmctrl is not installed: arrange the windows yourself. To automate it: sudo apt install wmctrl)"
    MSG="Recording starts in $COUNTDOWN s: arrange the windows now (Super + Left / Right), then put the headset on"
fi
say "$MSG"
for i in $(seq "$COUNTDOWN" -1 1); do printf '  %d\r' "$i"; sleep 1; done

# --------------------------------------------------------------------------- 5. record
# Keep the screen awake and notification pop-ups out of the video while recording.
if command -v gnome-session-inhibit >/dev/null && [ -z "$VIDEO_SOURCE" ]; then
    gnome-session-inhibit --inhibit idle --reason "Recording a Quest demo" sleep infinity >/dev/null 2>&1 &
    INHIBIT_PID=$!
fi
if [ -z "$VIDEO_SOURCE" ] && BANNERS="$(gsettings get org.gnome.desktop.notifications show-banners 2>/dev/null)"; then
    gsettings set org.gnome.desktop.notifications show-banners false 2>/dev/null
fi
SIZE="$(xrandr 2>/dev/null | awk '/\*/{print $1; exit}')"
if [ -n "$VIDEO_SOURCE" ]; then
    INPUT=($VIDEO_SOURCE)
elif [ -n "$REGION" ]; then   # only the arranged windows
    SIZE="${REGION%%+*}"
    INPUT=(-f x11grab -draw_mouse 0 -framerate 30 -video_size "$SIZE" -i "$DISPLAY+${REGION#*+}")
else                           # whole screen
    INPUT=(-f x11grab -draw_mouse 0 -framerate 30 -video_size "${SIZE:-1920x1080}" -i "$DISPLAY")
fi
set -m
ffmpeg -nostdin -loglevel error "${INPUT[@]}" -c:v libx264 -preset veryfast -crf 23 -pix_fmt yuv420p \
    "$OUT/screen.mp4" > "$OUT/ffmpeg.log" 2>&1 &
VIDEO_PID=$!
ros2 bag record -s mcap -o "$OUT/bag" /quest/pose /quest/pose_sample /quest/status /tf /tf_static \
    /scene/markers /scene/registration /quest/path /quest/trail /quest/markers \
    /quest/occupancy/map /quest/occupancy/markers /quest/occupancy/trail \
    /live_route/path /live_route/pose /live_route/status /live_route/events /live_route/markers \
    /live_route/cmd_vel_suggested /live_route/cmd_vel_guide /lookahead_point /local_plan > "$OUT/bag.log" 2>&1 &
BAG_PID=$!
set +m
sleep 2
kill -0 "$VIDEO_PID" 2>/dev/null || fail "screen recording did not start; see $OUT/ffmpeg.log"
kill -0 "$BAG_PID" 2>/dev/null || fail "ros2 bag record did not start; see $OUT/bag.log"
say "RECORDING (screen ${SIZE:-?} + Quest data) to $OUT"
if [ -n "$MINUTES" ]; then echo "Stops by itself after $MINUTES min, or press Ctrl+C."; else echo "Press Ctrl+C to stop."; fi

# --------------------------------------------------------------------------- 6. until done
REC_START=$SECONDS
while true; do
    sleep 1
    EL=$((SECONDS - REC_START))
    [ $((EL % 30)) -eq 0 ] && echo "  recording: ${EL} s"
    if [ -n "$MINUTES" ] && awk "BEGIN{exit !($EL >= $MINUTES * 60)}"; then break; fi
    kill -0 "$VIDEO_PID" 2>/dev/null || { echo "Screen recording stopped unexpectedly; see $OUT/ffmpeg.log"; break; }
done
cleanup
