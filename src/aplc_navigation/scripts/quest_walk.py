#!/usr/bin/env python3
"""Pretend to be the Quest: stream a startup scene, alignment and a walking headset pose
to aplc_scene_ros quest_bridge over TCP, so live_route can be tried without a headset.

  quest_walk                                     # default capture and walk, couch room -> podium
  quest_walk --scene maps/20261201T005435.json --floor-z 0.006 --waypoints "3.1,-4.2 3.2,-9.6"

The scene is the raw Quest snapshot (the file the portable scene was imported from), sent
the way the Quest app sends it at startup. The alignment is the identity, so the headset
positions given here are map coordinates. The headset walks the waypoints at --speed
(m/s) at --height above the floor, facing its direction of travel, then stands at the
last one until Ctrl+C. Ports default to the bridge's (5005 pose, 5006 scene/alignment).

--obey: start at the first waypoint facing --yaw and move the way the controller says
(/live_route/cmd_vel_suggested from live_route.launch.py, or live_route's path guide
/live_route/cmd_vel_guide while the controller has stopped), like a person following the
arrow, scaled by --gain. --detour "T,D,H ..." ignores it for D seconds from T (seconds
after the first command) and walks at --speed in map heading H (degrees) instead, to
test re-planning:
  quest_walk --scene maps/20261201T005435.json --obey --yaw -90 --detour "8,5,0"
"""
import argparse
import json
import math
import socket
import time
import uuid
from pathlib import Path

# Top floor of the 2 December capture: couch room (room_a) -> doorway -> along an aisle
# -> podium.
DEFAULT_SCENE = 'maps/captures/quest-20261202T231147Z-y02edufi/quest.snapshot.json'
DEFAULT_WALK = '3.62,-1.18 10.1,0.27 11.2,0.02 12.29,-1.05 15.78,-2.93 18.1,-2.2 20.6,-1.85 22.12,-1.73'


def frame(message):
    return (json.dumps(message, separators=(',', ':')) + '\n').encode()


def connect(port, host):
    deadline = time.monotonic() + 20
    while True:
        try:
            return socket.create_connection((host, port), timeout=2)
        except OSError:
            if time.monotonic() > deadline:
                raise
            time.sleep(0.2)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--scene', default=DEFAULT_SCENE, help='raw Quest snapshot JSON, path from the repository root')
    ap.add_argument('--waypoints', default=DEFAULT_WALK, help='"x,y x,y ..." in map coordinates')
    ap.add_argument('--speed', type=float, default=0.6)
    ap.add_argument('--height', type=float, default=1.2, help='headset height above the floor (m)')
    ap.add_argument('--floor-z', type=float, default=0.27)
    ap.add_argument('--rate', type=float, default=20.0)
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--pose-port', type=int, default=5005)
    ap.add_argument('--alignment-port', type=int, default=5006)
    ap.add_argument('--obey', action='store_true', help='follow /live_route/cmd_vel_suggested')
    ap.add_argument('--yaw', type=float, default=0.0, help='start heading with --obey (deg)')
    ap.add_argument('--gain', type=float, default=1.0, help='fraction of the commanded speed to move')
    ap.add_argument('--detour', default='', help='"T,D,H ..." with --obey: walk heading H deg for D s from T s')
    ap.add_argument('--duration', type=float, default=0.0, help='stop after this many seconds (0 = never)')
    a = ap.parse_args()
    cmd = [None]
    if a.obey:
        import threading
        import rclpy
        from geometry_msgs.msg import TwistStamped
        rclpy.init()
        node = rclpy.create_node('quest_walk')
        node.create_subscription(TwistStamped, 'live_route/cmd_vel_suggested',
                                 lambda m: cmd.__setitem__(0, (m.twist.linear.x, m.twist.angular.z, time.monotonic())), 10)
        guide = [None]   # live_route's path guide, used while the controller has stopped
        node.create_subscription(TwistStamped, 'live_route/cmd_vel_guide',
                                 lambda m: guide.__setitem__(0, (m.twist.linear.x, m.twist.angular.z, time.monotonic())), 10)
        threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    detours = [tuple(map(float, d.split(','))) for d in a.detour.split()]

    snapshot = json.loads(Path(a.scene).read_text())
    points = [tuple(map(float, p.split(','))) for p in a.waypoints.split()]
    session = 'walk-' + uuid.uuid4().hex[:8]
    map_id = 'quest:' + session
    z = a.floor_z + a.height

    def alignment(seq):
        return frame(dict(type='anchor_alignment', version=1, session_id=session, sequence=seq,
                          timestamp_us=time.monotonic_ns() / 1000, ttl_seconds=2, map_id=map_id,
                          parent_frame_id='map', child_frame_id='quest_world', valid=True, status='aligned',
                          transform=dict(position_m=[0, 0, 0], orientation_xyzw=[0, 0, 0, 1]),
                          inlier_uuids=['a', 'b', 'c']))

    def pose(seq, x, y, yaw):
        return frame(dict(version=1, session_id=session, sequence=seq, frame_id='quest_world',
                          timestamp_us=time.monotonic_ns() / 1000, position=dict(x=x, y=y, z=z),
                          orientation=dict(x=0, y=0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))))

    with connect(a.pose_port, a.host) as pose_sock, connect(a.alignment_port, a.host) as align_sock:
        align_sock.sendall(frame(dict(type='quest_scene', version=1, session_id=session, map_id=map_id,
                                      snapshot=snapshot)) + alignment(0))
        print(f'session {session}: scene sent, walking {len(points)} waypoints at {a.speed} m/s')
        seq, aseq, last_align = 0, 0, time.monotonic()
        x, y = points[0]
        yaw = math.atan2(points[1][1] - y, points[1][0] - x) if len(points) > 1 else 0.0
        if a.obey:
            yaw = math.radians(a.yaw)
        target = 1
        dt = 1.0 / a.rate
        t_start, t_first, detouring = time.monotonic(), None, None
        try:
            while not a.duration or time.monotonic() - t_start < a.duration:
                if a.obey:
                    c = cmd[0]
                    if (c is None or time.monotonic() - c[2] > 0.5 or (abs(c[0]) < 0.01 and abs(c[1]) < 0.01)) \
                            and guide[0] is not None and time.monotonic() - guide[0][2] < 0.5:
                        c = guide[0]
                    if c is not None and t_first is None:
                        t_first = time.monotonic()
                    el = time.monotonic() - t_first if t_first else 0.0
                    det = next((d for d in detours if d[0] <= el < d[0] + d[1]), None)
                    if det != detouring:
                        print(f'{el:5.1f} s: ' + (f'detour, heading {det[2]:.0f} deg for {det[1]:.0f} s' if det else 'following the command'))
                        detouring = det
                    if det:
                        yaw = math.radians(det[2])
                        x, y = x + a.speed * dt * math.cos(yaw), y + a.speed * dt * math.sin(yaw)
                    elif c is not None and time.monotonic() - c[2] < 0.5:
                        v, w = c[0] * a.gain, c[1] * a.gain
                        yaw += w * dt
                        x, y = x + v * dt * math.cos(yaw), y + v * dt * math.sin(yaw)
                elif target < len(points):
                    tx, ty = points[target]
                    d = math.hypot(tx - x, ty - y)
                    step = a.speed * dt
                    if d <= step:
                        x, y = tx, ty
                        print(f'at waypoint {target}: ({x:.2f}, {y:.2f})')
                        target += 1
                    else:
                        yaw = math.atan2(ty - y, tx - x)
                        x, y = x + (tx - x) * step / d, y + (ty - y) * step / d
                seq += 1
                pose_sock.sendall(pose(seq, x, y, yaw))
                if time.monotonic() - last_align > 0.5:
                    aseq += 1
                    align_sock.sendall(alignment(aseq))
                    last_align = time.monotonic()
                time.sleep(dt)
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
