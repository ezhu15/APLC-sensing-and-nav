"""Run the live launch with no map and exercise a Quest startup/reconnect over TCP."""
from copy import deepcopy
import json
from math import isclose
from pathlib import Path
import socket
import subprocess
import sys
from tempfile import TemporaryDirectory
import time

from aplc_scene.map import load_map
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


def connect(port):
    deadline = time.monotonic() + 10
    while True:
        try:
            return socket.create_connection(('127.0.0.1', port), timeout=2)
        except OSError:
            if time.monotonic() >= deadline:
                raise
            time.sleep(0.1)


def frame(message):
    return (json.dumps(message, separators=(',', ':')) + '\n').encode()


def main(snapshot_path, capture_dir):
    snapshot = json.loads(Path(snapshot_path).read_text())
    assert len(frame(snapshot)) > 65536, 'Use a capture large enough to span TCP reads'
    shifted_snapshot = deepcopy(snapshot)
    for room in shifted_snapshot['rooms']:
        room['world_transform']['translation'][0] += 100
        for anchor in room['anchors']:
            anchor['world_transform']['translation'][0] += 100
    proc = subprocess.Popen([
        'ros2', 'launch', 'aplc_scene_ros', 'view.launch.py', 'live:=true', 'rviz:=false',
        'pose_port:=15015', 'alignment_port:=15016', f'capture_dir:={capture_dir}',
    ])
    rclpy.init()
    node = rclpy.create_node('startup_scene_integration')
    poses, statuses, scenes, grids, floor_markers, floor_trails = [], [], [], [], [], []
    node.create_subscription(PoseStamped, 'quest/pose', poses.append, 10)
    node.create_subscription(String, 'quest/status', lambda m: statuses.append(json.loads(m.data)), 10)
    scene_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(MarkerArray, 'scene/markers', scenes.append, scene_qos)
    node.create_subscription(OccupancyGrid, 'quest/occupancy/map', grids.append, scene_qos)
    node.create_subscription(MarkerArray, 'quest/occupancy/markers', floor_markers.append, scene_qos)
    node.create_subscription(MarkerArray, 'quest/occupancy/trail', floor_trails.append, scene_qos)

    def wait_for(condition, refresh=None):
        deadline = time.monotonic() + 5
        next_refresh = 0
        while not condition():
            assert time.monotonic() < deadline, statuses[-1] if statuses else 'No bridge status'
            if refresh is not None and time.monotonic() >= next_refresh:
                refresh()
                next_refresh = time.monotonic() + 0.10
            rclpy.spin_once(node, timeout_sec=0.05)

    def status(expected):
        return bool(statuses and statuses[-1]['status'] == expected)

    def captured_snapshots():
        return {
            load_map(directory / 'quest.scene.json')['map_id']:
                json.loads((directory / 'quest.snapshot.json').read_text())
            for directory in capture_dir.glob('quest-*')
        }

    def scene(session, capture=snapshot):
        return frame(dict(type='quest_scene', version=1, session_id=session,
                          map_id='quest:' + session, snapshot=capture))

    def alignment(session, seq, offset):
        return frame(dict(type='anchor_alignment', version=1, session_id=session, sequence=seq,
                          timestamp_us=time.monotonic_ns() / 1000, ttl_seconds=2, map_id='quest:' + session,
                          parent_frame_id='map', child_frame_id='quest_world', valid=True, status='aligned',
                          transform=dict(position_m=[offset, 0, 0], orientation_xyzw=[0, 0, 0, 1]),
                          inlier_uuids=['a', 'b', 'c']))

    def pose(session, seq, position=(1, 0, 2)):
        return frame(dict(version=1, session_id=session, sequence=seq, frame_id='quest_world',
                          timestamp_us=time.monotonic_ns() / 1000, position=dict(zip('xyz', position)),
                          orientation=dict(x=0, y=0, z=0, w=1)))

    def arrow_at(x, y):
        return bool(floor_markers and any(
            marker.type == Marker.ARROW and marker.action == Marker.ADD and marker.ns == 'quest_on_floor'
            and isclose(marker.pose.position.x, x, abs_tol=1e-6)
            and isclose(marker.pose.position.y, y, abs_tol=1e-6) and marker.pose.position.z == 0.07
            for marker in floor_markers[-1].markers
        ))

    def occupancy(width, height):
        return bool(grids and (grids[-1].info.width, grids[-1].info.height) == (width, height))

    def arrow_cleared():
        return bool(floor_markers and floor_markers[-1].markers[0].action == Marker.DELETEALL)

    def trail_lines():
        if not floor_trails:
            return []
        return [marker for marker in floor_trails[-1].markers if marker.type == Marker.LINE_STRIP]

    def follow_floor(session, alignment_socket, pose_socket, sequences, position, size, offset=0):
        align_seq, pose_seq = sequences

        def refresh():
            nonlocal align_seq, pose_seq
            align_seq += 1
            pose_seq += 1
            alignment_socket.sendall(alignment(session, align_seq, offset))
            pose_socket.sendall(pose(session, pose_seq, position))

        x, y, _ = position
        wait_for(lambda: occupancy(*size) and arrow_at(x + offset, y), refresh)
        return align_seq, pose_seq

    try:
        with connect(15015) as pose_socket:
            with connect(15016) as alignment_socket:
                wait_for(lambda: status('waiting_scene'))
                pose_socket.sendall(pose('previous', 0))
                wait_for(lambda: status('waiting_scene') and statuses[-1]['received']['pose'] == 1)
                assert statuses[-1]['pose_age_seconds'] is not None
                alignment_socket.sendall(scene('first') + alignment('first', 0, 0))
                wait_for(lambda: bool(scenes))
                wait_for(lambda: captured_snapshots() == {'quest:first': snapshot})
                assert any(m.type == Marker.TRIANGLE_LIST and m.points for m in scenes[-1].markers)
                wait_for(lambda: status('pose_session_mismatch'))
                assert not poses
                pose_socket.sendall(pose('first', 1))
                wait_for(lambda: len(poses) == 1)
                assert poses[-1].header.frame_id == 'map' and poses[-1].pose.position.x == 1

                # Both levels cover the same XY. Start with a low mount on the
                # lower level and check that the arrow follows onto the upper level.
                x, y = 3.18, -3.40
                align_seq, pose_seq = follow_floor('first', alignment_socket, pose_socket, (0, 1),
                                                  (x, y, 0.20), (513, 835))
                assert grids[-1].header.frame_id == 'map' and set(grids[-1].data) == {-1, 0, 100}
                align_seq, pose_seq = follow_floor('first', alignment_socket, pose_socket, (align_seq, pose_seq),
                                                  (x + 0.05, y, 0.20), (513, 835))
                wait_for(lambda: any(isclose(point.x, x + 0.05) for line in trail_lines() for point in line.points))
                assert len(trail_lines()) == 1 and isclose(trail_lines()[0].points[0].x, x)
                assert all(point.z == 0.04 for point in trail_lines()[0].points)
                pose_seq += 1
                pose_socket.sendall(pose('first', pose_seq, (x, y, 5.60)))
                wait_for(arrow_cleared)
                assert trail_lines(), 'A missing floor cleared the recorded trail'
                align_seq, pose_seq = follow_floor('first', alignment_socket, pose_socket, (align_seq, pose_seq),
                                                  (x, y, 9.71), (201, 323))
                wait_for(lambda: not trail_lines())
                align_seq, pose_seq = follow_floor('first', alignment_socket, pose_socket, (align_seq, pose_seq),
                                                  (x + 0.10, y, 0.20), (513, 835))
                align_seq, pose_seq = follow_floor('first', alignment_socket, pose_socket, (align_seq, pose_seq),
                                                  (x + 0.15, y, 0.20), (513, 835))
                wait_for(lambda: len(trail_lines()) == 2)
                assert all(point.x < x + 0.10 for point in trail_lines()[0].points)
                assert isclose(trail_lines()[1].points[0].x, x + 0.10)

            wait_for(lambda: status('alignment_disconnected'))
            wait_for(arrow_cleared)
            with connect(15016) as alignment_socket:
                alignment_socket.sendall(scene('first') + alignment('first', align_seq + 1, 4))
                pose_socket.sendall(pose('first', pose_seq + 1))
                wait_for(lambda: len(poses) > 1 and poses[-1].pose.position.x == 5)
                assert len(scenes) == 1, 'Reconnect replaced the frozen map'
                assert len(list(capture_dir.iterdir())) == 1, 'Reconnect saved a duplicate capture'

        wait_for(lambda: status('alignment_disconnected'))
        with connect(15015) as pose_socket, connect(15016) as alignment_socket:
            alignment_socket.sendall(scene('second', shifted_snapshot) + alignment('second', 0, 8))
            wait_for(lambda: len(scenes) == 2)
            wait_for(lambda: captured_snapshots() == {'quest:first': snapshot, 'quest:second': shifted_snapshot})
            wait_for(lambda: occupancy(1, 1) and arrow_cleared())
            wait_for(lambda: not trail_lines())
            pose_socket.sendall(pose('second', 0))
            wait_for(lambda: poses[-1].pose.position.x == 9)
            wait_for(lambda: status('live') and statuses[-1]['map_id'] == 'quest:second')
            follow_floor('second', alignment_socket, pose_socket, (0, 0),
                         (x + 1 - 8, y, 1.61), (513, 835), offset=8)
            assert isclose(grids[-1].info.origin.position.x, -14.15, abs_tol=1e-6)
            assert statuses[-1]['rejected'] == 0
        print('PASS: startup geometry, floor selection, marker and trail, reconnect and map capture')
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    with TemporaryDirectory() as directory:
        main(sys.argv[1], Path(directory))
