"""Run the live launch with no map and exercise a Quest startup/reconnect over TCP."""
import json
from pathlib import Path
import socket
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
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


def main(snapshot_path):
    snapshot = json.loads(Path(snapshot_path).read_text())
    assert len(frame(snapshot)) > 65536, 'Use a capture large enough to span TCP reads'
    proc = subprocess.Popen([
        'ros2', 'launch', 'aplc_scene_ros', 'view.launch.py', 'live:=true', 'rviz:=false',
        'pose_port:=15015', 'alignment_port:=15016',
    ])
    rclpy.init()
    node = rclpy.create_node('startup_scene_integration')
    poses, statuses, scenes, samples = [], [], [], []
    markers, transforms = [], []
    node.create_subscription(PoseStamped, 'quest/pose', poses.append, 10)
    node.create_subscription(String, 'quest/pose_sample', lambda m: samples.append(json.loads(m.data)), 10)
    node.create_subscription(String, 'quest/status', lambda m: statuses.append(json.loads(m.data)), 10)
    node.create_subscription(MarkerArray, 'quest/markers', markers.append, 10)
    node.create_subscription(TFMessage, '/tf', transforms.append, 10)
    scene_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(MarkerArray, 'scene/markers', scenes.append, scene_qos)

    def wait_for(condition):
        deadline = time.monotonic() + 5
        while not condition():
            assert time.monotonic() < deadline, statuses[-1] if statuses else 'No bridge status'
            rclpy.spin_once(node, timeout_sec=0.05)

    def status(expected):
        return bool(statuses and statuses[-1]['status'] == expected)

    def scene(session):
        return frame(dict(type='quest_scene', version=1, session_id=session,
                          map_id='quest:' + session, snapshot=snapshot))

    def alignment(session, seq, offset, valid=True):
        return frame(dict(type='anchor_alignment', version=1, session_id=session, sequence=seq,
                          timestamp_us=time.monotonic_ns() / 1000, ttl_seconds=2, map_id='quest:' + session,
                          parent_frame_id='map', child_frame_id='quest_world', valid=valid,
                          status='aligned' if valid else 'insufficient_valid_anchors',
                          transform=dict(position_m=[offset, 0, 0], orientation_xyzw=[0, 0, 0, 1]),
                          inlier_uuids=['a', 'b', 'c']))

    def pose(session, seq, x=1):
        return frame(dict(version=1, session_id=session, sequence=seq, frame_id='quest_world',
                          timestamp_us=time.monotonic_ns() / 1000, position=dict(x=x, y=0, z=2),
                          orientation=dict(x=0, y=0, z=0, w=1)))

    try:
        with connect(15015) as pose_socket:
            with connect(15016) as alignment_socket:
                wait_for(lambda: status('waiting_scene'))
                pose_socket.sendall(pose('previous', 0))
                wait_for(lambda: status('waiting_scene') and statuses[-1]['received']['pose'] == 1)
                assert statuses[-1]['pose_age_seconds'] is not None
                wait_for(lambda: bool(samples))
                assert len(samples) == 1
                assert samples[-1]['session_id'] == 'previous' and not samples[-1]['aligned']
                assert samples[-1]['local_pose']['frame_id'] == 'quest_world'
                assert samples[-1]['map_pose'] is None
                alignment_socket.sendall(scene('first') + alignment('first', 0, 0))
                wait_for(lambda: bool(scenes))
                assert any(m.type == Marker.TRIANGLE_LIST and m.points for m in scenes[-1].markers)
                wait_for(lambda: status('pose_session_mismatch'))
                assert not poses
                pose_socket.sendall(pose('first', 1))
                wait_for(lambda: len(poses) == 1)
                assert poses[-1].header.frame_id == 'map' and poses[-1].pose.position.x == 1
                wait_for(lambda: samples[-1]['session_id'] == 'first')
                assert samples[-1]['aligned'] and samples[-1]['map_pose']['frame_id'] == 'map'

                alignment_socket.sendall(alignment('first', 1, 0, valid=False))
                wait_for(lambda: status('alignment_insufficient_valid_anchors'))
                pose_socket.sendall(pose('first', 2, x=2))
                wait_for(lambda: samples[-1]['sequence'] == 2)
                assert not samples[-1]['aligned'] and samples[-1]['map_pose'] is None
                assert samples[-1]['local_pose']['position_m'] == [2, 0, 2]
                wait_for(lambda: any(m.type == Marker.ARROW and m.pose.position.x == 2 and m.color.r == 1
                                     for m in markers[-1].markers))
                wait_for(lambda: any(t.child_frame_id == 'quest_headset_display' and t.transform.translation.x == 2
                                     for message in transforms for t in message.transforms))
                assert len(poses) == 1, 'Unaligned pose reached the map-only publisher'
                assert not any(t.child_frame_id == 'quest_headset' and t.transform.translation.x == 2
                               for message in transforms for t in message.transforms)
                wait_for(lambda: statuses[-1]['display_pose'] == 'unavailable')

            wait_for(lambda: status('alignment_disconnected'))
            with connect(15016) as alignment_socket:
                alignment_socket.sendall(scene('first') + alignment('first', 2, 4))
                wait_for(lambda: status('live') or status('pose_stale'))
                pose_socket.sendall(pose('first', 3))
                wait_for(lambda: len(poses) > 1 and poses[-1].pose.position.x == 5)
                wait_for(lambda: samples[-1]['sequence'] == 3)
                assert samples[-1]['aligned'] and samples[-1]['map_pose']['position_m'] == [5, 0, 2]
                assert len(scenes) == 1, 'Reconnect replaced the frozen map'

        wait_for(lambda: status('alignment_disconnected'))
        with connect(15015) as pose_socket, connect(15016) as alignment_socket:
            alignment_socket.sendall(scene('second') + alignment('second', 0, 8))
            wait_for(lambda: len(scenes) == 2)
            pose_socket.sendall(pose('second', 0))
            wait_for(lambda: poses[-1].pose.position.x == 9)
            wait_for(lambda: status('live') and statuses[-1]['map_id'] == 'quest:second')
            assert statuses[-1]['rejected'] == 0
        print('PASS: startup, estimated display poses, stale pose expiry, alignment recovery and reconnect')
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
    main(sys.argv[1])
