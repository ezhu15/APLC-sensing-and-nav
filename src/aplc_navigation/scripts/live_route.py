#!/usr/bin/env python3
"""Plan a route through the route graph from the live Quest pose and guide a person who
moves the headset (or a chair carrying it) along it, acting as the robot's motors.

Global plan: the Route Server's path from the headset to the goal node (ComputeRoute with
the headset as the start pose), so it is the route the robot's Route Server would pick
from that spot. It stays fixed while you follow it and is re-planned from where you are
when you have been more than `off_route_replan` m off it for `off_route_time` s, or when
the goal changes.

Progress: where along the plan you are (m done, % done, m left), the route nodes reached
(passed along the plan or within `node_radius`) and the next node. Every event (plan,
re-plan, node reached, arrived, controller result) is published on /live_route/events.

Local plan: the plan is sent to Nav2's controller_server (FollowPath action), which runs
the robot's controller on the Quest pose (quest_base provides its TF and odometry) and
publishes the velocity it would command on /live_route/cmd_vel_suggested. Nothing drives:
the command is drawn as an arrow at the headset and turned into an instruction ("turn
left 40 deg", "forward 0.45 m/s"). The heading error between where the headset faces and
where the command goes is shown too. With use_controller false (or while the controller
is not running) a built-in pure-pursuit rule with the same limits stands in.

Inputs
  /quest/pose        PoseStamped, map frame (aplc_scene_ros quest_bridge)
  /quest/status      String (JSON); nothing is planned or shown unless "status" is "live"
  /scene/registration  live scene identity and landmarks for registering the saved graph
  /quest/occupancy/map  downloaded floor grid for line-of-sight checks (by default)
  /goal_pose         RViz "2D Goal Pose": the goal snaps to the nearest graph node
  /live_route/cmd_vel_suggested  TwistStamped from controller_server
  /lookahead_point   PointStamped, the controller's carrot (Regulated Pure Pursuit)
Outputs
  /live_route/path, /live_route/status (JSON), /live_route/events (JSON lines),
  /live_route/markers, /live_route/pose (level headset pose in the graph frame)
"""
import json
import math
import os

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, PointStamped, PoseStamped, TransformStamped, TwistStamped
from nav2_msgs.action import ComputeRoute, FollowPath
from nav_msgs.msg import OccupancyGrid, Path
from std_msgs.msg import ColorRGBA, String
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray


def load_graph(path):
    with open(path) as f:
        data = json.load(f)
    nodes, rooms, by_id, edges = {}, {}, {}, set()
    for feat in data['features']:
        p = feat['properties']
        if feat['geometry']['type'] == 'Point':
            meta = p.get('metadata', {})
            name = meta.get('name', str(p['id']))
            nodes[name] = (p['id'], *feat['geometry']['coordinates'][:2])
            by_id[p['id']] = name
            if 'room_uuid' in meta:
                rooms[name] = meta['room_uuid']
        elif 'startid' in p:
            edges.add((p['startid'], p['endid']))
    edges = sorted({tuple(sorted((by_id[a], by_id[b]))) for a, b in edges})
    return nodes, rooms, edges, data.get('aplc') or {}


# nav2_msgs/action/FollowPath error codes, as the person moving the headset should read them.
CONTROLLER_ERRORS = {
    100: 'controller error', 101: 'unknown controller', 102: 'no transform for the headset',
    103: 'path not usable from here', 104: 'would stop: collision ahead or no safe command',
    105: 'no progress', 106: 'no safe command', 107: 'controller too slow',
}


def fit_2d(src, dst):
    """Rigid 2D fit dst ~ R(yaw) src + t (Kabsch): (yaw, tx, ty, rms)."""
    n = len(src)
    sx, sy = sum(p[0] for p in src) / n, sum(p[1] for p in src) / n
    dx, dy = sum(p[0] for p in dst) / n, sum(p[1] for p in dst) / n
    a = sum((p[0] - sx) * (q[0] - dx) + (p[1] - sy) * (q[1] - dy) for p, q in zip(src, dst))
    b = sum((p[0] - sx) * (q[1] - dy) - (p[1] - sy) * (q[0] - dx) for p, q in zip(src, dst))
    yaw = math.atan2(b, a)
    c, s = math.cos(yaw), math.sin(yaw)
    tx, ty = dx - (c * sx - s * sy), dy - (s * sx + c * sy)
    rms = math.sqrt(sum((c * p[0] - s * p[1] + tx - q[0]) ** 2 + (s * p[0] + c * p[1] + ty - q[1]) ** 2
                        for p, q in zip(src, dst)) / n)
    return yaw, tx, ty, rms


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Polyline:
    """A 2D path with arc-length lookups."""

    def __init__(self, pts):
        self.pts = pts
        self.cum = [0.0]
        for a, b in zip(pts, pts[1:]):
            self.cum.append(self.cum[-1] + math.dist(a, b))
        self.length = self.cum[-1]

    def project(self, p, s_min=None):
        """(distance, arc length) of the closest point; with s_min, only from s_min - 0.5 m
        on, so a plan that doubles back doesn't jump you onto its other leg."""
        best = (math.inf, 0.0)
        for i, (a, b) in enumerate(zip(self.pts, self.pts[1:])):
            if s_min is not None and self.cum[i + 1] < s_min - 0.5:
                continue
            dx, dy = b[0] - a[0], b[1] - a[1]
            L = dx * dx + dy * dy
            t = 0.0 if L == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L))
            d = math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)
            if d < best[0]:
                best = (d, self.cum[i] + t * (self.cum[i + 1] - self.cum[i]))
        return best

    def at(self, s):
        s = max(0.0, min(self.length, s))
        for i in range(len(self.pts) - 1):
            if self.cum[i + 1] >= s:
                seg = self.cum[i + 1] - self.cum[i]
                t = 0.0 if seg == 0 else (s - self.cum[i]) / seg
                a, b = self.pts[i], self.pts[i + 1]
                return a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])
        return self.pts[-1]


class LiveRoute(Node):
    def __init__(self):
        super().__init__('live_route')
        default = os.path.join(get_package_share_directory('aplc_navigation'), 'graphs',
                               'quest3s_20261202_top_route.geojson')
        p = lambda name, value: self.declare_parameter(name, value).value
        self.graph_path = p('graph_filepath', default)
        self.goal = p('goal', '') or None
        self.frame = p('frame', 'route_map')
        self.use_live_grid = p('use_live_grid', True)
        self.off_route_replan = p('off_route_replan', 0.7)
        self.other_edge_time = p('other_edge_time', 1.5)    # s nearer another graph edge before re-planning
        self.sight_clearance = p('sight_clearance', 0.15)   # m: line-of-sight check on the floor map
        self.off_route_time = p('off_route_time', 1.0)
        self.node_radius = p('node_radius', 0.5)
        self.goal_tolerance = p('goal_tolerance', 0.25)
        self.pose_timeout = p('pose_timeout', 1.0)
        self.check_scene = p('check_scene', True)
        self.use_controller = p('use_controller', True)
        self.controller_id = p('controller_id', 'FollowPath')
        # Built-in pure pursuit (fallback): same limits as the controller config.
        self.lookahead = p('lookahead', 0.8)
        self.max_speed = p('max_speed', 0.5)
        self.rotate_threshold = p('rotate_threshold', 0.785)
        self.rotate_speed = p('rotate_speed', 0.8)
        self.min_radius = p('min_radius', 0.9)
        self.approach_dist = p('approach_dist', 0.6)
        self.nodes, self.rooms, self.edges, info = load_graph(self.graph_path)
        self.landmarks = info.get('landmarks') or {}
        self.source_map_id = info.get('source_map_id')
        self.has_floor_z = info.get('z') is not None
        self.floor_z = p('floor_z', float(info.get('z') or 0.0))
        if self.goal and self.goal not in self.nodes:
            self.get_logger().error(f'unknown goal {self.goal!r}; nodes: {", ".join(self.nodes)}')
            self.goal = None

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path_pub = self.create_publisher(Path, 'live_route/path', latched)
        self.status_pub = self.create_publisher(String, 'live_route/status', 10)
        self.event_pub = self.create_publisher(String, 'live_route/events', 50)
        self.marker_pub = self.create_publisher(MarkerArray, 'live_route/markers', 10)
        self.pose_pub = self.create_publisher(PoseStamped, 'live_route/pose', 10)
        self.scene_tf = StaticTransformBroadcaster(self)
        self.create_subscription(PoseStamped, 'quest/pose', self.on_pose, 10)
        self.create_subscription(String, 'quest/status', self.on_status, 10)
        self.create_subscription(String, 'scene/registration', self.on_scene, latched)
        self.create_subscription(PoseStamped, 'goal_pose', self.on_goal, 10)
        self.create_subscription(TwistStamped, 'live_route/cmd_vel_suggested', self.on_cmd, 10)
        self.create_subscription(PointStamped, 'lookahead_point', self.on_carrot, 10)
        map_topic = 'quest/occupancy/map' if self.use_live_grid else 'map'
        self.create_subscription(OccupancyGrid, map_topic, self.on_map, latched)
        self.guide_pub = self.create_publisher(TwistStamped, 'live_route/cmd_vel_guide', 10)
        self.grid = None                  # (free/clearance array, resolution, origin x, origin y)
        self.grid_stamp = None
        self.grid_frame = None
        self.live_floor = {}
        self.map_id = None
        self.scene = None
        self.registration = None          # yaw and translation from route_map to the live frame
        self.other_since = None
        self.route_edges = set()
        self.via = None
        self.route_client = ActionClient(self, ComputeRoute, 'compute_route')
        self.follow_client = ActionClient(self, FollowPath, 'follow_path')

        self.quest_status = None
        self.pose = None                  # (x, y, yaw) in the map frame
        self.pose_time = None
        self.scene_ok, self.scene_msg = None, 'no live scene received yet'
        self.plan = None                  # Polyline of the global plan
        self.plan_msg = None
        self.route = []                   # [(name, arc length along the plan)]
        self.reached = []
        self.progress = 0.0
        self.off = None
        self.off_since = None
        self.replans = 0
        self.replan_reason = 'start'
        self.pending = False
        self.follow_handle = None
        self.follow_sent = None           # plan_id sent to the controller
        self.plan_id = 0
        self.ctrl_cmd, self.ctrl_time = None, None
        self.ctrl_error, self.retry_at = None, None
        self.ctrl_seen = False            # the controller has answered at least once
        self.ctrl_carrot, self.carrot_time = None, None
        self.cmd = (0.0, 0.0)
        self.carrot = None
        self.source = 'none'
        self.instruction = ''
        self.heading_err = None
        self.state = 'waiting for the Quest'
        self.arrived_logged = False
        self.create_timer(0.1, self.tick)
        self.get_logger().info(f'{len(self.nodes)} graph nodes from {self.graph_path}; '
                               f'goal {self.goal or "(use 2D Goal Pose in RViz)"}')

    def event(self, kind, **kw):
        kw = dict(event=kind, t=round(self.get_clock().now().nanoseconds * 1e-9, 2), **kw)
        self.event_pub.publish(String(data=json.dumps(kw)))
        self.get_logger().info(json.dumps(kw))

    # ------------------------------------------------------------------ inputs
    def on_map(self, msg):
        """Floor map for line-of-sight checks: clearance (m) of each free cell."""
        import numpy as np
        from scipy.ndimage import distance_transform_edt
        w, h, res = msg.info.width, msg.info.height, msg.info.resolution
        self.grid_stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        self.grid_frame = msg.header.frame_id
        if w * h <= 1:
            self.grid = None
            return
        data = np.array(msg.data, dtype=np.int16).reshape(h, w)
        free = data == 0
        self.grid = (distance_transform_edt(free) * res, res, msg.info.origin.position.x, msg.info.origin.position.y)
        self.get_logger().info(f'floor map {w}x{h} at {res} m for line-of-sight checks')

    def clear_at(self, x, y):
        clear, res, ox, oy = self.grid
        if self.use_live_grid:
            yaw, tx, ty, _ = self.registration
            c, s = math.cos(yaw), math.sin(yaw)
            x, y = c * x - s * y + tx, s * x + c * y + ty
        r, c = math.floor((y - oy) / res), math.floor((x - ox) / res)
        if 0 <= r < clear.shape[0] and 0 <= c < clear.shape[1]:
            return clear[r, c]
        return 0.0

    def in_sight(self, a, b, need=None):
        """Straight line a -> b through free space (each cell at least `need` from an obstacle)."""
        if self.grid is None:
            return True
        need = self.sight_clearance if need is None else need
        n = max(2, int(math.dist(a, b) / (self.grid[1] / 2)) + 1)
        return all(self.clear_at(a[0] + (b[0] - a[0]) * i / (n - 1), a[1] + (b[1] - a[1]) * i / (n - 1)) >= need
                   for i in range(n))

    def start_node(self):
        """Nearest graph node in sight of the headset (never one behind a table row or wall)."""
        p = self.pose[:2]
        for name in sorted(self.nodes, key=lambda n: math.dist(self.nodes[n][1:], p)):
            if self.in_sight(p, self.nodes[name][1:]):
                return name
        return min(self.nodes, key=lambda n: math.dist(self.nodes[n][1:], p))

    def nearest_edge(self):
        """The graph edge nearest the headset whose nearest point is in sight: (edge, distance)."""
        p = self.pose[:2]
        best = (None, math.inf)
        for a, b in self.edges:
            d, t = Polyline([self.nodes[a][1:], self.nodes[b][1:]]).project(p)
            if d < best[1]:
                q = Polyline([self.nodes[a][1:], self.nodes[b][1:]]).at(t)
                if self.in_sight(p, q):
                    best = ((a, b), d)
        return best

    def on_status(self, msg):
        try:
            status = json.loads(msg.data)
            self.quest_status = status.get('status')
        except (ValueError, AttributeError):
            self.quest_status = None
            return
        self.live_floor = status.get('occupancy') or {}
        if self.map_id != status.get('map_id'):
            self.map_id = status.get('map_id')
            self.register_scene()

    def in_route_frame(self, x, y):
        yaw, tx, ty, _ = self.registration
        c, s = math.cos(yaw), math.sin(yaw)
        return c * (x - tx) + s * (y - ty), -s * (x - tx) + c * (y - ty)

    def on_pose(self, msg):
        if self.registration is None or self.quest_status != 'live':
            return
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if msg.header.frame_id != self.scene['frame_id'] or stamp < self.scene['stamp_ns']:
            return
        q = msg.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        x, y = self.in_route_frame(msg.pose.position.x, msg.pose.position.y)
        yaw = wrap(yaw - self.registration[0])
        self.pose = (x, y, yaw)
        self.pose_time = self.get_clock().now()
        pose = PoseStamped()
        pose.header.stamp, pose.header.frame_id = msg.header.stamp, self.frame
        pose.pose.position = Point(x=x, y=y, z=msg.pose.position.z - self.registration[3])
        pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.pose_pub.publish(pose)

    def on_cmd(self, msg):
        self.ctrl_cmd = (msg.twist.linear.x, msg.twist.angular.z)
        self.ctrl_time = self.get_clock().now()

    def on_carrot(self, msg):
        self.ctrl_carrot = (msg.point.x, msg.point.y, msg.header.frame_id)
        self.carrot_time = self.get_clock().now()

    def on_scene(self, msg):
        scene = json.loads(msg.data)
        if scene != self.scene:
            self.scene = scene
            self.register_scene()

    def register_scene(self):
        self.registration = None
        self.pose = self.pose_time = None
        self.scene_ok, self.scene_msg = None, 'waiting for the current Quest scene'
        self.drop_plan()
        if self.scene is None or self.scene['map_id'] != self.map_id:
            return

        # The graph and live grid are gravity-aligned. Fit XY and yaw, then check
        # the common height shift against the same anchors.
        live = {uid[:8]: p for uid, p in self.scene['landmarks'].items()}
        shared = sorted(live.keys() & self.landmarks.keys())
        transform, rms = (0.0, 0.0, 0.0, 0.0), 0.0
        if not self.check_scene or self.map_id == self.source_map_id:
            self.scene_msg = 'using the shared map frame'
        elif len(shared) >= 3:
            src = [self.landmarks[k] for k in shared]
            dst = [live[k] for k in shared]
            yaw, tx, ty, rms_xy = fit_2d(src, dst)
            offsets = [b[2] - a[2] for a, b in zip(src, dst) if len(a) >= 3]
            tz = sum(offsets) / len(offsets) if offsets else 0.0
            rms_z = math.sqrt(sum((z - tz) ** 2 for z in offsets) / len(offsets)) if offsets else 0.0
            rms = math.hypot(rms_xy, rms_z)
            transform = yaw, tx, ty, tz
            self.scene_msg = (f'registered graph to downloaded scene with {len(shared)} landmarks '
                              f'({rms:.3f} m RMS, yaw {math.degrees(yaw):.1f}°)')
            if not math.isfinite(rms) or rms > 0.15:
                self.scene_ok = False
                self.scene_msg = f'live landmarks do not fit the graph ({len(shared)} shared, {rms:.2f} m RMS)'
        elif self.landmarks:
            self.scene_ok = False
            self.scene_msg = f'only {len(shared)} shared landmarks; need three to align the graph'
        elif self.rooms and not set(self.rooms.values()).intersection(self.scene['rooms']):
            self.scene_ok = False
            self.scene_msg = 'none of the graph rooms are in the downloaded scene'
        else:
            self.scene_msg = 'using graph coordinates directly (graph has no registration landmarks)'

        if self.scene_ok is not False:
            self.scene_ok = True
            self.registration = transform
            yaw, tx, ty, tz = transform
            link = TransformStamped()
            link.header.stamp = self.get_clock().now().to_msg()
            link.header.frame_id, link.child_frame_id = self.scene['frame_id'], self.frame
            link.transform.translation.x = tx
            link.transform.translation.y = ty
            link.transform.translation.z = tz
            link.transform.rotation.z, link.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            if link.header.frame_id != link.child_frame_id:
                self.scene_tf.sendTransform(link)
            self.get_logger().info(self.scene_msg)
        else:
            self.get_logger().error(self.scene_msg)
        yaw, tx, ty, tz = transform
        self.event('scene_check', ok=self.scene_ok, landmarks=len(shared), map_id=self.map_id,
                   offset_m=[round(tx, 3), round(ty, 3), round(tz, 3)],
                   yaw_deg=round(math.degrees(yaw), 2), rms_m=round(rms, 3))

    def on_goal(self, msg):
        x, y = msg.pose.position.x, msg.pose.position.y
        if msg.header.frame_id and msg.header.frame_id != self.frame:
            if self.registration is None or msg.header.frame_id != self.scene['frame_id']:
                return
            x, y = self.in_route_frame(x, y)
        name = min(self.nodes, key=lambda n: math.hypot(self.nodes[n][1] - x, self.nodes[n][2] - y))
        self.event('goal', goal=name, clicked=[round(x, 2), round(y, 2)])
        self.goal = name
        self.replans, self.replan_reason = 0, 'new goal'
        self.drop_plan()

    # ------------------------------------------------------------------ global plan
    def live(self):
        if self.quest_status != 'live' or self.pose is None or self.pose_time is None:
            return False
        return (self.get_clock().now() - self.pose_time).nanoseconds * 1e-9 < self.pose_timeout

    def floor_problem(self):
        if not self.use_live_grid:
            return None
        if (self.grid is None or self.grid_frame != self.scene['frame_id'] or
                self.live_floor.get('status') != 'live' or
                self.grid_stamp != self.live_floor.get('grid_stamp_ns')):
            return 'waiting for the downloaded floor map'
        elevation = self.live_floor.get('elevation_m')
        if self.has_floor_z and (elevation is None or abs(elevation - self.registration[3] - self.floor_z) > 0.35):
            return 'the route graph is on another floor'
        return None

    def request_plan(self):
        if not self.route_client.server_is_ready():
            self.state = 'Route Server not ready'
            return
        # Start at the nearest node in sight of the headset (the Route Server's own choice is
        # the nearest node, which can be across a table row), by node IDs.
        start = self.start_node()
        req = ComputeRoute.Goal()
        req.use_start, req.use_poses = True, False
        req.start_id, req.goal_id = self.nodes[start][0], self.nodes[self.goal][0]
        self.pending = True
        self.plan_start = self.pose[:2]
        generation = self.plan_id
        self.route_client.send_goal_async(req).add_done_callback(lambda f: self.on_route_accepted(f, generation))

    def on_route_accepted(self, future, generation):
        handle = future.result()
        if not handle.accepted:
            self.pending = False
            self.state = 'Route Server rejected the request'
            return
        handle.get_result_async().add_done_callback(lambda f: self.on_route(f, generation))

    def on_route(self, future, generation):
        self.pending = False
        if generation != self.plan_id or not self.live() or self.floor_problem():
            return
        res = future.result()
        if res.status != 4:
            err = getattr(res.result, 'error_code', '?')
            self.event('no_route', goal=self.goal, error=err)
            self.state = f'no route (error {err})'
            return
        names = {nid: n for n, (nid, _, _) in self.nodes.items()}
        route = [names.get(n.nodeid, str(n.nodeid)) for n in res.result.route.nodes]
        # The Route Server may start its path at the next node when the start pose is
        # already along the first edge: the plan starts where the headset was.
        pts = [self.plan_start] + [self.nodes[route[0]][1:]] * bool(route) + \
            [(q.pose.position.x, q.pose.position.y) for q in res.result.path.poses]
        if route and math.dist(pts[-1], self.nodes[route[-1]][1:]) > 0.05:
            pts.append(self.nodes[route[-1]][1:])
        pts = [p for i, p in enumerate(pts) if i == 0 or math.dist(p, pts[i - 1]) > 1e-3]
        # Fill gaps (the join from the headset can be metres long) at the Route Server's
        # 5 cm spacing: Regulated Pure Pursuit crashed (segfault in transformGlobalPlan,
        # Jazzy) on a path with a multi-metre gap between two poses.
        dense = pts[:1]
        for a, b in zip(pts, pts[1:]):
            n = int(math.dist(a, b) / 0.05)
            dense += [(a[0] + (b[0] - a[0]) * k / (n + 1), a[1] + (b[1] - a[1]) * k / (n + 1)) for k in range(1, n + 1)]
            dense.append(b)
        pts = dense
        old = [n for n, _ in self.route]
        self.via = next((n for n in route if n.startswith('aisle') and n not in old), None) if old else None
        self.route_edges = {tuple(sorted(e)) for e in zip(route, route[1:])}
        self.other_since = None
        self.plan = Polyline(pts)
        self.route = [(n, self.plan.project(self.nodes[n][1:])[1]) for n in route]
        self.reached, self.progress, self.off_since, self.arrived_logged = [], 0.0, None, False
        self.retry_at = None
        self.plan_id += 1
        self.retry_at = None
        self.event('replan' if self.replans else 'plan', goal=self.goal, route=route,
                   length_m=round(self.plan.length, 2), reason=self.replan_reason, via=self.via)
        msg = Path()
        msg.header.frame_id = self.frame
        msg.header.stamp = self.get_clock().now().to_msg()
        for i, (x, y) in enumerate(pts):
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = x, y, self.floor_z + 0.08
            nx, ny = pts[min(i + 1, len(pts) - 1)]
            px, py = pts[max(i - 1, 0)]
            yaw = math.atan2(ny - py, nx - px)
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            msg.poses.append(ps)
        self.plan_msg = msg
        self.path_pub.publish(msg)
        if self.follow_sent is None or self.follow_handle is not None:
            self.send_follow()

    def send_follow(self):
        if not self.use_controller or self.plan_msg is None or not self.follow_client.server_is_ready():
            return
        if self.follow_handle is not None:
            # Never hand a running goal a new path (controller_server's "Passing new path to
            # controller" crashed Regulated Pure Pursuit, seen 2 December): cancel it and
            # send the new plan when the old goal has ended (on_follow_done).
            self.follow_handle.cancel_goal_async()
            self.follow_handle = None
            self.follow_sent = 'cancelling'
            return
        goal = FollowPath.Goal()
        # Only the part still ahead: the controller looks for the robot near the start of
        # the path (Regulated Pure Pursuit within max_robot_pose_search_dist).
        start = 0
        while start + 1 < len(self.plan.cum) and self.plan.cum[start + 1] < self.progress - 0.3:
            start += 1
        goal.path.header = self.plan_msg.header
        goal.path.poses = self.plan_msg.poses[start:]
        goal.controller_id = self.controller_id
        goal.goal_checker_id = 'goal_checker'
        goal.progress_checker_id = 'progress_checker'
        sent = self.plan_id
        self.follow_sent = sent
        fut = self.follow_client.send_goal_async(goal)
        fut.add_done_callback(lambda f: self.on_follow_accepted(f, sent))

    def on_follow_accepted(self, future, sent):
        handle = future.result()
        if not handle.accepted:
            self.event('controller_rejected')
            self.follow_sent = None
            self.retry_at = self.get_clock().now().nanoseconds * 1e-9 + 1.0
            return
        self.ctrl_seen = True
        if sent != self.plan_id:              # a newer plan arrived meanwhile
            handle.cancel_goal_async()
        else:
            self.follow_handle = handle
        handle.get_result_async().add_done_callback(lambda f: self.on_follow_done(f, sent))

    def on_follow_done(self, future, sent):
        res = future.result()
        if sent != self.plan_id:              # superseded: now send the current plan
            if self.follow_sent == 'cancelling' or self.follow_sent == sent:
                self.follow_sent = None
            return
        self.follow_handle = None
        err = getattr(res.result, 'error_code', 0)
        why = CONTROLLER_ERRORS.get(err, f'error {err}') if res.status != 4 else None
        if why != self.ctrl_error:
            self.event('controller_stopped' if why else 'controller_done', status=res.status, error=err, why=why)
        self.ctrl_error = why
        self.follow_sent = None         # tick() re-sends while there is a plan and you're not there
        self.retry_at = self.get_clock().now().nanoseconds * 1e-9 + (1.0 if why else 0.0)

    def drop_plan(self):
        self.plan, self.plan_msg, self.route, self.reached = None, None, [], []
        self.carrot, self.cmd, self.off = None, (0.0, 0.0), None
        self.plan_id += 1
        if self.follow_handle is not None:
            self.follow_handle.cancel_goal_async()
            self.follow_handle = None
            self.follow_sent = 'cancelling'
        empty = Path()
        empty.header.frame_id = self.frame
        self.path_pub.publish(empty)

    # ------------------------------------------------------------------ progress + local plan
    def fresh(self, stamp, limit=0.6):
        return stamp is not None and (self.get_clock().now() - stamp).nanoseconds * 1e-9 < limit

    def follow(self):
        x, y, yaw = self.pose
        self.off, s = self.plan.project((x, y), self.progress)
        self.progress = max(self.progress, s) if self.off < self.off_route_replan else s
        for name, s_node in self.route:
            if name not in self.reached and (self.progress >= s_node - 0.05 or
                                             math.dist((x, y), self.nodes[name][1:]) < self.node_radius):
                self.reached.append(name)
                self.event('node_reached', node=name, progress_m=round(self.progress, 2),
                           length_m=round(self.plan.length, 2))
        remaining = self.plan.length - self.progress
        if math.dist((x, y), self.nodes[self.goal][1:]) < self.goal_tolerance:
            self.state, self.cmd, self.carrot = 'arrived', (0.0, 0.0), None
            self.instruction, self.heading_err = f'arrived at {self.goal}', None
            if not self.arrived_logged:
                self.event('arrived', goal=self.goal, replans=self.replans)
                self.arrived_logged = True
            return
        self.state = 'following'
        now_s = self.get_clock().now().nanoseconds * 1e-9
        if (self.use_controller and self.follow_sent is None and self.plan_msg is not None
                and (self.retry_at is None or now_s >= self.retry_at)):
            self.send_follow()
        if self.use_controller and self.ctrl_error and not self.fresh(self.ctrl_time, 0.3):
            # The controller stopped (and will be asked again in a moment): the robot would stand.
            # Keep guiding along the path with the built-in rule, marked as such.
            self.source = 'built-in pure pursuit (controller stopped)'
            self.carrot = self.plan.at(self.progress + self.lookahead)
            self.cmd = self.pure_pursuit(x, y, yaw, remaining)
            dx, dy = self.carrot[0] - x, self.carrot[1] - y
            self.heading_err = wrap(math.atan2(dy, dx) - yaw)
            stop = f'robot {self.ctrl_error}' if self.ctrl_error.startswith('would') else f'controller: {self.ctrl_error}'
            self.instruction = f'{stop}; path: {self.describe(*self.cmd)}'
            return
        if self.use_controller and self.fresh(self.ctrl_time):
            if self.ctrl_error:
                self.event('controller_resumed')
                self.ctrl_error = None
            self.source = 'controller'
            self.cmd = self.ctrl_cmd
            if self.fresh(self.carrot_time) and self.ctrl_carrot[2] in ('', self.frame):
                self.carrot = self.ctrl_carrot[:2]
            elif self.fresh(self.carrot_time) and self.ctrl_carrot[2] == 'base_footprint':
                cx, cy, _ = self.ctrl_carrot     # Regulated Pure Pursuit gives it in the base frame
                self.carrot = (x + cx * math.cos(yaw) - cy * math.sin(yaw), y + cx * math.sin(yaw) + cy * math.cos(yaw))
            else:
                self.carrot = self.plan.at(self.progress + self.lookahead)
        elif self.use_controller and self.ctrl_seen:
            self.source = 'controller'
            self.cmd, self.carrot = (0.0, 0.0), self.plan.at(self.progress + self.lookahead)
            self.instruction = 'waiting for the controller'
            return
        else:
            self.source = 'built-in pure pursuit'
            self.carrot = self.plan.at(self.progress + self.lookahead)
            self.cmd = self.pure_pursuit(x, y, yaw, remaining)
        dx, dy = self.carrot[0] - x, self.carrot[1] - y
        self.heading_err = wrap(math.atan2(dy, dx) - yaw)
        self.instruction = self.describe(*self.cmd)

    def describe(self, v, w):
        err = self.heading_err or 0.0
        side = 'left' if err > 0 else 'right'
        if abs(v) < 0.02 and abs(w) > 0.05:
            return f'turn in place {"left" if w > 0 else "right"} ({abs(math.degrees(err)):.0f} deg to go)'
        if abs(v) < 0.02:
            return 'stop'
        turn = '' if abs(math.degrees(err)) < 8 else f', bear {side} {abs(math.degrees(err)):.0f} deg'
        return f'forward {v:.2f} m/s{turn}'

    def pure_pursuit(self, x, y, yaw, remaining):
        dx, dy = self.carrot[0] - x, self.carrot[1] - y
        err = wrap(math.atan2(dy, dx) - yaw)
        if abs(err) > self.rotate_threshold:
            return 0.0, math.copysign(self.rotate_speed, err)
        curvature = 2.0 * math.sin(err) / max(math.hypot(dx, dy), 1e-3)
        v = self.max_speed
        radius = abs(1.0 / curvature) if abs(curvature) > 1e-6 else math.inf
        if radius < self.min_radius:
            v *= radius / self.min_radius
        if remaining < self.approach_dist:
            v *= max(remaining / self.approach_dist, 0.1)
        v = max(v, 0.05)
        return v, v * curvature

    def tick(self):
        if self.scene_ok is False:
            self.state = 'scene mismatch'
        elif not self.live():
            self.state = f'Quest not live ({self.quest_status or "no status"})'
            self.cmd, self.carrot, self.instruction = (0.0, 0.0), None, ''
        elif problem := self.floor_problem():
            self.state = problem
            if self.plan is not None:
                self.drop_plan()
        elif self.goal is None:
            self.state = 'no goal: use 2D Goal Pose in RViz'
        elif self.plan is None:
            self.state = 'planning'
            if not self.pending:
                self.request_plan()
        else:
            self.follow()
            now = self.get_clock().now()
            if self.state != 'arrived' and self.off is not None and self.off > self.off_route_replan:
                self.off_since = self.off_since or now
                if (now - self.off_since).nanoseconds * 1e-9 > self.off_route_time and not self.pending:
                    self.replans += 1
                    self.replan_reason = f'{self.off:.1f} m off the route'
                    self.state = 'off route: re-planning'
                    self.request_plan()
            else:
                self.off_since = None
            # Taking another aisle: the nearest graph edge in sight is not on the route (and
            # nearer than the route) for other_edge_time s.
            if self.state == 'following' and self.route_edges and not self.pending:
                edge, d = self.nearest_edge()
                if edge is not None and tuple(sorted(edge)) not in self.route_edges and d + 0.15 < (self.off or 0.0):
                    self.other_since = self.other_since or now
                    if (now - self.other_since).nanoseconds * 1e-9 > self.other_edge_time:
                        self.replans += 1
                        self.replan_reason = f'nearer the {edge[0]} - {edge[1]} edge than the route'
                        self.state = 'another way: re-planning'
                        self.request_plan()
                else:
                    self.other_since = None
        self.publish()

    # ------------------------------------------------------------------ outputs
    def next_node(self):
        return next((n for n, _ in self.route if n not in self.reached), None)

    def publish(self):
        total = self.plan.length if self.plan else None
        nxt = self.next_node()
        status = dict(state=self.state, goal=self.goal, route=[n for n, _ in self.route], reached=self.reached,
                      next=nxt, progress_m=None if total is None else round(self.progress, 2),
                      length_m=None if total is None else round(total, 2),
                      percent=None if not total else round(100 * self.progress / total),
                      off_route_m=None if self.off is None else round(self.off, 2), replans=self.replans,
                      last_replan=self.replan_reason if self.replans else None, via=self.via,
                      cmd_v=round(self.cmd[0], 2), cmd_w=round(self.cmd[1], 2), command_source=self.source,
                      heading_error_deg=None if self.heading_err is None else round(math.degrees(self.heading_err)),
                      instruction=self.instruction, quest=self.quest_status, scene_check=self.scene_msg)
        self.status_pub.publish(String(data=json.dumps(status)))
        if self.plan is not None and self.pose is not None and self.live() and self.state == 'following':
            guide = TwistStamped()
            guide.header.stamp, guide.header.frame_id = self.get_clock().now().to_msg(), 'quest_headset'
            carrot = self.plan.at(self.progress + self.lookahead)
            keep = self.carrot
            self.carrot = carrot
            guide.twist.linear.x, guide.twist.angular.z = self.pure_pursuit(*self.pose, self.plan.length - self.progress)
            self.carrot = keep
            self.guide_pub.publish(guide)

        z = self.floor_z
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        if self.goal:
            _, gx, gy = self.nodes[self.goal]
            flag = self.marker(0, Marker.CYLINDER, (0.35, 0.35, 0.6), (0.1, 0.85, 0.3, 0.9))
            flag.pose.position = Point(x=gx, y=gy, z=z + 0.3)
            arr.markers.append(flag)
        if self.reached:
            done = self.marker(1, Marker.SPHERE_LIST, (0.36, 0.36, 0.36), (0.2, 0.9, 0.3, 1.0))
            done.points = [Point(x=self.nodes[n][1], y=self.nodes[n][2], z=z + 0.12) for n in self.reached]
            arr.markers.append(done)
        if nxt:
            ring = self.marker(2, Marker.CYLINDER, (0.8, 0.8, 0.03), (1.0, 0.85, 0.1, 0.9))
            ring.pose.position = Point(x=self.nodes[nxt][1], y=self.nodes[nxt][2], z=z + 0.02)
            arr.markers.append(ring)
        if self.plan is not None and self.progress > 0:    # the part of the plan already done
            done_path = self.marker(3, Marker.LINE_STRIP, (0.16, 0.16, 0.16), (0.2, 0.9, 0.3, 0.9))
            s = 0.0
            while s < self.progress:
                px, py = self.plan.at(s)
                done_path.points.append(Point(x=px, y=py, z=z + 0.1))
                s += 0.1
            px, py = self.plan.at(self.progress)
            done_path.points.append(Point(x=px, y=py, z=z + 0.1))
            if len(done_path.points) >= 2:
                arr.markers.append(done_path)
        if self.pose is not None and self.live():
            x, y, yaw = self.pose
            disc = self.marker(4, Marker.CYLINDER, (0.54, 0.54, 0.03), (0.2, 0.6, 1.0, 0.7))
            disc.pose.position = Point(x=x, y=y, z=z + 0.03)
            arr.markers.append(disc)
            facing = self.marker(5, Marker.ARROW, (0.6, 0.06, 0.06), (0.2, 0.6, 1.0, 1.0))
            facing.pose.position = Point(x=x, y=y, z=z + 0.2)
            facing.pose.orientation.z, facing.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            arr.markers.append(facing)
            v, w = self.cmd
            if self.carrot is not None:
                carrot = self.marker(6, Marker.SPHERE, (0.2, 0.2, 0.2), (1.0, 0.3, 0.9, 1.0))
                carrot.pose.position = Point(x=self.carrot[0], y=self.carrot[1], z=z + 0.15)
                arr.markers.append(carrot)
            if abs(v) > 0.01 or abs(w) > 0.01:
                # Big arrow: the direction the command drives, length = 2 s at the commanded speed
                # (a turn in place shows as a short arrow toward the side it turns).
                heading = yaw + (w * 0.5 if abs(v) > 0.01 else math.copysign(math.pi / 2, w))
                length = max(abs(v) * 2.0, 0.4)
                go = self.marker(7, Marker.ARROW, (0.08, 0.2, 0.25), (1.0, 0.3, 0.9, 1.0))
                go.points = [Point(x=x, y=y, z=z + 0.3),
                             Point(x=x + length * math.cos(heading), y=y + length * math.sin(heading), z=z + 0.3)]
                arr.markers.append(go)
                arc = self.marker(8, Marker.LINE_STRIP, (0.05, 0.05, 0.05), (1.0, 0.3, 0.9, 0.8))
                px, py, th = x, y, yaw
                for _ in range(21):        # the arc the command would drive in the next 2 s
                    arc.points.append(Point(x=px, y=py, z=z + 0.12))
                    px, py, th = px + v * 0.1 * math.cos(th), py + v * 0.1 * math.sin(th), th + w * 0.1
                arr.markers.append(arc)
        text = self.marker(9, Marker.TEXT_VIEW_FACING, (0.0, 0.0, 0.32), (1.0, 1.0, 1.0, 1.0))
        if self.state == 'following' and total:
            lines = ([f're-planned via {self.via}'] if self.via and self.replans else []) + [self.instruction,
                     f'{self.progress:.1f} of {total:.1f} m ({100 * self.progress / total:.0f}%) to {self.goal}, next {nxt}']
            if self.off and self.off > 0.3:
                lines.append(f'{self.off:.1f} m off route' + (', re-plan at 1.0 m' if self.off < self.off_route_replan else ''))
            text.text = '\n'.join(lines)
        else:
            text.text = self.instruction if self.state == 'arrived' else self.state
        anchor = self.pose[:2] if self.pose is not None else (self.nodes[self.goal][1:] if self.goal else (0.0, 0.0))
        text.pose.position = Point(x=anchor[0], y=anchor[1], z=z + 1.8)
        arr.markers.append(text)
        self.marker_pub.publish(arr)

    def marker(self, mid, mtype, scale, rgba):
        m = Marker()
        m.header.frame_id = self.frame
        m.ns, m.id, m.type, m.action = 'live_route', mid, mtype, Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = scale
        m.color = ColorRGBA(r=rgba[0], g=rgba[1], b=rgba[2], a=rgba[3])
        return m


def main():
    rclpy.init()
    node = LiveRoute()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
