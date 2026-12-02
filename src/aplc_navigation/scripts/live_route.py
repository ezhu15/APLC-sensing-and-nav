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
  /scene/markers     live Quest scene; its room labels are checked against the graph's
                     rooms, and if none match (another scan, another frame) nothing is planned
  /goal_pose         RViz "2D Goal Pose": the goal snaps to the nearest graph node
  /live_route/cmd_vel_suggested  TwistStamped from controller_server
  /lookahead_point   PointStamped, the controller's carrot (Regulated Pure Pursuit)
Outputs
  /live_route/path, /live_route/status (JSON), /live_route/events (JSON lines),
  /live_route/markers
"""
import json
import math
import os

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, PointStamped, PoseStamped, TwistStamped
from nav2_msgs.action import ComputeRoute, FollowPath
from nav_msgs.msg import Path
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray


def load_graph(path):
    with open(path) as f:
        data = json.load(f)
    nodes, rooms = {}, {}
    for feat in data['features']:
        if feat['geometry']['type'] == 'Point':
            p = feat['properties']
            meta = p.get('metadata', {})
            name = meta.get('name', str(p['id']))
            nodes[name] = (p['id'], *feat['geometry']['coordinates'][:2])
            if 'room_uuid' in meta:
                rooms[name] = meta['room_uuid']
    return nodes, rooms, data.get('aplc') or {}


# nav2_msgs/action/FollowPath error codes, as the person moving the headset should read them.
CONTROLLER_ERRORS = {
    100: 'controller error', 101: 'unknown controller', 102: 'no transform for the headset',
    103: 'path not usable from here', 104: 'would stop: collision ahead or no safe command',
    105: 'no progress', 106: 'no safe command', 107: 'controller too slow',
}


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
                               'quest3s_floor1_route.geojson')
        p = lambda name, value: self.declare_parameter(name, value).value
        self.graph_path = p('graph_filepath', default)
        self.goal = p('goal', '') or None
        self.frame = p('frame', 'map')
        self.off_route_replan = p('off_route_replan', 1.0)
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
        self.nodes, self.rooms, info = load_graph(self.graph_path)
        self.floor_z = p('floor_z', float(info.get('z') or 0.0))
        if self.goal and self.goal not in self.nodes:
            self.get_logger().error(f'unknown goal {self.goal!r}; nodes: {", ".join(self.nodes)}')
            self.goal = None

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path_pub = self.create_publisher(Path, 'live_route/path', latched)
        self.status_pub = self.create_publisher(String, 'live_route/status', 10)
        self.event_pub = self.create_publisher(String, 'live_route/events', 50)
        self.marker_pub = self.create_publisher(MarkerArray, 'live_route/markers', 10)
        self.create_subscription(PoseStamped, 'quest/pose', self.on_pose, 10)
        self.create_subscription(String, 'quest/status', self.on_status, 10)
        self.create_subscription(MarkerArray, 'scene/markers', self.on_scene, latched)
        self.create_subscription(PoseStamped, 'goal_pose', self.on_goal, 10)
        self.create_subscription(TwistStamped, 'live_route/cmd_vel_suggested', self.on_cmd, 10)
        self.create_subscription(PointStamped, 'lookahead_point', self.on_carrot, 10)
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
    def on_status(self, msg):
        try:
            self.quest_status = json.loads(msg.data).get('status')
        except (ValueError, AttributeError):
            self.quest_status = None

    def on_pose(self, msg):
        if msg.header.frame_id and msg.header.frame_id != self.frame:
            self.state = f'Quest pose is in frame {msg.header.frame_id!r}, graph in {self.frame!r}'
            return
        q = msg.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (msg.pose.position.x, msg.pose.position.y, yaw)
        self.pose_time = self.get_clock().now()

    def on_cmd(self, msg):
        self.ctrl_cmd = (msg.twist.linear.x, msg.twist.angular.z)
        self.ctrl_time = self.get_clock().now()

    def on_carrot(self, msg):
        self.ctrl_carrot = (msg.point.x, msg.point.y, msg.header.frame_id)
        self.carrot_time = self.get_clock().now()

    def on_scene(self, msg):
        if not self.check_scene or not self.rooms:
            return
        texts = ' '.join(m.text for m in msg.markers if m.type == Marker.TEXT_VIEW_FACING)
        if not texts:
            if any(m.action == Marker.ADD for m in msg.markers):
                self.scene_ok, self.scene_msg = None, 'live scene has no labels; cannot check it against the graph'
            return
        found = sorted(n for n, uid in self.rooms.items() if uid[:8] in texts)
        if found:
            self.scene_ok, self.scene_msg = True, f'live scene contains the graph rooms {", ".join(found)}'
            self.get_logger().info(self.scene_msg)
        else:
            self.scene_ok = False
            self.scene_msg = ('live Quest scene is a different scan from the route graph (none of its rooms '
                              'match), so the route would be drawn in the wrong place. Load the scan the graph '
                              'was made from on the Quest, or regenerate the graph from this scan.')
            self.get_logger().error(self.scene_msg)
            self.drop_plan()

    def on_goal(self, msg):
        x, y = msg.pose.position.x, msg.pose.position.y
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

    def request_plan(self):
        if not self.route_client.server_is_ready():
            self.state = 'Route Server not ready'
            return
        req = ComputeRoute.Goal()
        req.use_start, req.use_poses = True, True
        req.start.header.frame_id = req.goal.header.frame_id = self.frame
        req.start.pose.position.x, req.start.pose.position.y = self.pose[:2]
        req.start.pose.orientation.z = math.sin(self.pose[2] / 2)
        req.start.pose.orientation.w = math.cos(self.pose[2] / 2)
        _, gx, gy = self.nodes[self.goal]
        req.goal.pose.position.x, req.goal.pose.position.y = gx, gy
        req.goal.pose.orientation.w = 1.0
        self.pending = True
        self.plan_start = self.pose[:2]
        self.route_client.send_goal_async(req).add_done_callback(self.on_route_accepted)

    def on_route_accepted(self, future):
        handle = future.result()
        if not handle.accepted:
            self.pending = False
            self.state = 'Route Server rejected the request'
            return
        handle.get_result_async().add_done_callback(self.on_route)

    def on_route(self, future):
        self.pending = False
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
        pts = [self.plan_start] + [(q.pose.position.x, q.pose.position.y) for q in res.result.path.poses]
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
        self.plan = Polyline(pts)
        self.route = [(n, self.plan.project(self.nodes[n][1:])[1]) for n in route]
        self.reached, self.progress, self.off_since, self.arrived_logged = [], 0.0, None, False
        self.retry_at = None
        self.plan_id += 1
        self.retry_at = None
        self.event('replan' if self.replans else 'plan', goal=self.goal, route=route,
                   length_m=round(self.plan.length, 2), reason=self.replan_reason)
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
            self.source = 'controller'
            self.cmd, self.carrot = (0.0, 0.0), self.plan.at(self.progress + self.lookahead)
            dx, dy = self.carrot[0] - x, self.carrot[1] - y
            self.heading_err = wrap(math.atan2(dy, dx) - yaw)
            self.instruction = f'robot {self.ctrl_error}' if self.ctrl_error.startswith('would') else f'controller: {self.ctrl_error}'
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
        v, w = self.cmd
        side = 'left' if self.heading_err > 0 else 'right'
        if abs(v) < 0.02 and abs(w) > 0.05:
            self.instruction = f'turn in place {"left" if w > 0 else "right"} ({abs(math.degrees(self.heading_err)):.0f} deg to go)'
        elif abs(v) < 0.02:
            self.instruction = 'stop'
        else:
            turn = '' if abs(math.degrees(self.heading_err)) < 8 else f', bear {side} {abs(math.degrees(self.heading_err)):.0f} deg'
            self.instruction = f'forward {v:.2f} m/s{turn}'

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
                      cmd_v=round(self.cmd[0], 2), cmd_w=round(self.cmd[1], 2), command_source=self.source,
                      heading_error_deg=None if self.heading_err is None else round(math.degrees(self.heading_err)),
                      instruction=self.instruction, quest=self.quest_status, scene_check=self.scene_msg)
        self.status_pub.publish(String(data=json.dumps(status)))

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
            lines = [self.instruction,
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
