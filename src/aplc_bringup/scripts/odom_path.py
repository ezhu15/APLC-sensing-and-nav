#!/usr/bin/env python3
"""Turn a nav_msgs/Odometry topic into a nav_msgs/Path trail for RViz.

Parameters:
- odom_topic: input odometry (default /odometry/filtered)
- path_topic: output path (default ~/path)
- frame_id: frame stamped on the path. Empty keeps the odometry's own frame. Set it to
  'map' for /ground_truth/odom, whose frame (Gazebo's world) has no TF but coincides with
  the map frame of the captured scene.
- min_step: metres the pose must move before a new path point is added (default 0.05)
- offset_x, offset_y, offset_z, offset_yaw (m, rad; default 0): a fixed transform applied
  to every pose, path pose = offset * odometry pose. Used to draw EKF 1 (frame odom) in the
  map with only its initial offset (the spawn pose), independent of map -> odom.

The path is latched (transient local) and republished every 2 s, so a display that
starts later still gets the whole trail.
"""

import math

import rclpy
from geometry_msgs.msg import Pose, PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile


class OdomPath(Node):

    def __init__(self):
        super().__init__('odom_path')
        odom_topic = self.declare_parameter('odom_topic', '/odometry/filtered').value
        path_topic = self.declare_parameter('path_topic', '~/path').value
        self.frame_id = self.declare_parameter('frame_id', '').value
        self.min_step = self.declare_parameter('min_step', 0.05).value
        self.offset = [self.declare_parameter(f'offset_{k}', 0.0).value for k in ('x', 'y', 'z', 'yaw')]
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(Path, path_topic, latched)
        self.path = Path()
        self.create_subscription(Odometry, odom_topic, self.on_odom, 20)
        self.create_timer(2.0, self.republish)

    def place(self, pose):
        """Apply the fixed offset (x, y, z, yaw) to a geometry_msgs/Pose."""
        ox, oy, oz, oyaw = self.offset
        if not any(self.offset):
            return pose
        c, s = math.cos(oyaw), math.sin(oyaw)
        p, q = pose.position, pose.orientation
        out = Pose()
        out.position.x = ox + c * p.x - s * p.y
        out.position.y = oy + s * p.x + c * p.y
        out.position.z = oz + p.z
        # offset yaw quaternion (0, 0, sin, cos) times the pose's orientation
        hz, hw = math.sin(oyaw / 2), math.cos(oyaw / 2)
        out.orientation.w = hw * q.w - hz * q.z
        out.orientation.x = hw * q.x - hz * q.y
        out.orientation.y = hw * q.y + hz * q.x
        out.orientation.z = hw * q.z + hz * q.w
        return out

    def on_odom(self, msg):
        placed = self.place(msg.pose.pose)
        p = placed.position
        if self.path.poses:
            last = self.path.poses[-1].pose.position
            if math.hypot(p.x - last.x, p.y - last.y) < self.min_step:
                return
        pose = PoseStamped()
        pose.header.frame_id = self.frame_id or msg.header.frame_id
        pose.header.stamp = msg.header.stamp
        pose.pose = placed
        self.path.header = pose.header
        self.path.poses.append(pose)
        self.pub.publish(self.path)

    def republish(self):
        if self.path.poses:
            self.pub.publish(self.path)


def main():
    rclpy.init()
    node = OdomPath()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
