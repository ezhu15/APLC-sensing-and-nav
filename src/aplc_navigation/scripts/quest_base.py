#!/usr/bin/env python3
"""Make the Quest headset look like a robot base to Nav2's controller, so the controller
can compute (but never send) the commands it would give while a person moves the headset.

From /quest/pose (map frame) it publishes, stamped with the current time:
  TF map -> odom              identity (the Quest pose is already in the map frame)
  TF odom -> base_footprint   the headset pose projected to the floor (z = floor_z),
                              yaw only, shifted by headset_to_base_x/y in the headset's
                              heading (e.g. -0.15 when the headset is 0.15 m ahead of
                              the base's center)
  /odom (nav_msgs/Odometry)   that pose, with the velocity in base_footprint from
                              differentiating it (low-pass filtered, time constant
                              `velocity_filter` s); the controller reads its current speed here

Frame names are parameters (odom_frame, base_frame) in case a robot runs on the same
ROS domain; the defaults match the robot's.
"""
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


class QuestBase(Node):
    def __init__(self):
        super().__init__('quest_base')
        p = lambda name, value: self.declare_parameter(name, value).value
        self.map_frame = p('map_frame', 'map')
        self.odom_frame = p('odom_frame', 'odom')
        self.base_frame = p('base_frame', 'base_footprint')
        self.floor_z = p('floor_z', 0.0)
        self.dx = p('headset_to_base_x', 0.0)
        self.dy = p('headset_to_base_y', 0.0)
        self.tau = p('velocity_filter', 0.3)
        self.tf = TransformBroadcaster(self)
        self.static = StaticTransformBroadcaster(self)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = self.map_frame, self.odom_frame
        t.transform.rotation.w = 1.0
        self.static.sendTransform(t)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.create_subscription(PoseStamped, 'quest/pose', self.on_pose, 10)
        self.last = None            # (t, x, y, yaw)
        self.vel = (0.0, 0.0, 0.0)  # vx, vy (base frame), wz

    def on_pose(self, msg):
        q = msg.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        x = msg.pose.position.x + self.dx * math.cos(yaw) - self.dy * math.sin(yaw)
        y = msg.pose.position.y + self.dx * math.sin(yaw) + self.dy * math.cos(yaw)
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        if self.last is not None and t - self.last[0] > 1e-3:
            dt = t - self.last[0]
            gx, gy = (x - self.last[1]) / dt, (y - self.last[2]) / dt
            dyaw = math.atan2(math.sin(yaw - self.last[3]), math.cos(yaw - self.last[3])) / dt
            c, s = math.cos(yaw), math.sin(yaw)
            raw = (c * gx + s * gy, -s * gx + c * gy, dyaw)
            a = dt / (self.tau + dt) if dt < 1.0 else 1.0
            self.vel = tuple(v + a * (r - v) for v, r in zip(self.vel, raw))
        self.last = (t, x, y, yaw)
        stamp = now.to_msg()
        tr = TransformStamped()
        tr.header.stamp, tr.header.frame_id, tr.child_frame_id = stamp, self.odom_frame, self.base_frame
        tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z = x, y, self.floor_z
        tr.transform.rotation.z, tr.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.tf.sendTransform(tr)
        od = Odometry()
        od.header.stamp, od.header.frame_id, od.child_frame_id = stamp, self.odom_frame, self.base_frame
        od.pose.pose.position.x, od.pose.pose.position.y, od.pose.pose.position.z = x, y, self.floor_z
        od.pose.pose.orientation = tr.transform.rotation
        od.twist.twist.linear.x, od.twist.twist.linear.y, od.twist.twist.angular.z = self.vel
        self.odom_pub.publish(od)


def main():
    rclpy.init()
    node = QuestBase()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
