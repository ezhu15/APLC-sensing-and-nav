#!/usr/bin/env python3
"""Simulated Meta Quest pose for the APLC in Gazebo.

Stands in for the Quest headset's tracked pose, already expressed in the map frame of the
captured scene. It takes Gazebo's true pose (/ground_truth/odom, whose world frame is the
map frame), delays it, adds noise and publishes it as
geometry_msgs/PoseWithCovarianceStamped on /quest/robot_pose (frame map).

Parameters (all can be changed at run time with ros2 param set):
- rate (20.0 Hz): publish rate.
- noise_xy (0.03 m): standard deviation of the Gaussian noise added to x and y.
- noise_yaw (1.0 deg): standard deviation of the Gaussian noise added to the heading.
- delay (0.05 s): age of the published pose. Each tick publishes the newest true pose at
  least this old, stamped with the time it was taken (a late measurement keeps its own
  timestamp, as a clock-synced Quest stream would).
- enabled (true): false stops publishing until set back to true.
- seed (-1): random seed for the noise; -1 picks one at random. Set it to repeat a run.

Service ~/dropout (aplc_localization/srv/QuestDropout): stop publishing for `seconds` of
sim time, then resume on its own, e.g.
    ros2 service call /simulate_quest/dropout aplc_localization/srv/QuestDropout "{seconds: 10.0}"

The output covariance is the noise variance (x, y, yaw). z is the true floor height with
a small variance; roll and pitch are zero (flat floors) with a small variance.

Ground truth is read here only to fake the Quest measurement; nothing else in the
localization stack may use it.
"""

import collections
import math
import random

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time

from aplc_localization.srv import QuestDropout

MIN_VARIANCE = 1e-6        # keeps the covariance positive definite when a noise is set to 0
Z_STDDEV = 0.01            # m; z is not noised, the variance just tells a filter it is trusted
ROLL_PITCH_STDDEV = 0.01   # rad


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class SimulateQuest(Node):

    def __init__(self):
        super().__init__('simulate_quest', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        rate = self.declare_parameter('rate', 20.0).value
        self.declare_parameter('noise_xy', 0.03)
        self.declare_parameter('noise_yaw', 1.0)
        self.declare_parameter('delay', 0.05)
        self.declare_parameter('enabled', True)
        seed = self.declare_parameter('seed', -1).value
        self.rng = random.Random(None if seed < 0 else seed)

        self.truth = collections.deque()   # (stamp ns, Odometry), oldest first
        self.dropout_until = None          # sim time ns, or None
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/quest/robot_pose', 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_truth, 50)
        self.create_service(QuestDropout, '~/dropout', self.on_dropout)
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(
            f'publishing /quest/robot_pose (frame map) at {rate:.0f} Hz: noise_xy '
            f'{self.p("noise_xy")} m, noise_yaw {self.p("noise_yaw")} deg, delay {self.p("delay")} s')

    def p(self, name):
        return self.get_parameter(name).value

    def on_truth(self, msg):
        self.truth.append((Time.from_msg(msg.header.stamp).nanoseconds, msg))
        # Keep about 2 s, plenty for any sensible delay.
        while len(self.truth) > 2 and self.truth[-1][0] - self.truth[0][0] > 2e9 + self.p('delay') * 1e9:
            self.truth.popleft()

    def on_dropout(self, request, response):
        now = self.get_clock().now().nanoseconds
        if request.seconds <= 0.0:
            self.dropout_until = None
            response.message = 'dropout ended'
        else:
            self.dropout_until = now + int(request.seconds * 1e9)
            response.message = f'no Quest pose for {request.seconds:.1f} s (sim time)'
        response.success = True
        self.get_logger().warning(response.message)
        return response

    def tick(self):
        now = self.get_clock().now().nanoseconds
        if self.dropout_until is not None:
            if now < self.dropout_until:
                return
            self.dropout_until = None
            self.get_logger().info('dropout over, publishing again')
        if not self.p('enabled') or not self.truth:
            return
        # Newest true pose at least `delay` old.
        cutoff = now - int(self.p('delay') * 1e9)
        sample = None
        for stamp, msg in reversed(self.truth):
            if stamp <= cutoff:
                sample = msg
                break
        if sample is None:
            return

        noise_xy = self.p('noise_xy')
        noise_yaw = math.radians(self.p('noise_yaw'))
        true_pose = sample.pose.pose
        out = PoseWithCovarianceStamped()
        out.header.stamp = sample.header.stamp
        out.header.frame_id = 'map'
        out.pose.pose.position.x = true_pose.position.x + self.rng.gauss(0.0, noise_xy)
        out.pose.pose.position.y = true_pose.position.y + self.rng.gauss(0.0, noise_xy)
        out.pose.pose.position.z = true_pose.position.z
        yaw = yaw_of(true_pose.orientation) + self.rng.gauss(0.0, noise_yaw)
        out.pose.pose.orientation.z = math.sin(yaw / 2)
        out.pose.pose.orientation.w = math.cos(yaw / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = max(noise_xy ** 2, MIN_VARIANCE)
        cov[14] = Z_STDDEV ** 2
        cov[21] = cov[28] = ROLL_PITCH_STDDEV ** 2
        cov[35] = max(noise_yaw ** 2, MIN_VARIANCE)
        out.pose.covariance = cov
        self.pub.publish(out)


def main():
    rclpy.init()
    node = SimulateQuest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
