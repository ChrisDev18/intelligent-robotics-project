"""Apply real-time LiDAR pedestrian checks to the ROS-to-Gazebo drive channel."""
from collections import deque
import math

import numpy as np

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from .pedestrian_guard import PedestrianGuard, Pose


def pose_of(transform):
    q = transform.rotation
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    return Pose(transform.translation.x, transform.translation.y, yaw)


class PedestrianNode(Node):
    def __init__(self):
        super().__init__('pedestrian_guard')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.pending = deque(maxlen=6)
        self.guard = PedestrianGuard()
        self.cmd = Twist()
        self.last_cmd = self.odom_time = self.last_tick = -math.inf
        self.speed = 0.
        self.state = None
        self.out = self.create_publisher(Twist, '/pedestrian_guard/base_cmd', 1)
        self.create_subscription(Twist, '/cmd_vel', self.command, 1)
        self.create_subscription(Odometry, '/odom', self.odometry, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', lambda msg: self.pending.append(msg), qos_profile_sensor_data)
        self.create_timer(.05, self.tick)

    def seconds(self):
        return self.get_clock().now().nanoseconds*1e-9

    def command(self, msg):
        self.cmd, self.last_cmd = msg, self.seconds()

    def odometry(self, msg):
        self.odom_time = Time.from_msg(msg.header.stamp).nanoseconds*1e-9
        self.speed = msg.twist.twist.linear.x

    def observe(self, now):
        for i in range(len(self.pending)-1, -1, -1):
            scan = self.pending[i]
            stamp = Time.from_msg(scan.header.stamp)
            ts = stamp.nanoseconds*1e-9
            if not 0 <= now-ts <= .38 or (self.guard.stamp is not None and ts <= self.guard.stamp):
                continue
            if scan.angle_increment <= 0 or not any(
                    r == math.inf or scan.range_min <= r <= scan.range_max for r in scan.ranges):
                continue
            try:
                pose = pose_of(self.tf.lookup_transform('odom', scan.header.frame_id, stamp).transform)
                scan_base = pose_of(self.tf.lookup_transform('odom', 'base_footprint', stamp).transform)
            except TransformException:
                continue
            # The supplied Xacro offsets the ray origin behind base_scan.
            if scan.header.frame_id == 'base_scan':
                pose = Pose(*pose.project(-.064, 0.), pose.yaw)
            ranges = np.asarray(scan.ranges)
            valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
            angles = pose.yaw + scan.angle_min + np.flatnonzero(valid)*scan.angle_increment
            hits = np.column_stack((pose.x+ranges[valid]*np.cos(angles),
                                    pose.y+ranges[valid]*np.sin(angles)))
            # Match PR #12's 0.26 m obstacle_min_range so lifted arm/cube hits are ignored.
            body = np.hypot(hits[:, 0]-scan_base.x, hits[:, 1]-scan_base.y) < .26
            filtered = ranges.copy()
            filtered[np.flatnonzero(valid)[body]] = math.inf
            self.guard.observe(filtered, scan.angle_min, scan.angle_increment,
                               scan.range_min, scan.range_max, pose, ts)
            for _ in range(i+1):
                self.pending.popleft()
            break

    def decision(self, now):
        v, w = self.cmd.linear.x, self.cmd.angular.z
        if not 0 <= now-self.last_cmd <= .35 or not all(map(math.isfinite, (v, w, self.speed))):
            return 'idle'
        if not 0 <= now-self.odom_time <= .38 or self.guard.stamp is None or now-self.guard.stamp > .38:
            return 'waiting for scan/odometry'
        try:
            odom = self.tf.lookup_transform('odom', 'base_footprint', Time())
            base = pose_of(odom.transform)
        except TransformException:
            return 'waiting for odometry transform'
        age = now - Time.from_msg(odom.header.stamp).nanoseconds*1e-9
        if not 0 <= age <= .38:
            return 'waiting for odometry transform'
        if abs(v) < .005:
            return 'clear'
        if self.guard.should_yield(base, v, w, now):
            return 'yielding to laser track'
        return 'clear'

    def tick(self):
        now = self.seconds()
        if now < self.last_tick:
            self.pending.clear()
            self.guard = PedestrianGuard()
            self.last_cmd = self.odom_time = -math.inf
        self.last_tick = now
        self.observe(now)
        state = self.decision(now)
        out = Twist()
        if state == 'clear':
            out.linear.x = self.cmd.linear.x
            out.angular.z = self.cmd.angular.z
        elif state.startswith('yielding'):
            # Preserve a requested turn while waiting outside the pedestrian path.
            out.angular.z = self.cmd.angular.z
        self.out.publish(out)
        if state != self.state and (state != 'idle' or self.state != 'clear'):
            self.get_logger().info(f'Pedestrian guard: {state}', throttle_duration_sec=.8)
        self.state = state


def main():
    rclpy.init()
    node = PedestrianNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.out.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()
