"""Apply pedestrian checks to the single final ROS-to-Gazebo drive channel."""
from array import array
from collections import deque
from copy import copy
import math
import os

import numpy as np

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from .pedestrian_map import planning_grid
from .patrol import crossing_speed, load_patrols, matches_patrol, passage_allowed
from .pedestrian_guard import PedestrianGuard, Pose


def pose_of(transform):
    q = transform.rotation
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    return Pose(transform.translation.x, transform.translation.y, yaw)


class PedestrianNode(Node):
    def __init__(self):
        super().__init__('pedestrian_guard')
        self.patrols = load_patrols(os.path.join(get_package_share_directory('robot_bringup'),
                                                'worlds', 'home.sdf'))
        self.spawn = (self.declare_parameter('spawn_x', 19.21).value,
                      self.declare_parameter('spawn_y', 0.79).value)
        self.map = None
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.planner_map = self.create_publisher(OccupancyGrid, '/pedestrian_guard/planning_map', map_qos)
        self.create_subscription(OccupancyGrid, '/map', self.update_map, map_qos)
        self.create_timer(.5, self.publish_map)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.pending = deque(maxlen=6)
        self.guard = PedestrianGuard()
        self.cmd = Twist()
        self.last_cmd = self.odom_time = self.last_tick = -math.inf
        self.speed = 0.
        self.smoothed = 0.
        self.smoothed_time = -math.inf
        self.state = None
        self.route = []
        self.route_time = -math.inf
        self.hits = np.empty((0, 2))
        self.selected_speed = 0.
        self.out = self.create_publisher(Twist, '/pedestrian_guard/base_cmd', 1)
        self.create_subscription(Twist, '/cmd_vel_smoothed', self.before_monitor, 1)
        self.create_subscription(Twist, '/cmd_vel', self.command, 1)
        self.create_subscription(Odometry, '/odom', self.odometry, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', lambda msg: self.pending.append(msg), qos_profile_sensor_data)
        self.create_subscription(Path, '/plan', self.plan, 1)
        self.create_timer(.05, self.tick)

    def update_map(self, msg):
        self.map = msg
        self.publish_map()

    def publish_map(self):
        if self.map is None or self.map.header.frame_id != 'map' or not self.map.data:
            return
        msg = copy(self.map)
        msg.header = copy(self.map.header)
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.data = array('b', planning_grid(self.map.data, self.map.info, self.patrols,
                                            self.seconds(), self.spawn))
        self.planner_map.publish(msg)

    def plan(self, msg):
        self.route = [(p.pose.position.x + self.spawn[0], p.pose.position.y + self.spawn[1])
                      for p in msg.poses] if msg.header.frame_id == 'map' else []
        self.route_time = self.seconds()


    def seconds(self):
        return self.get_clock().now().nanoseconds*1e-9

    def before_monitor(self, msg):
        self.smoothed = msg.linear.x
        self.smoothed_time = self.seconds()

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
            except TransformException:
                continue
            # The supplied Xacro offsets the ray origin behind base_scan.
            if scan.header.frame_id == 'base_scan':
                pose = Pose(*pose.project(-.064, 0.), pose.yaw)
            ranges = np.asarray(scan.ranges)
            valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
            angles = pose.yaw + scan.angle_min + np.flatnonzero(valid)*scan.angle_increment
            self.hits = np.column_stack((pose.x+ranges[valid]*np.cos(angles),
                                         pose.y+ranges[valid]*np.sin(angles)))
            try:
                scan_base = pose_of(self.tf.lookup_transform('odom', 'base_footprint', stamp).transform)
            except TransformException:
                continue
            # Match PR #12's 0.26 m obstacle_min_range so lifted arm/cube hits are ignored.
            body = np.hypot(self.hits[:, 0]-scan_base.x, self.hits[:, 1]-scan_base.y) < .26
            filtered = ranges.copy()
            filtered[np.flatnonzero(valid)[body]] = math.inf
            self.hits = self.hits[~body]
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
            # Upstream SLAM map origin is the initial, east-facing base pose.
            mapped = self.tf.lookup_transform('map', 'base_footprint', Time())
            site = pose_of(mapped.transform)
        except TransformException:
            return 'waiting for localisation'
        age = now - Time.from_msg(odom.header.stamp).nanoseconds*1e-9
        map_age = now - Time.from_msg(mapped.header.stamp).nanoseconds*1e-9
        if not 0 <= age <= .38 or not -.5 <= map_age <= .5:
            return 'waiting for localisation'
        if abs(v) < .005:
            return 'clear'
        site = Pose(site.x+self.spawn[0], site.y+self.spawn[1], site.yaw)
        yaw_offset = site.yaw-base.yaw
        cs, sn = math.cos(yaw_offset), math.sin(yaw_offset)

        def explained(x, y, stamp):
            dx, dy = x-base.x, y-base.y
            return matches_patrol(self.patrols, site.x+cs*dx-sn*dy, site.y+sn*dx+cs*dy, stamp)

        self.selected_speed = v
        reduced_by_monitor = (0 <= now-self.smoothed_time < .35 and
                              self.smoothed > v+.025)
        if self.route and 0 <= now-self.route_time <= 2. and not reduced_by_monitor and len(self.hits):
            delta = self.hits - (base.x, base.y)
            c, s = math.cos(base.yaw), math.sin(base.yaw)
            ahead = delta[:, 0]*c + delta[:, 1]*s
            lateral = delta[:, 1]*c - delta[:, 0]*s
            corridor = (ahead >= .10) & (ahead < 1.05) & (abs(lateral) < .39)
            free = not any(ahead[j] < .61 or not explained(*self.hits[j], self.guard.stamp)
                           for j in np.flatnonzero(corridor))
            self.selected_speed = crossing_speed(self.patrols, site, v, w, self.route, free)
        w *= self.selected_speed / v
        v = self.selected_speed
        if self.guard.should_yield(base, v, w, now, explained):
            return 'yielding to laser track'
        if not passage_allowed(self.patrols, site, v, w, self.speed, now, age):
            return 'waiting for a safe crossing'
        return 'clear'

    def tick(self):
        now = self.seconds()
        if now < self.last_tick:
            self.pending.clear()
            self.guard = PedestrianGuard()
            self.route.clear()
            self.last_cmd = self.odom_time = -math.inf
        self.last_tick = now
        self.observe(now)
        state = self.decision(now)
        out = Twist()
        if state == 'clear':
            out.angular.z = self.cmd.angular.z
            if abs(self.cmd.linear.x) >= .005:
                out.linear.x = self.selected_speed
                out.angular.z *= self.selected_speed / self.cmd.linear.x
        if state.startswith(('yielding', 'waiting for a safe')):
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
