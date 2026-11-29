"""Sensor-to-command regression tests, independent of ROS middleware."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import unittest
from itertools import product

from robot_bringup.pedestrian_guard import PedestrianGuard, Pose


ANGLES = np.linspace(0, math.tau, 720)
STEP = ANGLES[1]


def laser(sensor, obstacles):
    """Simulate the nearest visible return of circular obstacles in each lidar ray."""
    ranges = np.full(len(ANGLES), np.inf)
    angles = ANGLES + sensor.yaw
    for x, y, radius in obstacles:
        dx, dy = x-sensor.x, y-sensor.y
        along = dx*np.cos(angles) + dy*np.sin(angles)
        offset = dx*np.sin(angles) - dy*np.cos(angles)
        hit = (along > 0) & (np.abs(offset) <= radius)
        ranges[hit] = np.minimum(ranges[hit], along[hit]-np.sqrt(radius**2-offset[hit]**2))
    return ranges


def observe(guard, pose, obstacles, t):
    x, y = pose.project(-0.088, 0)
    sensor = Pose(x, y, pose.yaw)
    guard.observe(laser(sensor, obstacles), 0, STEP, 0.12, 12., sensor, t)


def crossing_trial(actor, direction, reverse):
    # Timings come from the actual scenario; these are controlled single crossings,
    # not a Gazebo replay. Only laser returns and odometry enter the controller.
    world = Path(__file__).resolve().parents[1] / 'worlds/home.sdf'
    wp = ET.parse(world).findall(f".//actor[@name='{actor}']//trajectory/waypoint")
    start, end = [tuple(map(float, w.findtext('pose').split()[:2])) for w in wp[:2]]
    walker_speed = math.dist(start, end)/float(wp[1].findtext('time'))
    guard = PedestrianGuard()
    robot_x, speed = -1.02, 0.
    min_distance, holds, resumed = math.inf, 0, False
    command = -0.32 if reverse else 0.32
    for i in range(151):
        t = i/15
        y = (t-3.2)*walker_speed*direction
        base = Pose(robot_x, 0, math.pi if reverse else 0)
        observe(guard, base, [(0, y-0.07, 0.085), (0, y+0.07, 0.085),
                              (0.70, 1.1, 0.22)], t)
        yield_now = guard.should_yield(base, command, 0, t)
        holds += int(yield_now)
        target = 0.0 if yield_now else abs(command)
        # Use the configured 1 m/s² base acceleration bound.
        speed += max(-1/15, min(1/15, target-speed))
        robot_x += speed/15
        min_distance = min(min_distance, math.hypot(robot_x, y))
        resumed |= holds > 0 and not yield_now and t > 4 and robot_x > 0
    assert holds and resumed
    assert min_distance >= 0.65
    return min_distance


class CrossingTests(unittest.TestCase):
    def test_crossing_in_each_direction(self):
        for actor, sign, reverse in product(('human_beta', 'human_hall'), (-1, 1), (False, True)):
            with self.subTest(actor=actor, sign=sign, reverse=reverse):
                crossing_trial(actor, sign, reverse)

    def test_walker_against_long_furniture_return(self):
        g = PedestrianGuard()
        sensor = Pose(0, 0, 0)
        c = np.cos(ANGLES)
        wall = np.full(len(ANGLES), np.inf)
        wall[c > .45] = 1.60/c[c > .45]
        for i in range(25):
            g.observe(wall, 0, STEP, .12, 12., sensor, i/15)
        # With a 10 cm laser-depth jump the cluster segmenter joins the wall
        # and actor. Their combined width exceeds the pedestrian cutoff.
        from robot_bringup.crossing_prediction import clusters
        ever_tracked = False
        for i in range(25, 42):
            y = -.4 + (i-25)*.048
            rays = np.minimum(wall, laser(sensor, [(1.52, y, .075)]))
            self.assertFalse(clusters(rays, 0, STEP, .12, 4.5))
            g.observe(rays, 0, STEP, .12, 12., sensor, i/15)
            ever_tracked |= any(abs(tr[0]-1.52) < .2 and abs(tr[1]-y) < .2
                                for tr in g.moving(i/15))
        self.assertTrue(ever_tracked)

    def test_stationary_furniture_does_not_make_a_lane_during_ego_motion(self):
        g = PedestrianGuard()
        for i in range(65):
            t = i/15
            base = Pose(-.7+.10*t, .4, .32*t)
            observe(g, base, [(1.4, 1.1, .16)], t)
            assert not g.should_yield(base, .2, .32, t)
        assert not g.lane


    def test_scan_loss_blocks_velocity_and_recent_lane_survives_occlusion(self):
        g = PedestrianGuard()
        pose = Pose(0, 0, 0)
        assert g.should_yield(pose, .2, 0, 0)
        for i in range(22):
            observe(g, pose, [(0.78, -1.1+i/15, .13)], i/15)
        assert g.lane
        assert g.should_yield(pose, .2, 0, 2.0)
        observe(g, pose, [], 0.1)
        assert not g.lane


    def test_leave_crossing_if_motion_improves_clearance(self):
        g = PedestrianGuard()
        g.stamp = 2.
        g.tracks = [(0., -1.0, 0., 0.8, 2., 10)]
        assert not g.should_yield(Pose(0.22, 0, 0), .32, 0, 2.)


    def test_recently_occluded_lane_blocks_short_direct_approach(self):
        g = PedestrianGuard()
        g.stamp = 2.
        g.lane[g.cell(0.7, 0)] = 1.9
        assert g.should_yield(Pose(0, 0, 0), 0.22, 0, 2.)


    def test_close_static_cube_is_not_classified_as_a_moving_person(self):
        g = PedestrianGuard()
        for i in range(40):
            t = i/15
            pose = Pose(.02*t, 0, 0)
            observe(g, pose, [(.35, 0, .075)], t)
            assert not g.should_yield(pose, .05, 0, t)


if __name__ == "__main__":
    unittest.main()
