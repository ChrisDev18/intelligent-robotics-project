"""Robot-side motion prediction and short-lived walking-lane memory (odom, metres)."""
from dataclasses import dataclass
import math

from .crossing_prediction import advance, clusters


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float

    def project(self, x, y):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return self.x + c*x - s*y, self.y + s*x + c*y


class PedestrianGuard:
    resolution = 0.10
    # Radius includes both bodies, uncertainty in a leg-cluster centroid, and a buffer.
    clearance = 0.76
    lane_lifetime = 12.0
    horizon = 2.8

    def __init__(self):
        self.tracks = []
        self.background = {}
        self.lane = {}
        self.stamp = None
        self.hold_until = -math.inf

    def observe(self, scan, angle_min, step, rmin, rmax, sensor, stamp):
        if self.stamp is not None and stamp <= self.stamp:
            if stamp == self.stamp:
                return
            self.__init__()
        limit = min(rmax, 4.5)
        points = clusters(scan, angle_min, step, rmin, limit)
        # A moving leg can touch a long furniture cluster in scan order. Suppress
        # repeatedly occupied odom cells on a second pass to separate its outline.
        # Keep the raw detections as well, including people turning in place.
        foreground = list(scan)
        seen = set()
        subtracted = False
        for i, distance in enumerate(scan):
            if not rmin <= distance <= limit:
                continue
            a = angle_min + i*step + sensor.yaw
            cell = self.cell(sensor.x+distance*math.cos(a), sensor.y+distance*math.sin(a))
            seen.add(cell)
            previous = self.background.get(cell)
            if previous and stamp-previous[1] <= 1.5 and previous[1]-previous[0] >= 0.75:
                foreground[i] = math.inf
                subtracted = True
        if subtracted:
            # Split only where known background was actually removed. Reject small
            # fragments of the same ordinary cluster as duplicate observations.
            for point in clusters(foreground, angle_min, step, rmin, limit):
                if any(math.dist(point, other) <= 0.22 for other in points):
                    continue
                # An uncovered edge of a wall also looks like a new short cluster.
                # Require a known surface behind it along the viewing direction.
                x, y = sensor.project(*point)
                distance = math.dist(point, (0, 0))
                if distance < rmin:
                    continue
                dx, dy = (x-sensor.x)/distance, (y-sensor.y)/distance
                for extra in (0.14, 0.23, 0.32, 0.46):
                    cell = self.cell(x+dx*extra, y+dy*extra)
                    previous = self.background.get(cell)
                    if previous and stamp-previous[1] <= 1.5 and previous[1]-previous[0] >= 0.75:
                        points.append(point)
                        break
        self.background = {c: times for c, times in self.background.items() if stamp-times[1] <= 1.5}
        for cell in seen:
            first, last = self.background.get(cell, (stamp, stamp))
            self.background[cell] = (first if stamp-last < 0.30 else stamp, stamp)
        self.tracks = advance(self.tracks, [sensor.project(*p) for p in points], stamp)
        self.stamp = stamp
        self.lane = {cell: ts for cell, ts in self.lane.items()
                     if stamp-ts <= self.lane_lifetime}
        for x, y, vx, vy, ts, hits in self.moving(stamp):
            if ts == stamp and hits >= 5 and math.hypot(vx, vy) >= 0.24:
                self.lane[self.cell(x, y)] = stamp

    def cell(self, x, y):
        return math.floor(x/self.resolution), math.floor(y/self.resolution)

    def moving(self, now):
        return (track for track in self.tracks if track[5] >= 3 and
                0 <= now-track[4] <= 0.55 and 0.14 <= math.hypot(*track[2:4]) <= 1.8)

    @staticmethod
    def path(pose, speed, turn, t):
        if abs(turn) < 0.001:
            return pose.project(speed*t, 0.0)
        return pose.project(speed*math.sin(turn*t)/turn, speed*(1-math.cos(turn*t))/turn)

    def should_yield(self, pose, speed, turn, now, explained=None):
        if self.stamp is None or not 0 <= now-self.stamp <= 0.45:
            return True
        risk = False
        sample_dt = 0.1
        steps = round(self.horizon/sample_dt)
        for x, y, vx, vy, ts, _ in self.moving(now):
            # A scripted walker that agrees with current laser observations is
            # checked against its turn-aware model instead of a straight-line
            # extrapolation through both turns of its short aisle.
            if explained is not None and explained(x, y, ts):
                continue
            # Compare stopping here with following the *requested* arc. Allow an
            # outward motion when already on the crossing and leaving is safer.
            moving_min = math.inf
            stopped_min = math.inf
            for k in range(steps+1):
                t = k*sample_dt
                px, py = x+vx*(now-ts+t), y+vy*(now-ts+t)
                rx, ry = self.path(pose, speed, turn, t)
                moving_min = min(moving_min, math.hypot(px-rx, py-ry))
                stopped_min = min(stopped_min, math.hypot(px-pose.x, py-pose.y))
            if moving_min < self.clearance and moving_min <= stopped_min + 0.025:
                risk = True
                break
        # Precision motions can bypass costmap planning. Do not let those enter
        # a recently observed lane either, including during a short occlusion.
        if not risk and abs(speed) > 0.01:
            end = self.path(pose, speed, turn, 1.0)
            for (ix, iy), seen in self.lane.items():
                if now-seen > 2.0:
                    continue
                centre = ((ix+0.5)*self.resolution, (iy+0.5)*self.resolution)
                if explained is not None and explained(*centre, seen):
                    continue
                before = math.dist(centre, (pose.x, pose.y))
                after = math.dist(centre, end)
                if after < 0.62 and after < before-0.015:
                    risk = True
                    break
        if risk:
            self.hold_until = now + 0.65
        return now < self.hold_until
