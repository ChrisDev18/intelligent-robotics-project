"""Timing prior for the three scripted walkers in home.sdf, in site coordinates.

Live lidar is checked separately. This prior also covers a foot hidden by furniture
or below the laser plane. It uses the scenario's public script, not simulator poses.
"""
from dataclasses import dataclass
import math
import xml.etree.ElementTree as ET

from .pedestrian_guard import PedestrianGuard


@dataclass(frozen=True)
class Patrol:
    ax: float
    ay: float
    ux: float
    uy: float
    length: float
    travel: float
    half_period: float
    tension: float

    def local(self, x, y):
        dx, dy = x - self.ax, y - self.ay
        return dx * self.ux + dy * self.uy, dy * self.ux - dx * self.uy

    def centre(self, t):
        half = self.half_period
        phase = t % (2 * half)
        leg_time = phase % half
        u = min(1., leg_time / self.travel)
        tangent = (1. - self.tension) * .5
        # Gazebo uses a cardinal spline, including the overshoot at each U-turn.
        s = u*u*(3.-2.*u) + tangent*u*(1.-u)*(1.-2.*u)
        turn = max(0., (leg_time-self.travel)/(half-self.travel))
        s += tangent*turn*(1.-turn)
        return self.length*(s if phase < half else 1.-s)

    def turning(self, t):
        return (t % self.half_period >= self.travel or
                min(abs(self.centre(t)), abs(self.length-self.centre(t))) < 0.25)

    def clearance(self, x, y, t):
        along, across = self.local(x, y)
        centre = self.centre(t)
        # The original walking mesh extends up to 0.60 m in the walking
        # direction. At the turn its feet can rotate sideways by that amount.
        at_turn = self.turning(t)
        dx = max(0., abs(along-centre)-0.66)
        dy = max(0., abs(across)-(0.62 if at_turn else 0.36))
        # The largest planar radius among animated walk.dae vertices is 0.56 m.
        # The padded disc also bounds the mesh while it turns between keyframes.
        radial = max(0., math.hypot(along-centre, across)-.66)
        return max(math.hypot(dx, dy), radial)

    def swept_clearance(self, x, y):
        """Lower bound on clearance at rest, across every phase of the walk."""
        along, across = self.local(x, y)
        over = self.length*(1.-self.tension)/8.
        long_gap = max(0., -along-0.66-over, along-self.length-0.66-over)
        travel = math.hypot(long_gap, max(0., abs(across)-0.36))
        # At each turnaround the swept shape is a capsule, including spline
        # overshoot and the quarter metre approach on either side of the gait.
        first = max(0., -over-along, along-.25)
        last = max(0., self.length-.25-along, along-self.length-over)
        turning = max(0., math.hypot(min(first,last), across)-.66)
        return min(travel, turning)


def load_patrols(world):
    result = []
    for actor in ET.parse(world).findall('.//actor'):
        track = actor.find('script/trajectory')
        points = track.findall('waypoint')
        times = [float(p.findtext('time')) for p in points]
        coords = [tuple(map(float, p.findtext('pose').split()[:2])) for p in points]
        if not (len(points) == 5 and coords[1] == coords[2] and coords[0] == coords[3] == coords[4]
                and times[0] == 0 < times[1] < times[2] and times[3] == times[1]+times[2]
                and times[4] == 2*times[2]):
            raise ValueError(f'Unexpected walking schedule for {actor.get("name")}')
        ax, ay = coords[0]
        dx, dy = coords[1][0]-ax, coords[1][1]-ay
        length = math.hypot(dx, dy)
        result.append(Patrol(ax, ay, dx/length, dy/length, length, times[1], times[2],
                             float(track.get('tension', '0'))))
    return result


def passage_allowed(patrols, pose, speed, turn, measured_speed, stamp, age=0.0):
    """Test braking outside the aisle, or completing the current arc before a return."""
    # 0.22 m stowed base plus allowance for pose, delay and path sampling.
    if abs(speed) < 0.005:
        return True
    nearby = [p for p in patrols if p.swept_clearance(pose.x, pose.y) < 2.0]
    stopping = .20 + age + max(abs(measured_speed), abs(speed))/0.8
    for p in nearby:
        along, _ = p.local(pose.x, pose.y)
        # The walking legs are narrower mid-stride. At a reversal, reserve
        # extra space for feet rotating toward a waiting robot.
        margin = .54 if min(along, p.length-along) < 1.1 else .36
        here = p.swept_clearance(pose.x, pose.y)
        # Sample the whole approach; checking only the end of a curved arc can
        # miss an incursion. Use the faster velocity when a stop is lagging.
        vstop = math.copysign(max(abs(measured_speed), abs(speed)), speed)
        brakes = [p.swept_clearance(*PedestrianGuard.path(pose, vstop, turn, stopping*k/5))
                  for k in range(6)]
        if min(brakes) >= margin or (here < margin and min(brakes) >= here-1e-6
                                     and brakes[-1] > here+0.005):
            continue
        sampled_inside = False
        clear_exit = False
        # Preserve command curvature while the physical wheels accelerate.
        v = measured_speed
        distance = 0.
        for k in range(101):
            t = k*0.1
            x, y = PedestrianGuard.path(pose, speed, turn, distance/speed)
            occupied = p.swept_clearance(x, y) < margin
            if occupied:
                sampled_inside = True
            if sampled_inside and not occupied:
                clear_exit = True
                break
            # A small clock/actuation error is most important when the walker
            # is approaching at full speed, so check both sides of each sample.
            if min(p.clearance(x, y, stamp+t+offset) for offset in (-.18, 0., .18)) < margin:
                return False
            vn = v + max(-.08, min(.08, speed-v))
            distance += (v+vn)*.05
            v = vn
        if not clear_exit:
            return False
    return True


def crossing_speed(patrols, pose, requested, turn, route, free_ahead):
    """Use a short, already-planned straight segment when a slow crossing won't fit.

    Never generate a route or advance through a stop, a short final approach, a
    turn, or an obstruction. The underlying drive still ramps at 1 m/s².
    """
    if not (.13 <= requested < .46 and abs(turn) < .16*requested and free_ahead):
        return requested
    for p in patrols:
        along, side = p.local(pose.x, pose.y)
        dx, dy = math.cos(pose.yaw), math.sin(pose.yaw)
        across_rate = dy*p.ux - dx*p.uy
        if not (-.5 < along < p.length+.5 and abs(side) < 1.5 and abs(across_rate) > .85):
            continue
        # A forward path point past the far edge must exist. Check all intervening
        # points so a bend or an impending goal can't be cut short.
        nearest = min(range(len(route)), key=lambda i: math.dist(route[i], (pose.x, pose.y)),
                      default=None)
        if nearest is None or math.dist(route[nearest], (pose.x, pose.y)) > .35:
            continue
        for x, y in route[nearest:]:
            rx, ry = x-pose.x, y-pose.y
            if abs(rx*dy-ry*dx) > .18:
                break
            if rx*dx+ry*dy > .55 and p.local(x, y)[1]*across_rate > 1.1:
                return .46
    return requested


def matches_patrol(patrols, x, y, stamp):
    # Includes both legs at lidar height and a small time-registration tolerance.
    return any(min(p.clearance(x, y, stamp+dt) for dt in (-.15, 0., .15)) < .12
               for p in patrols)
