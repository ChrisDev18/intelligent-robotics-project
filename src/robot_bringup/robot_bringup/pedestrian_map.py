"""Overlay near-future pedestrian footprints on the planner's copy of the SLAM map."""
import math
import numpy as np


def planning_grid(source, info, patrols, stamp, spawn):
    cells = np.frombuffer(source, dtype=np.int8).copy().reshape(info.height, info.width)
    origin = info.origin
    q = origin.orientation
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    c, s = math.cos(yaw), math.sin(yaw)
    ox, oy = spawn[0]+origin.position.x, spawn[1]+origin.position.y
    res = info.resolution
    for p in patrols:
        # Restrict work to the portion of the grid reached by this actor.
        indices = []
        for side in (-1.4, 1.4):
            for along in (-2., p.length+2.):
                dx = p.ax+along*p.ux-side*p.uy-ox
                dy = p.ay+along*p.uy+side*p.ux-oy
                indices.append(((dx*c+dy*s)/res, (-dx*s+dy*c)/res))
        x0 = max(0, math.floor(min(i for i,j in indices)))
        x1 = min(info.width, math.ceil(max(i for i,j in indices)))
        y0 = max(0, math.floor(min(j for i,j in indices)))
        y1 = min(info.height, math.ceil(max(j for i,j in indices)))
        if x0 >= x1 or y0 >= y1:
            continue
        cols, rows = np.meshgrid((np.arange(x0,x1)+.5)*res, (np.arange(y0,y1)+.5)*res)
        along, side = p.local(ox+c*cols-s*rows, oy+s*cols+c*rows)
        # The actor turns in place and swings its feet outside a straight walk.
        # A stopped robot must leave both turnaround points free even between visits.
        over = p.length*(1-p.tension)/8
        end_distance = np.minimum(np.abs(along+over/2), np.abs(along-p.length-over/2))
        # Reserve part of the stopping margin in the planner itself. A route
        # along the corner of a square keepout used to trigger repeated stops.
        turn_gap = np.maximum(0., end_distance-over/2)
        mask = np.hypot(turn_gap, side) <= .94
        for offset in np.arange(-.2, 2.21, .2):
            t = stamp+offset
            mask |= ((np.abs(along-p.centre(t)) <= .82) &
                     (np.abs(side) <= (.68 if p.turning(t) else .44)))
        cells[y0:y1,x0:x1][mask] = 100
    return cells.ravel().tobytes()
