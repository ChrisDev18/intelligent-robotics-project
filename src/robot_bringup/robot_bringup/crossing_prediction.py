"""Predict near-term crossing occupancy from compact moving 2-D scan clusters."""
import math


def clusters(scan, angle_min, step, rmin, rmax):
    groups = []
    current = []
    for i, r in enumerate(scan):
        a = angle_min + i * step
        point = (r * math.cos(a), r * math.sin(a)) if rmin <= r <= rmax else None
        if point is None or (current and math.dist(current[-1], point) > 0.18):
            if current:
                groups.append(current)
            current = []
        if point is not None:
            current.append(point)
    if current:
        groups.append(current)
    if len(groups) > 1 and math.dist(groups[0][0], groups[-1][-1]) < 0.18:
        groups[0] = groups.pop() + groups[0]
    return [(sum(x for x, y in g) / len(g), sum(y for x, y in g) / len(g))
            for g in groups if len(g) >= 3 and 0.035 <= math.dist(g[0], g[-1]) <= 0.75]


def advance(tracks, observations, now):
    pairs = []
    for i, (x, y, vx, vy, stamp, hits) in enumerate(tracks):
        dt = now - stamp
        if 0 < dt <= 0.65:
            for j, point in enumerate(observations):
                error = math.dist((x + vx * dt, y + vy * dt), point)
                if error <= 0.09 + 1.5 * dt:
                    pairs.append((error, i, j))
    used, matched, result = set(), set(), []
    for _, i, j in sorted(pairs):
        if i in used or j in matched:
            continue
        used.add(i)
        matched.add(j)
        x, y, vx, vy, stamp, hits = tracks[i]
        px, py = observations[j]
        dt = now - stamp
        w = dt / (0.32 + dt)
        result.append((px, py, vx + w * ((px-x)/dt-vx),
                       vy + w * ((py-y)/dt-vy), now, hits+1))
    result.extend((*p, 0., 0., now, 1) for j, p in enumerate(observations) if j not in matched)
    result.extend(t for i, t in enumerate(tracks) if i not in used and 0 <= now-t[4] <= 0.45)
    return result
