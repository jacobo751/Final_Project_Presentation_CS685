"""Pure-python frontier exploration helpers (no ROS, numpy only).

A grid is described by `Grid(data, width, height, resolution, ox, oy)` where data is
a flat row-major list/array like nav_msgs/OccupancyGrid: -1 unknown, 0 free, >=50 occupied.
"""
import math
from collections import deque

import numpy as np

UNKNOWN, FREE_MAX, OCC_MIN = -1, 20, 50


class Grid:
    def __init__(self, data, width, height, resolution, ox, oy):
        self.a = np.asarray(data, dtype=np.int16).reshape(height, width)
        self.w, self.h, self.res, self.ox, self.oy = width, height, resolution, ox, oy

    def to_cell(self, x, y):
        return int(math.floor((y - self.oy) / self.res)), int(math.floor((x - self.ox) / self.res))   # (row, col)

    def to_xy(self, r, c):
        return self.ox + (c + 0.5) * self.res, self.oy + (r + 0.5) * self.res

    def inside(self, r, c):
        return 0 <= r < self.h and 0 <= c < self.w

    def free(self, r, c):
        return self.inside(r, c) and 0 <= self.a[r, c] <= FREE_MAX

    def clear_disc(self, x, y, radius):
        """True if every cell within `radius` m is known free (robot footprint check)."""
        r0, c0 = self.to_cell(x, y)
        n = int(math.ceil(radius / self.res))
        for r in range(r0 - n, r0 + n + 1):
            for c in range(c0 - n, c0 + n + 1):
                if (r - r0) ** 2 + (c - c0) ** 2 <= n * n and not self.free(r, c):
                    return False
        return True


N8 = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]


def reachable_free(grid, start_xy):
    """Boolean mask of free cells connected to the robot (4-connected flood fill)."""
    r0, c0 = grid.to_cell(*start_xy)
    mask = np.zeros_like(grid.a, dtype=bool)
    if not grid.free(r0, c0):
        # snap to the nearest free cell within 0.5 m
        best = None
        n = int(0.5 / grid.res)
        for r in range(r0 - n, r0 + n + 1):
            for c in range(c0 - n, c0 + n + 1):
                if grid.free(r, c):
                    d = (r - r0) ** 2 + (c - c0) ** 2
                    if best is None or d < best[0]:
                        best = (d, r, c)
        if best is None:
            return mask
        r0, c0 = best[1], best[2]
    q = deque([(r0, c0)])
    mask[r0, c0] = True
    while q:
        r, c = q.popleft()
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            rr, cc = r + dr, c + dc
            if grid.free(rr, cc) and not mask[rr, cc]:
                mask[rr, cc] = True
                q.append((rr, cc))
    return mask


def find_frontiers(grid, robot_xy, min_cells=8):
    """Clusters of reachable free cells that touch unknown space.

    Returns a list of dicts: {'xy': goal (a reachable free cell nearest the centroid), 'size': n}.
    """
    reach = reachable_free(grid, robot_xy)
    unknown = grid.a == UNKNOWN
    near_unknown = np.zeros_like(unknown)
    for dr, dc in N8:
        shifted = np.roll(np.roll(unknown, dr, axis=0), dc, axis=1)
        near_unknown |= shifted
    front = reach & near_unknown
    seen = np.zeros_like(front)
    clusters = []
    for r, c in zip(*np.nonzero(front)):
        if seen[r, c]:
            continue
        cells, q = [], deque([(r, c)])
        seen[r, c] = True
        while q:
            cr, cc = q.popleft()
            cells.append((cr, cc))
            for dr, dc in N8:
                rr, cc2 = cr + dr, cc + dc
                if grid.inside(rr, cc2) and front[rr, cc2] and not seen[rr, cc2]:
                    seen[rr, cc2] = True
                    q.append((rr, cc2))
        if len(cells) < min_cells:
            continue
        mr = sum(p[0] for p in cells) / len(cells)
        mc = sum(p[1] for p in cells) / len(cells)
        r_best, c_best = min(cells, key=lambda p: (p[0] - mr) ** 2 + (p[1] - mc) ** 2)
        clusters.append({'xy': grid.to_xy(r_best, c_best), 'size': len(cells)})
    return clusters


def choose_frontier(clusters, robot_xy, blacklist, blacklist_radius=0.6, size_weight=0.02):
    """Best frontier: close and large.  Goals near a blacklisted point are skipped."""
    best, best_score = None, None
    for cl in clusters:
        x, y = cl['xy']
        if any(math.hypot(x - bx, y - by) < blacklist_radius for bx, by in blacklist):
            continue
        score = math.hypot(x - robot_xy[0], y - robot_xy[1]) - size_weight * cl['size']
        if best is None or score < best_score:
            best, best_score = cl, score
    return best


def approach_pose(grid, obj_xy, robot_xy, standoff=0.65, footprint=0.30, n_angles=24):
    """Where to stand to grab `obj_xy` with the arm (it extends to the robot's right side).

    Tries standing around the object on a circle of radius `standoff`, preferring the side
    nearest the robot, and returns (x, y, yaw) for the first spot whose footprint is free
    and reachable, or None.  yaw is set so base_link -y (the arm direction) points at the
    object, i.e. the robot's right side faces it.
    """
    reach = reachable_free(grid, robot_xy)
    to_robot = math.atan2(robot_xy[1] - obj_xy[1], robot_xy[0] - obj_xy[0])
    order = sorted((i * 2 * math.pi / n_angles for i in range(n_angles)),
                   key=lambda a: abs(math.atan2(math.sin(a - to_robot), math.cos(a - to_robot))))
    for a in order:
        x, y = obj_xy[0] + standoff * math.cos(a), obj_xy[1] + standoff * math.sin(a)
        r, c = grid.to_cell(x, y)
        if grid.inside(r, c) and reach[r, c] and grid.clear_disc(x, y, footprint):
            nx, ny = math.cos(a), math.sin(a)                      # outward normal: object -> robot
            yaw = math.atan2(-ny, -nx) + math.pi / 2
            yaw = math.atan2(math.sin(yaw), math.cos(yaw))
            return x, y, yaw
    return None
