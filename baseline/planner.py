"""
Baseline planner: original SPITE on a fixed roadmap, given only where the obstacles are right now.

Each replan treats the current obstacle positions as a brand new static environment:
  1. move the obstacle geometry in open-spite and relabel the roadmap edges,
  2. search the roadmap from the robot's position to the goal, using VALID edges as they are,
     skipping INVALID ones, and checking UNKNOWN ones exactly (only when the search reaches them).
No velocities, no prediction, nothing remembered about how the obstacles moved.
"""
import heapq
import math
import time
import xml.etree.ElementTree as ET
from collections import namedtuple

import spite_core

GRID = 0.25           # m, roadmap spacing
CONNECT = 0.4         # m, the robot joins the roadmap at vertices this close
WALL_MARGIN = 0.05    # m, kept between the robot's edge and the walls
SAME_COST = 0.01      # m, keep the previous path unless the new one is shorter by more than this
STEPS = [(1, 0), (0, 1), (1, 1), (1, -1), (2, 1), (1, 2), (2, -1), (1, -2)]   # and their reverses

# World-frame obstacle shape. circles: [(x, y, r)], rects: [(cx, cy, yaw, sx, sy)]
# outer: (cx, cy, yaw, sx, sy) box containing all of them
Obstacle = namedtuple('Obstacle', 'circles rects outer')
Plan = namedtuple('Plan', 'path label_ms search_ms exact_checks')   # path: [(x, y)] or None


# ---------- 2D geometry ----------

def point_segment(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    n = dx * dx + dy * dy
    f = 0.0 if n == 0 else min(1.0, max(0.0, ((px - ax) * dx + (py - ay) * dy) / n))
    return math.hypot(px - ax - f * dx, py - ay - f * dy)


def segment_rect(a, b, rect):
    """Distance from segment a-b to a filled rectangle (0 if they touch)."""
    cx, cy, yaw, sx, sy = rect
    c, s = math.cos(yaw), math.sin(yaw)
    (ax, ay), (bx, by) = ((c * (x - cx) + s * (y - cy), -s * (x - cx) + c * (y - cy)) for x, y in (a, b))
    hx, hy = sx / 2, sy / 2
    # clip the segment against the box; anything left means they touch
    t0, t1 = 0.0, 1.0
    for p, d, h in ((ax, bx - ax, hx), (ay, by - ay, hy)):
        if d == 0:
            if abs(p) > h:
                t0, t1 = 1.0, 0.0
        else:
            u, v = sorted(((-h - p) / d, (h - p) / d))
            t0, t1 = max(t0, u), min(t1, v)
    if t0 <= t1:
        return 0.0
    ends = (math.hypot(max(abs(x) - hx, 0), max(abs(y) - hy, 0)) for x, y in ((ax, ay), (bx, by)))
    corners = (point_segment(x, y, ax, ay, bx, by) for x in (-hx, hx) for y in (-hy, hy))
    return min(min(ends), min(corners))


def clearance(a, b, obstacle):
    """Distance from the robot-centre segment a-b to an obstacle's true shape."""
    d = math.inf
    for x, y, r in obstacle.circles:
        d = min(d, point_segment(x, y, *a, *b) - r)
    for rect in obstacle.rects:
        d = min(d, segment_rect(a, b, rect))
    return d


def disc_obstacle(x, y, r):
    return Obstacle([(x, y, r)], [], (x, y, 0.0, 2 * r, 2 * r))


def model_obstacle(shapes, x, y, yaw):
    """Obstacle from naive_driver.load_footprint() shapes, placed at a world pose."""
    c, s = math.cos(yaw), math.sin(yaw)
    place = lambda px, py: (x + c * px - s * py, y + s * px + c * py)
    circles, rects, xs, ys = [], [], [], []
    for sh in shapes:
        if sh[0] == 'circle':
            circles.append((*place(sh[1], sh[2]), sh[3]))
            ex = ey = sh[3]
        else:
            _, px, py, ryaw, sx, sy = sh
            rects.append((*place(px, py), yaw + ryaw, sx, sy))
            cr, sr = abs(math.cos(ryaw)), abs(math.sin(ryaw))
            ex, ey = (cr * sx + sr * sy) / 2, (sr * sx + cr * sy) / 2
        xs += [sh[1] - ex, sh[1] + ex]
        ys += [sh[2] - ey, sh[2] + ey]
    mid = place((min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2)
    return Obstacle(circles, rects, (*mid, yaw, max(xs) - min(xs), max(ys) - min(ys)))


def spite_geometry(obstacle, margin):
    """(outer box corners, inner circles) for open-spite, both grown by the safety margin."""
    cx, cy, yaw, sx, sy = obstacle.outer
    c, s = math.cos(yaw), math.sin(yaw)
    hx, hy = sx / 2 + margin, sy / 2 + margin
    corners = [[cx + c * u - s * v, cy + s * u + c * v]
               for u, v in ((-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy))]
    circles = [[x, y, r + margin] for x, y, r in obstacle.circles]
    for rx, ry, ryaw, w, h in obstacle.rects:   # circles along the rectangle's long side
        r, reach = min(w, h) / 2, abs(w - h) / 2
        ux, uy = (math.cos(ryaw), math.sin(ryaw)) if w >= h else (-math.sin(ryaw), math.cos(ryaw))
        n = max(1, math.ceil(2 * reach / r))
        circles += [[rx + ux * k, ry + uy * k, r + margin]
                    for k in (reach * (2 * i / n - 1) for i in range(n + 1))]
    return corners, circles


def load_walls(world_file):
    """Collision boxes of the world's static models: [(cx, cy, yaw, sx, sy)]."""
    walls = []
    for model in ET.parse(world_file).getroot().iter('model'):
        if (model.findtext('static') or '').strip() not in ('true', '1'):
            continue
        for col in model.iter('collision'):
            box = col.find('geometry/box')
            if box is None:
                continue
            if model.find('pose') is not None:
                raise ValueError(f'{model.get("name")}: walls in a posed model are not supported')
            p = [float(v) for v in col.findtext('pose').split()]
            sx, sy, _ = (float(v) for v in box.findtext('size').split())
            walls.append((p[0], p[1], p[5], sx, sy))
    return walls


# ---------- paths ----------

def path_length(path):
    return sum(math.dist(a, b) for a, b in zip(path, path[1:]))


def project(path, p):
    """(segment index, fraction, distance) of the point on `path` closest to p."""
    best = (0, 0.0, math.inf)
    for i, (a, b) in enumerate(zip(path, path[1:])):
        dx, dy = b[0] - a[0], b[1] - a[1]
        n = dx * dx + dy * dy
        f = 0.0 if n == 0 else min(1.0, max(0.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / n))
        d = math.hypot(p[0] - a[0] - f * dx, p[1] - a[1] - f * dy)
        if d <= best[2]:
            best = (i, f, d)
    return best


def remaining(path, p):
    """The part of `path` still ahead of a robot at p, starting at p."""
    return [tuple(p)] + path[project(path, p)[0] + 1:]


def path_gap(a, b):
    """Largest distance between two paths (both ways, sampled every 0.1 m)."""
    def one_way(p, q):
        worst = 0.0
        for u, v in zip(p, p[1:]):
            n = max(1, math.ceil(math.dist(u, v) / 0.1))
            for k in range(n + 1):
                pt = (u[0] + k / n * (v[0] - u[0]), u[1] + k / n * (v[1] - u[1]))
                worst = max(worst, project(q, pt)[2])
        return worst
    return max(one_way(a, b), one_way(b, a))


# ---------- planner ----------

class SpitePlanner:
    def __init__(self, walls, goal, robot_radius, margin):
        self.walls = [Obstacle([], [w], w) for w in walls]
        self.goal = tuple(goal)
        self.radius = robot_radius
        self.keep_out = robot_radius + margin   # robot centre to obstacle surface
        self.margin = margin
        self._build_roadmap(walls)
        self.reset()

    def reset(self):
        """Forget obstacles and the previous path (start of a run)."""
        self.obstacles = {}
        self.previous = None
        for i in range(getattr(self, 'slots', 0)):
            self.core.remove_obstacle(i)
        self.slots = 0
        self.slot_of = {}

    def _wall_free(self, a, b, gap):
        return all(clearance(a, b, w) >= self.radius + gap for w in self.walls)

    def _build_roadmap(self, walls):
        """Grid lattice lined up with the goal; keeps what is wall-free and connected to the goal."""
        xs = [w[0] + s * w[3] / 2 for w in walls for s in (-1, 1)]
        ys = [w[1] + s * w[4] / 2 for w in walls for s in (-1, 1)]
        gx, gy = self.goal
        point = lambda k: (gx + k[0] * GRID, gy + k[1] * GRID)
        free = {}
        for i in range(math.ceil((min(xs) - gx) / GRID), math.floor((max(xs) - gx) / GRID) + 1):
            for j in range(math.ceil((min(ys) - gy) / GRID), math.floor((max(ys) - gy) / GRID) + 1):
                p = point((i, j))
                if self._wall_free(p, p, WALL_MARGIN):
                    free[(i, j)] = p
        if (0, 0) not in free:
            raise ValueError('the goal is too close to a wall')
        links = {k: [] for k in free}
        for k in free:
            for di, dj in STEPS:
                n = (k[0] + di, k[1] + dj)
                if n in free and self._wall_free(free[k], free[n], WALL_MARGIN):
                    links[k].append(n)
                    links[n].append(k)
        index, stack = {(0, 0): 0}, [(0, 0)]
        while stack:
            for n in links[stack.pop()]:
                if n not in index:
                    index[n] = len(index)
                    stack.append(n)
        self.points = [free[k] for k in index]
        self.links = [[(index[n], math.dist(free[k], free[n])) for n in links[k]] for k in index]
        self.core = spite_core.SpiteRoadmap(self.radius)
        for a, nbrs in enumerate(self.links):
            for b, _ in nbrs:
                if a < b:
                    self.core.add_edge(a, b, *self.points[a], *self.points[b])
        self.core.build(min(xs), min(ys), max(xs), max(ys))

    def set_obstacles(self, obstacles):
        """{name: Obstacle} currently in the world; anything left out is gone."""
        for name in self.obstacles.keys() - obstacles.keys():
            self.core.remove_obstacle(self.slot_of[name])
        for name, ob in obstacles.items():
            if self.obstacles.get(name) == ob:
                continue   # hasn't moved
            if name not in self.slot_of:
                self.slot_of[name] = self.slots
                self.slots += 1
            self.core.set_obstacle(self.slot_of[name], *spite_geometry(ob, self.margin))
        self.obstacles = dict(obstacles)
        self.core.update()

    def exact_free(self, a, b):
        return all(clearance(a, b, ob) >= self.keep_out for ob in self.obstacles.values())

    def replan(self, position, obstacles):
        t0 = time.perf_counter()
        self.set_obstacles(obstacles)
        t1 = time.perf_counter()
        self.usable = {}
        self.exact_checks = 0
        path = self._search(tuple(position))
        path = self._prefer_previous(tuple(position), path)
        t2 = time.perf_counter()
        self.previous = path
        return Plan(path, (t1 - t0) * 1e3, (t2 - t1) * 1e3, self.exact_checks)

    def edge_usable(self, a, b):
        key = (a, b) if a < b else (b, a)
        if key not in self.usable:
            label = self.core.label(*key)
            if label == spite_core.Validity.UNKNOWN:
                self.exact_checks += 1
                self.usable[key] = self.exact_free(self.points[a], self.points[b])
            else:
                self.usable[key] = label == spite_core.Validity.VALID
        return self.usable[key]

    def _can_join(self, p, q):
        return self._wall_free(p, q, 0.0) and self.exact_free(p, q)

    def _search(self, position):
        """A* from the robot's position to the goal (vertex 0)."""
        pts, goal = self.points, self.goal
        cost, parent, queue = {}, {}, []
        for v, p in enumerate(pts):
            d = math.dist(p, position)
            if d <= CONNECT and self._can_join(position, p):
                cost[v], parent[v] = d, None
                heapq.heappush(queue, (d + math.dist(p, goal), v))
        done = set()
        while queue:
            _, v = heapq.heappop(queue)
            if v in done:
                continue
            if v == 0:
                path = []
                while v is not None:
                    path.append(v)
                    v = parent[v]
                return [position] + [pts[i] for i in reversed(path)]
            done.add(v)
            for n, step in self.links[v]:
                c = cost[v] + step
                if c < cost.get(n, math.inf) - 1e-9 and self.edge_usable(v, n):
                    cost[n], parent[n] = c, v
                    heapq.heappush(queue, (c + math.dist(pts[n], goal), n))
        return None

    def _prefer_previous(self, position, path):
        """A grid has many equally short paths. Keep the previous one while it is still free and
        just as short, so a path change always means the obstacles forced or allowed it."""
        if path is None or self.previous is None:
            return path
        old = remaining(self.previous, position)
        if len(old) < 2 or path_length(old) > path_length(path) + SAME_COST:
            return path
        if self._can_join(old[0], old[1]) and all(self.exact_free(a, b) for a, b in zip(old[1:], old[2:])):
            return old
        return path
