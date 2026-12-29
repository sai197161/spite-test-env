"""
One baseline run, independent of ROS: replans at a constant rate, follows the path, and measures it.
The Gazebo driver (spite_driver.py) and the quick kinematic sim (offline_sim.py) both use this, so
they run the same planner, controller and metrics.

Success = the robot reached the goal without a collision. Anything else is a failure.
"""
import math

from planner import (SpitePlanner, clearance, disc_obstacle, load_walls, model_obstacle, path_gap,
                     path_length, project, remaining)

MARGIN = 0.15         # m, safety margin around obstacles (0.35 m contact + 0.15 = 0.5 m between centres)
GOAL_TOLERANCE = 0.3  # m, as in the scenarios' pass criteria
CHANGED = 0.25        # m, a replan "changed the path" if it moved it by more than one grid cell
LOOKAHEAD = 0.15      # m
MAX_TURN = 1.5        # rad/s
TURN_IN_PLACE = 0.5   # rad, heading error above which the robot turns before driving


def make_planner(scenario, world_file, margin=MARGIN):
    robot = scenario['robot']
    return SpitePlanner(load_walls(world_file), (robot['goal']['x'], robot['goal']['y']),
                        robot.get('radius', 0.105), margin)


class BaselineRun:
    def __init__(self, planner, scenario, rate):
        self.planner = planner
        planner.reset()
        self.rate = rate
        self.speed = scenario['robot']['max_linear_velocity']
        self.time_limit = scenario['duration']   # s after the start
        contact = (scenario.get('actors') or {}).get('collision_distance', 0.35)
        self.actor_radius = contact - planner.radius   # robot + person = contact distance
        self.path = self.last_path = None
        self.t_start = None
        self.result = None
        self.replans = []       # one row per replan
        self.paths = []         # (t, path or None) per replan
        self.trace = []         # (t, x, y, yaw)
        self.distance = 0.0
        self.stopped_time = 0.0
        self.min_clearance = math.inf
        self.nominal = None

    def obstacles(self, actors, models):
        """actors: {name: (x, y)}, models: {name: (shapes, x, y, yaw)}, as they are right now."""
        obs = {n: disc_obstacle(x, y, self.actor_radius) for n, (x, y) in actors.items()}
        obs.update({n: model_obstacle(*m) for n, m in models.items()})
        return obs

    def start(self, t, x, y):
        self.nominal = path_length(self.planner.replan((x, y), {}).path) - GOAL_TOLERANCE
        self.planner.reset()
        self.t_start = self.next_replan = t

    def step(self, t, x, y, yaw, obstacles):
        """Call every control tick. Returns (forward, turn) speeds; self.result is set at the end."""
        if self.result is not None:
            return 0.0, 0.0
        if self.trace:
            self.distance += math.dist(self.trace[-1][1:3], (x, y))
            if self.path is None:
                self.stopped_time += t - self.trace[-1][0]
        self.trace.append((t, x, y, yaw))

        hit = self._collision(x, y, obstacles)
        if hit:
            return self._finish(t, False, f'collision with {hit}')
        if math.dist((x, y), self.planner.goal) <= GOAL_TOLERANCE:
            return self._finish(t, True, 'reached goal')
        if t - self.t_start >= self.time_limit:
            return self._finish(t, False, 'timeout')

        if t >= self.next_replan - 1e-6:
            self._replan(t, x, y, obstacles)
            while self.next_replan <= t + 1e-6:
                self.next_replan += 1.0 / self.rate
        return self._follow(x, y, yaw)

    def _collision(self, x, y, obstacles):
        p = (x, y)
        for name, ob in obstacles.items():
            gap = clearance(p, p, ob) - self.planner.radius
            self.min_clearance = min(self.min_clearance, gap)
            if gap < 0:
                return name
        if any(clearance(p, p, w) < self.planner.radius for w in self.planner.walls):
            return 'wall'
        return None

    def _replan(self, t, x, y, obstacles):
        plan = self.planner.replan((x, y), obstacles)
        gap = None
        if plan.path and self.last_path:
            gap = path_gap(plan.path, remaining(self.last_path, (x, y)))
        self.replans.append({
            't': round(t, 3), 'has_path': plan.path is not None,
            'lost_path': plan.path is None and self.path is not None,
            'path_moved': gap, 'changed': gap is not None and gap > CHANGED,
            'length': path_length(plan.path) if plan.path else None,
            'label_ms': plan.label_ms, 'search_ms': plan.search_ms, 'exact_checks': plan.exact_checks})
        self.path = plan.path
        self.paths.append((round(t, 3), plan.path))
        if plan.path:
            self.last_path = plan.path

    def _follow(self, x, y, yaw):
        if self.path is None:   # every route is blocked: stop and wait for the next replan
            return 0.0, 0.0
        i, f, _ = project(self.path, (x, y))
        a, b = self.path[i], self.path[i + 1]
        p = (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]))
        left = LOOKAHEAD
        while True:   # walk LOOKAHEAD metres along the path
            d = math.dist(p, b)
            if d >= left or i + 2 >= len(self.path):
                k = min(1.0, left / d) if d > 0 else 0.0
                p = (p[0] + k * (b[0] - p[0]), p[1] + k * (b[1] - p[1]))
                break
            left -= d
            i, p = i + 1, b
            b = self.path[i + 1]
        err = math.atan2(p[1] - y, p[0] - x) - yaw
        err = math.atan2(math.sin(err), math.cos(err))
        turn = max(-MAX_TURN, min(MAX_TURN, 3.0 * err))
        return (0.0 if abs(err) > TURN_IN_PLACE else self.speed * math.cos(err)), turn

    def _finish(self, t, success, reason):
        ms = sorted(r['label_ms'] + r['search_ms'] for r in self.replans) or [0.0]
        moved = [r['path_moved'] for r in self.replans if r['path_moved'] is not None]
        elapsed = t - self.t_start
        self.result = {
            'success': success, 'reason': reason, 'replan_rate_hz': self.rate,
            'time_s': round(elapsed, 2), 'nominal_time_s': round(self.nominal / self.speed, 2),
            'path_length_m': round(self.distance, 3), 'nominal_length_m': round(self.nominal, 3),
            'path_changes': sum(r['changed'] for r in self.replans),
            'path_losses': sum(r['lost_path'] for r in self.replans),
            'mean_path_movement_m': round(sum(moved) / len(moved), 4) if moved else 0.0,
            'waiting_time_s': round(self.stopped_time, 2),
            'waiting_at_end': self.path is None,
            'min_clearance_m': round(self.min_clearance, 3) if math.isfinite(self.min_clearance) else None,
            'replan_ms_median': round(ms[len(ms) // 2], 2),
            'replan_ms_max': round(ms[-1], 2),
            'end_position': [round(v, 2) for v in self.trace[-1][1:3]],
        }
        return 0.0, 0.0
