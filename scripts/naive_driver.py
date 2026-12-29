#!/usr/bin/env python3
"""
Baseline "no replanning" driver: drives the robot straight from its spawn toward the scenario
goal at max speed and never reacts to anything it senses.

Actor trajectories are read from the world file's <actor><script> waypoints (Gazebo doesn't
publish actor poses, and actors have no physics). While driving, the robot-to-actor distance is
checked for every actor that is above the floor (z > 0; actors hidden below the floor are
skipped). When one gets closer than the scenario's collision_distance the driver:
  - logs COLLISION with the actor name, sim time and distance,
  - stops the robot,
  - drops a red marker disc on the floor at the collision point (visible to the demo camera).
If it reaches the goal instead, it logs each actor's closest approach and drops a green disc there.

Moving obstacles (scenario `moving_obstacles`: models moved by obstacle_mover.py) are checked by
footprint instead: their pose comes from /model/<model>/odometry, their shape from the model's
<visual> boxes/cylinders/spheres in the world file, and a collision is the robot's circle
(robot.radius) overlapping that footprint.

If the scenario sets naive_driver.timed_start_actor, the start is delayed so the robot reaches
that actor's crossing of its path at the same moment the actor does (perpendicular_hallways);
otherwise it starts right away (crowd_hallway).

Usage (normally started by sim.launch.py with driver:=naive):
  python3 naive_driver.py --world worlds/perpendicular_hallways.sdf \
      --spawn-x -4.5 --spawn-y 0 --spawn-yaw 0 --ros-args -p use_sim_time:=true
"""
import argparse
import math
import os
import subprocess
import xml.etree.ElementTree as ET

import yaml

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry

ACCEL = 1.0  # m/s^2, max_linear_acceleration of the DiffDrive plugin in spite_burger
START_DELAY = 1.0  # s after the clock starts, when there is no timed start

MARKER_SDF = """<?xml version="1.0"?>
<sdf version="1.8"><model name="marker"><static>true</static><link name="l">
<visual name="v"><geometry><cylinder><radius>{r}</radius><length>0.01</length></cylinder></geometry>
<material><ambient>{c}</ambient><diffuse>{c}</diffuse><emissive>{e}</emissive></material>
</visual></link></model></sdf>"""
RED = ('1 0 0 1', '0.6 0 0 1')
GREEN = ('0 0.8 0.2 1', '0 0.45 0.1 1')


# ---------- actor trajectories (pure python, no ROS) ----------

class Actor:
    """An actor's scripted trajectory, linear between waypoints (Gazebo uses a spline; with evenly
    spaced waypoints the difference is small)."""

    def __init__(self, name, waypoints, loop):
        self.name = name
        self.wps = waypoints          # [{'t', 'x', 'y', 'z'}], sorted by t
        self.loop = loop
        self.period = waypoints[-1]['t']

    def pose(self, t):
        tt = t % self.period if self.loop and self.period > 0 else min(t, self.period)
        for a, b in zip(self.wps, self.wps[1:]):
            if a['t'] <= tt <= b['t']:
                f = 0.0 if b['t'] == a['t'] else (tt - a['t']) / (b['t'] - a['t'])
                return tuple(a[k] + f * (b[k] - a[k]) for k in ('x', 'y', 'z'))
        last = self.wps[-1]
        return last['x'], last['y'], last['z']


def load_actors(world_file):
    actors = []
    for el in ET.parse(world_file).getroot().iter('actor'):
        script = el.find('script')
        traj = script.find('trajectory') if script is not None else None
        if traj is None:
            continue
        wps = []
        for wp in traj.findall('waypoint'):
            p = [float(v) for v in wp.findtext('pose').split()]
            wps.append({'t': float(wp.findtext('time')), 'x': p[0], 'y': p[1], 'z': p[2]})
        loop = (script.findtext('loop') or 'true').strip().lower() in ('true', '1')
        if len(wps) >= 2:
            actors.append(Actor(el.get('name'), sorted(wps, key=lambda w: w['t']), loop))
    return actors


def load_footprint(world_file, model_name):
    """2D footprint of a model's visuals in the model frame: [('box', x, y, yaw, sx, sy) |
    ('circle', x, y, r)]."""
    shapes = []
    for model in ET.parse(world_file).getroot().iter('model'):
        if model.get('name') != model_name:
            continue
        for vis in model.iter('visual'):
            p = [float(v) for v in (vis.findtext('pose') or '0 0 0 0 0 0').split()]
            geom = vis.find('geometry')
            if geom.find('box') is not None:
                sx, sy, _ = (float(v) for v in geom.find('box').findtext('size').split())
                shapes.append(('box', p[0], p[1], p[5], sx, sy))
            elif geom.find('cylinder') is not None:
                shapes.append(('circle', p[0], p[1], float(geom.find('cylinder').findtext('radius'))))
            elif geom.find('sphere') is not None:
                shapes.append(('circle', p[0], p[1], float(geom.find('sphere').findtext('radius'))))
    return shapes


def footprint_distance(px, py, shapes, ox, oy, oyaw):
    """Signed distance from point (px, py) to the footprint placed at (ox, oy, oyaw); < 0 inside."""
    c, s = math.cos(oyaw), math.sin(oyaw)
    best = math.inf
    for sh in shapes:
        cx, cy = ox + c * sh[1] - s * sh[2], oy + s * sh[1] + c * sh[2]
        if sh[0] == 'circle':
            d = math.hypot(px - cx, py - cy) - sh[3]
        else:
            yaw = oyaw + sh[3]
            dx, dy = px - cx, py - cy
            lx, ly = math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy
            qx, qy = abs(lx) - sh[4] / 2, abs(ly) - sh[5] / 2
            d = math.hypot(max(qx, 0.0), max(qy, 0.0)) + min(max(qx, qy), 0.0)
        best = min(best, d)
    return best


def crossings(actor, start, direction, horizon):
    """(time, distance along robot path) for each time the actor crosses the robot's path line
    above the floor, sorted by time, up to `horizon` seconds."""
    sx, sy = start
    dx, dy = direction
    lateral = lambda w: dx * (w['y'] - sy) - dy * (w['x'] - sx)   # signed distance from the path line
    out = []
    k = 0
    while k * actor.period < horizon:
        for a, b in zip(actor.wps, actor.wps[1:]):
            if a['z'] < 0 and b['z'] < 0:
                continue
            la, lb = lateral(a), lateral(b)
            if la == lb or ((la > 0) == (lb > 0) and la != 0 and lb != 0):
                continue
            f = la / (la - lb)
            t = k * actor.period + a['t'] + f * (b['t'] - a['t'])
            x, y = a['x'] + f * (b['x'] - a['x']), a['y'] + f * (b['y'] - a['y'])
            out.append((t, dx * (x - sx) + dy * (y - sy)))
        k += 1
        if not actor.loop:
            break
    return sorted(set(out))


# ---------- ROS node ----------

class NaiveDriver(Node):
    def __init__(self, args, scenario, actors, world_file):
        super().__init__('naive_driver')
        robot = scenario['robot']
        self.world_name = os.path.splitext(os.path.basename(scenario['world']))[0]
        self.speed = args.speed if args.speed else robot['max_linear_velocity']
        self.actors = actors
        self.collision_distance = (scenario.get('actors') or {}).get('collision_distance', 0.35)
        timed = (scenario.get('naive_driver') or {}).get('timed_start_actor')
        self.timed_actor = next((a for a in actors if a.name == timed), None) if timed else None
        if timed and self.timed_actor is None:
            self.get_logger().warn(f'timed_start_actor "{timed}" not found in the world file')

        self.spawn = (args.spawn_x, args.spawn_y)
        self.yaw = args.spawn_yaw
        self.dir = (math.cos(self.yaw), math.sin(self.yaw))
        goal = robot['goal']
        self.goal_dist = self.dir[0] * (goal['x'] - self.spawn[0]) + self.dir[1] * (goal['y'] - self.spawn[1])

        self.odom = None
        self.state = 'wait_clock'
        self.start_time = None
        self.min_dist = float('inf')
        self.closest = {a.name: (float('inf'), None) for a in actors}   # name -> (distance, sim time)

        # moving obstacles: footprint from the world file, pose from odometry
        self.robot_radius = robot.get('radius', 0.105)
        self.obstacles = {}   # model -> {'shapes', 'pose'}
        for cfg in scenario.get('moving_obstacles') or []:
            m = cfg['model']
            self.obstacles[m] = {'shapes': load_footprint(world_file, m), 'pose': None}
            self.create_subscription(Odometry, f'/model/{m}/odometry',
                                     lambda msg, m=m: self.on_obstacle_odom(m, msg), 10)
            self.closest[m] = (float('inf'), None)   # clearance: robot edge to footprint

        self.cmd_pub = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_timer(0.05, self.tick)
        self.get_logger().info(
            f'{self.describe()}; {len(actors)} actor(s): {", ".join(a.name for a in actors)}')

    def describe(self):
        return f'naive driver: {self.speed:.2f} m/s straight for {self.goal_dist:.1f} m, no obstacle avoidance'

    def on_odom(self, msg):
        self.odom = msg

    def on_obstacle_odom(self, model, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.obstacles[model]['pose'] = (p.x, p.y, yaw)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def robot_xy(self):
        """Odom starts at the spawn pose, so world pose = spawn + rotate(yaw) * odom."""
        ox, oy = self.odom.pose.pose.position.x, self.odom.pose.pose.position.y
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return self.spawn[0] + c * ox - s * oy, self.spawn[1] + s * ox + c * oy

    def send(self, v):
        if not rclpy.ok():   # shutting down (Ctrl-C / launch exit)
            return
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x = v
        self.cmd_pub.publish(msg)

    def plan_start(self, now):
        if self.timed_actor is None:
            return now + START_DELAY
        # first crossing the robot can still reach on time; back out the start time
        lag = self.speed / (2 * ACCEL)   # distance lost while accelerating, expressed as time
        for t_cross, s in crossings(self.timed_actor, self.spawn, self.dir, now + 300):
            if s <= 0 or s > self.goal_dist:
                continue
            t_start = t_cross - s / self.speed - lag
            if t_start >= now + 0.5:
                self.get_logger().info(
                    f'{self.timed_actor.name} crosses the path at t={t_cross:.1f} s, {s:.1f} m ahead; '
                    f'starting at t={t_start:.1f} s to arrive at the same time')
                return t_start
        self.get_logger().warn('no reachable actor crossing found, starting now')
        return now

    def nearest_actor(self, rx, ry, now):
        best = (float('inf'), None, None)
        for a in self.actors:
            ax, ay, az = a.pose(now)
            if az < 0:   # hidden below the floor
                continue
            d = math.hypot(rx - ax, ry - ay)
            if d < self.closest[a.name][0]:
                self.closest[a.name] = (d, now)
            if d < best[0]:
                best = (d, a, (ax, ay))
        return best

    def tick(self):
        now = self.now()
        if self.state == 'wait_clock':
            if now > 0 and self.odom is not None:
                self.start_time = self.plan_start(now)
                self.state = 'wait_start'
            return

        if self.state == 'wait_start':
            self.send(0.0)
            if now >= self.start_time:
                self.get_logger().info(f'go! t={now:.1f} s')
                self.state = 'driving'
            return

        if self.state == 'driving':
            rx, ry = self.robot_xy()
            d, actor, apos = self.nearest_actor(rx, ry, now)
            self.min_dist = min(self.min_dist, d)

            if actor is not None and d < self.collision_distance:
                self.send(0.0)
                self.state = 'stopped'
                ax, ay = apos
                self.get_logger().error(
                    f'COLLISION with {actor.name} at t={now:.2f} s: centers {d:.2f} m apart '
                    f'(robot at {rx:.2f},{ry:.2f}; actor at {ax:.2f},{ay:.2f}). Stopping.')
                self.drop_marker('collision_marker', (rx + ax) / 2, (ry + ay) / 2, RED)
                return

            along = self.dir[0] * (rx - self.spawn[0]) + self.dir[1] * (ry - self.spawn[1])
            if along >= self.goal_dist:
                self.send(0.0)
                self.state = 'stopped'
                self.get_logger().info(f'reached goal at t={now:.1f} s, no collision; closest actor approach {self.min_dist:.2f} m')
                for name, (dist, t) in self.closest.items():
                    seen = f'{dist:.2f} m at t={t:.1f} s' if t is not None else 'never above the floor'
                    kind = 'clearance to' if name in self.obstacles else 'closest approach to'
                    self.get_logger().info(f'  {kind} {name}: {seen}')
                self.drop_marker('goal_marker', rx, ry, GREEN)
                return

            for m, ob in self.obstacles.items():
                if ob['pose'] is None or not ob['shapes']:
                    continue
                gap = footprint_distance(rx, ry, ob['shapes'], *ob['pose']) - self.robot_radius
                if gap < self.closest[m][0]:
                    self.closest[m] = (gap, now)
                if gap < 0:
                    self.send(0.0)
                    self.state = 'stopped'
                    ox, oy, _ = ob['pose']
                    self.get_logger().error(
                        f'COLLISION with {m} at t={now:.2f} s: robot overlaps its footprint '
                        f'(robot at {rx:.2f},{ry:.2f}; obstacle centre at {ox:.2f},{oy:.2f}). Stopping.')
                    self.drop_marker('collision_marker', rx, ry, RED)
                    return

            self.send(self.speed)
            return

        # stopped: keep commanding zero so the robot stays put
        self.send(0.0)

    def drop_marker(self, name, x, y, color):
        cmd = ['ros2', 'run', 'ros_gz_sim', 'create',
               '-world', self.world_name, '-name', name,
               '-string', MARKER_SDF.format(r=self.collision_distance, c=color[0], e=color[1]),
               '-x', f'{x:.3f}', '-y', f'{y:.3f}', '-z', '0.006']
        subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--world', help='world file (actor trajectories); scenario = scenarios/<world name>.yaml')
    parser.add_argument('--scenario', help='scenario yaml (overrides the --world lookup)')
    parser.add_argument('--spawn-x', type=float, required=True)
    parser.add_argument('--spawn-y', type=float, required=True)
    parser.add_argument('--spawn-yaw', type=float, default=0.0)
    parser.add_argument('--speed', type=float, help='m/s (default: scenario max_linear_velocity)')
    args, ros_args = parser.parse_known_args()

    repo_root = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
    path = args.scenario
    if not path:
        name = os.path.splitext(os.path.basename(args.world or ''))[0]
        path = os.path.join(repo_root, 'scenarios', f'{name}.yaml')
    with open(path) as f:
        scenario = yaml.safe_load(f)
    world_file = args.world or os.path.join(repo_root, scenario['world'])
    actors = load_actors(world_file)

    rclpy.init(args=ros_args)
    node = NaiveDriver(args, scenario, actors, world_file)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():   # a real error, not the SIGTERM shutdown race inside rclpy
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
