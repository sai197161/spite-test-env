#!/usr/bin/env python3
"""
Baseline "no replanning" driver: drives the robot straight from its spawn toward the scenario
goal at max speed and never reacts to anything it senses.

It times its start so the robot reaches the actor's crossing point at the same moment the actor
does, so the encounter happens every run. While driving it checks the robot-to-actor distance
(robot pose from /odom, actor pose from the scenario's waypoint schedule). When they get closer
than the scenario's collision_distance it:
  - logs COLLISION with the sim time and distance,
  - stops the robot,
  - drops a red marker disc on the floor at the collision point (visible to the demo camera).

Actors in Gazebo have no physics, so without this check the robot would just drive through them.

Usage (normally started by sim.launch.py with driver:=naive):
  python3 naive_driver.py --world worlds/perpendicular_hallways.sdf \
      --spawn-x -4.5 --spawn-y 0 --spawn-yaw 0 --ros-args -p use_sim_time:=true
"""
import argparse
import math
import os
import subprocess

import yaml

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry

ACCEL = 1.0  # m/s^2, max_linear_acceleration of the DiffDrive plugin in spite_burger

MARKER_SDF = """<?xml version="1.0"?>
<sdf version="1.8"><model name="collision_marker"><static>true</static><link name="l">
<visual name="v"><geometry><cylinder><radius>{r}</radius><length>0.01</length></cylinder></geometry>
<material><ambient>1 0 0 1</ambient><diffuse>1 0 0 1</diffuse><emissive>0.6 0 0 1</emissive></material>
</visual></link></model></sdf>"""


# ---------- actor schedule (pure math, no ROS) ----------

def actor_xy(waypoints, period, t):
    """Actor position at sim time t, linear between waypoints, looping every `period`."""
    tt = t % period
    for a, b in zip(waypoints, waypoints[1:]):
        if a['t'] <= tt <= b['t']:
            f = 0.0 if b['t'] == a['t'] else (tt - a['t']) / (b['t'] - a['t'])
            return a['x'] + f * (b['x'] - a['x']), a['y'] + f * (b['y'] - a['y'])
    return waypoints[-1]['x'], waypoints[-1]['y']


def crossings(waypoints, period, start, direction, horizon):
    """(time, distance along robot path) for each time the actor crosses the robot's path line,
    sorted by time, up to `horizon` seconds."""
    sx, sy = start
    dx, dy = direction
    lateral = lambda x, y: dx * (y - sy) - dy * (x - sx)   # signed distance from the path line
    along = lambda x, y: dx * (x - sx) + dy * (y - sy)
    out = []
    k = 0
    while k * period < horizon:
        for a, b in zip(waypoints, waypoints[1:]):
            la, lb = lateral(a['x'], a['y']), lateral(b['x'], b['y'])
            if la == lb or (la > 0) == (lb > 0) and la != 0 and lb != 0:
                continue
            f = la / (la - lb)
            t = k * period + a['t'] + f * (b['t'] - a['t'])
            x, y = a['x'] + f * (b['x'] - a['x']), a['y'] + f * (b['y'] - a['y'])
            out.append((t, along(x, y)))
        k += 1
    return sorted(set(out))


# ---------- ROS node ----------

class NaiveDriver(Node):
    def __init__(self, args, scenario):
        super().__init__('naive_driver')
        robot = scenario['robot']
        actor = scenario['actors'][0]
        self.world_name = os.path.splitext(os.path.basename(scenario['world']))[0]
        self.speed = args.speed if args.speed else robot['max_linear_velocity']
        self.waypoints = actor['waypoints']
        self.period = actor['loop_period']
        self.collision_distance = actor['collision_distance']
        self.actor_name = actor['name']

        self.spawn = (args.spawn_x, args.spawn_y)
        self.yaw = args.spawn_yaw
        self.dir = (math.cos(self.yaw), math.sin(self.yaw))
        goal = robot['goal']
        self.goal_dist = self.dir[0] * (goal['x'] - self.spawn[0]) + self.dir[1] * (goal['y'] - self.spawn[1])

        self.odom = None
        self.state = 'wait_clock'
        self.start_time = None
        self.min_dist = float('inf')

        self.cmd_pub = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_timer(0.05, self.tick)
        self.get_logger().info(
            f'naive driver: {self.speed:.2f} m/s straight for {self.goal_dist:.1f} m, no obstacle avoidance')

    def on_odom(self, msg):
        self.odom = msg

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
        # pick the first actor crossing the robot can still reach on time, and back out the start time
        lag = self.speed / (2 * ACCEL)   # distance lost while accelerating, expressed as time
        for t_cross, s in crossings(self.waypoints, self.period, self.spawn, self.dir, now + 300):
            if s <= 0 or s > self.goal_dist:
                continue
            t_start = t_cross - s / self.speed - lag
            if t_start >= now + 0.5:
                self.get_logger().info(
                    f'actor crosses the path at t={t_cross:.1f} s, {s:.1f} m ahead; '
                    f'starting at t={t_start:.1f} s to arrive at the same time')
                return t_start
        self.get_logger().warn('no reachable actor crossing found, starting now')
        return now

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
            ax, ay = actor_xy(self.waypoints, self.period, now)
            d = math.hypot(rx - ax, ry - ay)
            self.min_dist = min(self.min_dist, d)

            if d < self.collision_distance:
                self.send(0.0)
                self.state = 'stopped'
                self.get_logger().error(
                    f'COLLISION with {self.actor_name} at t={now:.2f} s: centers {d:.2f} m apart '
                    f'(robot at {rx:.2f},{ry:.2f}; actor at {ax:.2f},{ay:.2f}). Stopping.')
                self.drop_marker((rx + ax) / 2, (ry + ay) / 2)
                return

            along = self.dir[0] * (rx - self.spawn[0]) + self.dir[1] * (ry - self.spawn[1])
            if along >= self.goal_dist:
                self.send(0.0)
                self.state = 'stopped'
                self.get_logger().info(f'reached goal at t={now:.1f} s, closest actor approach {self.min_dist:.2f} m')
                return

            self.send(self.speed)
            return

        # stopped: keep commanding zero so the robot stays put
        self.send(0.0)

    def drop_marker(self, x, y):
        cmd = ['ros2', 'run', 'ros_gz_sim', 'create',
               '-world', self.world_name, '-name', 'collision_marker',
               '-string', MARKER_SDF.format(r=self.collision_distance),
               '-x', f'{x:.3f}', '-y', f'{y:.3f}', '-z', '0.006']
        subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--world', help='world file; scenario config = scenarios/<world name>.yaml')
    parser.add_argument('--scenario', help='scenario yaml (overrides --world lookup)')
    parser.add_argument('--spawn-x', type=float, required=True)
    parser.add_argument('--spawn-y', type=float, required=True)
    parser.add_argument('--spawn-yaw', type=float, default=0.0)
    parser.add_argument('--speed', type=float, help='m/s (default: scenario max_linear_velocity)')
    args, ros_args = parser.parse_known_args()

    path = args.scenario
    if not path:
        repo_root = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
        name = os.path.splitext(os.path.basename(args.world or ''))[0]
        path = os.path.join(repo_root, 'scenarios', f'{name}.yaml')
    with open(path) as f:
        scenario = yaml.safe_load(f)

    rclpy.init(args=ros_args)
    node = NaiveDriver(args, scenario)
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
