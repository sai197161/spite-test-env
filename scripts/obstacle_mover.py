#!/usr/bin/env python3
"""
Moves the scenario's moving obstacles (models, not actors) along scripted paths.

For each entry in the scenario's `moving_obstacles` it follows the waypoints (sim time, world x/y;
linear in between, holds the last one) while spinning at `spin` rad/s. Each tick it commands
  velocity = path velocity + K * (where it should be - where it is)
through the model's VelocityControl system (/model/<model>/cmd_vel, in the model's own frame), using
the pose from its OdometryPublisher (/model/<model>/odometry, world frame). Closing the loop on the
pose keeps the obstacle on schedule even though this node starts a moment after the sim does.

Started by sim.launch.py for every world; exits right away if the scenario has no moving obstacles.
  python3 obstacle_mover.py --world worlds/changing_obstacle.sdf --ros-args -p use_sim_time:=true
"""
import argparse
import math
import os

import yaml

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

K_POS = 1.5   # 1/s
K_YAW = 1.5   # 1/s
RATE = 30.0   # Hz


def path_state(wps, t):
    """(x, y, vx, vy) on the piecewise-linear path at time t."""
    if t <= wps[0]['t']:
        return wps[0]['x'], wps[0]['y'], 0.0, 0.0
    for a, b in zip(wps, wps[1:]):
        if a['t'] <= t <= b['t']:
            dt = b['t'] - a['t']
            f = (t - a['t']) / dt
            vx, vy = (b['x'] - a['x']) / dt, (b['y'] - a['y']) / dt
            return a['x'] + f * (b['x'] - a['x']), a['y'] + f * (b['y'] - a['y']), vx, vy
    return wps[-1]['x'], wps[-1]['y'], 0.0, 0.0


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Obstacle:
    def __init__(self, node, cfg):
        self.model = cfg['model']
        self.wps = sorted(cfg['waypoints'], key=lambda w: w['t'])
        self.spin = cfg.get('spin', 0.0)
        self.yaw0 = cfg.get('yaw0', 0.0)
        self.pose = None
        self.pub = node.create_publisher(Twist, f'/model/{self.model}/cmd_vel', 10)
        node.create_subscription(Odometry, f'/model/{self.model}/odometry', self.on_odom, 10)

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, yaw)

    def command(self, t):
        if self.pose is None:
            return
        x, y, yaw = self.pose
        px, py, vx, vy = path_state(self.wps, t)
        wx = vx + K_POS * (px - x)                    # world-frame velocity
        wy = vy + K_POS * (py - y)
        c, s = math.cos(yaw), math.sin(yaw)
        msg = Twist()
        msg.linear.x = c * wx + s * wy                 # -> model frame
        msg.linear.y = -s * wx + c * wy
        msg.angular.z = self.spin + K_YAW * wrap(self.yaw0 + self.spin * t - yaw)
        self.pub.publish(msg)


class Mover(Node):
    def __init__(self, configs):
        super().__init__('obstacle_mover')
        self.obstacles = [Obstacle(self, c) for c in configs]
        self.create_timer(1.0 / RATE, self.tick)
        self.get_logger().info('moving ' + ', '.join(o.model for o in self.obstacles))

    def tick(self):
        t = self.get_clock().now().nanoseconds * 1e-9
        if t <= 0 or not rclpy.ok():
            return
        for o in self.obstacles:
            o.command(t)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--world', help='world file; scenario = scenarios/<world name>.yaml')
    parser.add_argument('--scenario', help='scenario yaml (overrides the --world lookup)')
    args, ros_args = parser.parse_known_args()

    path = args.scenario
    if not path:
        repo_root = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
        name = os.path.splitext(os.path.basename(args.world or ''))[0]
        path = os.path.join(repo_root, 'scenarios', f'{name}.yaml')
    configs = []
    if os.path.exists(path):
        with open(path) as f:
            configs = (yaml.safe_load(f) or {}).get('moving_obstacles') or []
    if not configs:
        return   # nothing to move in this world

    rclpy.init(args=ros_args)
    node = Mover(configs)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
