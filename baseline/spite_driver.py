#!/usr/bin/env python3
"""
Original-SPITE baseline driver: replans at a constant rate from the obstacles' true current
positions, with no knowledge of their future. See baseline/README.md.

Obstacle positions come from the same places naive_driver.py uses: actors from their scripts in the
world file, models from /model/<model>/odometry. The robot's true pose comes from
/model/spite_burger/odometry (wheel odometry drifts once the robot turns).

Started by sim.launch.py with driver:=spite. Writes results/<scenario>/<time>_spite_<rate>hz/:
  metrics.json  result and summary metrics      replans.csv  one row per replan
  trace.csv     robot pose at every control tick
  paths.json    planned path at every replan (draw_path.py puts them on the video)
"""
import argparse
import csv
import json
import math
import os
import sys
from datetime import datetime

import yaml

HERE = os.path.dirname(os.path.realpath(__file__))
REPO = os.path.dirname(HERE)
sys.path[:0] = [HERE, os.path.join(REPO, 'scripts')]

import rclpy                                                                            # noqa: E402
from rclpy.executors import ExternalShutdownException                                   # noqa: E402
from geometry_msgs.msg import TwistStamped                                              # noqa: E402
from nav_msgs.msg import Odometry                                                       # noqa: E402

from naive_driver import GREEN, RED, NaiveDriver, load_actors                           # noqa: E402
from record_video import chown_like                                                     # noqa: E402
from run import BaselineRun, make_planner                                               # noqa: E402


class SpiteDriver(NaiveDriver):
    """Reuses the naive driver's start timing, obstacle subscriptions and markers."""

    def __init__(self, args, scenario, actors, world_file):
        self.run = BaselineRun(make_planner(scenario, world_file), scenario, args.rate)
        self.pose = None
        super().__init__(args, scenario, actors, world_file)
        self.args = args
        self.saved = False
        self.create_subscription(Odometry, '/model/spite_burger/odometry', self.on_true_pose, 10)

    def describe(self):
        return (f'spite baseline: replanning at {self.run.rate:g} Hz from current obstacle positions, '
                f'{len(self.run.planner.points)} roadmap vertices')

    def on_true_pose(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.pose = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def drive(self, v, w):
        if not rclpy.ok():
            return
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x, msg.twist.angular.z = float(v), float(w)
        self.cmd_pub.publish(msg)

    def current_obstacles(self, now):
        poses = {a.name: a.pose(now) for a in self.actors}
        return self.run.obstacles(
            {n: (x, y) for n, (x, y, z) in poses.items() if z >= 0},   # below the floor = not there
            {m: (o['shapes'], *o['pose']) for m, o in self.obstacles.items()})

    def tick(self):
        now = self.now()
        if self.state == 'wait_clock':
            if now > 0 and self.pose and all(o['pose'] for o in self.obstacles.values()):
                self.start_time = self.plan_start(now)
                self.state = 'wait_start'
        elif self.state == 'wait_start':
            self.drive(0, 0)
            if now >= self.start_time:
                self.get_logger().info(f'go! t={now:.1f} s')
                self.run.start(now, *self.pose[:2])
                self.state = 'driving'
        elif self.state == 'driving':
            self.drive(*self.run.step(now, *self.pose, self.current_obstacles(now)))
            if self.run.result:
                self.state = 'stopped'
                r = self.run.result
                log = self.get_logger()
                (log.info if r['success'] else log.error)(
                    f'{"SUCCESS" if r["success"] else "FAILURE"}: {r["reason"]} after {r["time_s"]} s')
                self.save()
                self.drop_marker('result_marker', *self.pose[:2], GREEN if r['success'] else RED)
        else:
            self.drive(0, 0)
            if self.args.exit_when_done:
                raise SystemExit

    def save(self):
        if self.saved or self.run.t_start is None:
            return
        self.saved = True
        result = self.run.result or {'success': False, 'reason': 'interrupted before the run ended',
                                     'replan_rate_hz': self.run.rate}
        base = os.path.join(self.args.output_dir, self.world_name)
        out = os.path.join(base, f'{datetime.now():%Y%m%d-%H%M%S}_spite_{self.run.rate:g}hz')
        os.makedirs(out, exist_ok=True)
        files = [os.path.join(out, n) for n in ('metrics.json', 'replans.csv', 'trace.csv', 'paths.json')]
        with open(files[0], 'w') as f:
            json.dump({'scenario': self.world_name, 'start_time_s': round(self.run.t_start, 2), **result}, f, indent=2)
        with open(files[1], 'w', newline='') as f:
            if self.run.replans:
                w = csv.DictWriter(f, self.run.replans[0].keys())
                w.writeheader()
                w.writerows(self.run.replans)
        with open(files[2], 'w', newline='') as f:
            csv.writer(f).writerows([('t', 'x', 'y', 'yaw'), *self.run.trace])
        with open(files[3], 'w') as f:
            json.dump(self.run.paths, f)
        for p in (self.args.output_dir, base, out, *files):
            chown_like(p, REPO)
        print(f'wrote {out}', flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--world', required=True, help='world file; scenario = scenarios/<world name>.yaml')
    ap.add_argument('--spawn-x', type=float, required=True)
    ap.add_argument('--spawn-y', type=float, required=True)
    ap.add_argument('--spawn-yaw', type=float, default=0.0)
    ap.add_argument('--rate', type=float, default=5.0, help='replans per second of sim time')
    ap.add_argument('--output-dir', default=os.path.join(REPO, 'results'))
    ap.add_argument('--exit-when-done', type=lambda s: s.lower() == 'true', default=False)
    args, ros_args = ap.parse_known_args()
    args.speed = None
    name = os.path.splitext(os.path.basename(args.world))[0]
    with open(os.path.join(REPO, 'scenarios', f'{name}.yaml')) as f:
        scenario = yaml.safe_load(f)

    rclpy.init(args=ros_args)
    node = SpiteDriver(args, scenario, load_actors(args.world), args.world)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, SystemExit):
        pass
    except Exception:
        if rclpy.ok():   # a real error, not the SIGTERM shutdown race inside rclpy
            raise
    finally:
        node.save()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
