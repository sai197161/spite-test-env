#!/usr/bin/env python3
"""
Quick kinematic version of the scenarios (no Gazebo, no ROS clock): same planner, controller, actor
scripts and metrics as the Gazebo driver, but an ideal robot. Used to sweep replan rates and start
times; use Gazebo for the reported runs.

  python3 baseline/offline_sim.py                         # all scenarios, 1/2/5/10 Hz, 21 start times
  python3 baseline/offline_sim.py --scenarios crowd_hallway --rates 5 --starts 1 --json out.json
  python3 baseline/offline_sim.py --blind                 # reference: same robot, never sees obstacles
  python3 baseline/offline_sim.py --scenarios perpendicular_hallways --actor-speed 0.2 --time-limit 200
"""
import argparse
import faulthandler
import json
import math
import multiprocessing as mp
import os
import sys
from concurrent.futures import ProcessPoolExecutor

import yaml

HERE = os.path.dirname(os.path.realpath(__file__))
REPO = os.path.dirname(HERE)
sys.path[:0] = [HERE, os.path.join(REPO, 'scripts')]

from naive_driver import ACCEL, START_DELAY, crossings, load_actors, load_footprint   # noqa: E402
from obstacle_mover import path_state                                                 # noqa: E402
from run import BaselineRun, make_planner                                             # noqa: E402

DT = 0.05
SCENARIOS = ['perpendicular_hallways', 'crowd_hallway', 'passing_walkers', 'changing_obstacle']
BLIND = False
WORLDS = {}   # filled before forking, so workers share the built roadmaps


def load(name, speed=1.0, time_limit=None):
    with open(os.path.join(REPO, 'scenarios', f'{name}.yaml')) as f:
        scenario = yaml.safe_load(f)
    world = os.path.join(REPO, scenario['world'])
    movers = [(m['model'], load_footprint(world, m['model']), m) for m in scenario.get('moving_obstacles') or []]
    actors = load_actors(world)
    for wps in [a.wps for a in actors] + [m[2]['waypoints'] for m in movers]:
        for w in wps:
            w['t'] /= speed
    for a in actors:
        a.period /= speed
    scenario['duration'] = time_limit or scenario['duration']
    return scenario, actors, movers, make_planner(scenario, world)


def start_time(scenario, actors):
    """Same start the Gazebo drivers use (timed to the crossing actor if the scenario asks for it)."""
    timed = (scenario.get('naive_driver') or {}).get('timed_start_actor')
    if timed:
        r = scenario['robot']
        sp, v = r['spawn'], r['max_linear_velocity']
        actor = next(a for a in actors if a.name == timed)
        for t, s in crossings(actor, (sp['x'], sp['y']), (math.cos(sp['yaw']), math.sin(sp['yaw'])), 300):
            if s > 0 and t - s / v - v / (2 * ACCEL) >= 0.5:
                return t - s / v - v / (2 * ACCEL)
    return START_DELAY


def simulate(job):
    name, rate, offset = job
    scenario, actors = WORLDS[name][:2]
    result = drive(WORLDS[name], rate, start_time(scenario, actors) + offset, BLIND)
    return {'scenario': name, 'start_offset_s': offset, **result}


def drive(world, rate, t, blind=False):
    """One run starting at sim time t. blind: obstacles still count for collisions, but the planner never sees them."""
    scenario, actors, movers, planner = world
    run = BaselineRun(planner, scenario, rate)
    sp = scenario['robot']['spawn']
    x, y, yaw, v = sp['x'], sp['y'], sp['yaw'], 0.0
    planner.__dict__.pop('replan', None)
    if blind:
        planner.replan = lambda pos, _: type(planner).replan(planner, pos, {})
    run.start(t, x, y)
    while run.result is None:
        poses = {a.name: a.pose(t) for a in actors}
        models = {}
        for m, shapes, cfg in movers:
            ox, oy, _, _ = path_state(cfg['waypoints'], t)
            models[m] = (shapes, ox, oy, cfg.get('yaw0', 0.0) + cfg.get('spin', 0.0) * t)
        obs = run.obstacles({n: p[:2] for n, p in poses.items() if p[2] >= 0}, models)
        cmd, w = run.step(t, x, y, yaw, obs)
        v += max(-ACCEL * DT, min(ACCEL * DT, cmd - v))
        yaw += w * DT
        x, y, t = x + v * math.cos(yaw) * DT, y + v * math.sin(yaw) * DT, t + DT
    return run.result


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--scenarios', nargs='+', default=SCENARIOS)
    ap.add_argument('--rates', nargs='+', type=float, default=[1, 2, 5, 10])
    ap.add_argument('--starts', type=int, default=21, help='start times per case, 0.1 s apart')
    ap.add_argument('--jobs', type=int, default=max(1, (os.cpu_count() or 2) * 3 // 4))
    ap.add_argument('--blind', action='store_true', help='hide all obstacles from the planner')
    ap.add_argument('--actor-speed', type=float, default=1.0, help='scale every obstacle speed by this')
    ap.add_argument('--time-limit', type=float, help='s, instead of the scenario duration')
    ap.add_argument('--json', help='also write every run to this file')
    args = ap.parse_args()
    global BLIND
    BLIND = args.blind
    for n in args.scenarios:
        WORLDS[n] = load(n, args.actor_speed, args.time_limit)
    jobs = [(n, r, round(0.1 * k, 1)) for n in args.scenarios for r in args.rates for k in range(args.starts)]
    faulthandler.enable()
    # raises if a worker dies (multiprocessing.Pool would wait for it forever)
    with ProcessPoolExecutor(min(args.jobs, len(jobs)), mp_context=mp.get_context('fork')) as pool:
        rows = list(pool.map(simulate, jobs))
    if args.json:
        with open(args.json, 'w') as f:
            json.dump(rows, f, indent=1)
    mean = lambda rs, k: sum(r[k] for r in rs) / len(rs)
    print(f'{"scenario":24}{"Hz":>4}{"success":>9}{"changes":>9}{"losses":>8}{"wait s":>8}'
          f'{"min gap":>9}{"ms/replan":>11}  failures')
    for n in args.scenarios:
        for rate in args.rates:
            rs = [r for r in rows if r['scenario'] == n and r['replan_rate_hz'] == rate]
            why = {}
            for r in rs:
                if not r['success']:
                    why[r['reason']] = why.get(r['reason'], 0) + 1
            print(f'{n:24}{rate:4g}{sum(r["success"] for r in rs):>5}/{len(rs):<3}{mean(rs, "path_changes"):9.1f}'
                  f'{mean(rs, "path_losses"):8.1f}{mean(rs, "waiting_time_s"):8.1f}'
                  f'{min(r["min_clearance_m"] for r in rs):9.2f}{mean(rs, "replan_ms_median"):11.1f}  '
                  + ', '.join(f'{k} x{v}' for k, v in why.items()))


if __name__ == '__main__':
    main()
