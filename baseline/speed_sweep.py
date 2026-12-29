#!/usr/bin/env python3
"""
Success rate against actor speed in perpendicular_hallways (offline, same planner as Gazebo).

Every run is a real conflict: the robot would be hit if it ignored the actor. For each speed, the
blind robot is used to find the range of start times that end in a collision, and the runs are
spread evenly over that range. (The hallway is symmetric, so the side the actor comes from doesn't matter.)

  python3 baseline/speed_sweep.py
"""
import argparse
import faulthandler
import json
import multiprocessing as mp
import os
from concurrent.futures import ProcessPoolExecutor

import offline_sim as sim
from naive_driver import crossings
from offline_sim import ACCEL

NAME = 'perpendicular_hallways'
STEP = 0.05   # s, resolution of the search for colliding start times
WORLDS = {}   # speed -> world, filled before forking


def hit_when_blind(speed, t):
    return not sim.drive(WORLDS[speed], 1, t, blind=True)['success']


def conflict_starts(job):
    """`count` start times, spread evenly over the range where the blind robot is hit."""
    speed, count = job
    scenario, actors = WORLDS[speed][:2]
    spawn, v = scenario['robot']['spawn'], scenario['robot']['max_linear_velocity']
    lead = -spawn['x'] / v + v / (2 * ACCEL)   # s from start to the crossing point at x = 0
    times = [t - lead for t, s in crossings(actors[0], (spawn['x'], spawn['y']), (1.0, 0.0), 4 * actors[0].period)]
    lo = hi = next(t for t in times if t > 10 / speed)
    while hit_when_blind(speed, lo - STEP):
        lo -= STEP
    while hit_when_blind(speed, hi + STEP):
        hi += STEP
    starts = [lo + (k + 0.5) * (hi - lo) / count for k in range(count)]
    assert all(hit_when_blind(speed, t) for t in starts)
    return starts


def simulate(job):
    speed, rate, t = job
    return {'actor_speed': speed, 'start': round(t, 3), **sim.drive(WORLDS[speed], rate, t)}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--speeds', nargs='+', type=float, default=[0.1, 0.2, 0.3, 0.5, 0.75, 1.0], help='m/s')
    ap.add_argument('--rates', nargs='+', type=float, default=[1, 5, 10], help='Hz')
    ap.add_argument('--runs', type=int, default=20, help='per speed and rate')
    ap.add_argument('--jobs', type=int, default=max(1, (os.cpu_count() or 2) // 2))
    ap.add_argument('--json', help='also write every run to this file')
    args = ap.parse_args()
    faulthandler.enable()
    for s in args.speeds:   # the actor walks at 1 m/s in the world file
        WORLDS[s] = sim.load(NAME, speed=s)
    with ProcessPoolExecutor(args.jobs, mp_context=mp.get_context('fork')) as pool:
        starts = dict(zip(args.speeds, pool.map(conflict_starts, [(s, args.runs) for s in args.speeds])))
        rows = list(pool.map(simulate, [(s, r, t) for s in args.speeds for r in args.rates for t in starts[s]]))
    if args.json:
        with open(args.json, 'w') as f:
            json.dump(rows, f, indent=1)
    print('success rate (%), then failed runs where the robot was moving / waiting for a free path')
    print('actor m/s ' + ''.join(f'{s:>7g}' for s in args.speeds))
    for rate in args.rates:
        cells = [[r for r in rows if r['actor_speed'] == s and r['replan_rate_hz'] == rate] for s in args.speeds]
        print(f'{rate:4g} Hz   ' + ''.join(f'{100 * sum(r["success"] for r in c) / len(c):7.0f}' for c in cells))
        failed = [[r for r in c if not r['success']] for c in cells]
        print('  moving   ' + ''.join(f'{sum(not r["waiting_at_end"] for r in c):>7}' for c in failed))
        print('  waiting  ' + ''.join(f'{sum(r["waiting_at_end"] for r in c):>7}' for c in failed))


if __name__ == '__main__':
    main()
