"""Run inside the container:  python3 -m pytest -q /spitesim_ws/src/baseline/tests"""
import math
import os
import random
import sys

import pytest

BASE = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
sys.path[:0] = [BASE, os.path.join(os.path.dirname(BASE), 'scripts')]

import spite_core                                                                          # noqa: E402
from planner import (SpitePlanner, clearance, disc_obstacle, model_obstacle, path_gap,     # noqa: E402
                     path_length, segment_rect)
from run import BaselineRun                                                                # noqa: E402

ROOM = [(0, 2, 0, 8, .1), (0, -2, 0, 8, .1), (4, 0, 0, .1, 4), (-4, 0, 0, .1, 4)]
SHAPES = [('box', 0.1, 0.0, 0.0, 0.7, 0.22), ('box', -0.25, 0.2, 0.0, 0.22, 0.5),
          ('circle', 0.35, -0.2, 0.15), ('circle', -0.15, -0.25, 0.17)]
SCENARIO = {'robot': {'max_linear_velocity': 0.22}, 'duration': 60.0, 'actors': {'collision_distance': 0.35}}


@pytest.fixture(scope='module')
def planner():
    return SpitePlanner(ROOM, (3.0, 0.0), 0.105, 0.15)


@pytest.fixture(autouse=True)
def fresh(planner):
    planner.reset()


def edges(p):
    return [(a, b) for a, nbrs in enumerate(p.links) for b, _ in nbrs if a < b]


def test_segment_rect_against_sampling():
    rnd = random.Random(1)
    for _ in range(300):
        rect = (rnd.uniform(-1, 1), rnd.uniform(-1, 1), rnd.uniform(-3, 3), rnd.uniform(.1, 1), rnd.uniform(.1, 1))
        a, b = [(rnd.uniform(-2, 2), rnd.uniform(-2, 2)) for _ in range(2)]
        sampled = min(segment_rect(q, q, rect) for q in
                      ((a[0] + k / 400 * (b[0] - a[0]), a[1] + k / 400 * (b[1] - a[1])) for k in range(401)))
        assert segment_rect(a, b, rect) == pytest.approx(sampled, abs=0.01)


def test_spite_labels_agree_with_exact_checks(planner):
    """VALID must really be free and INVALID must really be blocked, for both obstacle kinds."""
    rnd, seen = random.Random(2), {}
    for _ in range(40):
        x, y = rnd.uniform(-3, 3), rnd.uniform(-1.5, 1.5)
        planner.set_obstacles({'a': disc_obstacle(x, y, 0.245),
                               'b': model_obstacle(SHAPES, -x, y, rnd.uniform(-3, 3))})
        for a, b in edges(planner):
            label = planner.core.label(a, b)
            free = planner.exact_free(planner.points[a], planner.points[b])
            seen[label] = seen.get(label, 0) + 1
            if label == spite_core.Validity.VALID:
                assert free
            elif label == spite_core.Validity.INVALID:
                assert not free
    assert len(seen) == 3 and min(seen.values()) > 100, seen


def test_moving_or_removing_an_obstacle_reopens_edges(planner):
    planner.set_obstacles({'a': disc_obstacle(0, 0, 0.245)})
    assert any(planner.core.label(*e) != spite_core.Validity.VALID for e in edges(planner))
    planner.set_obstacles({})
    assert all(planner.core.label(*e) == spite_core.Validity.VALID for e in edges(planner))


def test_plans_straight_when_free_and_around_when_blocked(planner):
    free = planner.replan((-3, 0), {}).path
    assert path_length(free) == pytest.approx(6.0)
    ob = disc_obstacle(0, 0, 0.245)
    around = planner.replan((-3, 0), {'a': ob}).path
    assert 6.0 < path_length(around) < 6.6
    assert all(clearance(a, b, ob) >= 0.255 for a, b in zip(around, around[1:]))
    assert path_gap(free, around) > 0.4


def test_no_path_when_everything_is_blocked(planner):
    wall = {f'p{i}': disc_obstacle(0, -2 + 0.4 * i, 0.245) for i in range(11)}
    assert planner.replan((-3, 0), wall).path is None
    assert planner.replan((-3, 0), {}).path is not None


def drive(planner, obstacles_at, rate=5):
    run = BaselineRun(planner, SCENARIO, rate)
    x, y, yaw, t = -3.0, 0.0, 0.0, 0.0
    run.start(t, x, y)
    while run.result is None:
        v, w = run.step(t, x, y, yaw, obstacles_at(t))
        yaw += w * 0.05
        x, y, t = x + v * math.cos(yaw) * 0.05, y + v * math.sin(yaw) * 0.05, t + 0.05
    return run


def test_run_reaches_goal_and_replans_at_the_set_rate(planner):
    for rate in (1, 5, 10):
        run = drive(planner, lambda t: {}, rate)
        assert run.result['success'] and run.result['path_changes'] == 0
        assert run.result['path_length_m'] == pytest.approx(5.7, abs=0.05)
        assert len(run.replans) == pytest.approx(run.result['time_s'] * rate, abs=2)


def test_run_detours_a_static_obstacle_without_flickering(planner):
    r = drive(planner, lambda t: {'a': disc_obstacle(0, 0, 0.245)}).result
    assert r['success'] and r['min_clearance_m'] > 0.1 and r['path_changes'] == 0


def test_any_contact_is_a_failure_even_when_stopped(planner):
    def boxed_in(t):   # blocked from the start, then a person walks into the waiting robot
        obs = {f'p{i}': disc_obstacle(0, -2 + 0.4 * i, 0.245) for i in range(11)}
        obs['walker'] = disc_obstacle(-1 - 0.5 * t, 0, 0.245)
        return obs
    r = drive(planner, boxed_in).result
    assert not r['success'] and r['reason'] == 'collision with walker' and r['path_length_m'] == 0


def test_timeout_is_a_failure(planner):
    wall = {f'p{i}': disc_obstacle(0, -2 + 0.4 * i, 0.245) for i in range(11)}
    r = drive(planner, lambda t: wall, 1).result
    assert not r['success'] and r['reason'] == 'timeout'
