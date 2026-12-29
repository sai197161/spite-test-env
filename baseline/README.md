# Baseline: original SPITE + replanning at a constant rate

Tests SPITE with only current obstacle positions (ground truth, no perception involved).

Uses [open-spite](https://github.com/parasollab/open-spite) unmodified (commit pinned in the `Dockerfile`).

## Overview

1. **Roadmap** : 0.25 m grid over the free space is generated once, walls included. open-spite builds an outer box and an inner swept sphere per edge.
2. **Relabel** : occurs at every replan. move each obstacle's geometry, call `ShallowUpdate()`. Edges become `VALID`, `INVALID` or `UNKNOWN`.
3. **Search**: A* from the robot to the goal, exact checking only at relevant `UNKNOWN`.
4. **Drive**: follow the path until the next replan, or wait if no available routes.

## Run

Gazebo (writes `results/<scenario>/<time>_spite_<rate>hz/`: `metrics.json`, `replans.csv`, `trace.csv`, `paths.json`):
```bash
docker run --rm -e PYTHONDONTWRITEBYTECODE=1 -v "$PWD":/spitesim_ws/src spite-sim \
    ros2 launch /spitesim_ws/src/launch/sim.launch.py world:=/spitesim_ws/src/worlds/perpendicular_hallways.sdf \
    x_pos:=-4.5 driver:=spite replan_rate:=5.0
```

## Metrics

| Metric | Significance |
|---|---|
| `success`, `reason` | outcome |
| `path_length_m`, `time_s` | driven; `nominal_*` is the same trip with no obstacles |
| `path_changes` | effective replans |
| `path_losses` | times every route became blocked |
| `mean_path_movement_m` | average movement of the path per replan |
| `min_clearance_m` | smallest gap between robot and obstacle surfaces |
| `replan_ms_*` | wall-clock time per replan |

## Results

| Scenario | Outcome | Time (s) | Path (m) |
|---|---|---|---|
| `perpendicular_hallways` | collision | 20.3 | 4.4 of 8.7 |
| `crowd_hallway` | collision | 11.3 - 11.4 | 2.0 - 2.1 of 13.7 |
| `passing_walkers` | success | 62.6 | 13.7 of 13.7 |
| `changing_obstacle` | collision | 25.9 - 26.0 | 5.6 - 5.7 of 13.7 |

Success rate against actor speed in `perpendicular_hallways` (offline sim, `baseline/speed_sweep.py`), 20 runs each, all timed so a robot that ignores the actor gets hit:

| Actor speed (m/s) | 0.1 | 0.2 | 0.3 | 0.5 | 0.75 | 1.0 |
|---|---|---|---|---|---|---|
| Blind | 0% | 0% | 0% | 0% | 0% | 0% |
| 1 Hz | 40% | 30% | 10% | 0% | 0% | 0% |
| 5 Hz | 40% | 60% | 40% | 25% | 15% | 10% |
| 10 Hz | 35% | 60% | 40% | 25% | 15% | 10% |

At 5 and 10 Hz, almost all failures are the robot waiting with no free path while the actor walks into it.

Gazebo check, one run per case: same outcome in 4 of 6. The other two (0.2 m/s) were near misses that collided offline and succeeded in Gazebo.

## Demos

### Perpendicular hallways: collision

<table>
  <tr>
    <td><img src="../demos/perpendicular_hallways_spite.gif" width="480" alt="The plan bends around the actor crossing the intersection, straightens, and the actor returns and hits the robot"></td>
    <td><img src="../demos/perpendicular_hallways_spite.png" width="320" alt="The plan goes straight past an approaching actor"></td>
  </tr>
  <tr>
    <td align="center">11 to 25 s</td>
    <td align="center">0.3 s before the collision, t = 22.9 s</td>
  </tr>
</table>

[Full overhead video (30 s)](../demos/perpendicular_hallways_spite.mp4)

### Crowd moving in one direction: collision

<table>
  <tr>
    <td><img src="../demos/crowd_hallway_spite.gif" width="480" alt="The detour around the nearest actor slides toward the robot until the actor reaches it"></td>
    <td><img src="../demos/crowd_hallway_spite.png" width="320" alt="The plan bends around an actor that is almost touching the robot"></td>
  </tr>
  <tr>
    <td align="center">5 to 15 s</td>
    <td align="center">0.5 s before the collision, t = 11.8 s</td>
  </tr>
</table>

[Full overhead video (18 s)](../demos/crowd_hallway_spite.mp4)

### Dynamic obstacles that don't interfere: success
The plan briefly detours around an actor crossing 2.5 m ahead, but the actor is gone before the robot gets there.

<table>
  <tr>
    <td><img src="../demos/passing_walkers_spite.gif" width="480" alt="The robot crosses the room while actors pass; the plan bends briefly and straightens again"></td>
    <td><img src="../demos/passing_walkers_spite.png" width="320" alt="The plan detours around an actor crossing ahead"></td>
  </tr>
  <tr>
    <td align="center">Whole run at 4x speed</td>
    <td align="center">Unneeded detour, t = 35.4 s</td>
  </tr>
</table>

[Full overhead video (68 s)](../demos/passing_walkers_spite.mp4)

### Obstacle that changes its trajectory: collision
less than 1.5 s before contact.

<table>
  <tr>
    <td><img src="../demos/changing_obstacle_spite.gif" width="480" alt="The orange obstacle cuts toward the robot; the plan bends only just before it hits"></td>
    <td><img src="../demos/changing_obstacle_spite.png" width="320" alt="The plan bends around the obstacle, which is already next to the robot"></td>
  </tr>
  <tr>
    <td align="center">20 to 29 s</td>
    <td align="center">0.4 s before the collision, t = 26.6 s</td>
  </tr>
</table>

[Full overhead video (33 s)](../demos/changing_obstacle_spite.mp4)

## Known limits

- Uses ground truth
- test variable obstacle speeds
