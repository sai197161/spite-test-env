# Baseline: original SPITE, replanning at a constant rate

Tests how far original SPITE gets with continuously moving obstacles. At every replan the planner is given
the obstacles' **true current positions** and nothing else: no velocity, no prediction. Each position
change is treated as a new static environment.

Uses [open-spite](https://github.com/parasollab/open-spite) unmodified (commit pinned in the `Dockerfile`).

## How it works

1. **Roadmap** (once): 0.25 m grid over the free space, walls included. open-spite builds an outer box and an inner swept sphere per edge.
2. **Relabel** (every replan): move each obstacle's geometry, call `ShallowUpdate()`. Edges become `VALID`, `INVALID` or `UNKNOWN`.
3. **Search**: A* from the robot to the goal. `UNKNOWN` edges get an exact check when the search reaches them.
4. **Drive**: follow the path until the next replan. If every route is blocked, stop and wait.

| Setting | Value |
|---|---|
| Obstacle shapes | prebuilt: actors are discs, `moving_obstacle` uses its visuals |
| Safety margin | 0.15 m (actor contact is 0.35 m between centres, so the planner keeps 0.5 m) |
| Replan rate | `replan_rate:=`, default 5 Hz |
| Success | reached within 0.3 m of the goal, no collision, within the scenario's `duration` (counted from the start of driving) |

Any contact is a failure, including an actor walking into the robot while it waits.

## Run

Gazebo (writes `results/<scenario>/<time>_spite_<rate>hz/`: `metrics.json`, `replans.csv`, `trace.csv`, `paths.json`):
```bash
docker run --rm -e PYTHONDONTWRITEBYTECODE=1 -v "$PWD":/spitesim_ws/src spite-sim \
    ros2 launch /spitesim_ws/src/launch/sim.launch.py world:=/spitesim_ws/src/worlds/perpendicular_hallways.sdf \
    x_pos:=-4.5 driver:=spite replan_rate:=5.0
```

To record a video, add `record:=true duration:=30`, then draw the plan on it (needs ffmpeg and Pillow):
```bash
python3 baseline/draw_path.py results/<scenario>/<time> results/<scenario>/<time>_spite_5hz out.mp4
```

Running several sims at once on one machine: give each container its own `-e ROS_DOMAIN_ID=<n>`, otherwise they read each
other's clock and poses.

Quick sweep without Gazebo (same planner, controller and metrics, ideal robot), and tests:
```bash
docker run --rm -v "$PWD":/spitesim_ws/src spite-sim python3 /spitesim_ws/src/baseline/offline_sim.py
docker run --rm -v "$PWD":/spitesim_ws/src spite-sim python3 -m pytest -q /spitesim_ws/src/baseline/tests
```

## Metrics

| Metric | Meaning |
|---|---|
| `success`, `reason` | outcome, and what ended the run |
| `path_length_m`, `time_s` | driven; `nominal_*` is the same trip with no obstacles |
| `path_changes` | replans that moved the path by more than 0.25 m. The raw replan count is just rate x time |
| `path_losses` | times every route became blocked |
| `mean_path_movement_m` | average movement of the path per replan |
| `min_clearance_m` | smallest gap between robot and obstacle surfaces |
| `replan_ms_*` | wall-clock time per replan (Python search, so not a measure of SPITE's speed) |

## Results

Successes over 21 start times, 0 to 2 s after the scenario's own start (offline sim). *Blind* is the same robot with
obstacles hidden from the planner.

| Scenario | Blind | 1 Hz | 2 Hz | 5 Hz | 10 Hz |
|---|---|---|---|---|---|
| `perpendicular_hallways` | 4 | 4 | 4 | 7 | 7 |
| `crowd_hallway` | 0 | 0 | 0 | 0 | 0 |
| `passing_walkers` | 21 | 21 | 21 | 21 | 21 |
| `changing_obstacle` | 0 | 0 | 0 | 0 | 0 |

Gazebo, one run per scenario and rate, at the scenario's own start time. The outcome was the same at every rate:

| Scenario | Outcome | Time (s) | Path (m) |
|---|---|---|---|
| `perpendicular_hallways` | collision | 20.3 | 4.4 of 8.7 |
| `crowd_hallway` | collision | 11.3 - 11.4 | 2.0 - 2.1 of 13.7 |
| `passing_walkers` | success | 62.6 | 13.7 of 13.7 |
| `changing_obstacle` | collision | 25.9 - 26.0 | 5.6 - 5.7 of 13.7 |

Slowing the actor down in `perpendicular_hallways` (5 Hz, `--actor-speed`, `--time-limit 200`):

| Actor speed (m/s) | 0.05 | 0.1 | 0.2 | 0.3 | 0.5 | 1.0 |
|---|---|---|---|---|---|---|
| Successes / 21 | 14 | 15 | 20 | 17 | 12 | 7 |

## Demos

Gazebo runs at 5 Hz. The magenta line is the current plan, the ring is the goal, and a red disc marks a collision.

### Perpendicular hallways: collision
The plan bends around the actor while it is in the intersection, then goes straight again once it leaves. When the actor comes back, the plan stays straight until it is too late.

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
Every plan goes around where the actor is now, so the detour moves toward the robot with it. At t = 8.3 s the crowd blocks every route and the robot stops for about 1 s.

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
The plan ignores the approaching obstacle until it reaches the robot's straight path, less than 1.5 s before contact.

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

- `crowd_hallway` is solvable at the 0.15 m margin, but only by timing the gaps: driving between two lanes leaves 0.4 m to each. A
  search that knows the walkers' future finds a path that keeps 0.5 m and arrives in about 69 s (limit 75 s), from all 5 start times
  tried. It ignores the time the robot needs to turn.
- Scenarios are scripted, so repeated runs are nearly identical. Vary the start time to get a success rate.
