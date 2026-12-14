# SPITE test environments for added temporal dimension

A collection of testing environments. The following scenarios will be added:
1. Perpendicular hallways: robot moving at max velocity would be forced to intersect, forcing replanning
2. Crowd of obstacles moving in on direction, requires weaving
3. Dynamic obstacle that doesn’t interfere planning: overhead for considering dynamic obstacle when it doesn’t interfere with planning
4. Undefined geometry obstacle changes direction/velocity during trajectory to test prediction
5. And more as needed

## How to run
Everything runs in Docker (ROS 2 Jazzy + Gazebo Harmonic), headless. You need a Linux x86_64 machine with Docker; no GPU is needed. The sim runs about real time with CPU rendering.

**1. Clone and build the image** (once):
```bash
git clone https://github.com/sai197161/spite-test-env.git
cd spite-test-env
docker build -t spite-sim .
```
If `docker` needs `sudo`, add yourself to the docker group (`sudo usermod -aG docker $USER`, then log in again).

**2. Run a scenario.** From the repo root, this runs the perpendicular hallways scenario with the no-replanning driver and records a video:
```bash
docker run --rm --name spite-demo -e PYTHONDONTWRITEBYTECODE=1 -v "$PWD":/spitesim_ws/src spite-sim \
    ros2 launch /spitesim_ws/src/launch/sim.launch.py world:=/spitesim_ws/src/worlds/perpendicular_hallways.sdf \
    x_pos:=-4.5 driver:=naive record:=true duration:=35
```
The launch shuts down by itself once the video is recorded. Without `record:=true` it runs until you press Ctrl-C (or `docker stop spite-demo`). The first run downloads the actor mesh from Gazebo Fuel, so it needs internet.

| Scenario | `world:=/spitesim_ws/src/worlds/...` | `x_pos:=` | `duration:=` |
|---|---|---|---|
| Perpendicular hallways | `perpendicular_hallways.sdf` | `-4.5` | `35` |
| Crowd moving in one direction | `crowd_hallway.sdf` | `-7.0` | `22` |
| Dynamic obstacles that don't interfere | `passing_walkers.sdf` | `-7.0` | `68` |

**Launch arguments**
| Argument | Default | Meaning |
|---|---|---|
| `world` | TurtleBot3 empty world | world file to load |
| `x_pos`, `y_pos`, `yaw` | `0.0` | robot spawn pose (m, m, rad) |
| `driver` | `none` | `none`: robot stays put. `naive`: drives straight to the goal at max speed and never replans; logs and marks collisions |
| `record` | `false` | record the overhead demo camera to a video |
| `duration` | `60.0` | sim seconds of video to record |
| `video_topic` | `/demo_cam/image` | image topic to record |
| `output_dir` | `results/` | where videos are saved |

**3. Outputs.** Videos go to `results/<scenario>/<timestamp>/demo.mp4` in the repo (git-ignored). To turn a run into the README demo files (`demos/<scenario>.mp4`, `.gif`, `.png`):
```bash
GIF_CROP=240 GIF_WIDTH=480 GIF_START=15 GIF_SECONDS=14 STILL_AT=23.7 scripts/keep_demo.sh perpendicular_hallways
```
See the top of `scripts/keep_demo.sh` for the crop, speed and size options. `demos/*.mp4` are stored with Git LFS (`git lfs install` once before committing them).

**Interactive shell** (for `ros2 topic list`, `ros2 bag record`, running nodes by hand):
```bash
docker run --rm -it --name spite-shell -v "$PWD":/spitesim_ws/src spite-sim
```
Open more shells in the same container with `docker exec -it spite-shell bash`.

**Notes**
- Run `git pull` on the host, not inside the container: files created in the container are owned by root, and git refuses to run in a repo owned by another user.
- `-e PYTHONDONTWRITEBYTECODE=1` stops the container from leaving root-owned `__pycache__` folders in the repo, which would block `git pull`.
- Actor positions aren't published by Gazebo. The naive driver reads the actors' scripted trajectories from the world file to check for collisions.
- To clean up: `docker rmi spite-sim`, and delete the repo folder.

## Perpendicular hallways with collision
A robot moving at max speed to arrive at a target location would intersect with a moving actor. In this scenario, the turtlebot should be forced to make replanning decisions, such as slowing down or moving around.

<table>
  <tr>
    <td><img src="demos/perpendicular_hallways_naive.gif" width="400" alt="Close-up of the intersection: the blue robot drives left to right, the walker steps into its path, a red disc marks the collision"></td>
    <td><img src="demos/perpendicular_hallways_naive.png" width="400" alt="Moment of collision: walker on top of the stopped robot, red collision marker"></td>
  </tr>
  <tr>
    <td align="center">Close-up of the intersection, 15 to 29 s</td>
    <td align="center">Collision at t = 23.2 s</td>
  </tr>
</table>

[Full overhead video (35 s)](demos/perpendicular_hallways_naive.mp4)

The actor can't be seen until the robot is almost at the intersection, so a plan made at the start of the scenario is no longer valid.

Reproduce (inside the `spite-sim` container):
```bash
ros2 launch /spitesim_ws/src/launch/sim.launch.py world:=/spitesim_ws/src/worlds/perpendicular_hallways.sdf \
    x_pos:=-4.5 driver:=naive record:=true duration:=35
```


## Crowd moving in one direction
A crowd of 7 actors moves down a 4 m wide, 16 m long hallway, all heading toward the robot. They are spread over 5 lanes at different speeds (0.85–1.15 m/s) and start times, so 4–7 people are in the hallway at once and gaps keep opening and closing. To get from one end to the other, the robot has to weave between actors in neighboring lanes.

<table>
  <tr>
    <td><img src="demos/crowd_hallway.gif" width="540" alt="The blue robot drives into the hallway from the left while the crowd walks toward it; a walker in its lane walks into it and a red disc marks the collision"></td>
    <td><img src="demos/crowd_hallway.png" width="260" alt="Moment of collision: a walker has just walked through the stopped robot, red collision marker"></td>
  </tr>
  <tr>
    <td align="center">Robot's half of the hallway, 0 to 16 s</td>
    <td align="center">Collision at t = 12.0 s</td>
  </tr>
</table>

[Full overhead video (22 s, whole hallway)](demos/crowd_hallway.mp4)

The system must keep predicting where each actor is going and replanning.

The crowd is generated by `scripts/gen_crowd_actors.py`.

Reproduce (inside the `spite-sim` container):
```bash
ros2 launch /spitesim_ws/src/launch/sim.launch.py world:=/spitesim_ws/src/worlds/crowd_hallway.sdf \
    x_pos:=-7.0 driver:=naive record:=true duration:=22
```

## Dynamic obstacles that don't interfere
Three actors move around an open 16 × 8 m room while the robot drives across it: one walks the opposite way 1.0 m beside the robot's path, one crosses 2.5 m in front of it, and one crosses 2.5 m behind it. None of them gets in the way, so driving straight at full speed is already safe. This scenario measures overhead: the system should keep driving straight at full speed, and any slowdown, detour or replanning is pure cost.

<table>
  <tr>
    <td><img src="demos/passing_walkers.gif" width="540" alt="The blue robot drives straight across the room from left to right while three actors pass beside it, in front of it and behind it; a green disc marks the goal"></td>
    <td><img src="demos/passing_walkers.png" width="260" alt="Closest pass: an actor walks by 1.0 m from the robot"></td>
  </tr>
  <tr>
    <td align="center">Whole run at 4x speed</td>
    <td align="center">Closest pass, t = 17.1 s (1.0 m)</td>
  </tr>
</table>

[Full overhead video (68 s)](demos/passing_walkers.mp4)

Without replanning the robot reaches the goal (green disc) at t = 64.9 s with no collision; the closest approaches are 1.00 m, 2.47 m and 2.41 m. A planner should match this: reach the goal within 70 s, with path efficiency ≥ 0.95.

The actors are generated by `scripts/gen_passing_walkers.py`.

Reproduce (inside the `spite-sim` container):
```bash
ros2 launch /spitesim_ws/src/launch/sim.launch.py world:=/spitesim_ws/src/worlds/passing_walkers.sdf \
    x_pos:=-7.0 driver:=naive record:=true duration:=68
```
