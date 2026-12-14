# SPITE test environments for added temporal dimension

A collection of testing environments. The following scenarios will be added:
1. Perpendicular hallways: robot moving at max velocity would be forced to intersect, forcing replanning
2. Crowd of obstacles moving in on direction, requires weaving
3. Dynamic obstacle that doesn’t interfere planning: overhead for considering dynamic obstacle when it doesn’t interfere with planning
4. Undefined geometry obstacle changes direction/velocity during trajectory to test prediction
5. And more as needed

## Perpendicular hallways with collision
A robot moving at max speed to arrive at a target location would intersect with a moving actor. In this scenario, the turtlebot should be forced to make replanning decisions, such as slowing down or moving around.

### Without replanning: the robot drives into the actor
Baseline run with no replanning (`driver:=naive`): the robot drives straight down its hallway at max speed (0.22 m/s) and ignores its sensors. The walker comes out of the side hallway, hidden by the corner walls until the last moment, and the two collide in the intersection.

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

- **Blue:** the robot, `spite_burger` (TurtleBot3 Burger with an RGB-D camera), driving left to right
- **Walker:** a Gazebo actor pacing the cross hallway at 1.0 m/s
- **Red disc:** where they collided. Gazebo actors have no physics, so the robot would otherwise pass straight through the person. Instead, a collision is flagged when their centers are within 0.35 m, and the robot stops there.

[Full overhead video (35 s)](demos/perpendicular_hallways_naive.mp4)

This is why the robot needs dynamic replanning: the walker can't be seen until the robot is almost at the intersection, so a plan made at the start can't avoid it.

Reproduce (inside the `spite-sim` container):
```bash
ros2 launch /spitesim_ws/src/launch/sim.launch.py world:=/spitesim_ws/src/worlds/perpendicular_hallways.sdf \
    x_pos:=-4.5 driver:=naive record:=true duration:=35
```

