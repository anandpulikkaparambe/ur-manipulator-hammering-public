# UR manipulator hammering

A UR robot arm with a hammer in Gazebo (ROS 2 Jazzy). It started as one compliant strike on a block. It now picks a nail from a stand with a second arm, places it anywhere on a wood block and drives it in. Each step is its own task, with its own page:

| # | Task | What it shows | Status |
|---|---|---|---|
| 1 | [Compliant hammering on a block, all 9 UR models](task1_block/README.md) | MoveIt approach + Cartesian compliance control; joint jerk after each impact on UR3 … UR30 | Done |
| 2 | [Driving a nail into wood](task2_nail/README.md) | Closed loop on the nail depth; flush after ~20 strikes | Done |
| 3 | [A second arm holds the nail](task3_holder/README.md) | Two arms share the space; strikes changed from press to blow after the hammer slid onto the gripper | Done |
| 4 | [Pick the nail, place it anywhere, hammer it in](task4_pick/README.md) | Runtime IK for any stand and target; impact nail model, ~1 mm per strike at every position | Done |

Demo videos: [Task 1](videos/task1_block_hammering.webm) · [Task 2](videos/task2_nail_hammering.webm) · [Task 3](videos/task3_two_arm_nail_hammering.webm) · [Task 4](videos/task4_pick_place_hammering.mp4)

## How it works

Every task uses the same pipeline:
1. **Approach:** MoveIt 2 Task Constructor plans a collision-free path to a hover pose above the target, executed with the joint trajectory controller.
2. **Controller switch:** the node swaps the joint trajectory controller for the **FZI Cartesian compliance controller**, so the hammer makes force-sensitive contact instead of following a stiff trajectory.
3. **Strikes:** the node streams Cartesian targets to the controller. In the nail tasks it reads the nail depth after every strike and stops when the nail is flush.

The code is split into one ROS 2 package per task, on top of a shared package (approach, controller switch, strikes, second-arm client, Gazebo model spawning).

## Progress

| When | Step | Task |
|---|---|---|
| Nov–Dec 2025 | First ROS 2 / MoveIt workspace with a UR3e | – |
| Jun 2026 | First compliant strike on a block (UR5) | 1 |
| Dec 2026 | Joint jerk analysis; the same strike on all 9 UR models | 1 |
| Dec 2026 | Why the models differ: controller dynamics, joint effort limits, posture; force/torque sensor; steel block | 1 |
| Dec 2026 | Nail into wood, closed loop on the depth | 2 |
| Dec 2026 | Second UR5 with a gripper holds the nail; blows instead of presses | 3 |
| Dec 2026 | Holder picks the nail and places it anywhere; impact nail model; faster start-up | 4 |

## Future plans

- **One nail model for all nail tasks:** use the impact model of Task 4 in tasks 2 and 3 too.
- **A physical impact model:** hammer, effective arm mass and nail with Hertz / Hunt-Crossley contact, in place of today's placeholder wood resistance.
- **A faster, real swing:** the hammer reaches only ~0.4 m/s at contact; a carpenter swings several m/s.
- **Statistics instead of single runs:** 20 nails per setting, success rate, strikes per nail, aim, run-to-run variance.
- **Uncertain nail position:** find the nail with the force/torque sensor or a camera.

## What I learned
- Making the simulated result depend on the right cause: with a friction nail the drive per strike depended on the arm's posture (1 to 19 mm); an impact model makes it depend on the blow only.
- Running a second robot in the same world and planning around it, with inverse kinematics solved at runtime so the targets can be anywhere.
- Tuning compliance stiffness and PD gains so the controller does not fight Gazebo's physics solver.
- Simulation-time handling for TF lookups in a mixed MoveIt / ros2_control pipeline.
- Working around missing packages on a new ROS distribution (KDL instead of TRAC-IK on Jazzy).
- Closing the loop on the task result (nail depth) instead of a fixed strike count, and checking that the simulation does not reward the wrong behaviour (pushing on after the nail is flush).
- Checking what really happens before tuning: forward kinematics on the recorded joint states showed that the hammer slid off the nail head onto the gripper while the arm kept pushing after the hit, and that the nail only moves in the first ~20 ms of contact.
- Adapting one task to 9 arm models. The heavy UR16e needed a lower hover pose and a deeper strike to reach the block. The long UR20 needed a longer OMPL planning timeout (10 s per attempt) to fold into the hover pose.

## Tech
ROS 2 Jazzy · MoveIt 2 · MoveIt Task Constructor · FZI Cartesian Controllers · ros2_control · Gazebo Harmonic · C++ · Python (NumPy, SciPy, Matplotlib) · Universal Robots UR3–UR30 · Robotiq 2F-140 · KDL

---

> **Code:** the source code is kept in a private repository. It is available on request for interviews and technical discussions.
