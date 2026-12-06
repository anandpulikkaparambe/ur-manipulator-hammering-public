# UR3e compliant hammering in Gazebo (ROS 2 Jazzy)

A UR3e arm that hammers an object in simulation. It combines rigid motion planning with **Cartesian compliance control**, so the robot can make force-sensitive contact instead of following a stiff trajectory.

## How it works
A custom C++ node runs the task in three phases:
1. **Approach:** MoveIt 2 Task Constructor (MTC) with OMPL plans a collision-free path to a hover pose above the target, executed with the standard joint trajectory controller.
2. **Controller switch:** the node calls the ROS 2 `controller_manager` to swap the joint trajectory controller for the **FZI Cartesian compliance controller**.
3. **Compliant strikes:** the node reads the hammer head's pose from TF and streams Cartesian targets to drive the virtual spring downward, performs 10 consecutive strikes and retracts.

## Impact analysis: joint jerk
I recorded the joint states at 100 Hz during the 10-strike sequence and computed the jerk of each joint (2nd derivative of joint velocity, Savitzky–Golay filtered) for the 0.5 s after the hammer lands on the block, compared with the 0.5 s before.

![Joint jerk around the first strike](media/joint_jerk_strike1.png)

Mean over 10 strikes, jerk in rad/s³:

| Joint | Peak after impact | Peak before | RMS after | RMS before |
|---|---|---|---|---|
| shoulder_pan | 49.7 | 3.4 | 16.8 | 0.6 |
| shoulder_lift | 84.3 | 75.7 | 49.8 | 44.0 |
| elbow | 104.7 | 51.4 | 44.1 | 30.5 |
| wrist_1 | 385.0 | 307.5 | 152.5 | 94.3 |
| wrist_2 | 40.5 | 21.3 | 18.7 | 4.2 |
| wrist_3 | 15.9 | 6.6 | 6.7 | 2.9 |

- **wrist_1 takes the largest jerk** on every strike (about 380–410 rad/s³).
- The impact adds the most, relative to before contact, at shoulder_pan, wrist_2 and wrist_3, which are almost still before the hammer lands.
- All 10 strikes are consistent: the hammer rests on the block for about 0.9 s each time.
- A 10 Hz ripple during all motion comes from sending the strike target in 100 ms steps. Streaming the target at a higher rate is the next step, to separate the impact from the command steps.

![Hammer height and joint jerk over all 10 strikes](media/joint_jerk_all_strikes.png)

## What I learned
- Tuning compliance stiffness and PD gains so the controller does not fight Gazebo's physics solver.
- Simulation-time handling for TF lookups in a mixed MoveIt / ros2_control pipeline.
- Working around missing packages on a new ROS distribution (KDL instead of TRAC-IK on Jazzy).

## Tech
ROS 2 Jazzy · MoveIt 2 · MoveIt Task Constructor · FZI Cartesian Controllers · ros2_control · Gazebo Harmonic · C++ · UR3e

---

> **Code:** the source code is kept in a private repository. It is available on request for interviews and technical discussions.
