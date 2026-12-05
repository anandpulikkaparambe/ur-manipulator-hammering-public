# UR5 compliant hammering in Gazebo (ROS 2 Jazzy)

A UR5 arm that hammers an object in simulation. It combines rigid motion planning with **Cartesian compliance control**, so the robot can make force-sensitive contact instead of following a stiff trajectory.

## How it works
A custom C++ node runs the task in three phases:
1. **Approach:** MoveIt 2 Task Constructor (MTC) with OMPL plans a collision-free path to a hover pose above the target, executed with the standard joint trajectory controller.
2. **Controller switch:** the node calls the ROS 2 `controller_manager` to swap the joint trajectory controller for the **FZI Cartesian compliance controller**.
3. **Compliant strikes:** the node reads the hammer head's pose from TF and streams Cartesian targets to drive the virtual spring downward, performs 10 consecutive strikes and retracts.

## What I learned
- Tuning compliance stiffness and PD gains so the controller does not fight Gazebo's physics solver.
- Simulation-time handling for TF lookups in a mixed MoveIt / ros2_control pipeline.
- Working around missing packages on a new ROS distribution (KDL instead of TRAC-IK on Jazzy).

## Tech
ROS 2 Jazzy · MoveIt 2 · MoveIt Task Constructor · FZI Cartesian Controllers · ros2_control · Gazebo Harmonic · C++ · UR5

---

> **Code:** the source code is kept in a private repository. It is available on request for interviews and technical discussions.
