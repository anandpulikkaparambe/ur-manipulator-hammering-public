# UR manipulator hammering analysis

Compliant hammering with Universal Robots arms in Gazebo (ROS 2 Jazzy), with a joint-jerk analysis of each hammer impact on all 9 UR models: UR3, UR3e, UR5, UR5e, UR10, UR10e, UR16e, UR20 and UR30. Two more tasks drive a nail into wood: [Task 2](task2_nail/README.md) with one UR5, and [Task 3](task3_holder/README.md) with a second UR5 that picks the nail up and holds it while the hammer sets it.

The task combines rigid motion planning with **Cartesian compliance control**, so the robot makes force-sensitive contact instead of following a stiff trajectory. The default arm is a UR3. Each model has its own settings file (hover pose, strike depth, planning attempts and timeout), and one script runs a model end to end: simulation, recording, hammering and analysis.

[Demo video](hammering.webm)

## How it works
A custom C++ node runs the task in three phases:
1. **Approach:** MoveIt 2 Task Constructor (MTC) with OMPL plans a collision-free path to a hover pose above the target, executed with the standard joint trajectory controller.
2. **Controller switch:** the node calls the ROS 2 `controller_manager` to swap the joint trajectory controller for the **FZI Cartesian compliance controller**.
3. **Compliant strikes:** the node reads the hammer head's pose from TF and streams Cartesian targets to drive the virtual spring downward, performs 10 consecutive strikes and retracts.

## Impact analysis: joint jerk
I recorded the joint states at 100 Hz during the 10-strike sequence and computed the jerk of each joint (2nd derivative of joint velocity, Savitzky–Golay filtered) for the 0.5 s after the hammer lands on the block, compared with the 0.5 s before. An impact is the first sample at which the hammer rests on the block.

### Single run in detail: UR3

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

### Comparison across all 9 UR models

Every model completed the sequence: 10 strikes each, with the hammer landing on the block at z = 0.270–0.273 m.

![Joint jerk at impact for all 9 UR models](media/jerk_all_models.png)

Mean peak |jerk| in the 0.5 s after impact, rad/s³ (mean over 10 strikes):

| Model | shoulder_pan | shoulder_lift | elbow | wrist_1 | wrist_2 | wrist_3 |
|---|---|---|---|---|---|---|
| UR3 | 50.8 | 81.5 | 100.3 | **393.7** | 60.4 | 14.4 |
| UR3e | 6.7 | 75.7 | 82.4 | **311.4** | 41.3 | 9.7 |
| UR5 | 74.8 | 74.3 | 39.3 | **331.0** | 105.2 | 13.5 |
| UR5e | 5.4 | 88.4 | 24.7 | **215.4** | 54.1 | 9.8 |
| UR10 | 1.8 | 91.7 | 56.4 | **245.0** | 24.6 | 7.4 |
| UR10e | 0.6 | 88.9 | 34.3 | **91.3** | 1.1 | 15.4 |
| UR16e* | 13.9 | 127.7 | 237.5 | **335.3** | 220.2 | 9.8 |
| UR20 | 1.3 | 77.8 | 21.2 | **81.6** | 18.0 | 12.5 |
| UR30 | 4.3 | 81.8 | 46.2 | **106.8** | 41.9 | 10.7 |

\* The UR16e hovers 3.5 cm lower and strikes 0.20 m deep instead of 0.15 m. The UR16e (27.3 kg, lighter than the UR10e) lags the compliance target by about 6 cm for reasons not yet identified, and otherwise never reaches the block, so its values are not directly comparable with the other models.

What the comparison shows:
- **wrist_1 takes the largest peak jerk on all 9 models.**
- **The impact matters less as the arm gets bigger.** The small arms (UR3, UR3e, UR5, UR5e) see 215–394 rad/s³ at wrist_1. On the UR10e, UR20 and UR30 it is 82–107 rad/s³. On these three arms the RMS jerk after impact is about the same as before contact, or lower (shoulder_lift: −18, −9 and −21 rad/s³). The impact barely stands out from the jerk of the motion itself.
- **The e-Series model has lower impact jerk than the matching CB-Series model at every size.** For wrist_1: UR3e 311 vs UR3 394, UR5e 215 vs UR5 331, UR10e 91 vs UR10 245. The shoulder_pan jerk drops from 51–75 to under 7 rad/s³ on the UR3e and UR5e.
- **On the UR3 and UR5 the impact adds the most jerk at wrist_1, wrist_2 and shoulder_pan** (red in the right-hand plot).

These are simulation results. The differences between models come mainly from link geometry. The compliance controller uses the same virtual link masses and the same gains for every model, so the real masses from the Universal Robots description packages only enter in the Gazebo physics step. The collision geometry of the UR10, UR10e, UR16e, UR20 and UR30 uses estimated cylinder radii, because Universal Robots ships placeholder values for those models.

## Task 2: Driving a nail into wood (UR5)

The UR5 drives a 2.0 x 40 mm nail, pre-started 5 mm, into a wood block. It strikes until the nail head is flush with the wood instead of a fixed number of times. A longer swing (15 cm lift, 1.0 m/s target) drives the nail about 13 times further per strike than the first version, and the nail is flush after 20 strikes (about 40 s).

Details, results and limits: [task2_nail/README.md](task2_nail/README.md)

## Task 3: A second arm holds the nail (2 x UR5)

A second UR5 with a Robotiq 2F-140 gripper takes the nail from a stand on the table, puts it on the wood and holds it upright while the hammer arm taps it 5 mm deep. Then it lets go, and the hammer drives the nail flush (31 and 32 strikes, 52–54 s in two runs). The taps are short blows that rebound off the nail head, so the hammer no longer slides off the head onto the gripper.

Details, results and limits: [task3_holder/README.md](task3_holder/README.md)

## What I learned
- Tuning compliance stiffness and PD gains so the controller does not fight Gazebo's physics solver.
- Simulation-time handling for TF lookups in a mixed MoveIt / ros2_control pipeline.
- Working around missing packages on a new ROS distribution (KDL instead of TRAC-IK on Jazzy).
- Closing the loop on the task result (nail depth) instead of a fixed strike count, and checking that the simulation does not reward the wrong behaviour (pushing on after the nail is flush).
- Checking what really happens before tuning: forward kinematics on the recorded joint states showed that the hammer slid off the nail head onto the gripper while the arm kept pushing after the hit, and that the nail only moves in the first ~20 ms of contact.
- Adapting one task to 9 arm models. The heavy UR16e needed a lower hover pose and a deeper strike to reach the block. The long UR20 needed a longer OMPL planning timeout (10 s per attempt) to fold into the hover pose.

## Tech
ROS 2 Jazzy · MoveIt 2 · MoveIt Task Constructor · FZI Cartesian Controllers · ros2_control · Gazebo Harmonic · C++ · Python (NumPy, SciPy, Matplotlib) · Universal Robots UR3–UR30 · Robotiq 2F-140

---

> **Code:** the source code is kept in a private repository. It is available on request for interviews and technical discussions.
