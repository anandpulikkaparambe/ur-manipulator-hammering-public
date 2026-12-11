# Task 1: Compliant hammering on a block (all 9 UR models)

[Back to the overview](../README.md)

[Demo video: block hammering](../videos/task1_block_hammering.webm)

The first task, and where the project started: a UR arm with a hammer strikes a block 10 times with a Cartesian compliance controller, and I measured the joint jerk after each impact on all 9 UR models.

## How it started

The first version (June 2026) planned a path with MoveIt and then switched to the FZI Cartesian compliance controller. The first runs went wrong in instructive ways:
- The strike target was computed for the wrist flange (`tool0`) while the controller expects the hammer head, 15 cm further out, so the arm was yanked 60 cm instead of striking.
- The compliance controller "exploded" in Gazebo until the stiffness and PD gains were lowered (500 N/m, 0.05 / 0.05).
- A TF lookup with "latest available" returned a pose from before the approach, so the first target was 34 cm off. The node now waits for a transform at the current simulation time.

## How it works
A custom C++ node runs the task in three phases:
1. **Approach:** MoveIt 2 Task Constructor (MTC) with OMPL plans a collision-free path to a hover pose above the target, executed with the standard joint trajectory controller.
2. **Controller switch:** the node calls the ROS 2 `controller_manager` to swap the joint trajectory controller for the **FZI Cartesian compliance controller**.
3. **Compliant strikes:** the node reads the hammer head's pose from TF and streams Cartesian targets to drive the virtual spring downward, performs 10 consecutive strikes and retracts.

## Impact analysis: joint jerk
I recorded the joint states at 100 Hz during the 10-strike sequence and computed the jerk of each joint (2nd derivative of joint velocity, Savitzky–Golay filtered) for the 0.5 s after the hammer lands on the block, compared with the 0.5 s before. An impact is the first sample at which the hammer rests on the block.

### Single run in detail: UR3

![Joint jerk around the first strike](../media/joint_jerk_strike1.png)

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

![Hammer height and joint jerk over all 10 strikes](../media/joint_jerk_all_strikes.png)

### Comparison across all 9 UR models

Every model completed the sequence: 10 strikes each, with the hammer landing on the block at z = 0.270–0.273 m.

![Joint jerk at impact for all 9 UR models](../media/jerk_all_models.png)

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

## Why the models differ

Checked afterwards in the code and with extra runs on the UR5:
- The compliance controller's internal dynamics ignore the URDF masses (every link 0.1 kg, 1 kg at the end), so geometry sets the difference: the jerk falls roughly with 1 / link length.
- The comparison is confounded: the planner picked a different arm posture in each run, and Gazebo's joint effort limits grow with arm size. A fixed hover posture now gives the same posture every run.
- On the UR5 the wrist joints (28 Nm in Gazebo) are back-driven at contact. With 150 Nm wrists the wrist jerk falls to its pre-impact level, but the shoulder and elbow jerk double: the whole arm stops and rebounds instead.
- A wrist force/torque sensor fed to the controller lets the hammer yield about 1 cm, with the force back to 0 in about 0.4 s, but it raised the jerk after impact.
- A 62.8 kg steel block showed the limit of the simulation: about 630 N held for 0.4 s is the hammer pressing, not an impact. Gazebo's 1 ms rigid contact cannot resolve a steel-on-steel hit (~0.2 ms).

## Current status

Done as an analysis. Re-run after the code was split into one package per task (December 2026): 10 strikes, 10 impacts, same contact height.

## Next

- Stream the strike target at 100 Hz (as the nail tasks do) to remove the 10 Hz ripple.
- Repeat runs per model to know the run-to-run variance.
