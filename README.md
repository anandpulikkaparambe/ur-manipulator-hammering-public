# UR manipulator hammering analysis

Compliant hammering with Universal Robots arms in Gazebo (ROS 2 Jazzy), with a joint-jerk analysis of each hammer impact on all 9 UR models: UR3, UR3e, UR5, UR5e, UR10, UR10e, UR16e, UR20 and UR30. A second task has a UR5 [drive a nail into wood](#task-2-driving-a-nail-into-wood-ur5) until the nail head is flush.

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

The second task uses the same approach and controller switch, but the UR5 now has to drive a 2.0 x 40 mm nail into a wood block until the nail head is flush with the wood.

**Holding the nail.** No second robot holds the nail: a gripper holding it would take every hit through the nail. Instead the nail is pre-started 5 mm into the wood, as a carpenter does with a first light tap, so it stands on its own.

**Nail model.** The nail sits on a prismatic joint. The wood resistance is Coulomb friction on that joint (300 N, a placeholder value), so the nail only moves while the hammer pushes harder than that. Only the nail head has a collision shape, so the shank can pass through the wood block.

**Closed-loop strikes.** Each strike moves the compliance target to a lift height above the nail head, centred on the nail axis. It then drives the target down at a set speed to below the nail head, streamed at 100 Hz. After each strike the node reads the nail depth. It stops as soon as the nail head is flush, instead of striking a fixed number of times.

![Nail depth over time and drive per strike](media/nail_depth.png)

| Swing | Hammer speed at contact | Drive per strike | Result |
|---|---|---|---|
| 0.5 m/s target, 8 cm lift | ~0.15 m/s | ~0.13 mm | 2.6 of 35 mm after 20 strikes |
| 1.0 m/s target, 15 cm lift | ~0.48 m/s | ~1.75 mm | flush after 20 strikes (about 40 s) |

What I found:
- **The hammer only reaches the commanded speed with a long enough swing.** With an 8 cm lift the compliance controller reached only about 0.15 m/s against a 0.5 m/s target. With a 15 cm lift and a 1.0 m/s target the hammer hits at about 0.48 m/s, and the nail goes in about 13 times further per strike.
- **The aim is good enough for the nail.** The hammer face lands within about 2 mm (x) and 5 mm (y) of the nail axis. The face is 40 mm wide, so every strike hits the nail head.
- **Stop pushing when the job is done.** At first the robot kept pushing after the nail was flush. The hammer face pressed 1.5 mm into the stopped nail head, and when the hammer lifted, Gazebo pushed the 5 g nail back out by 1.7 mm. Now the push ends the moment the nail is flush, and the nail stays flush.

Limits of this first version:
- The nail goes in because the arm keeps pushing (about 460 N for about 0.7 s, limited by the wrist joint effort) against the 300 N friction, not because of the energy of the hit. Gazebo's 1 ms rigid contact cannot resolve a real steel-on-steel hit, which lasts about 0.2 ms.
- Close to flush the contact force rises to about 950 N. In one strike the nail came back out 0.4 mm before the next strike drove it flush.
- Next step: an impact model (Hertz / Hunt-Crossley contact) that gives the drive per strike from the hammer speed, to replace the constant friction.

## What I learned
- Tuning compliance stiffness and PD gains so the controller does not fight Gazebo's physics solver.
- Simulation-time handling for TF lookups in a mixed MoveIt / ros2_control pipeline.
- Working around missing packages on a new ROS distribution (KDL instead of TRAC-IK on Jazzy).
- Closing the loop on the task result (nail depth) instead of a fixed strike count, and checking that the simulation does not reward the wrong behaviour (pushing on after the nail is flush).
- Adapting one task to 9 arm models. The heavy UR16e needed a lower hover pose and a deeper strike to reach the block. The long UR20 needed a longer OMPL planning timeout (10 s per attempt) to fold into the hover pose.

## Tech
ROS 2 Jazzy · MoveIt 2 · MoveIt Task Constructor · FZI Cartesian Controllers · ros2_control · Gazebo Harmonic · C++ · Python (NumPy, SciPy, Matplotlib) · Universal Robots UR3–UR30

---

> **Code:** the source code is kept in a private repository. It is available on request for interviews and technical discussions.
