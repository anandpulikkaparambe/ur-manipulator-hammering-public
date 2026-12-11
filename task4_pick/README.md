# Task 4: Pick the nail, place it anywhere, hammer it in (2 x UR5)

[Back to the overview](../README.md)

[Demo video: pick, place and hammering](<../Screencast from 2026-12-11 00-36-10-compressed.mp4>)

In [Task 3](../task3_holder/README.md) the nail already stood on the wood. Here the holder arm (a UR5 with a Robotiq 2F-140) first fetches it: it takes the nail from a stand on the table, carries it over the wood and puts it down tip first at a target. Then it holds it while the hammer arm taps it 5 mm deep, lets go, and the hammer drives it flush. The stand and the target can be anywhere the holder can reach.

## How it started

The first version used fixed joint poses for one stand and one target. To put the stand and the target anywhere, the holder poses are now solved at runtime:

- **Inverse kinematics from a reference grasp:** the grasp that works at one spot is turned about the vertical, so the gripper points from the holder base towards the nail, and solved again for the new spot. Each solution starts from the previous one, so the arm keeps one posture.
- **Closed-loop moves:** on a long reach the arm sagged about 19 mm under gravity. The node compares the measured pose with the goal and corrects up to three times.
- **Gripper off the wood:** over the wood edge Gazebo stopped the arm although the gripper mesh had 8 mm clearance; it treats the gripper base like its bounding box. The approach is turned by up to 60° until that box is 10 mm off the wood.
- **Placement check:** the hammer only starts if the nail is within 3 mm and 2° of the target, and it strikes where the nail actually is.

The placement was exact at three positions. The drive was not: with the nail model of tasks 2 and 3 (a joint with 300 N friction), the nail went in by how hard the hammer arm pushed in its posture at that spot, from 1.0 to 18.8 mm per strike.

## Impact nail model

So the nail no longer gives way to the arm's push. It is held rigid in Gazebo, and for each blow the node measures the hammer speed v just before contact and drives the nail by the energy of the blow:

½ · m · v² = F · s  (m = 0.7 kg hammer head and handle, F = wood resistance, s = nail travel)

![Nail drive per strike, friction model vs impact model, at three positions](../media/nail_drive_friction_vs_impact.png)

| Stand → place | Friction model | Impact model |
|---|---|---|
| (0.45, 0.45) → (0.21, 0.40) | 1.7 mm per strike, flush after 32 strikes | 1.0 mm, flush after 46 strikes |
| (0.55, 0.50) → (0.17, 0.44) | 1.1 mm, not flush after 45 strikes | 1.1 mm, flush after 45 strikes |
| (0.60, 0.30) → (0.26, 0.35) | 18.8 mm in the first strike, flush after 6 | 1.0 mm, flush after 48 strikes |

With the impact model the hammer hits at 0.38 m/s at every position, and the nail goes in about 1.0 mm per strike (0.92–1.14 mm). The placement was 0.0 mm off the target in all runs.

**The wood resistance (50 N) is a placeholder,** scaled to the slow simulated swing: the hammer reaches only ~0.4 m/s at contact (~0.05 J per blow), while a carpenter's blow is 2–6 J against several hundred newtons. The model makes the drive depend on the blow and not on the arm. It does not predict a real nail.

## Faster start-up

The second arm and the nail stand used to appear 33 s and ~50 s after the hammer arm, because the controllers were started on fixed timers and the holder only after the hammer arm was ready. Now each controller starts as soon as the one before it is up, and the holder arm and stand are spawned in parallel:

| Event (s after Gazebo start) | Before | Now |
|---|---|---|
| Holder arm in Gazebo | 33.0 | 1.6 |
| Stand and nail in Gazebo | ~50 | 1.3 |
| Task node starts | 45.9 | 12.4 |
| Nail flush | 150.4 | 115.7 |

## Current status

Done: pick at any reachable stand, place within 0.0 mm at any target on the wood, drive flush with ~1 mm per strike at every position. One run per position so far.

## Limits

- The depth per blow comes from the model's parameters, not from contact physics.
- When less than ~1 mm is left, the last blow drives the nail straight to flush instead of by the computed step (2 of 3 runs). Not explained yet.
- The nail cannot tip over in the simulation, and the grasp is a fixed joint, not friction (see Task 3).

## Next

- A physical impact model (hammer, effective arm mass, Hertz / Hunt-Crossley contact) and a faster swing, instead of the placeholder resistance.
- 20 nails per setting: success rate, strikes per nail, run-to-run variance.
- Find the nail with the force/torque sensor or a camera instead of knowing where the stand is.
