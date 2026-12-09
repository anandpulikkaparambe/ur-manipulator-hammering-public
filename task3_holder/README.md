# Task 3: A second arm holds the nail (2 x UR5)

[Back to the overview](../README.md)

In [Task 2](../task2_nail/README.md) the nail was pre-started 5 mm into the wood, so it stood on its own. In this task the nail starts in a stand on the table. A second UR5 with a Robotiq 2F-140 gripper brings it to the wood and holds it upright while the hammer arm sets it.

## Sequence

1. **Approach:** the hammer arm moves to its hover pose above the wood (MoveIt Task Constructor) and switches to the Cartesian compliance controller, as in tasks 1 and 2.
2. **Pick:** the holder arm grasps the nail in the stand, lifts it 60 mm out and carries it over the wood.
3. **Place:** it puts the nail down tip first on the wood and keeps holding it.
4. **Taps:** the hammer taps the nail until it is 5 mm deep.
5. **Release:** the holder opens the gripper and moves back to its park pose.
6. **Drive:** the hammer drives the nail flush, closed loop on the nail depth as in Task 2.

The holder arm is generic: one description with a name prefix and its own controller manager, so a second robot can be added to any world. The gripper is closed to leave about 1.2 mm on each side of the 2 mm shank. It guides the nail rather than clamps it. At the fully closed limit the fingers jammed on the shank and the gripper could not open again.

## The problem: the hammer slid off the nail onto the gripper

In the first version the hammer hit the gripper fingers during the taps. I checked it with forward kinematics on the recorded joint states, for the hammer face and for the gripper meshes:

- The nail moves only in the first ~20 ms of contact.
- The arm kept pushing for about half a second after the hit, because the target was 50 mm below the nail head.
- While pushing, the hammer slid sideways on the 5 mm nail head by up to 25 mm. The face (40 mm wide) dropped off the head and landed on the fingers: about 26 mm above the wood, while the top of the fingers is at 31.5 mm.

**Fix: a blow instead of a press.** The hammer swings down as before. Once the face reaches the nail head, the arm pushes 20 ms more, then the target jumps 30 mm up so the face leaves the head at once.

![Hammer face height during the taps, and nail depth in the pick-and-place task](../media/holder_pick.png)

| Tap strategy | Hammer slides on the head | Contact per tap | Closest hammer–gripper distance | Taps to 5 mm |
|---|---|---|---|---|
| Press: target 50 mm below the head, 0.3 s dwell | up to 25 mm | ~550 ms | **−1.2 mm (hits the fingers)** | 11 |
| Blow: 50 ms push, then rests on the head | up to 15.6 mm | ~280 ms | 4.0 mm | 11 |
| Blow: 20 ms push, then rebound 30 mm | up to 5.2 mm | ~86 ms | **4.2 mm** | 11 |

The 4.2 mm is the geometric limit: at 5 mm depth the nail head is only 5 mm above the top of the fingers.

Two things that did not work:
- **A floor for the hammer target**, 3 mm above the gripper. The compliance controller pushes in proportion to how far the target is below the hammer, so the taps no longer moved the nail at all.
- **Ending the push as soon as the target arrived.** The arm lags behind the target, so the hammer never reached the nail. The blow now waits for the face to reach the head before it counts the 20 ms.

## The drive strikes as blows too

After the gripper has let go, the same blow works for the drive strikes:

| Drive strategy | Strikes to flush (incl. 11 taps) | Contact per strike | Peak contact force | Slide on the head |
|---|---|---|---|---|
| Press, as in Task 2 | 32, 72 s | 184 ms (up to 627 ms) | 939 N | 37.9 mm: slides off and hits again |
| Blow | 31, 61 s | 83 ms | 468 N | 6.8 mm |

The nail goes in about 1.7 mm per strike either way. The blow saves time and avoids the force peaks that pushed the nail back out in Task 2.

## Results: pick, place and drive

| Run | Nail put down | Taps to 5 mm | Result |
|---|---|---|---|
| 1 | 0.5 mm from the planned spot, no tilt | 11 (5.24 mm) | flush after 31 strikes, 52.4 s |
| 2 | 0.5 mm from the planned spot, no tilt | 11 (5.15 mm) | flush after 32 strikes, 53.9 s |

The hammer strikes at the spot where the nail was actually put down, not at the planned one.

## Limits

- **The nail cannot tip over in the simulation.** It sits on a joint that only lets it move down, so it stays upright even without the holder. The holder arm shows that two arms can share the space and the sequence without collisions, but the simulation does not yet show that the holder is needed. Next step: tilt joints at the nail tip whose stiffness grows with depth, so a nail without support falls over.
- **Gazebo has no grasping.** When the gripper closes, the nail is fixed to the gripper with a joint, and at the wood it is handed over to the nail-in-wood model. The placement error only shows the holder arm's accuracy, not slip in the fingers.
- **The contact force on the nail head points about 49° from vertical**, although the hammer face lies flat on the head (about 1 mm off centre, 2° tilt). This is most likely an artefact of Gazebo's cylinder-on-cylinder contact, and it is what pushes the hammer sideways.
- As in Task 2, the depth per strike comes from the arm pushing against a 300 N friction, not from the energy of the hit.
