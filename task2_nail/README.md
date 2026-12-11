# Task 2: Driving a nail into wood (UR5)

[Back to the overview](../README.md)

[Demo video: driving the nail](../videos/task2_nail_hammering.webm)

The second task uses the same approach and controller switch, but the UR5 now has to drive a 2.0 x 40 mm nail into a wood block until the nail head is flush with the wood.

**How it started.** After Task 1 I wanted a task with a result to check, not just a fixed number of hits. I defined it as: a nail pre-started 5 mm in softwood, driven flush, with the number of strikes and the aim measured.

**Holding the nail.** In this task no second robot holds the nail. The nail is pre-started 5 mm into the wood, as a carpenter does with a first light tap, so it stands on its own. [Task 3](../task3_holder/README.md) adds a second arm that holds the nail for the first 5 mm.

**Nail model.** The nail sits on a prismatic joint. The wood resistance is Coulomb friction on that joint (300 N, a placeholder value), so the nail only moves while the hammer pushes harder than that. Only the nail head has a collision shape, so the shank can pass through the wood block.

**Closed-loop strikes.** Each strike moves the compliance target to a lift height above the nail head, centred on the nail axis. It then drives the target down at a set speed to below the nail head, streamed at 100 Hz. After each strike the node reads the nail depth. It stops as soon as the nail head is flush, instead of striking a fixed number of times.

![Nail depth over time and drive per strike](../media/nail_depth.png)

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

**Current status:** done. Re-run after the code was split into one package per task (December 2026): flush after 22 strikes, 44 s.

**Next:** the impact nail model of [Task 4](../task4_pick/README.md), where the drive per strike comes from the hammer speed instead of the arm's push.
