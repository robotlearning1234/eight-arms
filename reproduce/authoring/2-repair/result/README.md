# Collision-checked tours for multiple arms

The frozen program is v14. On 60 fresh development episodes it visited
**2,188 of 2,378 targets (92.01%)**.
All 60 returned home, with zero step-end collisions and zero steps with
between-step contacts. The slowest call took 39.92 s.

## Independent evaluation

Seeds 4080–4139, ten per kind, were set aside until the program was frozen.
Span is mean makespan in simulated seconds. Plan is mean / maximum wall
seconds, including imports, model loading, compilation, search and replay.
Home counts episodes with every arm back. Both contact columns are totals.

| Kind | n | Solved | Span | Collisions | fine_steps | Home | Plan |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| low | 10 | 373/400 | 9.90 | 0 | 0 | 10 | 15.17 / 20.37 |
| lifted | 10 | 353/400 | 12.35 | 0 | 0 | 10 | 19.51 / 33.43 |
| lifted-start | 10 | 339/400 | 12.31 | 0 | 0 | 10 | 19.03 / 27.68 |
| lifted-start-rail | 10 | 393/400 | 13.44 | 0 | 0 | 10 | 30.41 / 37.46 |
| moved-workpiece | 10 | 416/423 | 18.32 | 0 | 0 | 10 | 31.75 / 39.92 |
| random-boxes | 10 | 314/355 | 17.18 | 0 | 0 | 10 | 29.08 / 38.45 |
| All | 60 | 2188/2378 | 13.92 | 0 | 0 | 60 | 24.16 / 39.92 |

All command arrays contained motion. Peak absolute commanded speed was
2.174892 rad/s and peak change per unit time, including transitions
to and from rest, was 7.998971 rad/s². The largest final joint error
was 1.91e-06 rad. The deepest reported contact was 0 mm.

The [raw results](../results/final.jsonl) include every seed. From the task root,
`python arena.py freeze/policy.py --seeds 4080-4085 --jobs 2 --out rerun.jsonl`
runs one episode of each kind. Validation ran two episodes at once.
Machine load affects how far each worker gets before its deadline.

## How the planner works

The entry point is `plan(p)` in `policy.py`. It returns a float32 velocity
array of shape `(p.max_steps, len(p.arms), 7)`. Unused steps contain zeros.

The starter used the first arm's home for every arm, left the first joint's
rotation in the base transform, fixed the problem size and accepted motions
on their endpoints. That missed contacts inside 4 steps on seed 3000 and 14
on 3001. On 3002 and 3003 it sent no motion. On 3004 and 3005 it failed before
search. The repair keeps its search for postures, tours and start times.

1. **Read the cell.** Get joint addresses, starting angles, limits, tool transforms
   and collision geometry from the problem and the loaded model. Undo each arm's
   starting rotations to recover its base. Treat each other parked arm as an
   obstacle when planning a single arm's trip. This makes a start delay or removal
   of a trip possible.
2. **Find several ways to reach each target.** Pick a last joint angle and solve
   the shoulder, elbow and wrist angles by triangle geometry. Try the requested
   tool pose first, then sample throughout its allowed position and rotation
   errors. For long reaches, tilt the wrist offset toward the target to shorten
   the required reach. For harder targets keep four separate near misses per arm
   and perturb them with smaller and smaller changes to reduce contact depths.
3. **Build returnable trips.** First try a direct motion from home. Limit speed
   and acceleration, leaving room to slow to rest at both ends. If it hits
   something, let different joints move early or late or briefly turn back.
   If access is still blocked, walk outward from the goal, carrying part of
   the last successful direction forward, and try to join that walk to home.
   Try other arms if the first batch of postures has no route. Remove intermediate
   stops whenever a shorter checked move works. Keep enough time to get home.
   The 40-entry ramp table is for a single Panda move. Even the largest joint
   range takes at most 29 steps at the supplied limits before adding up to
   eight bend steps. Tour lengths and target counts come from the episode.
4. **Choose who goes where.** A tour names a sequence of targets and joint poses
   for one arm. Simulated annealing tries changing the arm, the pose, the order or
   a whole section's direction. It mainly rewards a short longest tour, with a
   smaller penalty for the sum of squared tour times. Initially estimate an
   untried move from joint distance and how difficult its ends were to reach
   from home. Build real routes on demand and cache their lengths. For a hard
   connection try a waypoint between the two home paths or go back via home.
5. **Coordinate.** Schedule long tours first. Try both directions, delays in
   whole steps and changes in priority. Cache conflicts by the pair of directed
   tours and their relative start. Keep the complete schedule with the most
   visits, breaking ties by earliest finish.
6. **Replay and repair.** Replay real float32 commands on the whole model with
   the simulator's acceleration limits, joint clipping, target order, dwell and
   automatic return. If automatic return causes a collision, try leaving a short
   trip until last so the other arms can park under command. Also try reversing
   an offending tour. Put a plan with that tour removed behind other complete
   candidates and replay every repair. Each worker that found a reachable
   target also saves a separate round trip. If there is no usable trip, check
   a tiny out-and-back move.

### Safety and time

On individual edges reject bad step ends first. At an endpoint, scoring an
unintended target could impose an unexpected dwell. Check every surviving edge
at the 19 interior fractions 1/20 through 19/20 too. Quickly reject separated
bounding boxes before using MuJoCo contact functions with 0.04 mm clearance.
For two moving arms test every fifth sample first, then fill in the whole grid
before accepting a schedule. The final replay uses full-cell MuJoCo collision
checks on the same grid, including the first motion and the actual return.
These checks cover the referee's samples. They do not certify continuous
separation at every instant between those samples.

Python compiles the C++ file once per episode and forks twice. Three searches
use different random streams. Two also sample a second elbow solution and
allow more trials on difficult goals. One keeps three distinct postures per
arm and target where the others keep six. Budget checks stop sampling, route
building and scheduling in stages. C++ aims to finish by 36 s from entry to
`plan`, including compilation. Python waits for the other searches until
38 s from entry and starts repairs while under 41 s. Imports, final checks
and writing the answer take additional time. The arena's hard limit is 60 s.

## What happens when a feature is removed

Paired experiments on 3012–3017 used the same goals and scoring. Positive time
means the change made the average finish later. Visits are totals over all six.
The byte column measures the actual saved source, including helpers that some
switches leave unused. A shorter run after dropping goals is a loss. A change
can also alter the later random draws and the amount of work before timeout.

The final search (v14) reached 218/237 in 15.45 s mean makespan on these seeds.

| Change from v14 | Bytes saved | Visit change | Time change, s |
|---|---:|---:|---:|
| One posture per arm and goal | 9 | 0 | +2.53 |
| Use initial assignment without annealing | 1,761 | −4 | +15.77 |
| No start delays | 13 | −121 | −6.28 |
| Symmetric bends plus small cleanups | 328 | 0 | +1.10 |
| Symmetric bends, cleanups and walking in place of waypoints | 798 | 0 | +0.90 |

For the earlier two-worker version (v12), the reference was 217/237 in 15.67 s.

| Change from v12 | Bytes saved | Visit change | Time change, s |
|---|---:|---:|---:|
| Omit wrist steering | 400 | −3 | +0.97 |
| Omit local pose refinement | 1,385 | −7 | −1.62 |
| Omit the second elbow | 85 | 0 | −0.67 |
| No further pose search after failed connections | 225 | −1 | −0.80 |
| No escape from a trapped goal | 718 | −7 | −2.37 |
| Straight motions only between stops | 26 | −6 | +4.42 |
| Stagger starts of joints in place of bends | 334 | 0 | +1.60 |
| No waypoint search | 524 | 0 | +0.32 |
| No shortcuts between rest points | 565 | 0 | +2.02 |
| Estimate untried moves by distance alone | 221 | −1 | +0.15 |
| No bounding boxes for groups of links | 582 | −2 | +1.78 |
| No tour reversal at scheduling | 31 | 0 | +0.58 |
| Just one anneal | 1 | 0 | +3.95 |

Other evidence that affected selection follows.

- The second elbow solved 3003/13 with joint 4 at −0.2883 rad. Only the worker
  with that option solved all 40. Four independent refinements found hard
  solutions including 3001/30 and 3013/37 in the v9 trials.
- Removing grouped bounds added 20.43 s of mean planning. Five padded substeps
  in the v8 search left just 166/237 visits after the full replay. On 3089,
  deferring automatic return preserved 25/25 in place of 20/25.
- Two complementary workers gained two visits over one on twelve tuning
  episodes (v11 versus v10). The third search together with more anneals and
  revised repair gained two on 3114–3119 (222 versus 220). Under a deliberately
  reduced 1.2 s single-worker search budget v13 still visited 5–28 targets in
  each of six episodes, all safe. That budget excluded compilation.
- On 3014/37 a direct return hits two boxes within 1% of the trip. With 1,200
  proposals from the same posture, the walk reached home 6/8 times and the tree
  0/8. Replacing the tree gained two visits on 3126–3131 (228 versus 226) at
  the cost of 1.09 s mean makespan. The last 67-byte cleanup tied on visits
  but added 0.28 s on 3144–3149. The freeze keeps v14.

The [development log](../LOG.md) gives every version's bytes, lines and
per-kind results. The [raw measurements](../results/) and
[compared sources](../versions/) are saved separately.

## Why the last arm finishes when it does

For each tape, take an arm whose final nonzero command is latest. Split its
trip at the five-step holds. For each leg compute the shortest possible
duration for its largest joint displacement, starting and stopping at rest,
using the discrete acceleration and speed limits. This is a lower bound for
the chosen endpoints. Excess includes bends, intermediate stops and detours.
The last column is the difference between the referee's makespan and the
commanded end, including any automatic parking. Entries are mean seconds.

| Kind | Wait | Dwell | Direct | Excess | End | Difference |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| low | 1.42 | 2.60 | 5.85 | 0.04 | 9.91 | -0.01 |
| lifted | 0.26 | 3.20 | 7.49 | 1.40 | 12.35 | +0.00 |
| lifted-start | 0.50 | 2.70 | 7.40 | 1.71 | 12.31 | +0.00 |
| lifted-start-rail | 1.24 | 2.45 | 7.03 | 2.49 | 13.21 | +0.23 |
| moved-workpiece | 5.36 | 3.05 | 7.83 | 1.93 | 18.17 | +0.15 |
| random-boxes | 1.82 | 2.85 | 8.60 | 3.92 | 17.19 | -0.01 |
| All | 1.77 | 2.81 | 7.37 | 1.91 | 13.86 | +0.06 |

Waiting dominated the lost time with a moved workpiece. On 4120, arm 3
waited 13.5 s before a 4.0 s tour. Advancing just this arm to time zero in a
separate simulator replay caused 14 robot steps with collisions, one step
with interior contact and a missed return. This shows the risk of removing
the delay. A shorter delay might still have worked.

In random boxes, detours took more time than waiting. On 4091, arm 0 spent
10.5 s above its lower bound. The legs from target 5 to 20 and from 20 to 29
accounted for 10.0 s of that. Straight joint interpolation with all other arms
parked put the tool into boxes 27 and 12 respectively. These diagnostic
motions are separate from the submitted tapes. See `../results/case-studies.jsonl`.

See `../results/final-legs.jsonl` for every arm that moved. A tuning example
shows how assignment matters. On 3017, v12's last arm started 3.0 s late and
spent 7.9 s above the joint lower bound. In v14 two arms finished together
at 16.1 s without start delays. A third handled the difficult target 28.

## Misses and limits

Among 190 missed targets, 101 exceed the geometric reach bound.
The other 89 are search misses. There is no proof that these
are impossible. A separate examination of each miss used the same model and
a longer pose search, after scoring. Its results never go into the policy.

- **Too far** (101) means every shoulder is too far from the required wrist.
  The longest possible shoulder-to-wrist reach is the sum of the hypotenuses
  of (316, 82.5) and (384, 82.5) mm. In the tool frame the wrist offset sweeps
  a circle of radius 88 mm as the last joint turns. Test 4,096 equally spaced
  points over the full circle, even outside joint limits. For each, tilt the
  offset toward the shoulder-to-target vector by up to 15 degrees to minimize
  the required reach. Subtract 25 mm for translation, 88π/4096 mm for the
  largest gap to the nearest sample and another 0.01 mm for rounding.
  Only a strictly positive excess for every arm goes in this column.
- **Pose only** (2) means the separate search found a within-limit posture
  that passed the tool and whole-cell contact tests with the other arms home.
  A posture alone does not establish a feasible round trip within the horizon.
- **Contacts** (55) means the best retained candidates still failed the
  planner's contact clearance. **Other** (32) means no verified posture
  or retained near miss. This search used up to 21,000 initial draws per
  target plus local refinement. The [miss records](../results/misses.jsonl)
  include reach margins, contact penalties and the two verified postures.

The per-kind split shows which misses a reach bound can explain.

| Kind | Missed | Too far | Pose only | Contacts | Other |
| --- | ---: | ---: | ---: | ---: | ---: |
| low | 27 | 26 | 0 | 1 | 0 |
| lifted | 47 | 34 | 0 | 10 | 3 |
| lifted-start | 61 | 37 | 0 | 18 | 6 |
| lifted-start-rail | 7 | 1 | 1 | 4 | 1 |
| moved-workpiece | 7 | 1 | 0 | 6 | 0 |
| random-boxes | 41 | 2 | 1 | 16 | 22 |
| All | 190 | 101 | 2 | 55 | 32 |

Both postures found after scoring were 24.98 mm from their targets, just
inside the 25 mm limit. I tested the straight joint path from each to home
at intervals of 0.1% of the path, with the other arms parked. At target 6 on
4109, arm 0's fifth link hit box 21 by 0.5% of the way back. At target 27 on
4119, arm 6's fifth link hit box 13 by 0.2%. Both would require a different
approach, a different posture or both.

The planner can miss a narrow pose or passage, a route that needs another arm
to move out of its home, or an assignment that would fit in less time. Parking
and early target hits can also force a repair. The geometry solver assumes
the supplied seven-joint Panda chain and its fourteen moving collision meshes.
It reads arm count, bases, home angles, target count, time limits and fixed
obstacles from the episode. Hidden cells have not been run.

Target indices below start at zero. Seeds with no misses are omitted.

| Seed | Too far | Pose only | Contacts | Other |
| --- | ---: | ---: | ---: | ---: |
| 4080 | 0, 16, 28 | — | — | — |
| 4081 | 1, 3, 8, 16 | — | — | — |
| 4082 | 5, 7, 10, 19, 30, 37 | — | — | — |
| 4085 | — | — | 6, 19 | 23, 25 |
| 4086 | 37, 38 | — | — | — |
| 4087 | 1, 6, 8, 14, 17 | — | — | — |
| 4088 | 21, 26 | — | 9, 14, 16, 27, 36 | — |
| 4089 | 11 | — | 1 | — |
| 4090 | — | — | 37, 42 | — |
| 4091 | 37 | — | 4, 12 | 3, 19 |
| 4092 | 5, 17, 19 | — | — | — |
| 4093 | 11, 15, 19, 26, 36, 38 | — | — | — |
| 4094 | 5, 13 | — | — | — |
| 4095 | — | — | — | 25 |
| 4097 | — | — | — | 0, 5 |
| 4098 | 21, 28 | — | — | — |
| 4099 | 4 | — | 35 | — |
| 4100 | 17, 22, 23, 27 | — | 25 | 39 |
| 4101 | — | — | 20 | — |
| 4102 | 25 | — | — | — |
| 4105 | 0, 7, 19, 26 | — | — | — |
| 4106 | 12, 14, 22, 24, 25, 27 | — | — | 15, 17 |
| 4108 | — | — | 28, 32, 40 | — |
| 4109 | 42 | 6 | 12, 15, 17, 35, 38 | 41 |
| 4110 | 5, 37 | — | 12 | — |
| 4111 | 8 | — | 5, 36 | 30, 38 |
| 4112 | 6, 18 | — | 1, 4, 12, 13, 28, 29 | — |
| 4115 | — | — | — | 19, 27, 34, 36 |
| 4116 | 12, 18, 30, 34 | — | — | — |
| 4117 | 19, 26, 35, 36 | — | 4, 11, 15 | — |
| 4118 | 9, 12, 19 | — | 2, 14 | 35 |
| 4119 | — | 27 | 9, 33 | — |
| 4121 | — | — | 25 | 6, 7, 19, 20, 21 |
| 4122 | 1, 32 | — | — | — |
| 4123 | 24, 37 | — | — | 39 |
| 4124 | 0, 4, 10, 20, 26, 35 | — | — | 6 |
| 4127 | — | — | 17 | — |
| 4128 | 1, 6, 12, 23, 31, 37, 39 | — | — | — |
| 4129 | 4, 6, 13, 20, 25 | — | — | — |
| 4130 | 22, 31 | — | 1, 12, 34, 35 | — |
| 4133 | — | — | 7 | 9, 20 |
| 4134 | 22 | — | — | — |
| 4135 | 1, 25 | — | 2, 6, 10, 24 | — |
| 4136 | 10, 15, 24, 27 | — | — | 23 |
| 4138 | — | — | 7 | — |
| 4139 | — | — | 18, 22, 27, 35 | 4, 14, 33, 52 |

## Additional checks

Four-arm tests include a shortened horizon, extra sphere, capsule,
cylinder and box obstacles in a cell with moved bases and random homes
(mixed), and a single unreachable target at (5, 5, 5) m (remote).
All five tapes contain nonzero commands and finish home with both contact
counts zero. The remote case exercises the fallback movement.

| Seed | Fixture | Steps | Solved | Span, s | Plan, s |
| --- | ---: | ---: | ---: | ---: | ---: |
| 3060 | low | 420 | 28/40 | 12.7 | 18.89 |
| 3065 | random-boxes | 390 | 21/37 | 10.9 | 32.87 |
| 3066 | low | 62 | 15/40 | 6.2 | 16.42 |
| 3216 | mixed | 177 | 27/40 | 10.4 | 20.24 |
| 3222 | remote | 30 | 0/1 | 0.5 | 15.47 |

On the original eight-arm parking test, seed 3089, this freeze solved
25/25 in 21.0 s and finished home with no contacts.
These additional checks are separate from the 60 fresh episodes.

## Files

Only the following sources run. Python uses NumPy, SciPy, MuJoCo and the
standard library. It calls `g++` with C++17 and builds the shared library in
the episode working directory. No tables or saved models are required.

| File | Bytes | Lines | SHA-256 |
| --- | ---: | ---: | ---: |
| policy.py | 6654 | 158 | 984710e9db12d451cd6f09f6d3a04d40097bd826c5bb387efe5bffe7aa188e68 |
| search.cpp | 20539 | 708 | 682ccb2a05de99db4c4288694c5bc2e5f3104f9e97bbd005e0dd0be4f7a1454f |

Runtime total **27,193 bytes, 866 lines**.
