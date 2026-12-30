# Multi-arm planning log

All runs use arena.py unchanged with single-threaded BLAS. Development seeds only.
A kind is seed modulo 6. I use 0–17 for the paired baselines (three seeds each).
I reserve 4200–4259 for the final blind evaluation. Unless specified the size is the
sum of policy.py and any source it needs. Raw episode records are in results/*.jsonl.

## Reference planners
First check the performance gap between numerical growth (short), analytic growth (middle)
and complete tour search with lazy routing (fast). Save commands to diagnose late finishes.

The first 4-worker baseline launch stalled during simultaneous world creation (no
planner invoked in 110 s, workers ~2–5 GB each and blocked on I/O). I stopped it and
split the runs into smaller chunks with fewer simultaneous builds.
Two simultaneous builds also put the workers into I/O wait before reaching
the planner (over 6 GB each), stopped. An isolated arena.make_env(0) took
17.52 s and peaked at 7,254,896 KiB RSS. Serializing the builds.

**before-update** · 24365 bytes, 790 lines · seeds 0–4

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 31/40 | 9.80 | 0 | 0 | 1/1 | 10.16 / 10.16 |
| lifted | 37/40 | 13.10 | 0 | 0 | 1/1 | 17.40 / 17.40 |
| lifted-start | 34/40 | 16.70 | 0 | 0 | 1/1 | 20.86 / 20.86 |
| lifted-start-rail | 38/40 | 14.30 | 0 | 0 | 1/1 | 29.63 / 29.63 |
| moved-workpiece | 47/49 | 17.70 | 0 | 0 | 1/1 | 33.59 / 33.59 |
| All | 187/209 | 14.32 | 0 | 0 | 5/5 | 22.33 / 33.59 |

The lead paused the serial fast run during seed 5. New user instructions permit 6
simultaneous episodes and 8 busy processes. Display meshes have been removed by
the lead. I will re-run all paired measurements under the new conditions. The five
old rows above are kept separately. Initial full-world checks on seed 2 cost about
173 µs CPU per kinematics+collision query, 11 µs for kinematics.

**fast** · 24365 bytes, 790 lines · seeds 0–17

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 103/120 | 11.10 | 0 | 0 | 3/3 | 10.06 / 12.71 |
| lifted | 110/120 | 12.53 | 0 | 0 | 3/3 | 17.47 / 18.76 |
| lifted-start | 101/120 | 15.17 | 0 | 0 | 3/3 | 19.65 / 23.54 |
| lifted-start-rail | 116/120 | 15.30 | 0 | 0 | 3/3 | 26.86 / 28.51 |
| moved-workpiece | 137/142 | 19.93 | 0 | 0 | 3/3 | 37.19 / 40.61 |
| random-boxes | 108/122 | 20.57 | 0 | 0 | 3/3 | 27.96 / 35.98 |
| All | 675/744 | 15.77 | 0 | 0 | 18/18 | 23.20 / 40.61 |

fast is clean, but its 40.61 s peak exceeds our 30 s target. On seed 2 the six
misses were all zero-IK by its own search. Seed 3 target 5 had 24 free endpoints but
no route, as did seed 4 target 38 with 10. Check these against independent IK and
test whether improving the approach is worth code. The smaller model costs ~68 µs CPU
for a full query on seed 2, ~9 µs for kinematics alone.

**middle** · 13359 bytes, 322 lines · seeds 0–17

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 102/120 | 12.43 | 0 | 0 | 3/3 | 9.18 / 10.74 |
| lifted | 108/120 | 20.40 | 0 | 0 | 3/3 | 14.09 / 17.62 |
| lifted-start | 96/120 | 19.87 | 0 | 0 | 3/3 | 17.85 / 25.77 |
| lifted-start-rail | 104/120 | 20.40 | 0 | 0 | 3/3 | 22.19 / 36.16 |
| moved-workpiece | 119/142 | 16.90 | 0 | 0 | 3/3 | 25.69 / 33.07 |
| random-boxes | 47/122 | 11.53 | 0 | 0 | 3/3 | 21.70 / 25.10 |
| All | 576/744 | 16.92 | 0 | 0 | 18/18 | 18.45 / 36.16 |

middle fell 99 targets short of fast. On 5 its numerical probe found free endpoints
for three fast misses (18, 20, 31). On 2 misses.py called 6 and 15 out of reach,
10, 21, 31, 37 blocked. It also called solved control 29 blocked. On 3 it found
seven free poses for missed target 5. On 4 even a known endpoint (38) was called
blocked. Thus these categories are evidence, not proofs. See results/fast.misses.jsonl.

## v1
Try the analytic sampler, a few diverse routes home with acceleration-limited bends,
Python annealing with lazy inter-target links and longest-first scheduling.
Replay in float32 on the actual model for every proposed incumbent. Save a checked
first trip to survive timeouts. Quick six-kind comparison before improvements.

**v1** · 11264 bytes, 250 lines · seeds 0–5

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 1/40 | 2.70 | 0 | 0 | 1/1 | 18.90 / 18.90 |
| lifted | 1/40 | 1.90 | 0 | 0 | 1/1 | 21.36 / 21.36 |
| lifted-start | 1/40 | 3.10 | 0 | 0 | 1/1 | 18.56 / 18.56 |
| lifted-start-rail | 1/40 | 1.90 | 0 | 0 | 1/1 | 24.46 / 24.46 |
| moved-workpiece | 1/49 | 2.50 | 0 | 0 | 1/1 | 26.77 / 26.77 |
| random-boxes | 1/47 | 2.90 | 0 | 0 | 1/1 | 26.43 / 26.43 |
| All | 6/256 | 2.50 | 0 | 0 | 6/6 | 22.75 / 26.77 |

Frozen as the initial safety baseline. All six kept just the first trip. That's a
serious coverage failure. In results/trace-v1 on 0 the first tour solved all 31
but hit on fine sample 2, the second solved 13 early with arm 4 and came back
0.034 rad off. Search kept retrying identical failing schedules.

**short** · 6658 bytes, 147 lines · seeds 0–17

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 102/120 | 28.43 | 0 | 0 | 3/3 | 46.56 / 46.78 |
| lifted | 107/120 | 32.67 | 0 | 0 | 3/3 | 46.83 / 47.34 |
| lifted-start | 87/120 | 27.13 | 0 | 0 | 3/3 | 46.73 / 47.24 |
| lifted-start-rail | 113/120 | 27.57 | 0 | 0 | 3/3 | 45.76 / 46.61 |
| moved-workpiece | 121/142 | 29.13 | 0 | 0 | 3/3 | 46.67 / 47.14 |
| random-boxes | 92/122 | 25.27 | 0 | 0 | 3/3 | 46.38 / 46.47 |
| All | 622/744 | 28.37 | 0 | 0 | 18/18 | 46.49 / 47.34 |

The short planner beat middle in coverage but took ~46.5 s, and mean finish
was 12.6 s longer than fast. Replay in middle on 17 lost 41 provisional targets.

## v2
Trace 0 had arm–arm clashes, 3 and 5 had tool–box clashes. I will fully sample
each new static path, exclude accidental visits and tighten insertion from 1 to 4
samples/step, trying both directions at a given delay. Test the costs in an
exploratory version before shortening. For the single moving arm, disabling
collision types of the other bodies only in the planner reduced 9000 repeated
checks from 75 to 41 µs CPU each in a microbenchmark on 3. The contacts of the
moving arm with those bodies still use their affinities. Restore all filters for replay.

**v2** · 12579 bytes, 278 lines · seeds 0–5

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 31/40 | 17.00 | 0 | 0 | 1/1 | 13.39 / 13.39 |
| lifted | 31/40 | 12.60 | 0 | 0 | 1/1 | 16.08 / 16.08 |
| lifted-start | 25/40 | 10.20 | 0 | 0 | 1/1 | 14.16 / 14.16 |
| lifted-start-rail | 29/40 | 10.50 | 0 | 0 | 1/1 | 15.50 / 15.50 |
| moved-workpiece | 43/49 | 16.90 | 0 | 0 | 1/1 | 26.46 / 26.46 |
| random-boxes | 33/47 | 12.00 | 0 | 0 | 1/1 | 17.87 / 17.87 |
| All | 192/256 | 13.20 | 0 | 0 | 6/6 | 17.24 / 26.46 |

v2 recovered multi-target tours, but oversize and short 34 visits compared
to fast on 0–5. For each v2 miss I counted all unfiltered analytic candidates
and free endpoints per arm in results/ik1 through ik5. Examples on 2 are t=5
(no free posture among 805, best penetration 4.1 mm), t=28 (one free but no
connection), and t=29 (none among 358). On 3 t=5 has 45 free on arm 5.
On 5 t=31 has 44 across 3 arms, none connected. More samples alone won't
solve both issues. Try a contact-aware numerical solver like short for
the pose, with repeated restarts around home.

## v3
IK-only probe with up to 20 restarts, 8 if solved (per-kind free endpoints after
these attempts, CPU seconds in parentheses). The base is damped IK plus a Jacobian
row per penetration. The second version reduces resistance to tangential moves,
locks joints already pressing out of range, shrinks contact clearance to 0.3 mm
and allows 36 vs 28 iterations. See results/solve-? and results/project-?.

| Probe | low | lifted | lifted-start | rail | moved | boxes |
|---|---|---|---|---|---|---|
| base |31 (1.32)|35 (2.11)|31 (2.41)|38 (2.95)|47 (4.90)|42 (5.32)|
| projected |31 (1.63)|36 (1.78)|34 (3.43)|39 (3.33)|48 (3.70)|43 (6.51)|

Adopt projected IK. Cycle close arm/goal pairs from home and random starts,
reserving later iterations for still missing targets. Keep the v2 planner.

**v3** · 11407 bytes, 252 lines · seeds 0–5

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 31/40 | 11.90 | 0 | 0 | 1/1 | 12.90 / 12.90 |
| lifted | 36/40 | 18.20 | 0 | 0 | 1/1 | 20.38 / 20.38 |
| lifted-start | 30/40 | 20.50 | 0 | 0 | 1/1 | 16.57 / 16.57 |
| lifted-start-rail | 34/40 | 16.50 | 0 | 0 | 1/1 | 20.17 / 20.17 |
| moved-workpiece | 45/49 | 21.60 | 0 | 0 | 1/1 | 26.58 / 26.58 |
| random-boxes | 35/47 | 13.80 | 0 | 0 | 1/1 | 24.26 / 24.26 |
| All | 211/256 | 17.08 | 0 | 0 | 6/6 | 20.14 / 26.58 |

v3 gained 19 solves over v2 but uses 252 lines. Diagnostic timeline.py
reconstructs the stops for 0–5 in results/legs. In 0 arm 2 ran only 66
steps but waited 53, finishing last at 119. fast's arm 5 used 63 motion and 35
dwell steps, no waiting. In 2 our arm 5 spent 78 extra steps above straight
rest-to-rest costs for its joints (four detours on the way to targets 12, 30,
29 and 33). fast's last arm, also 5, spent only five extra. Both scheduling and
direct connections matter. The 5 trace ran into the 13 s build budget with 12
still missing. See results/trace-v3-5.

## v4
Share the contact normal calculation with path search. Add velocity earlier and
subtract later so the path bows away from a contact. Limit each joint's bend
to available space and acceleration. Also vary the placement order, cap delay by
the incumbent and try up to two postures per arm. Test on 0–5.

**v4** · 11808 bytes, 256 lines · seeds 0–5

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 31/40 | 12.80 | 0 | 0 | 1/1 | 20.78 / 20.78 |
| lifted | 36/40 | 15.50 | 0 | 0 | 1/1 | 27.18 / 27.18 |
| lifted-start | 32/40 | 17.50 | 0 | 0 | 1/1 | 26.20 / 26.20 |
| lifted-start-rail | 34/40 | 12.00 | 0 | 0 | 1/1 | 27.30 / 27.30 |
| moved-workpiece | 40/49 | 18.90 | 0 | 0 | 1/1 | 27.40 / 27.40 |
| random-boxes | 34/47 | 12.20 | 0 | 0 | 1/1 | 26.79 / 26.79 |
| All | 207/256 | 14.82 | 0 | 0 | 6/6 | 25.94 / 27.40 |

v4 lost 4 solves and costs 6.4 s more per episode despite shorter mean spans. In
results/paths-2 arm 0 approaching 28 and 32 alternates between hitting links 5
and 6 against different boxes. In paths-5 there were 65 repeated routing failures
on free endpoints. One bend is too restrictive and the 13 s budget truncated
restarts. The trace on 3 did sometimes connect 5.

## v5
Replace bending with one backwards tree of straight, speed-limited links. Check
roughly half of the fine samples on the links and keep every sample on replay.
Order arms with jitter and prune if the incumbent is already better.

**v5** · 11395 bytes, 250 lines · seeds 0–5

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 31/40 | 13.00 | 0 | 0 | 1/1 | 19.42 / 19.42 |
| lifted | 36/40 | 34.10 | 0 | 0 | 1/1 | 26.49 / 26.49 |
| lifted-start | 33/40 | 29.40 | 0 | 0 | 1/1 | 26.86 / 26.86 |
| lifted-start-rail | 1/40 | 2.90 | 0 | 0 | 1/1 | 26.54 / 26.54 |
| moved-workpiece | 1/49 | 4.50 | 0 | 0 | 1/1 | 26.37 / 26.37 |
| random-boxes | 35/47 | 22.80 | 0 | 0 | 1/1 | 26.34 / 26.34 |
| All | 137/256 | 17.78 | 0 | 0 | 6/6 | 25.34 / 26.86 |

v5's backwards tree reached 39 targets on 3 (including 5, see trace-v5-3)
but scheduling never got off the ground. Seed 4 also reverted to one. Straight
segments with many stops are too costly as the default. Diagnostic trace edits
for 2 versions had indentation errors on first use. Fixed trace, not policies.
In an instrumented v3 on 3 (results/time-v3), IK took 7.36 s for 789 solves,
route 6.45 s for 399 attempts, score 3.54 s for 54,583 evaluations, and
checking fine samples on accepted plans 7087 queries. Profiling inflates times.

## v6
Use v3's bend up front, then add short retreats to the same connection attempt.
Half density for the links, full density for the return value. Keep two postures
per arm at most, let IK iterate longer and prune waits by the best makespan.

**v6** · 11559 bytes, 246 lines · seeds 0–5

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 31/40 | 11.40 | 0 | 0 | 1/1 | 17.35 / 17.35 |
| lifted | 36/40 | 19.50 | 0 | 0 | 1/1 | 26.35 / 26.35 |
| lifted-start | 31/40 | 20.80 | 0 | 0 | 1/1 | 26.57 / 26.57 |
| lifted-start-rail | 37/40 | 23.30 | 0 | 0 | 1/1 | 26.34 / 26.34 |
| moved-workpiece | 40/49 | 22.50 | 0 | 0 | 1/1 | 26.41 / 26.41 |
| random-boxes | 38/47 | 22.80 | 0 | 0 | 1/1 | 26.38 / 26.38 |
| All | 213/256 | 20.05 | 0 | 0 | 6/6 | 24.90 / 26.57 |

v6: all six multi-target again, including t=5 on 3. Timing is still poor.
Confirm in the first fresh block 18–23 for replacing v1; 246 lines.

**v6-fresh** · 11559 bytes, 246 lines · seeds 18–23

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 38/40 | 13.30 | 0 | 0 | 1/1 | 20.10 / 20.10 |
| lifted | 33/40 | 15.90 | 0 | 0 | 1/1 | 25.44 / 25.44 |
| lifted-start | 1/40 | 3.10 | 0 | 0 | 1/1 | 26.56 / 26.56 |
| lifted-start-rail | 39/40 | 34.50 | 0 | 0 | 1/1 | 26.51 / 26.51 |
| moved-workpiece | 1/51 | 3.90 | 0 | 0 | 1/1 | 26.43 / 26.43 |
| random-boxes | 17/21 | 11.50 | 0 | 0 | 1/1 | 14.57 / 14.57 |
| All | 129/232 | 13.70 | 0 | 0 | 6/6 | 23.27 / 26.56 |

v6 replaces the first safe version. It still falls back to one target in
seed 20, and in 21 it takes 34.5 s. Investigate 20 before improving tours.
Seed 22 also returned the first trip. Replaying a diagnostic 20 found both static
and moving violations between the reduced samples. For example a panda3 tip vs a
panda7 tool arm at 7/20 (0.67 mm) and a panda2 tip vs box 3 at 1/20
(2.36 mm). The last safety gate correctly rejected those proposals.

## v7
Restore all 20 static route samples. On placement omit already checked static
pairs and raise the temporal resolution between moving arms. On bends, keep the
joints that would run out of range straight. Occasionally start IK from another
target on the same arm to get short links. Try three postures and 28 iterations.
Include 20 and 22 as regressions.

**v7** · 11823 bytes, 247 lines · seeds 0–22

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 31/40 | 11.90 | 0 | 0 | 1/1 | 24.84 / 24.84 |
| lifted | 36/40 | 21.10 | 0 | 0 | 1/1 | 26.48 / 26.48 |
| lifted-start | 67/80 | 19.45 | 0 | 0 | 2/2 | 26.77 / 27.04 |
| lifted-start-rail | 1/40 | 2.90 | 0 | 0 | 1/1 | 26.39 / 26.39 |
| moved-workpiece | 86/100 | 22.20 | 0 | 0 | 2/2 | 26.98 / 27.29 |
| random-boxes | 36/47 | 21.60 | 0 | 0 | 1/1 | 26.65 / 26.65 |
| All | 257/347 | 17.60 | 0 | 0 | 8/8 | 26.48 / 27.29 |

v7 did recover 20 and 22, but fell back to one on seed 3. No promotion.
In a margin probe on 2, margins >=1 mm generate permanent link0/link1 proximity
contacts on eight arms. Avoid blanket margin changes. MuJoCo's mju_boxQP
can take the joint bounds directly. With 24 iterations and tangential weight 0.40,
free-posture counts in the IK probe were 31,36,34,38,48,42 in 0.90,2.04,2.56,
2.55,3.74,6.84 CPU s (results/box-?). On hard pairs, 32 iterations with
weight 0.19 and a 1.2 mm push improved 2 target 5 from 2/60 to 6/60 on arm 0
and 3 target 35 from 1/60 to 9/60 on arm 3. See results/limited-? and soft-?.

## v8
Use the bounded QP for IK. Defer dense checks on tree branches until the
other segment connects. A +2 estimate on unknown edges reuses known short
moves. Skip whole schedules too long to win. Same regression set.

**v8** · 11832 bytes, 250 lines · seeds 0–22

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 31/40 | 10.70 | 0 | 0 | 1/1 | 22.46 / 22.46 |
| lifted | 36/40 | 21.50 | 0 | 0 | 1/1 | 26.79 / 26.79 |
| lifted-start | 67/80 | 27.45 | 0 | 0 | 2/2 | 26.36 / 26.65 |
| lifted-start-rail | 35/40 | 24.60 | 0 | 0 | 1/1 | 26.55 / 26.55 |
| moved-workpiece | 43/100 | 12.10 | 0 | 0 | 2/2 | 26.52 / 26.63 |
| random-boxes | 33/47 | 15.70 | 0 | 0 | 1/1 | 26.23 / 26.23 |
| All | 245/347 | 18.95 | 0 | 0 | 8/8 | 25.97 / 26.79 |

v8: seed 4 fell back to one. In a separate instrumented run most schedules
could not beat their incumbent on length alone, but the planner still spent
several seconds resolving repeated close conflicts (see results/trace-v8-*).
Machine load average reached >200 and build time often hit the ceiling.

## v9
Fork three Python workers by target, each doing IK and finding checked ways home
for 10 seconds. Two simultaneous episodes at most (six workers and two parents).
During insertion check previously failing indices first. Time the result.

**v9** · 12417 bytes, 264 lines · seeds 0–5

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 31/40 | 11.70 | 0 | 0 | 1/1 | 12.81 / 12.81 |
| lifted | 36/40 | 17.50 | 0 | 0 | 1/1 | 20.79 / 20.79 |
| lifted-start | 32/40 | 17.60 | 0 | 0 | 1/1 | 23.26 / 23.26 |
| lifted-start-rail | 39/40 | 16.80 | 0 | 0 | 1/1 | 25.49 / 25.49 |
| moved-workpiece | 44/49 | 17.40 | 0 | 0 | 1/1 | 26.08 / 26.08 |
| random-boxes | 38/47 | 18.20 | 0 | 0 | 1/1 | 25.45 / 25.45 |
| All | 220/256 | 16.53 | 0 | 0 | 6/6 | 22.31 / 26.08 |

v9 reached 220/256 (fast 226), including one more on rail seed 3. Its
slowest plan was 26.08 s. Timing decomposition in results/legs-v9. In 1
arm 4 waited 42 steps while arm 5 paid 38 in detours. In 4 arm 3 took 67
steps extra, including 22 each on 5→37 and 37→7. In 5 arm 0 paid 59, 23
of them to reach 22. Diagnostic reruns in results/diag-v9-* separate the
IK and path problems. Seed 1 t0 produced zero endpoints in 80 attempts.
In 4 t45 had 5 endpoints and t38 had 1, neither reached. Inter-target
pricing often resets ~25 edges per iteration on 4.

## v10
Use one contact-normal calculation for both bounded IK and guiding bends,
without a separate escape search. Grow the time allocated to a bend more
slowly. Prefer already checked links (+4 vs +2 steps). Try to avoid delaying
the longest tours by decreasing the order jitter. Same comparison on 0–5.

**v10** · 12149 bytes, 261 lines · seeds 0–5

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 31/40 | 10.20 | 0 | 0 | 1/1 | 9.21 / 9.21 |
| lifted | 36/40 | 15.20 | 0 | 0 | 1/1 | 17.72 / 17.72 |
| lifted-start | 33/40 | 15.70 | 0 | 0 | 1/1 | 19.32 / 19.32 |
| lifted-start-rail | 37/40 | 12.40 | 0 | 0 | 1/1 | 20.88 / 20.88 |
| moved-workpiece | 46/49 | 22.00 | 0 | 0 | 1/1 | 25.55 / 25.55 |
| random-boxes | 38/47 | 15.80 | 0 | 0 | 1/1 | 26.11 / 26.11 |
| All | 221/256 | 15.22 | 0 | 0 | 6/6 | 19.80 / 26.11 |

v10 improves coverage to 221/256, with shorter mean time. Reached t45
on 4. Still missed 0 on 1, 28 on 2, 8 and 30 on 3, 8 on 4, 22 on 5
relative to fast and gained 5 on 3. 261 lines remains too long.

## v11
Reuse the same three Linux workers first to distribute IK by target, then for
independent parallel tour search with shared initial alternatives inherited
at fork. Return each checked improvement through the queue so the parent can
still use it at timeout. Simplify temporal checking and filters to fit in 245
lines. Allow 65 attempts on hard goals. 25 s wall clock cutoff.

**v11** · 11773 bytes, 245 lines · seeds 0–5

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 31/40 | 13.20 | 0 | 0 | 1/1 | 16.11 / 16.11 |
| lifted | 37/40 | 14.40 | 0 | 0 | 1/1 | 24.68 / 24.68 |
| lifted-start | 33/40 | 15.40 | 0 | 0 | 1/1 | 22.98 / 22.98 |
| lifted-start-rail | 39/40 | 14.50 | 0 | 0 | 1/1 | 24.85 / 24.85 |
| moved-workpiece | 47/49 | 19.10 | 0 | 0 | 1/1 | 25.41 / 25.41 |
| random-boxes | 38/47 | 16.80 | 0 | 0 | 1/1 | 24.71 / 24.71 |
| All | 225/256 | 15.57 | 0 | 0 | 6/6 | 23.12 / 25.41 |

225 compared with 226 fast. Seed 1 t0 was finally reached. A late low-cell
finish (13.2 s) needs work. Compare v6 and v11 on untouched 24–29 to decide
whether to replace the safety incumbent. Same process limits for both.

**v6-24** · 11559 bytes, 246 lines · seeds 24–29

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 37/40 | 14.20 | 0 | 0 | 1/1 | 21.24 / 21.24 |
| lifted | 1/40 | 3.10 | 0 | 0 | 1/1 | 26.37 / 26.37 |
| lifted-start | 33/40 | 17.20 | 0 | 0 | 1/1 | 26.38 / 26.38 |
| lifted-start-rail | 1/40 | 4.90 | 0 | 0 | 1/1 | 26.41 / 26.41 |
| moved-workpiece | 1/47 | 3.70 | 0 | 0 | 1/1 | 26.55 / 26.55 |
| random-boxes | 43/58 | 22.50 | 0 | 0 | 1/1 | 26.50 / 26.50 |
| All | 116/265 | 10.93 | 0 | 0 | 6/6 | 25.57 / 26.55 |


**v11-24** · 11773 bytes, 245 lines · seeds 24–29

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 37/40 | 13.90 | 0 | 0 | 1/1 | 25.86 / 25.86 |
| lifted | 38/40 | 15.60 | 0 | 0 | 1/1 | 25.84 / 25.84 |
| lifted-start | 33/40 | 14.20 | 0 | 0 | 1/1 | 25.26 / 25.26 |
| lifted-start-rail | 39/40 | 22.80 | 0 | 0 | 1/1 | 25.49 / 25.49 |
| moved-workpiece | 40/47 | 15.20 | 0 | 0 | 1/1 | 25.63 / 25.63 |
| random-boxes | 43/58 | 20.80 | 0 | 0 | 1/1 | 25.48 / 25.48 |
| All | 230/265 | 17.08 | 0 | 0 | 6/6 | 25.59 / 25.86 |

Promoted v11. Improved from 116 to 230 on fresh 24–29 with three fewer
fallbacks, never worse on coverage. Faster in all three cases with equal
coverage. All 12 runs kept home and zero contacts. In 0 arm 0 spent 60
steps idle then traveled for 52 (plus 20 dwell), with zero excess on
individual moves. On 4 arms 6 and 7 waited 68 and 78 steps each.
On 5 v11 gained t18 over fast but missed 22 and 43 (results/legs-v11).

## v12
For each joint interpolate between two acceleration-limited profiles whose
total displacements bracket the desired one, as in middle. Mix that extreme
with the straight path using the contact gradient from v10. Return to
prioritizing recent collision indices when testing start times.

**v12** · 12209 bytes, 250 lines · seeds 0–5

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 31/40 | 12.90 | 0 | 0 | 1/1 | 19.05 / 19.05 |
| lifted | 36/40 | 13.10 | 0 | 0 | 1/1 | 24.72 / 24.72 |
| lifted-start | 33/40 | 14.40 | 0 | 0 | 1/1 | 21.75 / 21.75 |
| lifted-start-rail | 39/40 | 16.00 | 0 | 0 | 1/1 | 25.24 / 25.24 |
| moved-workpiece | 47/49 | 23.80 | 0 | 0 | 1/1 | 25.37 / 25.37 |
| random-boxes | 35/47 | 10.80 | 0 | 0 | 1/1 | 24.62 / 24.62 |
| All | 221/256 | 15.17 | 0 | 0 | 6/6 | 23.46 / 25.37 |

v12 lost 4 solves to v11. Diagnostic repeated solves on 2 and 5
(results/diag-v11-*, diag-v12-*) found t28 on 2 had 23 and 19 free poses
on arm 0 respectively, but no connection. fast takes 41 steps to approach
and 26 to exit. On 5, v11 found 5 free poses for t22 and 28 for t31 but
no route, with worker 1 only getting 21 starts against worker 0's 65.
The more extreme bend alone is insufficient. Keep v11's smaller profile.

## v13
Try a short retreat before requiring a single continuous bend. Use up to
25 random intermediate points close to the target and test both links
with the same function. Stop stagnating IK iterations. Keep 3 workers.

**v13** · 12250 bytes, 250 lines · seeds 0–5

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 31/40 | 12.80 | 0 | 0 | 1/1 | 25.37 / 25.37 |
| lifted | 36/40 | 16.30 | 0 | 0 | 1/1 | 25.37 / 25.37 |
| lifted-start | 33/40 | 15.30 | 0 | 0 | 1/1 | 25.41 / 25.41 |
| lifted-start-rail | 39/40 | 16.40 | 0 | 0 | 1/1 | 25.40 / 25.40 |
| moved-workpiece | 46/49 | 18.50 | 0 | 0 | 1/1 | 25.82 / 25.82 |
| random-boxes | 39/47 | 17.60 | 0 | 0 | 1/1 | 25.99 / 25.99 |
| All | 224/256 | 16.15 | 0 | 0 | 6/6 | 25.56 / 25.99 |

v13 solved 224 and matched fast exactly on random boxes but missed t28
again. Under load every plan came close to the cap and seed 1 lost t0.

## v14
Test wider parallelism (seven forked workers, parent receives and ranks their
results, one episode at a time). Run 95 starts on hard targets, six on
ordinary ones. Only 20 straight/gradient proposals before retreat. Make
this comparison on the same 0–5. The 25 s wall timer still applies.

**v14** · 12250 bytes, 250 lines · seeds 0–5

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 31/40 | 10.80 | 0 | 0 | 1/1 | 24.69 / 24.69 |
| lifted | 36/40 | 13.30 | 0 | 0 | 1/1 | 25.39 / 25.39 |
| lifted-start | 33/40 | 15.40 | 0 | 0 | 1/1 | 24.78 / 24.78 |
| lifted-start-rail | 39/40 | 16.30 | 0 | 0 | 1/1 | 26.10 / 26.10 |
| moved-workpiece | 47/49 | 24.40 | 0 | 0 | 1/1 | 25.45 / 25.45 |
| random-boxes | 40/47 | 21.80 | 0 | 0 | 1/1 | 25.58 / 25.58 |
| All | 226/256 | 17.00 | 0 | 0 | 6/6 | 25.33 / 26.10 |

v14 totals 226, same as fast. It gained 18 on 5 and 5 on 3 but missed 0 on
1 and 28 on 2, and took 24.4 s on 4. Test on untouched 30–35 vs the
incumbent to see whether the coverage gain survives.
The fixed-endpoint diagnostic compared bends (v11), one retreat (v13) and
a backward tree of retreats (v15 below). See results/hard-v*.jsonl. On
3 arm 5 t8 the number of routes rose 0→0→5/28, on 5 arm 0 t22 it
rose 2→5→7/26. None found any way to 2 t28, 4 t38 or 5 t31 in this probe.

**v11-30** · 11773 bytes, 245 lines · seeds 30–35

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 35/40 | 13.90 | 0 | 0 | 1/1 | 25.39 / 25.39 |
| lifted | 31/40 | 15.40 | 0 | 0 | 1/1 | 25.56 / 25.56 |
| lifted-start | 37/40 | 12.80 | 0 | 0 | 1/1 | 25.17 / 25.17 |
| lifted-start-rail | 40/40 | 15.20 | 0 | 0 | 1/1 | 25.99 / 25.99 |
| moved-workpiece | 20/22 | 6.50 | 0 | 0 | 1/1 | 18.25 / 18.25 |
| random-boxes | 19/24 | 22.40 | 0 | 0 | 1/1 | 25.31 / 25.31 |
| All | 182/206 | 14.37 | 0 | 0 | 6/6 | 24.28 / 25.99 |


**v14-30** · 12250 bytes, 250 lines · seeds 30–35

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 35/40 | 12.20 | 0 | 0 | 1/1 | 25.70 / 25.70 |
| lifted | 31/40 | 16.10 | 0 | 0 | 1/1 | 20.76 / 20.76 |
| lifted-start | 37/40 | 11.70 | 0 | 0 | 1/1 | 20.41 / 20.41 |
| lifted-start-rail | 40/40 | 15.40 | 0 | 0 | 1/1 | 25.37 / 25.37 |
| moved-workpiece | 20/22 | 6.00 | 0 | 0 | 1/1 | 13.30 / 13.30 |
| random-boxes | 18/24 | 24.50 | 0 | 0 | 1/1 | 14.13 / 14.13 |
| All | 181/206 | 14.32 | 0 | 0 | 6/6 | 19.95 / 25.70 |

No promotion. v14 lost a target on 35, where both solutions came close to
the 26 s deadline for just 24 poses. They chose different subsets. Inspect
command tapes before evaluating an alternative to whole-tour shifts.

## v15
Use the backward tree tested with hardroute.py on the whole problem. 3
workers, 64 chances to grow the tree from a free endpoint after 20 bends.

**v15** · 12338 bytes, 250 lines · seeds 0–5

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 31/40 | 12.50 | 0 | 0 | 1/1 | 25.01 / 25.01 |
| lifted | 36/40 | 18.10 | 0 | 0 | 1/1 | 25.38 / 25.38 |
| lifted-start | 33/40 | 15.60 | 0 | 0 | 1/1 | 25.43 / 25.43 |
| lifted-start-rail | 39/40 | 15.30 | 0 | 0 | 1/1 | 25.18 / 25.18 |
| moved-workpiece | 47/49 | 24.60 | 0 | 0 | 1/1 | 25.43 / 25.43 |
| random-boxes | 38/47 | 20.30 | 0 | 0 | 1/1 | 25.38 / 25.38 |
| All | 224/256 | 17.73 | 0 | 0 | 6/6 | 25.30 / 25.43 |

v15 loses a solve vs v11. The gains on isolated paths did not translate.
In results/legs-35, arm 0 starts immediately on 35 and accounts for 10/19
visits under v11 (11/18 under v14). It only pays 32/224 steps above
the per-leg minimum. In contrast, last arm on 0 under v11 could not
start a step earlier in either direction with the other paths fixed.
Neither could the last arm on 4. See results/conflicts for the first
body pairs (using the recorded intended paths and step ends only).

## v16
Try waiting within a tour. A conflicting arm may extend one of its already
stationary stops before the conflict, or wait at home. Try both directions.

**v16** · 11985 bytes, 248 lines · seeds 0–5

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 31/40 | 12.50 | 0 | 0 | 1/1 | 23.17 / 23.17 |
| lifted | 36/40 | 16.00 | 0 | 0 | 1/1 | 25.59 / 25.59 |
| lifted-start | 33/40 | 16.20 | 0 | 0 | 1/1 | 25.46 / 25.46 |
| lifted-start-rail | 39/40 | 19.40 | 0 | 0 | 1/1 | 21.87 / 21.87 |
| moved-workpiece | 46/49 | 32.20 | 0 | 0 | 1/1 | 25.96 / 25.96 |
| random-boxes | 36/47 | 13.40 | 0 | 0 | 1/1 | 26.20 / 26.20 |
| All | 221/256 | 18.28 | 0 | 0 | 6/6 | 24.71 / 26.20 |

v16's delays got worse on seed 4 (32.2 s). Holding an earlier target for
longer can block an incoming arm. Simpler whole shifts won.

## v17
Shorten v11 to 229 lines by dropping the body masks and simplifying
bookkeeping. Set aside 12 s for IK. Run annealing until the wall limit, even
on easy cells. Check whether MuJoCo's own filtering suffices.

**v17** · 11179 bytes, 229 lines · seeds 0–5

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 31/40 | 11.40 | 0 | 0 | 1/1 | 25.41 / 25.41 |
| lifted | 37/40 | 16.70 | 0 | 0 | 1/1 | 26.04 / 26.04 |
| lifted-start | 33/40 | 16.70 | 0 | 0 | 1/1 | 25.50 / 25.50 |
| lifted-start-rail | 39/40 | 16.20 | 0 | 0 | 1/1 | 25.49 / 25.49 |
| moved-workpiece | 44/49 | 17.60 | 0 | 0 | 1/1 | 25.87 / 25.87 |
| random-boxes | 36/47 | 14.00 | 0 | 0 | 1/1 | 25.75 / 25.75 |
| All | 220/256 | 15.43 | 0 | 0 | 6/6 | 25.68 / 26.04 |

v17 saved 594 bytes versus v11 but lost 5 solves, all on 4 and 5.
The multi-stop retreats, internal waits and removing filters have now
all failed to improve the primary result. Stop exploratory changes.

## v18 — final safety pass
Keep the v11 search with masks, the shorter bookkeeping, and the wall limit.
In the simulator, the automatic parking reference is the unrounded start,
while joint_configurations() (p.home) uses float32. Replay that reference
and the early all-parked terminal condition. On short episodes check the
return cost before appending any target, including the first. Handle zero
goals. Derive bend acceleration from the specified limits. Paired check
on fresh 36–41, then single-feature removals.

**v18-36** · 12049 bytes, 246 lines · seeds 36–41

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 37/40 | 12.90 | 0 | 0 | 1/1 | 24.96 / 24.96 |
| lifted | 33/40 | 10.90 | 0 | 0 | 1/1 | 25.29 / 25.29 |
| lifted-start | 35/40 | 14.80 | 0 | 0 | 1/1 | 25.58 / 25.58 |
| lifted-start-rail | 34/40 | 15.10 | 0 | 0 | 1/1 | 25.38 / 25.38 |
| moved-workpiece | 39/43 | 14.40 | 0 | 0 | 1/1 | 25.91 / 25.91 |
| random-boxes | 33/47 | 23.00 | 0 | 0 | 1/1 | 26.11 / 26.11 |
| All | 211/250 | 15.18 | 0 | 0 | 6/6 | 25.54 / 26.11 |


**v11-36** · 11773 bytes, 245 lines · seeds 36–41

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 37/40 | 12.40 | 0 | 0 | 1/1 | 24.97 / 24.97 |
| lifted | 33/40 | 10.30 | 0 | 0 | 1/1 | 25.93 / 25.93 |
| lifted-start | 35/40 | 13.80 | 0 | 0 | 1/1 | 18.37 / 18.37 |
| lifted-start-rail | 36/40 | 18.00 | 0 | 0 | 1/1 | 25.52 / 25.52 |
| moved-workpiece | 40/43 | 15.20 | 0 | 0 | 1/1 | 25.05 / 25.05 |
| random-boxes | 36/47 | 28.90 | 0 | 0 | 1/1 | 25.19 / 25.19 |
| All | 217/250 | 16.43 | 0 | 0 | 6/6 | 24.17 / 25.93 |

v18 lost six solves versus v11. Keep the v11 search parameters. The actual
home/reference difference on cached 0–5 is zero for 0 and 1 but reaches
1.1782e-7 rad on 5. v11 tapes across four six-episode blocks passed a
separate velocity/acceleration audit (max 2.174783 rad/s, 0.799921 rad/s
change, home error <2.7e-6 rad).

## v19 — isolate the replay and horizon corrections
Restore v11's bend factor and number of annealing passes, keep the revised
parking reference and conservative horizon check. Check on a separate
fresh paired block 42–47 against v11. No new search mechanisms.

**v11-42** · 11773 bytes, 245 lines · seeds 42–47

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 38/40 | 12.80 | 0 | 0 | 1/1 | 25.64 / 25.64 |
| lifted | 38/40 | 11.60 | 0 | 0 | 1/1 | 25.44 / 25.44 |
| lifted-start | 33/40 | 12.50 | 0 | 0 | 1/1 | 19.38 / 19.38 |
| lifted-start-rail | 39/40 | 19.80 | 0 | 0 | 1/1 | 25.53 / 25.53 |
| moved-workpiece | 37/40 | 23.60 | 0 | 0 | 1/1 | 25.39 / 25.39 |
| random-boxes | 17/23 | 23.50 | 0 | 0 | 1/1 | 25.18 / 25.18 |
| All | 202/223 | 17.30 | 0 | 0 | 6/6 | 24.43 / 25.64 |


**v19-42** · 11915 bytes, 245 lines · seeds 42–47

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 38/40 | 12.90 | 0 | 0 | 1/1 | 22.28 / 22.28 |
| lifted | 38/40 | 11.30 | 0 | 0 | 1/1 | 23.15 / 23.15 |
| lifted-start | 33/40 | 13.90 | 0 | 0 | 1/1 | 24.62 / 24.62 |
| lifted-start-rail | 39/40 | 19.30 | 0 | 0 | 1/1 | 25.44 / 25.44 |
| moved-workpiece | 37/40 | 21.20 | 0 | 0 | 1/1 | 26.02 / 26.02 |
| random-boxes | 16/23 | 25.00 | 0 | 0 | 1/1 | 25.47 / 25.47 |
| All | 201/223 | 17.27 | 0 | 0 | 6/6 | 24.50 / 26.02 |

v19 was a target behind in the smallest random-boxes episode, matching
every other visit. Before choosing, do a safety comparison on the available
4-arm XML (low 78, boxes 83) and six-target variants of 79 and 80 with
only 8 seconds for visits and return. These are supplementary runs through
arena.evaluate saved as JSONL by stress.py. Keep them separate from all
default-cell benchmarks.

**v11-stress** · 11773 bytes, 245 lines · seeds 78–83

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 29/40 | 14.70 | 0 | 0 | 1/1 | 21.73 / 21.73 |
| lifted | 6/6 | 4.00 | 0 | 0 | 1/1 | 4.41 / 4.41 |
| lifted-start | 5/6 | 3.50 | 0 | 0 | 1/1 | 4.17 / 4.17 |
| random-boxes | 40/50 | 23.20 | 0 | 0 | 1/1 | 25.75 / 25.75 |
| All | 80/102 | 11.35 | 0 | 0 | 4/4 | 14.02 / 25.75 |

The wrist bound uses the shoulder→elbow→joint 6→wrist chain. Rigid
lengths measured as .326592, .392762, .088 m with less than 8e-16 m
variation across random joint angles, and a fixed lever in tool coordinates.
The upper limit including both tolerances is .899452 m, below the policy's
.902 filter. See inspect_bound.py and results/bound.

The first fresh comparison of v19 to v11 came down to one target in a
23-target episode. Use one more prespecified block 48–53 to estimate
whether that holds, then finish the one-at-a-time removals. Use a
combined 42–53 comparison and the four extra safety checks.

**v19-stress** · 11915 bytes, 245 lines · seeds 78–83

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 29/40 | 14.80 | 0 | 0 | 1/1 | 17.14 / 17.14 |
| lifted | 6/6 | 4.00 | 0 | 0 | 1/1 | 6.05 / 6.05 |
| lifted-start | 5/6 | 3.50 | 0 | 0 | 1/1 | 7.58 / 7.58 |
| random-boxes | 42/50 | 26.80 | 0 | 0 | 1/1 | 25.66 / 25.66 |
| All | 82/102 | 12.28 | 0 | 0 | 4/4 | 14.11 / 25.66 |


**v19-48** · 11915 bytes, 245 lines · seeds 48–53

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 36/40 | 13.00 | 0 | 0 | 1/1 | 26.12 / 26.12 |
| lifted | 32/40 | 11.40 | 0 | 0 | 1/1 | 25.50 / 25.50 |
| lifted-start | 34/40 | 14.00 | 0 | 0 | 1/1 | 25.81 / 25.81 |
| lifted-start-rail | 39/40 | 20.00 | 0 | 0 | 1/1 | 27.41 / 27.41 |
| moved-workpiece | 47/59 | 23.80 | 0 | 0 | 1/1 | 26.77 / 26.77 |
| random-boxes | 38/51 | 33.10 | 0 | 0 | 1/1 | 26.22 / 26.22 |
| All | 226/270 | 19.22 | 0 | 0 | 6/6 | 26.31 / 27.41 |


**v11-48** · 11773 bytes, 245 lines · seeds 48–53

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 36/40 | 12.20 | 0 | 0 | 1/1 | 25.49 / 25.49 |
| lifted | 32/40 | 11.80 | 0 | 0 | 1/1 | 25.24 / 25.24 |
| lifted-start | 34/40 | 13.10 | 0 | 0 | 1/1 | 25.33 / 25.33 |
| lifted-start-rail | 39/40 | 18.20 | 0 | 0 | 1/1 | 25.09 / 25.09 |
| moved-workpiece | 52/59 | 26.20 | 0 | 0 | 1/1 | 25.58 / 25.58 |
| random-boxes | 42/51 | 32.20 | 0 | 0 | 1/1 | 25.43 / 25.43 |
| All | 235/270 | 18.95 | 0 | 0 | 6/6 | 25.36 / 25.58 |

v11 wins 437 vs 427 on 42–53. v19 gained 2 extra on the four extra tests,
but loses 10 on standard episodes. The v19 second block also had a slower
machine (peak 27.41 s). Both passed the command audit. Keep v11. Do
not add the new search or truncation logic.

## Component costs on the common 0–5 block

Use v11 as control and change just one mechanism per experiment. Multi-worker
search is sensitive to load and result order. All runs keep complete replay.
The paired numerical differences are observations on these seeds only.
First group: center = near-exact targets (both errors <1% of tolerance),
contact = omit separating contact rows from the endpoint solve, isotropic
= remove the downweighting for tangential motion. Every variant is stored
in versions, with its matching JSONL and commands in results.

**v11-center** · 11768 bytes, 245 lines · seeds 0–5

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 20/40 | 9.10 | 0 | 0 | 1/1 | 15.86 / 15.86 |
| lifted | 14/40 | 9.70 | 0 | 0 | 1/1 | 16.17 / 16.17 |
| lifted-start | 9/40 | 6.70 | 0 | 0 | 1/1 | 18.71 / 18.71 |
| lifted-start-rail | 11/40 | 5.90 | 0 | 0 | 1/1 | 17.96 / 17.96 |
| moved-workpiece | 14/49 | 6.10 | 0 | 0 | 1/1 | 20.49 / 20.49 |
| random-boxes | 10/47 | 6.50 | 0 | 0 | 1/1 | 19.47 / 19.47 |
| All | 78/256 | 7.33 | 0 | 0 | 6/6 | 18.11 / 20.49 |


**v11-contact** · 11628 bytes, 242 lines · seeds 0–5

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 31/40 | 13.90 | 0 | 0 | 1/1 | 25.13 / 25.13 |
| lifted | 33/40 | 13.00 | 0 | 0 | 1/1 | 25.34 / 25.34 |
| lifted-start | 24/40 | 11.50 | 0 | 0 | 1/1 | 25.61 / 25.61 |
| lifted-start-rail | 31/40 | 12.00 | 0 | 0 | 1/1 | 26.32 / 26.32 |
| moved-workpiece | 42/49 | 21.80 | 0 | 0 | 1/1 | 25.68 / 25.68 |
| random-boxes | 32/47 | 13.60 | 0 | 0 | 1/1 | 25.63 / 25.63 |
| All | 193/256 | 14.30 | 0 | 0 | 6/6 | 25.62 / 26.32 |


**v11-isotropic** · 11592 bytes, 242 lines · seeds 0–5

| Kind | Solved | Mean finish s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|
| low | 31/40 | 13.20 | 0 | 0 | 1/1 | 24.45 / 24.45 |
| lifted | 36/40 | 15.40 | 0 | 0 | 1/1 | 25.63 / 25.63 |
| lifted-start | 31/40 | 13.80 | 0 | 0 | 1/1 | 25.98 / 25.98 |
| lifted-start-rail | 37/40 | 19.20 | 0 | 0 | 1/1 | 25.40 / 25.40 |
| moved-workpiece | 44/49 | 19.30 | 0 | 0 | 1/1 | 25.98 / 25.98 |
| random-boxes | 34/47 | 11.70 | 0 | 0 | 1/1 | 26.42 / 26.42 |
| All | 213/256 | 15.43 | 0 | 0 | 6/6 | 25.64 / 26.42 |

The near-exact solve lost 147 visits and removing contact rows lost 32.
Full tangential resistance cost 12. All three choices paid for themselves.

In the second group, bounds replaces the joint-limit QP with a damped
linear solve followed by clipping. Gradient replaces contact-steered bends
with independent random directions. Detour removes inter-target shortcuts
so each pair travels via home with a full stop.
