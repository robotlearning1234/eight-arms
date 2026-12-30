# Development log

I read TASK.md before inspecting the starter, arena and simulator. All tests are local.
No changes to arena.py, sim/ or the original start/. The working copy is dev/.
Measurements use one thread for numerical libraries. PYTHONHASHSEED is 0.
Tables count source bytes and physical lines, total solves, step-end robot collisions,
steps with at least one interior contact, home episodes and arithmetic mean makespan.
Wall time includes process startup, loading the model, building the shared library and replay.
A 0.5 s span with zero targets is an arena scoring artifact.

## Baseline

Run with python arena.py start/policy.py --seeds 3000-3005 --jobs 2 --out results/start.jsonl.

start uses 17,532 bytes, 581 lines. Raw runs in results/ (start).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 38/40 | 13.10 | 0 | 4 | 1 | 9.05 / 9.05 |
| lifted | 1 | 33/40 | 11.10 | 0 | 14 | 1 | 9.88 / 9.88 |
| lifted-start | 1 | 0/40 | 0.50 | 0 | 0 | 1 | 8.20 / 8.20 |
| lifted-start-rail | 1 | 0/40 | 0.50 | 0 | 0 | 1 | 11.89 / 11.89 |
| moved-workpiece | 1 | 0/33 | 0.50 | 0 | 0 | 1 | 4.85 / 4.85 |
| random-boxes | 1 | 0/43 | 0.50 | 0 | 0 | 1 | 3.69 / 3.69 |
| Total | 6 | 71/236 | 4.37 | 0 | 18 | 6 | 7.93 / 11.89 |

The two moving plans penetrate by up to 22.84 and 36.64 mm. No endpoint failures.
With different starts, both tapes are all zeros. A common home and a base rotation
that still contains joint 1 invalidate FK and parking. The remaining two seeds fail
in reshape before search starts. C++ also fixes schedule dimensions and duration.
The final check discards everybody for any one fault.

Seed 2 model probe (inspect_env.py) confirmed arm order differs from joint order,
p.home is float32 rounded whereas p.qpos holds the true start. Each Panda has
14 moving collision meshes. The floor is a plane, even the generated boxes are
meshes here. 10,000 whole-cell kinematics + collision calls took 1.65 s under load.
This makes full final checks affordable. The edge search will reject bad endpoints
first and do interior checks on survivors.

For repeatable paired measurements bench.py captures initial episode state from
arena.make_env. On restore it checks identical arena.problem fields, then runs
arena.call_planner in a fresh process and arena.referee with the unmodified
simulator. Only reset-related fields are omitted. Raw rows use arena's JSONL format.
Promotions and the final set will also use direct arena.py --out runs.

## Safe search and first freeze

Kept analytical IK, refinement, several configurations per arm and target, cached edges,
stochastic tours and delayed or reversed starts. Unrotate joint 1 too, index homes by
arm, size tables from the episode, cap the return leg to max_steps. Use the geometry's
actual contact function, all 20 samples after endpoint rejection on edges and at all
overlapping arm times. Replay the float32 commands and automatic parking with the
whole model on the arena grid. Try reversing a failed tour and then remove only the
implicated arm. Save a single connected round trip outside the tour search.

versions/safe uses 23,253 bytes, 741 lines. Raw runs in results/ (safe).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 38/40 | 14.00 | 0 | 0 | 1 | 27.97 / 27.97 |
| lifted | 1 | 33/40 | 11.60 | 0 | 0 | 1 | 16.54 / 16.54 |
| lifted-start | 1 | 34/40 | 10.00 | 0 | 0 | 1 | 13.57 / 13.57 |
| lifted-start-rail | 1 | 39/40 | 17.70 | 0 | 0 | 1 | 22.66 / 22.66 |
| moved-workpiece | 1 | 32/33 | 10.50 | 0 | 0 | 1 | 23.48 / 23.48 |
| random-boxes | 1 | 39/43 | 13.30 | 0 | 0 | 1 | 27.42 / 27.42 |
| Total | 6 | 215/236 | 12.85 | 0 | 0 | 6 | 21.94 / 27.97 |

Same seeds as baseline, via bench.py. All six clean, none needed replay repair.
Coverage matched the first two starter scores, now with a safe path. Every miss
had zero accepted pose candidates. On 3000 the longest tour was 10.0 s before
waiting, but it finished in 14.0 s. On 3003 the longest tour alone was 16.8 s.
These need different improvements. 35 schedules consumed most of planning time.

Froze v1 straight away, splitting long lines, adding comments, handling zero targets
and trying smaller checked excursions if there are no connected targets at all.
These edits leave the search above unchanged. Check on fresh seeds 3012-3017
using arena.py --out. All later challenger tests will use a new block of six.

versions/v1 uses 23,695 bytes, 769 lines. Raw runs in results/ (v1).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 36/40 | 9.30 | 0 | 0 | 1 | 23.96 / 23.96 |
| lifted | 1 | 35/40 | 12.00 | 0 | 0 | 1 | 20.18 / 20.18 |
| lifted-start | 1 | 31/40 | 14.20 | 0 | 0 | 1 | 13.25 / 13.25 |
| lifted-start-rail | 1 | 38/40 | 13.30 | 0 | 0 | 1 | 25.28 / 25.28 |
| moved-workpiece | 1 | 46/48 | 22.30 | 0 | 0 | 1 | 24.69 / 24.69 |
| random-boxes | 1 | 23/29 | 14.50 | 0 | 0 | 1 | 15.89 / 15.89 |
| Total | 6 | 209/237 | 14.27 | 0 | 0 | 6 | 20.54 / 25.28 |

V1 direct runs all clean. Seven poses passed IK but failed to connect
(3013/17, 3015/15 and 24, 3016/0, 3017/6, 15, 28). Large loads and a completely
unused arm on 3016 point to scarce choices and assignment as well as coordination.

### Diagnostic experiments

For the training block, diagnose.py bounds how far the wrist must be from the
shoulder even after using the full orientation cone, position ball and any last
joint angle. It subtracts a grid error bound. Nine of 21 misses are too far
(results/reach-safe.txt). The rest are unknown.

probe.py tried both elbow solutions with 15,000 samples and up to 6,500
perturbations near each arm's best IK for the misses. The first diagnostic
library crashed without hidden symbols. Recompiling with the starter's hidden
visibility fixed it. See results/ik-safe.txt. 3005/29 yielded ten valid postures.
On 3001/30, 3003/13 and 3005/27 the best residual mesh penalties were just
0.096, 0.82 and 0.58 mm. Many other residuals exceed 10 mm and the limiting
contacts reported were with fixed obstacles. These numbers do not prove
infeasibility. A more local optimizer and a way out of tight pockets look worthwhile.

## V2. Finer IK optimization and a tree to escape tight pockets

15,000 IK samples on hard targets, a second elbow branch near full extension,
smaller random refinements. Connect easy goals first, then grow random short
collision-checked steps from unconnected goals. For coordination test every
fifth sample first and fill all remaining samples before accepting an improvement.
Paired with v1 on the same seeds 3012-3017.

versions/v2 uses 24,365 bytes, 790 lines. Raw runs in results/ (v2).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 36/40 | 11.00 | 0 | 0 | 1 | 10.47 / 10.47 |
| lifted | 1 | 35/40 | 12.20 | 0 | 0 | 1 | 16.68 / 16.68 |
| lifted-start | 1 | 32/40 | 15.90 | 0 | 0 | 1 | 13.22 / 13.22 |
| lifted-start-rail | 1 | 40/40 | 22.00 | 0 | 0 | 1 | 21.13 / 21.13 |
| moved-workpiece | 1 | 47/48 | 34.50 | 0 | 0 | 1 | 29.41 / 29.41 |
| random-boxes | 1 | 24/29 | 17.30 | 0 | 0 | 1 | 22.80 / 22.80 |
| Total | 6 | 214/237 | 18.82 | 0 | 0 | 6 | 18.95 / 29.41 |

Five more solves, all clean. Found routes to 3013/17, 3015/15 and 24,
3016/0 and 3017/15 but lost 3013/37 to the changed IK sampling. The last
arm is much slower. routes.py reports motion steps versus a lower bound
for each leg in results/stops.txt. In 3015 two legs around 24 take 105
steps instead of a minimum of 36. On 3016 the two slowest arms spend
139 and 154 steps over the sum of direct lower bounds. On 3000 it is all
waiting with just one extra step of motion. Need to give annealing a better
estimate for edges around hard poses and make retries of a full schedule cheaper.

versions/v2 uses 24,365 bytes, 790 lines. Raw runs in results/ (v2fresh).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 37/40 | 13.00 | 0 | 0 | 1 | 9.03 / 9.03 |
| lifted | 1 | 30/40 | 9.10 | 0 | 0 | 1 | 10.57 / 10.57 |
| lifted-start | 1 | 33/40 | 9.80 | 0 | 0 | 1 | 10.47 / 10.47 |
| lifted-start-rail | 1 | 40/40 | 15.40 | 0 | 0 | 1 | 18.07 / 18.07 |
| moved-workpiece | 1 | 26/26 | 13.90 | 0 | 0 | 1 | 10.42 / 10.42 |
| random-boxes | 1 | 29/35 | 23.70 | 0 | 0 | 1 | 22.13 / 22.13 |
| Total | 6 | 195/221 | 14.15 | 0 | 0 | 6 | 13.45 / 22.13 |

Direct six-seed check on 3024-3029 (new for v2), zero contacts, full coverage
on rail and moved workpiece. Run v1 on the same inputs to decide the promotion.

## V3. Penalize untried shortcuts

Same six seeds as v2. Add two steps and half of each home-route overrun to the
direct lower bound until a route is actually built. Skip unchanged tours.

versions/v3 uses 24,614 bytes, 797 lines. Raw runs in results/ (v3).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 36/40 | 9.80 | 0 | 0 | 1 | 5.85 / 5.85 |
| lifted | 1 | 35/40 | 11.50 | 0 | 0 | 1 | 12.19 / 12.19 |
| lifted-start | 1 | 32/40 | 15.50 | 0 | 0 | 1 | 11.56 / 11.56 |
| lifted-start-rail | 1 | 40/40 | 19.70 | 0 | 0 | 1 | 15.49 / 15.49 |
| moved-workpiece | 1 | 47/48 | 34.70 | 0 | 0 | 1 | 22.13 / 22.13 |
| random-boxes | 1 | 24/29 | 18.50 | 0 | 0 | 1 | 18.31 / 18.31 |
| Total | 6 | 214/237 | 18.28 | 0 | 0 | 6 | 14.26 / 22.13 |

Identical solves, mean slightly better but 3016 still takes 34.7 s. Strong
bias toward known edges can lock in an early choice. Try changing how
middle waypoints and the approach to a difficult endpoint are chosen.

versions/v1 uses 23,695 bytes, 769 lines. Raw runs in results/ (v1fresh).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 37/40 | 11.70 | 0 | 0 | 1 | 14.81 / 14.81 |
| lifted | 1 | 30/40 | 8.30 | 0 | 0 | 1 | 12.51 / 12.51 |
| lifted-start | 1 | 33/40 | 10.90 | 0 | 0 | 1 | 12.69 / 12.69 |
| lifted-start-rail | 1 | 40/40 | 13.50 | 0 | 0 | 1 | 27.56 / 27.56 |
| moved-workpiece | 1 | 26/26 | 12.50 | 0 | 0 | 1 | 15.19 / 15.19 |
| random-boxes | 1 | 29/35 | 20.10 | 0 | 0 | 1 | 18.64 / 18.64 |
| Total | 6 | 195/221 | 12.83 | 0 | 0 | 6 | 16.90 / 27.56 |

On 3024-3029 v2 did not confirm an advantage over the freeze, 195/221 for each,
v1 finishing 1.32 s earlier on average. Keep v1 in freeze for now.

## V4. Shortcut unnecessary intermediate stops

On a tree escape or a full detour home, try a direct move between separated
rest points and replace only if shorter. More waypoints near the endpoint,
one step of extra estimated risk plus half the home overruns. Seeds 3012-3017.

versions/v4 uses 25,198 bytes, 817 lines. Raw runs in results/ (v4).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 36/40 | 10.20 | 0 | 0 | 1 | 6.41 / 6.41 |
| lifted | 1 | 35/40 | 11.30 | 0 | 0 | 1 | 11.99 / 11.99 |
| lifted-start | 1 | 32/40 | 14.60 | 0 | 0 | 1 | 17.38 / 17.38 |
| lifted-start-rail | 1 | 40/40 | 17.20 | 0 | 0 | 1 | 19.02 / 19.02 |
| moved-workpiece | 1 | 47/48 | 25.20 | 0 | 0 | 1 | 23.10 / 23.10 |
| random-boxes | 1 | 25/29 | 21.40 | 0 | 0 | 1 | 20.93 / 20.93 |
| Total | 6 | 215/237 | 16.65 | 0 | 0 | 6 | 16.47 / 23.10 |

Recovers 3017/28, though the additional random draws affect all subsequent
connections. Shorter routes on 3015 and 3016. Second diagnostic (results/ik-v1.txt)
found acceptable IK for 3017/6 on three arms, but v4 had only 24 options total.
3017/17, 19 and 21 still show 312, 21 and 4 mm of summed penalties. On
3016 only one target is geometrically plausible for arm 3 versus 35 for arm 0.
Try searching for alternative arms on failed connections.

## V5. Try a different arm after failed connections

After the fast connections, rerun sampling and per-arm refinement on failed
targets whose quota of solutions was filled. Reduce the mesh clearance
to 40 micrometres, shrink the perturbation as refinement progresses and
sometimes extend the most recent escape branch. Paired seeds 3012-3017.

versions/v5 uses 25,471 bytes, 823 lines. Raw runs in results/ (v5).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 36/40 | 10.20 | 0 | 0 | 1 | 13.74 / 13.74 |
| lifted | 1 | 35/40 | 11.20 | 0 | 0 | 1 | 21.81 / 21.81 |
| lifted-start | 1 | 32/40 | 15.70 | 0 | 0 | 1 | 14.53 / 14.53 |
| lifted-start-rail | 1 | 40/40 | 15.10 | 0 | 0 | 1 | 20.55 / 20.55 |
| moved-workpiece | 1 | 47/48 | 22.70 | 0 | 0 | 1 | 32.59 / 32.59 |
| random-boxes | 1 | 26/29 | 16.90 | 0 | 0 | 1 | 25.87 / 25.87 |
| Total | 6 | 216/237 | 15.30 | 0 | 0 | 6 | 21.52 / 32.59 |

Found 3017/6 this time and solved all three formerly disconnected targets
there. Shorter span on both difficult 3015 and 3016. Failure to find
3013/37 persisted. Try a second independent seed in parallel, taking
the better complete plan by coverage and then time.

## V4 promotion check

Direct paired check on 3036-3041. Compare against v1 independently of v5 and v6 development.

versions/v4 uses 25,198 bytes, 817 lines. Raw runs in results/ (v4fresh).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 37/40 | 11.70 | 0 | 0 | 1 | 10.24 / 10.24 |
| lifted | 1 | 35/40 | 13.60 | 0 | 0 | 1 | 19.53 / 19.53 |
| lifted-start | 1 | 36/40 | 13.80 | 0 | 0 | 1 | 15.80 / 15.80 |
| lifted-start-rail | 1 | 39/40 | 14.40 | 0 | 0 | 1 | 16.31 / 16.31 |
| moved-workpiece | 1 | 42/43 | 12.90 | 0 | 0 | 1 | 18.28 / 18.28 |
| random-boxes | 1 | 51/57 | 33.20 | 0 | 0 | 1 | 33.55 / 33.55 |
| Total | 6 | 240/260 | 16.60 | 0 | 0 | 6 | 18.95 / 33.55 |


## Restart after the supplied simulator asset change

The user reported that display-only meshes were removed and the old MJB files
cleared, with unchanged collision geometry, contacts and tool transforms.
They also raised the limit to six episodes and eight busy processes total.
I did not edit sim/ or arena.py. The 3036-3041 v1 comparison was interrupted
before the first record. The v6 run stopped after 3013, 3017, 3014 and 3015.
Rerun v1 and the two missing v6 seeds with arena.py, rebuilding inputs as needed.
Geometry IDs in the old diagnostic text refer to the old models only.

versions/v1 uses 23,695 bytes, 769 lines. Raw runs in results/ (v1pair).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 37/40 | 9.50 | 0 | 0 | 1 | 24.88 / 24.88 |
| lifted | 1 | 35/40 | 15.10 | 0 | 0 | 1 | 22.88 / 22.88 |
| lifted-start | 1 | 36/40 | 14.30 | 0 | 0 | 1 | 24.27 / 24.27 |
| lifted-start-rail | 1 | 38/40 | 14.10 | 0 | 0 | 1 | 37.50 / 37.50 |
| moved-workpiece | 1 | 42/43 | 14.10 | 0 | 0 | 1 | 44.32 / 44.32 |
| random-boxes | 1 | 13/57 | 18.30 | 0 | 0 | 1 | 35.00 / 35.00 |
| Total | 6 | 201/260 | 14.23 | 0 | 0 | 6 | 31.47 / 44.32 |

Rebuilding all 12 paired instances produced identical problem fields. Still
14 moving collision meshes per arm (results/recapture.txt). V1 reached the
node-building cutoff on 3041 with only 34 nodes and solved 13. This comparison
has load differences across the simulator restart. V4 covered an additional
target on 3039 as well as 38 on 3041, with no safety regressions. Promoted
v4. Its easy connections before hard retries matter for robustness.

## V6. Two simultaneous searches

V5 versus two copies with different random streams. Each copy retains
a fallback, sharing only scores and commands. Select by number of planned
visits and then by scheduled duration. Seeds 3012-3017 as above.

versions/v6 uses 26,291 bytes, 845 lines. Raw runs in results/ (v6).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 36/40 | 10.20 | 0 | 0 | 1 | 11.53 / 11.53 |
| lifted | 1 | 35/40 | 11.20 | 0 | 0 | 1 | 17.67 / 17.67 |
| lifted-start | 1 | 32/40 | 15.70 | 0 | 0 | 1 | 14.59 / 14.59 |
| lifted-start-rail | 1 | 40/40 | 15.10 | 0 | 0 | 1 | 23.82 / 23.82 |
| moved-workpiece | 1 | 47/48 | 22.70 | 0 | 0 | 1 | 37.28 / 37.28 |
| random-boxes | 1 | 26/29 | 16.90 | 0 | 0 | 1 | 31.52 / 31.52 |
| Total | 6 | 216/237 | 15.30 | 0 | 0 | 6 | 22.73 / 37.28 |

The first seed won all six. No gain in this comparison for 820 extra bytes.
Test the two single searches v4 and v5 on a new block, 3048-3053, with the
new models in both cases. Revisit parallelism with a more different second search.

## V5 promotion check

Direct paired block 3048-3053. Same two streams of episodes, one job per policy.

versions/v4 uses 25,198 bytes, 817 lines. Raw runs in results/ (v4pair).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 37/40 | 11.70 | 0 | 0 | 1 | 6.45 / 6.45 |
| lifted | 1 | 34/40 | 10.90 | 0 | 0 | 1 | 13.74 / 13.74 |
| lifted-start | 1 | 31/40 | 11.40 | 0 | 0 | 1 | 12.75 / 12.75 |
| lifted-start-rail | 1 | 37/40 | 13.60 | 0 | 0 | 1 | 29.12 / 29.12 |
| moved-workpiece | 1 | 47/48 | 20.50 | 0 | 0 | 1 | 31.85 / 31.85 |
| random-boxes | 1 | 38/42 | 16.70 | 0 | 0 | 1 | 39.59 / 39.59 |
| Total | 6 | 224/250 | 14.13 | 0 | 0 | 6 | 22.25 / 39.59 |


versions/v5 uses 25,471 bytes, 823 lines. Raw runs in results/ (v5fresh).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 37/40 | 11.70 | 0 | 0 | 1 | 11.55 / 11.55 |
| lifted | 1 | 34/40 | 11.10 | 0 | 0 | 1 | 16.25 / 16.25 |
| lifted-start | 1 | 31/40 | 10.00 | 0 | 0 | 1 | 14.22 / 14.22 |
| lifted-start-rail | 1 | 37/40 | 12.70 | 0 | 0 | 1 | 25.89 / 25.89 |
| moved-workpiece | 1 | 47/48 | 18.70 | 0 | 0 | 1 | 37.53 / 37.53 |
| random-boxes | 1 | 36/42 | 16.30 | 0 | 0 | 1 | 35.98 / 35.98 |
| Total | 6 | 222/250 | 13.42 | 0 | 0 | 6 | 23.57 / 37.53 |

Keep v4. V5 sacrificed two visits on 3053 while saving time. Its extra
sampling and previous failures used the connection budget before all arms
were tried on that target. A paired comparison under load is important here.

## V7 and V8. How coarse can checks be?

V7 tries tighter world-axis bounds for meshes, mj_geomDistance with the
transforms from local FK, five substeps and inflated shapes (0.3 mm on
motion, 0.6 mm for moving pairs), full 20-pose final replay.

versions/v7 uses 25,237 bytes, 819 lines. Raw runs in results/ (v7).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 17/40 | 9.70 | 0 | 0 | 1 | 9.18 / 9.18 |
| lifted | 1 | 0/40 | 0.50 | 0 | 0 | 1 | 12.67 / 12.67 |
| lifted-start | 1 | 0/40 | 0.50 | 0 | 0 | 1 | 11.61 / 11.61 |
| lifted-start-rail | 1 | 1/40 | 3.10 | 0 | 0 | 1 | 11.67 / 11.67 |
| moved-workpiece | 1 | 0/48 | 0.50 | 0 | 0 | 1 | 16.12 / 16.12 |
| random-boxes | 1 | 3/29 | 5.60 | 0 | 0 | 1 | 13.55 / 13.55 |
| Total | 6 | 21/237 | 3.32 | 0 | 0 | 6 | 12.47 / 16.12 |

Serious regression. mj_geomDistance did not work as a drop-in test for
this partial data update. False clears even at goal poses. Replay rejected
whole sequences of tours, leaving only small checked movements on some seeds.
V8 isolates the contact call by restoring direct collision functions.

versions/v8 uses 25,393 bytes, 822 lines. Raw runs in results/ (v8).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 36/40 | 10.20 | 0 | 0 | 1 | 7.26 / 7.26 |
| lifted | 1 | 31/40 | 10.70 | 0 | 0 | 1 | 11.32 / 11.32 |
| lifted-start | 1 | 24/40 | 15.50 | 0 | 0 | 1 | 13.15 / 13.15 |
| lifted-start-rail | 1 | 29/40 | 14.00 | 0 | 0 | 1 | 18.51 / 18.51 |
| moved-workpiece | 1 | 29/48 | 24.80 | 0 | 0 | 1 | 14.77 / 14.77 |
| random-boxes | 1 | 17/29 | 15.30 | 0 | 0 | 1 | 18.40 / 18.40 |
| Total | 6 | 166/237 | 15.08 | 0 | 0 | 6 | 13.90 / 18.51 |

Direct dispatch restored the bulk of the visits, but replay still needed
to intervene in five episodes. Padding alone is inadequate around edges
and tool tips. Keep exact motion checks and coarse rejection only.

## Generality checks on v4

small.py calls arena.make_env with the supplied four-arm model and uses
arena.call_planner and arena.referee. On 3066 the horizon is deliberately
set to 62 before making the problem. Seeds 3060, 3065 and 3066.

versions/v4 uses 25,198 bytes, 817 lines. Raw runs in results/ (v4small).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 2 | 41/80 | 11.75 | 0 | 0 | 2 | 6.35 / 7.33 |
| random-boxes | 1 | 21/37 | 13.50 | 0 | 0 | 1 | 22.33 / 22.33 |
| Total | 3 | 62/117 | 12.33 | 0 | 0 | 3 | 11.68 / 22.33 |

3060 solved 28/40 in 17.3 s, 3065 solved 21/37 in 13.5 s and 3066
solved 13/40 in exactly 6.2 s, with all home. Maximum commanded speed
over the three episodes was 2.17463 rad/s.

## V9. Independent local IK searches

Both tuning blocks, 3000-3005 and 3012-3017. Restore full contact checks,
keep tighter bounds, remove the second elbow branch, divide refinement into
four independent hill climbs. Reduce 15,000 samples to 9,500 and suppress
near-duplicate failed connection retries.

versions/v9 uses 25,427 bytes, 826 lines. Raw runs in results/ (v9).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 2 | 74/80 | 11.95 | 0 | 0 | 2 | 6.04 / 6.33 |
| lifted | 2 | 70/80 | 12.35 | 0 | 0 | 2 | 9.71 / 10.36 |
| lifted-start | 2 | 66/80 | 13.05 | 0 | 0 | 2 | 9.16 / 10.35 |
| lifted-start-rail | 2 | 78/80 | 15.35 | 0 | 0 | 2 | 13.02 / 15.78 |
| moved-workpiece | 2 | 78/81 | 16.50 | 0 | 0 | 2 | 15.16 / 15.18 |
| random-boxes | 2 | 64/72 | 13.65 | 0 | 0 | 2 | 15.08 / 16.66 |
| Total | 12 | 430/473 | 13.81 | 0 | 0 | 12 | 11.36 / 16.66 |

This found a valid 3013/37 and solved 3001/30, two previously difficult
IK cases. However, on 3015/24, 3016/0, 3017/28 and 3005/29 the search
had reachable postures but no connections. Repeated escape attempts even
from similar joint poses are worth testing.

## V10. Restore repeated escapes and vary the tours

Undo the suppression of failed approaches, shuffle every fifth anneal
and sometimes change configuration in place. Allow 55 iterations and
budget 37 s including compilation for search. Seeds as for v9.

versions/v10 uses 25,483 bytes, 825 lines. Raw runs in results/ (v10).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 2 | 74/80 | 10.95 | 0 | 0 | 2 | 6.99 / 7.22 |
| lifted | 2 | 70/80 | 11.15 | 0 | 0 | 2 | 9.78 / 10.01 |
| lifted-start | 2 | 66/80 | 12.95 | 0 | 0 | 2 | 10.12 / 10.83 |
| lifted-start-rail | 2 | 79/80 | 17.30 | 0 | 0 | 2 | 13.89 / 16.36 |
| moved-workpiece | 2 | 78/81 | 16.30 | 0 | 0 | 2 | 14.91 / 16.27 |
| random-boxes | 2 | 65/72 | 15.75 | 0 | 0 | 2 | 16.92 / 20.75 |
| Total | 12 | 432/473 | 14.07 | 0 | 0 | 12 | 12.10 / 20.75 |

Found 3015/24 and 3017/28 but 3016/0 still had no approach. 3000 now
takes 12.3 s versus 14.2 for v9. Test on fresh 3072-3077 against v4.

versions/v4 uses 25,198 bytes, 817 lines. Raw runs in results/ (v4check).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 37/40 | 12.10 | 0 | 0 | 1 | 4.19 / 4.19 |
| lifted | 1 | 34/40 | 10.50 | 0 | 0 | 1 | 8.10 / 8.10 |
| lifted-start | 1 | 31/40 | 10.60 | 0 | 0 | 1 | 7.25 / 7.25 |
| lifted-start-rail | 1 | 39/40 | 14.20 | 0 | 0 | 1 | 15.84 / 15.84 |
| moved-workpiece | 1 | 25/27 | 10.50 | 0 | 0 | 1 | 9.41 / 9.41 |
| random-boxes | 1 | 37/40 | 17.30 | 0 | 0 | 1 | 11.72 / 11.72 |
| Total | 6 | 203/227 | 12.53 | 0 | 0 | 6 | 9.42 / 15.84 |


versions/v10 uses 25,483 bytes, 825 lines. Raw runs in results/ (v10fresh).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 37/40 | 10.80 | 0 | 0 | 1 | 5.90 / 5.90 |
| lifted | 1 | 34/40 | 12.30 | 0 | 0 | 1 | 7.76 / 7.76 |
| lifted-start | 1 | 31/40 | 10.10 | 0 | 0 | 1 | 8.61 / 8.61 |
| lifted-start-rail | 1 | 38/40 | 13.20 | 0 | 0 | 1 | 15.56 / 15.56 |
| moved-workpiece | 1 | 26/27 | 13.90 | 0 | 0 | 1 | 8.77 / 8.77 |
| random-boxes | 1 | 37/40 | 15.50 | 0 | 0 | 1 | 11.62 / 11.62 |
| Total | 6 | 203/227 | 12.63 | 0 | 0 | 6 | 9.70 / 15.56 |

Both solve 203/227, v10 traded one rail target for one moved-workpiece
target and cost 0.10 s in mean span. No promotion. This is a reason to try
two complementary streams instead of identical streams with different seeds.

## V11. Two different workers

One stays with v10. The other also tries the other elbow near full
extension, a different distribution for escape step lengths and 14,000
samples for the hard targets. Same 12 seeds.

versions/v11 uses 26,467 bytes, 850 lines. Raw runs in results/ (v11).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 2 | 74/80 | 10.50 | 0 | 0 | 2 | 6.42 / 6.80 |
| lifted | 2 | 70/80 | 11.15 | 0 | 0 | 2 | 9.37 / 9.83 |
| lifted-start | 2 | 66/80 | 12.25 | 0 | 0 | 2 | 8.94 / 9.21 |
| lifted-start-rail | 2 | 80/80 | 16.15 | 0 | 0 | 2 | 13.72 / 16.15 |
| moved-workpiece | 2 | 79/81 | 16.25 | 0 | 0 | 2 | 16.69 / 17.80 |
| random-boxes | 2 | 65/72 | 15.75 | 0 | 0 | 2 | 18.63 / 19.11 |
| Total | 12 | 434/473 | 13.67 | 0 | 0 | 12 | 12.30 / 19.11 |

Two extra solves (3003/13 and 3016/0), shorter spans on several episodes,
none worse than v10. Try fresh 3084-3089 against v4, with similar loads.

versions/v4 uses 25,198 bytes, 817 lines. Raw runs in results/ (v4duel).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 37/40 | 13.90 | 0 | 0 | 1 | 8.25 / 8.25 |
| lifted | 1 | 33/40 | 12.30 | 0 | 0 | 1 | 12.10 / 12.10 |
| lifted-start | 1 | 28/40 | 9.90 | 0 | 0 | 1 | 11.90 / 11.90 |
| lifted-start-rail | 1 | 39/40 | 17.50 | 0 | 0 | 1 | 15.01 / 15.01 |
| moved-workpiece | 1 | 45/48 | 16.80 | 0 | 0 | 1 | 16.57 / 16.57 |
| random-boxes | 1 | 17/25 | 24.40 | 0 | 0 | 1 | 14.26 / 14.26 |
| Total | 6 | 199/233 | 15.80 | 0 | 0 | 6 | 13.02 / 16.57 |


versions/v11 uses 26,467 bytes, 850 lines. Raw runs in results/ (v11fresh).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 37/40 | 11.60 | 0 | 0 | 1 | 7.66 / 7.66 |
| lifted | 1 | 34/40 | 10.80 | 0 | 0 | 1 | 9.79 / 9.79 |
| lifted-start | 1 | 28/40 | 9.50 | 0 | 0 | 1 | 12.02 / 12.02 |
| lifted-start-rail | 1 | 39/40 | 18.10 | 0 | 0 | 1 | 20.23 / 20.23 |
| moved-workpiece | 1 | 45/48 | 15.00 | 0 | 0 | 1 | 19.22 / 19.22 |
| random-boxes | 1 | 20/25 | 14.20 | 0 | 0 | 1 | 12.06 / 12.06 |
| Total | 6 | 203/233 | 13.20 | 0 | 0 | 6 | 13.50 / 20.23 |

Promoted v11. Found one more lifted and three more random-boxes targets
than v4 and finished earlier on average. On 3089 the full replay intervened
on both versions. Even after planning all 25, v11 returned only 20, because
it discarded arm 0 before trying the other worker's complete plan.

### Tree probe

access.py records branch counts and maximum joint excursion for failed
escape attempts (results/trees.txt, v10 diagnostic, no scheduling). On
3005/29 none of ten trees gets past 0.085 rad, 5-18 nodes apiece.
On 3016/0 many get more than 0.5 rad away and still miss a way home.

## V12. Defer automatic parking

Trace.py (trace.py on disk) on v11 and seed 3089 showed arm 0
hitting box geom 132 during automatic parking in both workers
(results/trace3089.txt). One at step 130 substep 10, one at step
189's endpoint, after all targets had been scored. Replaying the raw tape
after moving arm 2's short job to start after everyone else solved 25/25
in 16.6 s, both contact counts zero (results/parking.jsonl). This isolated
simulator replay excludes planning.

Add this as a checked repair before reversal and removal. Remove search
diagnostic printing. Check the 3084 block and new 3096-3101 directly.

versions/v12 uses 26,846 bytes, 852 lines. Raw runs in results/ (v12).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 2 | 73/80 | 11.45 | 0 | 0 | 2 | 9.50 / 9.94 |
| lifted | 2 | 64/80 | 10.15 | 0 | 0 | 2 | 11.30 / 11.99 |
| lifted-start | 2 | 62/80 | 11.00 | 0 | 0 | 2 | 14.32 / 14.77 |
| lifted-start-rail | 2 | 79/80 | 15.85 | 0 | 0 | 2 | 20.21 / 20.53 |
| moved-workpiece | 2 | 89/95 | 16.65 | 0 | 0 | 2 | 21.80 / 22.59 |
| random-boxes | 2 | 55/58 | 14.90 | 0 | 0 | 2 | 14.46 / 15.16 |
| Total | 12 | 422/473 | 13.33 | 0 | 0 | 12 | 15.27 / 22.59 |

Identical outcomes for 3084-3088, all 25 visits retained on 3089 and safe
across the six new episodes. Promoted v12. Start size and mechanism trials.

## Size trials on v12

Control and independent deletions or simplifications from cuts.py. Use seeds
3012-3017 with arena.py --out, same measurements as above. These are deliberately
difficult examples. Edits that change random draws affect later search too.
The v12 reference run, then removing the interpolated waypoint search (midpoint),
then replacing the acceleration bends with random joint start times (stagger).

versions/v12 uses 26,846 bytes, 852 lines. Raw runs in results/ (control).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 36/40 | 9.60 | 0 | 0 | 1 | 9.54 / 9.54 |
| lifted | 1 | 36/40 | 11.00 | 0 | 0 | 1 | 16.40 / 16.40 |
| lifted-start | 1 | 32/40 | 14.90 | 0 | 0 | 1 | 17.07 / 17.07 |
| lifted-start-rail | 1 | 40/40 | 16.40 | 0 | 0 | 1 | 24.78 / 24.78 |
| moved-workpiece | 1 | 47/48 | 21.60 | 0 | 0 | 1 | 22.01 / 22.01 |
| random-boxes | 1 | 26/29 | 20.50 | 0 | 0 | 1 | 21.41 / 21.41 |
| Total | 6 | 217/237 | 15.67 | 0 | 0 | 6 | 18.54 / 24.78 |


versions/midpoint uses 26,322 bytes, 834 lines. Raw runs in results/ (midpoint).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 36/40 | 10.00 | 0 | 0 | 1 | 10.37 / 10.37 |
| lifted | 1 | 36/40 | 11.10 | 0 | 0 | 1 | 16.24 / 16.24 |
| lifted-start | 1 | 32/40 | 16.10 | 0 | 0 | 1 | 17.71 / 17.71 |
| lifted-start-rail | 1 | 40/40 | 14.80 | 0 | 0 | 1 | 22.72 / 22.72 |
| moved-workpiece | 1 | 47/48 | 22.90 | 0 | 0 | 1 | 21.44 / 21.44 |
| random-boxes | 1 | 26/29 | 21.00 | 0 | 0 | 1 | 25.03 / 25.03 |
| Total | 6 | 217/237 | 15.98 | 0 | 0 | 6 | 18.92 / 25.03 |


versions/stagger uses 26,512 bytes, 841 lines. Raw runs in results/ (stagger).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 36/40 | 9.60 | 0 | 0 | 1 | 11.21 / 11.21 |
| lifted | 1 | 36/40 | 11.40 | 0 | 0 | 1 | 21.14 / 21.14 |
| lifted-start | 1 | 32/40 | 16.80 | 0 | 0 | 1 | 14.62 / 14.62 |
| lifted-start-rail | 1 | 40/40 | 15.40 | 0 | 0 | 1 | 35.02 / 35.02 |
| moved-workpiece | 1 | 47/48 | 26.60 | 0 | 0 | 1 | 32.64 / 32.64 |
| random-boxes | 1 | 26/29 | 23.80 | 0 | 0 | 1 | 31.09 / 31.09 |
| Total | 6 | 217/237 | 17.27 | 0 | 0 | 6 | 24.29 / 35.02 |

Both alternatives retain all 217 solves. Removing waypoints saves 524 bytes,
helps on 3015, costs 0.32 s on average. Stagger saves 334 bytes but costs
1.60 s, including 5.0 s on 3016. Keep bends, reconsider waypoint choice.
Started separate trials without the wrist steering bias (steer), local
IK optimization (polish), escape trees (escape), and shortcuts (shorten).

versions/steer uses 26,446 bytes, 842 lines. Raw runs in results/ (steer).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 36/40 | 10.00 | 0 | 0 | 1 | 8.30 / 8.30 |
| lifted | 1 | 35/40 | 10.30 | 0 | 0 | 1 | 15.89 / 15.89 |
| lifted-start | 1 | 31/40 | 14.90 | 0 | 0 | 1 | 12.46 / 12.46 |
| lifted-start-rail | 1 | 40/40 | 16.30 | 0 | 0 | 1 | 16.26 / 16.26 |
| moved-workpiece | 1 | 47/48 | 20.70 | 0 | 0 | 1 | 20.07 / 20.07 |
| random-boxes | 1 | 25/29 | 27.60 | 0 | 0 | 1 | 21.36 / 21.36 |
| Total | 6 | 214/237 | 16.63 | 0 | 0 | 6 | 15.72 / 21.36 |


versions/polish uses 25,461 bytes, 809 lines. Raw runs in results/ (polish).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 36/40 | 9.60 | 0 | 0 | 1 | 6.67 / 6.67 |
| lifted | 1 | 35/40 | 10.80 | 0 | 0 | 1 | 10.91 / 10.91 |
| lifted-start | 1 | 31/40 | 15.20 | 0 | 0 | 1 | 8.53 / 8.53 |
| lifted-start-rail | 1 | 38/40 | 12.70 | 0 | 0 | 1 | 15.57 / 15.57 |
| moved-workpiece | 1 | 46/48 | 20.30 | 0 | 0 | 1 | 18.30 / 18.30 |
| random-boxes | 1 | 24/29 | 15.70 | 0 | 0 | 1 | 16.64 / 16.64 |
| Total | 6 | 210/237 | 14.05 | 0 | 0 | 6 | 12.77 / 18.30 |


versions/escape uses 26,128 bytes, 832 lines. Raw runs in results/ (escape).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 36/40 | 9.60 | 0 | 0 | 1 | 6.69 / 6.69 |
| lifted | 1 | 35/40 | 10.50 | 0 | 0 | 1 | 10.19 / 10.19 |
| lifted-start | 1 | 32/40 | 15.40 | 0 | 0 | 1 | 8.31 / 8.31 |
| lifted-start-rail | 1 | 39/40 | 12.50 | 0 | 0 | 1 | 18.41 / 18.41 |
| moved-workpiece | 1 | 45/48 | 18.20 | 0 | 0 | 1 | 15.77 / 15.77 |
| random-boxes | 1 | 23/29 | 13.60 | 0 | 0 | 1 | 12.57 / 12.57 |
| Total | 6 | 210/237 | 13.30 | 0 | 0 | 6 | 11.99 / 18.41 |


versions/shorten uses 26,281 bytes, 834 lines. Raw runs in results/ (shorten).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 36/40 | 9.40 | 0 | 0 | 1 | 6.48 / 6.48 |
| lifted | 1 | 36/40 | 12.00 | 0 | 0 | 1 | 10.96 / 10.96 |
| lifted-start | 1 | 32/40 | 15.60 | 0 | 0 | 1 | 9.85 / 9.85 |
| lifted-start-rail | 1 | 40/40 | 17.10 | 0 | 0 | 1 | 21.87 / 21.87 |
| moved-workpiece | 1 | 47/48 | 24.10 | 0 | 0 | 1 | 21.74 / 21.74 |
| random-boxes | 1 | 26/29 | 27.90 | 0 | 0 | 1 | 25.43 / 25.43 |
| Total | 6 | 217/237 | 17.68 | 0 | 0 | 6 | 16.05 / 25.43 |

Wrist steering recovers three (3013/17, 3014/27, 3017/6). Local improvements
and the escape tree are each worth seven visits, including some in common.
Removing shortcutting keeps coverage but adds 7.4 s on 3017 alone.
These are all useful. See also results/stops-control.txt from routes.py.
For the last arm in each v12 case, start delay and excess motion time over
per-leg direct limits in steps are (10,0), (4,12), (0,14), (20,24), (15,33)
and (30,79). The 3015 simulator finishes 3 ticks after the commanded return.
On 3017 the approaches to targets 6, 1 and 7 account for 72 of the 79 extra
steps. Delays and motion lengths both matter.

Next, isolate the second elbow solution, repeat IK after failed connections,
initial cost guess and reversibility. The directory names refer to the
mechanism removed in each case.

versions/elbow uses 26,761 bytes, 850 lines. Raw runs in results/ (elbow).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 36/40 | 9.60 | 0 | 0 | 1 | 10.41 / 10.41 |
| lifted | 1 | 36/40 | 11.00 | 0 | 0 | 1 | 21.17 / 21.17 |
| lifted-start | 1 | 32/40 | 14.70 | 0 | 0 | 1 | 15.91 / 15.91 |
| lifted-start-rail | 1 | 40/40 | 16.60 | 0 | 0 | 1 | 30.46 / 30.46 |
| moved-workpiece | 1 | 47/48 | 20.40 | 0 | 0 | 1 | 27.63 / 27.63 |
| random-boxes | 1 | 26/29 | 17.70 | 0 | 0 | 1 | 32.08 / 32.08 |
| Total | 6 | 217/237 | 15.00 | 0 | 0 | 6 | 22.94 / 32.08 |


versions/retry uses 26,621 bytes, 846 lines. Raw runs in results/ (retry).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 36/40 | 9.60 | 0 | 0 | 1 | 13.94 / 13.94 |
| lifted | 1 | 36/40 | 11.30 | 0 | 0 | 1 | 22.20 / 22.20 |
| lifted-start | 1 | 32/40 | 15.40 | 0 | 0 | 1 | 15.98 / 15.98 |
| lifted-start-rail | 1 | 40/40 | 14.80 | 0 | 0 | 1 | 28.43 / 28.43 |
| moved-workpiece | 1 | 47/48 | 21.60 | 0 | 0 | 1 | 37.09 / 37.09 |
| random-boxes | 1 | 25/29 | 16.50 | 0 | 0 | 1 | 27.76 / 27.76 |
| Total | 6 | 216/237 | 14.87 | 0 | 0 | 6 | 24.23 / 37.09 |


versions/guess uses 26,625 bytes, 846 lines. Raw runs in results/ (guess).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 36/40 | 9.10 | 0 | 0 | 1 | 10.01 / 10.01 |
| lifted | 1 | 36/40 | 11.90 | 0 | 0 | 1 | 17.94 / 17.94 |
| lifted-start | 1 | 32/40 | 15.30 | 0 | 0 | 1 | 14.14 / 14.14 |
| lifted-start-rail | 1 | 40/40 | 15.80 | 0 | 0 | 1 | 33.40 / 33.40 |
| moved-workpiece | 1 | 46/48 | 22.00 | 0 | 0 | 1 | 40.71 / 40.71 |
| random-boxes | 1 | 26/29 | 20.80 | 0 | 0 | 1 | 32.91 / 32.91 |
| Total | 6 | 216/237 | 15.82 | 0 | 0 | 6 | 24.85 / 40.71 |

Removing the second elbow makes this set 0.67 s faster, same coverage.
However, on 3003 the only v11 worker to get target 13 uses q4 = -0.2883,
above -atan(0.0825/0.316) - atan(0.0825/0.384), so on the added branch.
Measured joint 4 at the stop from the saved commands and FK. Keep the branch.
Without the second sampling attempt 3017/28 is lost. The plain distance
guess lost one on 3016 in a loaded run (40.71 s) and makespan did not improve.
This change only affects tours, so the lost solve may be a time effect.

versions/direction uses 26,815 bytes, 851 lines. Raw runs in results/ (direction).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 36/40 | 11.20 | 0 | 0 | 1 | 9.95 / 9.95 |
| lifted | 1 | 36/40 | 12.30 | 0 | 0 | 1 | 16.50 / 16.50 |
| lifted-start | 1 | 32/40 | 15.40 | 0 | 0 | 1 | 12.70 / 12.70 |
| lifted-start-rail | 1 | 40/40 | 16.40 | 0 | 0 | 1 | 21.28 / 21.28 |
| moved-workpiece | 1 | 47/48 | 22.10 | 0 | 0 | 1 | 24.18 / 24.18 |
| random-boxes | 1 | 26/29 | 20.10 | 0 | 0 | 1 | 26.62 / 26.62 |
| Total | 6 | 217/237 | 16.25 | 0 | 0 | 6 | 18.54 / 26.62 |

Without reversibility mean duration rises by 0.58 s, with a 1.6 s loss on low.
The one-pass (anytime), straight-motion (plain) and ungrouped broad phase
(groups) tests check the cost of removing the corresponding features.
Relink tries fewer mechanisms for recovering expensive connections. Discard
midpoint search, and retry a long detour on later uses instead.

versions/anytime uses 26,845 bytes, 852 lines. Raw runs in results/ (anytime).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 36/40 | 11.00 | 0 | 0 | 1 | 8.11 / 8.11 |
| lifted | 1 | 36/40 | 15.20 | 0 | 0 | 1 | 10.94 / 10.94 |
| lifted-start | 1 | 32/40 | 19.00 | 0 | 0 | 1 | 11.51 / 11.51 |
| lifted-start-rail | 1 | 40/40 | 19.70 | 0 | 0 | 1 | 12.06 / 12.06 |
| moved-workpiece | 1 | 47/48 | 28.00 | 0 | 0 | 1 | 20.56 / 20.56 |
| random-boxes | 1 | 26/29 | 24.80 | 0 | 0 | 1 | 23.76 / 23.76 |
| Total | 6 | 217/237 | 19.62 | 0 | 0 | 6 | 14.49 / 23.76 |


versions/plain uses 26,820 bytes, 852 lines. Raw runs in results/ (plain).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 36/40 | 10.40 | 0 | 0 | 1 | 18.84 / 18.84 |
| lifted | 1 | 36/40 | 14.00 | 0 | 0 | 1 | 23.95 / 23.95 |
| lifted-start | 1 | 32/40 | 24.80 | 0 | 0 | 1 | 20.78 / 20.78 |
| lifted-start-rail | 1 | 39/40 | 19.70 | 0 | 0 | 1 | 38.77 / 38.77 |
| moved-workpiece | 1 | 47/48 | 34.10 | 0 | 0 | 1 | 39.34 / 39.34 |
| random-boxes | 1 | 21/29 | 17.50 | 0 | 0 | 1 | 34.87 / 34.87 |
| Total | 6 | 211/237 | 20.08 | 0 | 0 | 6 | 29.43 / 39.34 |

One anneal keeps coverage but costs 3.95 s on average. Straight paths with the
same checked tree fallback cost six visits and slow planning. Keep the bends
and repeated anneals.

## Harder clock checks and v13

Check time inside the delay loop, also on retries. Use joint IDs to assign
collision shapes. Keep the next complete candidate ahead of any plan with
a tour removed. Increase to three streams and up to 105 anneals each, with
one worker keeping just three separated poses per arm per goal. Stop C++
at 36 s including compilation and give replay its own reserve. As a stress
test, run one stream with only 1.2 s of actual search on all six.

versions/groups uses 26,264 bytes, 831 lines. Raw runs in results/ (groups).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 36/40 | 10.00 | 0 | 0 | 1 | 37.96 / 37.96 |
| lifted | 1 | 36/40 | 12.10 | 0 | 0 | 1 | 39.45 / 39.45 |
| lifted-start | 1 | 32/40 | 15.00 | 0 | 0 | 1 | 39.47 / 39.47 |
| lifted-start-rail | 1 | 40/40 | 18.50 | 0 | 0 | 1 | 40.93 / 40.93 |
| moved-workpiece | 1 | 47/48 | 34.80 | 0 | 0 | 1 | 40.14 / 40.14 |
| random-boxes | 1 | 24/29 | 14.30 | 0 | 0 | 1 | 35.85 / 35.85 |
| Total | 6 | 215/237 | 17.45 | 0 | 0 | 6 | 38.97 / 40.93 |


versions/relink uses 26,531 bytes, 836 lines. Raw runs in results/ (relink).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 36/40 | 10.00 | 0 | 0 | 1 | 13.73 / 13.73 |
| lifted | 1 | 36/40 | 11.50 | 0 | 0 | 1 | 19.13 / 19.13 |
| lifted-start | 1 | 32/40 | 15.90 | 0 | 0 | 1 | 17.09 / 17.09 |
| lifted-start-rail | 1 | 40/40 | 15.70 | 0 | 0 | 1 | 30.15 / 30.15 |
| moved-workpiece | 1 | 46/48 | 23.00 | 0 | 0 | 1 | 39.31 / 39.31 |
| random-boxes | 1 | 22/29 | 10.10 | 0 | 0 | 1 | 30.52 / 30.52 |
| Total | 6 | 212/237 | 14.37 | 0 | 0 | 6 | 24.99 / 39.31 |

Removing the three groups of bounding boxes raises mean planning to
38.97 s and loses two solves. The relink idea lost five at this load.
Both reach the search cutoff on difficult seeds, both rejected.

Now run v13 directly on 3012-3017, two episodes at a time with three
workers per episode. These experiments run alongside the single-worker
short test. New audit.py checks a shoulder-to-wrist bound on every miss
and runs a longer independent posture search on unresolved ones.

versions/short uses 27,199 bytes, 864 lines. Raw runs in results/ (short).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 28/40 | 9.60 | 0 | 0 | 1 | 10.21 / 10.21 |
| lifted | 1 | 7/40 | 5.10 | 0 | 0 | 1 | 12.10 / 12.10 |
| lifted-start | 1 | 5/40 | 5.20 | 0 | 0 | 1 | 14.09 / 14.09 |
| lifted-start-rail | 1 | 6/40 | 5.90 | 0 | 0 | 1 | 8.00 / 8.00 |
| moved-workpiece | 1 | 19/48 | 13.10 | 0 | 0 | 1 | 7.73 / 7.73 |
| random-boxes | 1 | 10/29 | 10.30 | 0 | 0 | 1 | 10.60 / 10.60 |
| Total | 6 | 75/237 | 8.20 | 0 | 0 | 6 | 10.46 / 14.09 |

The 1.2 s search test still scored at least five visits in every episode,
75 total, all home and clean. Compilation and loading are outside that
artificial limit. The displayed plan time includes them as usual.

versions/v13 uses 27,234 bytes, 864 lines. Raw runs in results/ (v13).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 36/40 | 9.30 | 0 | 0 | 1 | 20.41 / 20.41 |
| lifted | 1 | 36/40 | 10.40 | 0 | 0 | 1 | 28.64 / 28.64 |
| lifted-start | 1 | 32/40 | 14.90 | 0 | 0 | 1 | 24.86 / 24.86 |
| lifted-start-rail | 1 | 40/40 | 13.10 | 0 | 0 | 1 | 38.49 / 38.49 |
| moved-workpiece | 1 | 47/48 | 21.60 | 0 | 0 | 1 | 37.79 / 37.79 |
| random-boxes | 1 | 26/29 | 21.20 | 0 | 0 | 1 | 32.23 / 32.23 |
| Total | 6 | 217/237 | 15.08 | 0 | 0 | 6 | 30.40 / 38.49 |

V13 retains all 217 visits, 0.58 s faster in mean makespan. Try v12 and
v13 on fresh 3114-3119 with up to six busy workers for each batch.

### Miss diagnostics on both tuning blocks

Results in results/ik-audit.jsonl. With 21,000 additional samples and
four refinement basins (audit.py), 21 of the 39 v11 misses are geometrically
too far. Another 14 have only near misses with contact penalties, two lack
even near misses in the retained pool. Two have full-cell checked postures.
On a scratch copy of the model, wedge.py asks for nearby contacts within
a few mm (results/wedge.txt). At 3014/37 the tip is just 0.279 mm off box 24.
One percent of a straight return drives links 5 and 6 into boxes 3 and 21
by 2.79 and 2.74 mm. On 3005/29 link 6 is hemmed in by boxes 21, 32 and
28, within half a mm of all three. These two are approach problems.

versions/v12 uses 26,846 bytes, 852 lines. Raw runs in results/ (v12pair).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 33/40 | 10.30 | 0 | 0 | 1 | 11.46 / 11.46 |
| lifted | 1 | 32/40 | 14.80 | 0 | 0 | 1 | 18.09 / 18.09 |
| lifted-start | 1 | 34/40 | 10.50 | 0 | 0 | 1 | 17.74 / 17.74 |
| lifted-start-rail | 1 | 39/40 | 14.00 | 0 | 0 | 1 | 27.68 / 27.68 |
| moved-workpiece | 1 | 30/31 | 9.30 | 0 | 0 | 1 | 24.23 / 24.23 |
| random-boxes | 1 | 52/58 | 18.50 | 0 | 0 | 1 | 35.39 / 35.39 |
| Total | 6 | 220/249 | 12.90 | 0 | 0 | 6 | 22.43 / 35.39 |


versions/v13 uses 27,234 bytes, 864 lines. Raw runs in results/ (v13pair).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 33/40 | 10.20 | 0 | 0 | 1 | 12.03 / 12.03 |
| lifted | 1 | 32/40 | 14.30 | 0 | 0 | 1 | 14.77 / 14.77 |
| lifted-start | 1 | 34/40 | 10.50 | 0 | 0 | 1 | 16.81 / 16.81 |
| lifted-start-rail | 1 | 39/40 | 13.60 | 0 | 0 | 1 | 24.51 / 24.51 |
| moved-workpiece | 1 | 31/31 | 10.50 | 0 | 0 | 1 | 19.26 / 19.26 |
| random-boxes | 1 | 53/58 | 18.50 | 0 | 0 | 1 | 35.28 / 35.28 |
| Total | 6 | 222/249 | 12.93 | 0 | 0 | 6 | 20.44 / 35.28 |

Promote v13, two extra visits (one each on 3118 and 3119), both contact
counts zero. Averages include the extra targets.

### Fixed-start escape experiments and v14

For the two checked but unconnected postures, branches.py makes ten
attempts per method with 350 extensions each, independently of tour search.
All failed. Mean furthest excursions in radians in maximum joint difference
from the goal, for 3014/37 and 3005/29, were respectively

| Proposal | 3014/37 | 3005/29 |
|---|---:|---:|
| Original | .332 | .053 |
| Include single joints and finer steps | .442 | .133 |
| Extrapolate random pair of nodes | .264 | .064 |
| Extrapolate from goal | .401 | .065 |
| Continue previous successful direction | .455 | .115 |
| Pick extreme node along random vector | .391 | .052 |
| Single joints less frequently | .481 | .120 |

Then farther.py varied parent selection, 1,200 extensions per attempt,
eight attempts from each posture. The last direction is the vector from
the first step of the way back to the current posture. Most recent k means
pick uniformly from the last k additions. Raw data in results/branches.jsonl
and results/farther.jsonl, with arrays of final shortened steps, tree size
excluding root, maximum excursion and elapsed seconds.

| Proposal | 3014/37 connected | 3005/29 connected | Mean max rad, 3014 / 3005 |
|---|---:|---:|---:|
| Most recent 1 + direction | 6 | 0 | 1.487 / .274 |
| Most recent 5 + direction | 4 | 0 | 1.041 / .256 |
| Most recent 24 + direction | 4 | 0 | 1.268 / .133 |
| Original, longer | 0 | 0 | .485 / .109 |
| Recent 6, direction and single joints | 1 | 0 | .968 / .436 |
| Recent 6, single joints | 3 | 0 | 1.014 / .250 |

Always advancing from the most recent node seems promising. After shortcutting,
the six paths are 28-38 steps. It also removes tree storage. V14 replaces
tree growth with this walk, up to 900 trials. First compare on 3012-3017.
Separately try simpler bends (blend) on v12, using a weighted mixture of
a direct ramp and one that goes out and back symmetrically.

versions/v14 uses 27,193 bytes, 866 lines. Raw runs in results/ (v14).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 36/40 | 9.30 | 0 | 0 | 1 | 9.46 / 9.46 |
| lifted | 1 | 36/40 | 11.50 | 0 | 0 | 1 | 15.66 / 15.66 |
| lifted-start | 1 | 33/40 | 17.00 | 0 | 0 | 1 | 18.48 / 18.48 |
| lifted-start-rail | 1 | 40/40 | 15.40 | 0 | 0 | 1 | 31.71 / 31.71 |
| moved-workpiece | 1 | 47/48 | 23.40 | 0 | 0 | 1 | 26.85 / 26.85 |
| random-boxes | 1 | 26/29 | 16.10 | 0 | 0 | 1 | 23.87 / 23.87 |
| Total | 6 | 218/237 | 15.45 | 0 | 0 | 6 | 21.00 / 31.71 |

The full walk solves 3014/37, improves 3017 by 5.1 s, but costs 0.37 s
on average while reaching one more target. depth.py tried 5,000 extensions
from both difficult poses with v14 walk proposals, finer movements, and
stronger extrapolation, respectively. All three reached 3014/37 on 5/5
tries, none reached 3005/29. Mean excursions on 3005/29 were .543, .571,
.493 rad. See results/depth.jsonl. More samples alone have diminishing returns.

Check v14 and v13 on fresh 3126-3131.

versions/blend uses 26,679 bytes, 847 lines. Raw runs in results/ (blend).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 36/40 | 9.50 | 0 | 0 | 1 | 8.17 / 8.17 |
| lifted | 1 | 36/40 | 11.70 | 0 | 0 | 1 | 13.71 / 13.71 |
| lifted-start | 1 | 32/40 | 16.50 | 0 | 0 | 1 | 12.05 / 12.05 |
| lifted-start-rail | 1 | 40/40 | 15.00 | 0 | 0 | 1 | 21.59 / 21.59 |
| moved-workpiece | 1 | 47/48 | 20.30 | 0 | 0 | 1 | 21.54 / 21.54 |
| random-boxes | 1 | 26/29 | 21.00 | 0 | 0 | 1 | 22.11 / 22.11 |
| Total | 6 | 217/237 | 15.67 | 0 | 0 | 6 | 16.53 / 22.11 |

The symmetric blend on v12 is 167 bytes shorter, the same 217 visits
and exactly the same average makespan across these six. A candidate cut.
Note on this comparison. A shell variable in the paired command included
the suffix in the variable name. Arena appended both policies to results/.jsonl.
Split by the original policy field to get v14walk and v13walk and check the
seed counts. Copies of the first set of command tapes were saved separately
before the second set overwrote them.

versions/v13 uses 27,234 bytes, 864 lines. Raw runs in results/ (v13walk).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 38/40 | 9.80 | 0 | 0 | 1 | 12.48 / 12.48 |
| lifted | 1 | 32/40 | 12.70 | 0 | 0 | 1 | 15.27 / 15.27 |
| lifted-start | 1 | 34/40 | 10.70 | 0 | 0 | 1 | 16.78 / 16.78 |
| lifted-start-rail | 1 | 40/40 | 19.70 | 0 | 0 | 1 | 38.27 / 38.27 |
| moved-workpiece | 1 | 32/35 | 12.20 | 0 | 0 | 1 | 30.97 / 30.97 |
| random-boxes | 1 | 50/53 | 27.50 | 0 | 0 | 1 | 33.77 / 33.77 |
| Total | 6 | 226/248 | 15.43 | 0 | 0 | 6 | 24.59 / 38.27 |


versions/v14 uses 27,193 bytes, 866 lines. Raw runs in results/ (v14walk).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 38/40 | 9.80 | 0 | 0 | 1 | 13.22 / 13.22 |
| lifted | 1 | 32/40 | 12.80 | 0 | 0 | 1 | 15.51 / 15.51 |
| lifted-start | 1 | 34/40 | 13.70 | 0 | 0 | 1 | 14.31 / 14.31 |
| lifted-start-rail | 1 | 40/40 | 19.70 | 0 | 0 | 1 | 38.07 / 38.07 |
| moved-workpiece | 1 | 33/35 | 17.90 | 0 | 0 | 1 | 23.89 / 23.89 |
| random-boxes | 1 | 51/53 | 25.20 | 0 | 0 | 1 | 37.77 / 37.77 |
| Total | 6 | 228/248 | 16.52 | 0 | 0 | 6 | 23.80 / 38.07 |

Verified 12 raw rows in results/pair3126.jsonl, split by policy path.
Promote v14. One more on 3130 and one more on 3131, with no contacts.
The extra visits cost time, especially on 3130.

## V15. Smaller joint profiles and reuse of the walk

Use the symmetric blend. Replace the separate waypoint routine between
targets with up to 24 walk proposals and the usual checked fallback.
Simplify indexing of the offending arms, share the movement index lists.
Total savings 798 bytes versus v14. Compare on 3012-3017.

versions/v15 uses 26,395 bytes, 842 lines. Raw runs in results/ (v15).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 36/40 | 9.60 | 0 | 0 | 1 | 10.74 / 10.74 |
| lifted | 1 | 36/40 | 11.10 | 0 | 0 | 1 | 18.43 / 18.43 |
| lifted-start | 1 | 33/40 | 17.30 | 0 | 0 | 1 | 20.54 / 20.54 |
| lifted-start-rail | 1 | 40/40 | 13.60 | 0 | 0 | 1 | 31.16 / 31.16 |
| moved-workpiece | 1 | 47/48 | 24.00 | 0 | 0 | 1 | 37.01 / 37.01 |
| random-boxes | 1 | 26/29 | 22.50 | 0 | 0 | 1 | 32.69 / 32.69 |
| Total | 6 | 218/237 | 16.35 | 0 | 0 | 6 | 25.09 / 37.01 |

Same coverage but a regression of 6.4 s on 3017. For v14,
results/stops-v14.txt shows that 3014/37 accounts for 23 extra motion steps
across its two incident edges. On 3017, arms 1 and 4 tie for last with no
start delay. Arm 0 takes the difficult 28, leaving work better distributed.
Keep the separate waypoint routine. Try the blend and the small cleanups alone
(v16). Check the final cost of restricting each arm to one pose (onepose).

versions/v16 uses 26,865 bytes, 859 lines. Raw runs in results/ (v16).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 36/40 | 9.30 | 0 | 0 | 1 | 17.62 / 17.62 |
| lifted | 1 | 36/40 | 11.20 | 0 | 0 | 1 | 30.04 / 30.04 |
| lifted-start | 1 | 33/40 | 18.30 | 0 | 0 | 1 | 22.47 / 22.47 |
| lifted-start-rail | 1 | 40/40 | 13.30 | 0 | 0 | 1 | 26.43 / 26.43 |
| moved-workpiece | 1 | 47/48 | 24.00 | 0 | 0 | 1 | 30.31 / 30.31 |
| random-boxes | 1 | 26/29 | 23.20 | 0 | 0 | 1 | 29.68 / 29.68 |
| Total | 6 | 218/237 | 16.55 | 0 | 0 | 6 | 26.09 / 30.31 |

Blend still loses time in combination with the new escape procedure.
On 3017 the 7.1 s cost dominates. Keep the original bend. Extra generality
fixture construction in extras.py initially failed because MuJoCo resolves
relative asset paths in the current directory. Used arena's sim working
directory for the recompile, after which both fixtures were clean at home.

versions/onepose uses 27,184 bytes, 866 lines. Raw runs in results/ (onepose).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 36/40 | 11.10 | 0 | 0 | 1 | 11.14 / 11.14 |
| lifted | 1 | 36/40 | 11.40 | 0 | 0 | 1 | 11.54 / 11.54 |
| lifted-start | 1 | 33/40 | 19.00 | 0 | 0 | 1 | 11.17 / 11.17 |
| lifted-start-rail | 1 | 40/40 | 22.50 | 0 | 0 | 1 | 25.36 / 25.36 |
| moved-workpiece | 1 | 47/48 | 25.20 | 0 | 0 | 1 | 19.33 / 19.33 |
| random-boxes | 1 | 26/29 | 18.70 | 0 | 0 | 1 | 19.10 / 19.10 |
| Total | 6 | 218/237 | 17.98 | 0 | 0 | 6 | 16.27 / 25.36 |

The single-pose restriction cost 7.1 s on 3015. In the next two ablations
keep every collision and replay check, but schedule the initial allocation
without annealing (greedy) or allow directions but no start delays (nodelay).
Both start from v14. Code sizes include unused helpers where an experiment
only switched off a feature.
The initial no-anneal experiment failed before any JSONL output.
Arena could not find commands.npy. I removed the cost table initialization
along with annealing but missed the write in edge(). Removed the dead write
in this experimental variant and reran. The installed policy retains both.

versions/nodelay uses 27,180 bytes, 866 lines. Raw runs in results/ (nodelay).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 1/40 | 2.30 | 0 | 0 | 1 | 12.98 / 12.98 |
| lifted | 1 | 36/40 | 13.90 | 0 | 0 | 1 | 24.18 / 24.18 |
| lifted-start | 1 | 32/40 | 16.60 | 0 | 0 | 1 | 14.70 / 14.70 |
| lifted-start-rail | 1 | 1/40 | 2.70 | 0 | 0 | 1 | 29.23 / 29.23 |
| moved-workpiece | 1 | 1/48 | 3.70 | 0 | 0 | 1 | 32.49 / 32.49 |
| random-boxes | 1 | 26/29 | 15.80 | 0 | 0 | 1 | 31.95 / 31.95 |
| Total | 6 | 97/237 | 9.17 | 0 | 0 | 6 | 24.25 / 32.49 |

Without start delays three seeds fell back to one safe round trip. Keep them.

versions/greedy uses 25,432 bytes, 795 lines. Raw runs in results/ (greedy).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 36/40 | 23.70 | 0 | 0 | 1 | 7.95 / 7.95 |
| lifted | 1 | 36/40 | 27.50 | 0 | 0 | 1 | 10.13 / 10.13 |
| lifted-start | 1 | 33/40 | 27.70 | 0 | 0 | 1 | 15.80 / 15.80 |
| lifted-start-rail | 1 | 40/40 | 29.10 | 0 | 0 | 1 | 20.26 / 20.26 |
| moved-workpiece | 1 | 44/48 | 48.60 | 0 | 0 | 1 | 31.52 / 31.52 |
| random-boxes | 1 | 25/29 | 30.70 | 0 | 0 | 1 | 32.14 / 32.14 |
| Total | 6 | 214/237 | 31.22 | 0 | 0 | 6 | 19.63 / 32.14 |

Greedy loses four visits and adds about 16 s. This and the three preceding
simplifications are not worth pursuing.

## V17. Consolidate and check the release

Keep the v14 search. Classify shapes by welded body and joint in a single
pass so even non-welded static obstacles outside the arms enter the fixed
set. Use one list of Panda mesh group boundaries. Write commands in the
actual return precision and share movement index lists when repairing.
Check time in shortcutting. These are small code cuts, no intended change
in the tours. Paired promotion check on fresh 3144-3149. Run one job per
policy simultaneously for the same load.

versions/v14 uses 27,193 bytes, 866 lines. Raw runs in results/ (v14check17).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 37/40 | 11.10 | 0 | 0 | 1 | 13.20 / 13.20 |
| lifted | 1 | 31/40 | 14.60 | 0 | 0 | 1 | 13.67 / 13.67 |
| lifted-start | 1 | 33/40 | 10.60 | 0 | 0 | 1 | 13.61 / 13.61 |
| lifted-start-rail | 1 | 40/40 | 13.70 | 0 | 0 | 1 | 35.10 / 35.10 |
| moved-workpiece | 1 | 24/26 | 11.10 | 0 | 0 | 1 | 11.84 / 11.84 |
| random-boxes | 1 | 34/40 | 14.70 | 0 | 0 | 1 | 32.28 / 32.28 |
| Total | 6 | 199/226 | 12.63 | 0 | 0 | 6 | 19.95 / 35.10 |


versions/v17 uses 27,126 bytes, 863 lines. Raw runs in results/ (v17check17).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 1 | 37/40 | 11.10 | 0 | 0 | 1 | 13.83 / 13.83 |
| lifted | 1 | 31/40 | 14.60 | 0 | 0 | 1 | 13.95 / 13.95 |
| lifted-start | 1 | 33/40 | 10.60 | 0 | 0 | 1 | 14.53 / 14.53 |
| lifted-start-rail | 1 | 40/40 | 13.70 | 0 | 0 | 1 | 37.48 / 37.48 |
| moved-workpiece | 1 | 24/26 | 11.10 | 0 | 0 | 1 | 12.09 / 12.09 |
| random-boxes | 1 | 34/40 | 16.40 | 0 | 0 | 1 | 27.79 / 27.79 |
| Total | 6 | 199/226 | 12.92 | 0 | 0 | 6 | 19.94 / 37.48 |

The first five command arrays match exactly. Same coverage on the sixth
but v17 takes 16.4 s there versus 14.7 s on v14. The 67-byte saving loses
on the earlier criterion. Keep v14 in freeze. Stop tuning after the unsuccessful
replacements and restrictions. The following tests do not feed back into the
choice of schedule, parameters, scoring, version or seeds.

## Independent evaluation

Seeds 4080-4139 are new, ten per kind. Run the actual freeze/policy.py
through arena.py --out results/final.jsonl in five blocks of twelve, two
episodes and up to six busy searches. Start each block with bash validate.sh
and its first seed. Check saved arrays with check_tapes.py. Postmortem only
on misses with audit.py and diagnose.py. No changes to the planner after
seeing these seeds.

The first three 12-episode blocks solved 460/500, 433/459 and 477/520,
respectively. At 36 episodes, 1,370/1,479 overall, maximum planning 39.92 s,
peak speed 2.174892, peak change per second 7.998971, maximum home error
1.91e-6 rad. All arrays have motion. Zero contacts. Continue the fixed set.
The independent pose examination of the first 24 rows classifies 43 of 66
misses as too far, 15 with positive residual contact penalties and 8
unresolved. For timing, leg_stats.py splits commands at the five-step holds
and compares every leg to a discrete rest-to-rest lower bound for the
particular chosen endpoints. The delay is the number of initial zero
commands. Ties for last are broken by arm index.

freeze uses 27,193 bytes, 866 lines. Raw runs in results/ (final).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 10 | 373/400 | 9.90 | 0 | 0 | 10 | 15.17 / 20.37 |
| lifted | 10 | 353/400 | 12.35 | 0 | 0 | 10 | 19.51 / 33.43 |
| lifted-start | 10 | 339/400 | 12.31 | 0 | 0 | 10 | 19.03 / 27.68 |
| lifted-start-rail | 10 | 393/400 | 13.44 | 0 | 0 | 10 | 30.41 / 37.46 |
| moved-workpiece | 10 | 416/423 | 18.32 | 0 | 0 | 10 | 31.75 / 39.92 |
| random-boxes | 10 | 314/355 | 17.18 | 0 | 0 | 10 | 29.08 / 38.45 |
| Total | 60 | 2188/2378 | 13.92 | 0 | 0 | 60 | 24.16 / 39.92 |

The last two blocks scored 399/438 and 419/461, giving 2,188/2,378 (92.01%).
All 60 returned home with nonzero commands and neither step-end nor sampled
interior collisions. There were no planner errors or stderr messages.
The independent command checks in results/tape-check.jsonl agree with the
three-block peak values. The final mean wall time was 24.16 s, worst 39.92 s
including process startup. Fourteen episodes scored every target.

### Postmortem of the 60 frozen tapes

For each block, audit.py checked all misses after scoring. Of 190 misses,
101 are beyond the shoulder-to-wrist bound even after allowing every last
joint angle, the whole orientation cone and position tolerance, and rounding
the distance down for the sample spacing. The smallest positive bound gap
was 0.068 mm. Among the other 89, the separate search retained candidates
with contact penalties for 55, no verified posture or near miss for 32 and
a legal posture for two. None of those 89 are classified as impossible.
See results/misses.jsonl, one row per seed. The README lists every target ID.

leg_stats.py found the same number of dwell stops as arena visits on every
tape. The mean last arm waited 1.767 s, held for 2.808 s and spent 7.367 s
in minimum necessary motion plus 1.915 s above that bound. The scored
end was on average 0.060 s later than the last nonzero command. The largest
mean wait was on moved-workpiece (5.36 s), largest extra movement time on
random-boxes (3.92 s). See results/final-legs.jsonl and results/last-arms.txt.

case_studies.py used four rebuilt cells to check the two posture witnesses and
the worst delay and motion overhead. This is diagnostic only, with no planner
run or changes. See results/case-studies.jsonl. For straight interpolation
with other arms home, test 1,000 intervals from one joint vector to the other.

| Seed / target | Arm | Position mm | Angle degrees | First contact toward home |
|---|---:|---:|---:|---|
| 4109 / 6 | 0 | 24.98 | 14.9977 | 0.5%, link 5 against box 21 |
| 4119 / 27 | 6 | 24.98 | 14.0743 | 0.2%, link 5 against box 13 |

Both postures sit at the edge of the allowed position ball. A free posture
is insufficient. The straight path into each one would hit something. On
4091, two legs of arm 0's actual tour cost 100 of its 105 excess steps.
The first moves from 5 to 20 in 69 steps versus a minimum of 9. The second
moves from 20 to 29 in 52 versus 12. A direct interpolation collides with
boxes 27 and 12 respectively. On 4120 the last arm waited 135 steps before
a 40-step tour. To test starting sooner, I advanced only that arm to step
zero in a separate copy of the commands and used arena.referee.

| 4120 replay | Solved | Span s | Collisions | fine_steps | Home | Deepest mm |
|---|---:|---:|---:|---:|---:|---:|
| Frozen commands | 41/41 | 18.2 | 0 | 0 | 1 | 0 |
| Remove arm 3 wait | 40/41 | 13.5 | 14 | 1 | 0 | 30.02 |

Dropping the whole delay is unsafe. This does not prove the shortest safe
delay. The second row is a failed counterfactual, excluded from scoring.

### Other tests of freeze

bash fixtures.sh uses small.py and extras.py with arena.call_planner and
arena.referee on four arms, and arena.py --out on 3089. These checks
are separate from the 60 episodes above. On 3060 and 3065 use the normal
horizon, on 3066 shorten it to 62 steps. Check the home deadline in all three.

freeze uses 27,193 bytes, 866 lines. Raw runs in results/ (small-final).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 2 | 43/80 | 9.45 | 0 | 0 | 2 | 17.66 / 18.89 |
| random-boxes | 1 | 21/37 | 10.90 | 0 | 0 | 1 | 32.87 / 32.87 |
| Total | 3 | 64/117 | 9.93 | 0 | 0 | 3 | 22.73 / 32.87 |

3066 fits 15 visits and a return in exactly 6.2 s. All three tapes have
nonzero commands. Next test new static sphere, box, capsule and cylinder
geometries, moved bases, random starts and 177 steps on 3216. On 3222 use
one remote target at (5,5,5) m and a 30-step horizon. Both start as low.

freeze uses 27,193 bytes, 866 lines. Raw runs in results/ (extra-final).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| low | 2 | 27/41 | 5.45 | 0 | 0 | 2 | 17.86 / 20.24 |
| Total | 2 | 27/41 | 5.45 | 0 | 0 | 2 | 17.86 / 20.24 |

3216 solves 27/40 in 10.4 s. The unreachable target on 3222 triggers a
checked two-command excursion at 0.002 rad/s. Test the known parking
problem 3089 once more with the selected policy and eight arms.

freeze uses 27,193 bytes, 866 lines. Raw runs in results/ (park-final).

| Kind | n | Solved | Span s | Collisions | fine_steps | Home | Plan mean / max s |
|---|---:|---:|---:|---:|---:|---:|---:|
| random-boxes | 1 | 25/25 | 21.00 | 0 | 0 | 1 | 23.74 / 23.74 |
| Total | 1 | 25/25 | 21.00 | 0 | 0 | 1 | 23.74 / 23.74 |

All six extra fixtures were clean. The 3089 call kept all 25 targets.
V14 remains frozen. The checks cover all arena samples, without guaranteeing
separation between samples. The actual hidden cells have not been run.

## Release checks

Regenerated 59 version and fixture tables from the raw records using table.py.
They agree with the log, including all 37 version directories. Generated
freeze/README.md with report.py and verified the 190 individual miss IDs
and classifications for all 46 episodes with misses. Checked all 60 saved
arrays against the full (max_steps, arms, 7) shape. The frozen Python and
C++ sources match versions/v14 byte for byte. Their longest lines are 99 and
88 characters. Runtime total is 27,193 bytes in 866 lines. The README adds
18,272 bytes in 337 lines for documentation.

Retained the saved tapes, raw measurements and scripts. Removed the temporary
compiled diagnostic libraries and the twelve development MJB caches. They
can be rebuilt with python bench.py capture --seeds 3000-3005,3012-3017.
Neither the report nor the planner depends on these caches.

SHA-256 of the delivered files

```text
984710e9db12d451cd6f09f6d3a04d40097bd826c5bb387efe5bffe7aa188e68  freeze/policy.py
682ccb2a05de99db4c4288694c5bc2e5f3104f9e97bbd005e0dd0be4f7a1454f  freeze/search.cpp
e33e5587689e947e896d1afeaa2032d4e08c5c981d4bf41e719a73d23c18536c  freeze/README.md
```
