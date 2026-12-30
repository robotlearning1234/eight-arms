# Development notebook
All episodes here are development episodes. Raw referee runs are in raw/<version>.jsonl with policy snapshots in versions/. Additional diagnostics use arena.make_env and the same model/poses cached locally for quick repeated checks. No simulator or arena edits.

## Inspection
Seed 1 has 56 hinges, 571 geoms and 0 contacts at home. Kinematics alone took 15 ms/1000, full position checking 182 ms/1000 in the first probe. The wrist has a rigid bent tool. Inverting the final joint leaves a wrist centre in a plane, then a cosine law gives joint 4 and two possible forearm directions. Try 31 samples, both shoulder signs, straight home round trips and greedy simultaneous starts. Dwell needs actual braking, so use trapezoidal profiles with <=0.8 rad/s at each end.

## base and start
Caught a wrong q6 projection in base and cancelled that arena batch before results (parallel env construction also caused heavy swapping). With q6 fixed, seed 1 yielded 754 angle solutions covering 33 targets before collision checks. Sampled FK residuals rounded to zero. Quick replay (no collision rollback) solved 12 but had 12 contact frames and .037 rad drift. Target 22 was hit early en route, then commands were suppressed. Rejected trips with any unintended solve. Same seed now 12, no contacts, 3e-7 home error. Arm 1 runs 165 steps on five solo trips while three arms are idle. Freeze start and test serially.
Arena start seeds 0,1 confirmed quick replay exactly, 20 and 12, 16.7 and 16.5 s, zero collisions and home both. MJB is 339 MiB, environment creation uses several GiB per worker. Serial arena, and for faster paired diagnostics reuse MJB with fresh target sets sampled by simulator _sample_and_add_target at the same geometry (seed stride 12). Hash order affects triangle order, so fix PYTHONHASHSEED=10 going forward. Use quick.py for diagnostics only, check final batches with arena.py --out.

## tilt and guard
Sample the tolerated translation ball and axial rotations up to .261 rad as well as the exact target. Move search into C++ with MJ transforms and broad phase, prioritize rare poses, allow waiting. First shared library failed (segfault, fixed with hidden visibility). mj_geomDistance with short cutoff gave false negatives, e.g. 197/564 on 3 returned +.00486 with -.0198 contact, leading to 157 contact frames. Discard. Using MuJoCo's mesh pair collision function instead (guard), paired quick 2-5 low 23.5 -> 34, lifted 12 -> 27, no contacts, max drift 4e-7. Times 15.3 -> 17.55 and 13.8 -> 15.25 s due to more round trips. Seed 3 targets 15/23/25 had no IK. Numerical lower estimates ignoring limits by optimizing wrist distance exceeded max reach by 15/6/12 mm. 4/8/18/32 had IK but no free endpoint. 7 more including 22 and 35 had free endpoints but no safe line. Seed 2 target 6 had just ~2 mm theoretical slack. Test dense sampling and curved moves.
Arena guard 2,3 confirmed 34/26 and 16.3/15.5 s clean. Promoted. Quick sample generator check returned .6 m difference on even seeds initially (added lift to x/y too), repaired before use. Corrected generator matches seed 4 within 3e-8 and 3/5 exactly.

## curve / arc
Try nonuniform speed profiles (blend stretched trapezoid with earliest or latest feasible velocities), more IK for sparse goals, replay float32 including clamp/dwell/parking. Curve rejected all 4 lifted in 2-5,14-17 in replay. Found 0.12485 rad lower limit overrun seed 3. Bound blend using the smaller clearance of both endpoints, refine bisection. Arc on 2-5,14-17,26-29 solved means 35.33/32.17, 18.23/17.8 s, all clean. Fresh 26-29 vs guard 36/26 -> 36/32; freeze arc. Seed 15 still fails connections to 39 and 24. Need better diversity. Arm 0 on seed 27 runs 209 steps vs arm 7's 52.

## aim
Rotate the tool offset toward the shoulder-to-goal displacement and shift toward the shoulder, plus random poses. Increase diversity and retries. Got seed 2 #6 and remaining 5 missing connections on 2-5/14-17. Fresh 38-41 means 35/31 -> 35.5/32, clean. Freeze. Still 24.2s on seed 41 where arm 4 is busy, arm 7 finishes by 3.3s. Test routing explicitly.
## tours
Cache calibrated edge times, anneal assignments, IK choice and order, then try reversing and time-shifting entire routes. Quick 2-5,38-41,50-53 clean. Fresh 50-53 coverage unchanged at 37.5/34, makespans 18.65/18.95 -> 12.50/13.00. Promote. Last arm on 50 (index 5) still runs to step 154, 44 beyond next latest.
Arena tours 50-51 matches, 5.98/8.69 s planning while other diagnostics running. #50 first solve by the last arm only at 6.2s. #4 index 6 doesn't hit until step 76. Whole-tour offsets sometimes costly. #5 gaps of 35 steps on index 4 from via-home fallback.
## polish
Collect a small population with low summed contact penetration, perturb goal orientation, translation and wrist within tolerance, solve again. Shorten broad sampling to 6500. Paired fresh 63,65,75,77 lifted mean 32.75 -> 34.25 (low 62/64 unchanged). But lost connections on 41 (#6), 51 (#19), 65 (#33), 77 (#3,#6). Try random intermediate stops for the next iteration. Freeze polish.

## bridge / rescue
Bridge tried random intermediate configurations on second connection pass and 20k initial samples. Fresh 87,89,99,101 34.5 vs tours 34.25. But accidentally turned off penetration scoring before the final local search. Rescue retained it and used 9500 broad samples, 2600 mutations. Compared to polish on 87-101 (four above) + fresh 111,113,123,125 got +3 targets (274 vs 271), no drift or contact issues. No connection failures on rescue 14 episodes. Freeze rescue.

## midway
Link group bounds for faster clash checks, 35 annealing rounds, 48 order variations and opportunistic intermediate stops on disconnected edges. Seed 50 arm 5 first solve now step 12 and finish 102. Fresh 74/76/86/88 and 135/137/147/149 compared to rescue, same coverage, 10.98/13.18 -> 10.68/11.88 clean, freeze midway. Seed 41 still 20.9 s, eight targets each on arms 4 and 5, only one on arm 7. Several lifted misses show low but nonzero penetration (1.21 mm on 135 #0). Try joint-space local feasibility.

## project, branch, parking
Project tried a local linearization using tip and penetration Jacobians with cyclic half-space projection. Zero change in 13 lifted replays including fresh 159/161/171/173/183/185. Discard. Branch added the other acos solution near full extension. Same totals as midway (13 lifted 33.615, six fresh low 98/100/110/112/122/124 35.33), timings 11.79 -> 11.77 and 10.48 -> 10.68. Mixed wins/losses, discard. On 171 #3 free but no path. Scan relaxed wrist reach across low cached samples 206-998 (geometry 2/4) for all-solved takeover checks. Midway 242 misses #4, four others 266/554/652/686 solve 40 with 0 home error and 0 contacts. Automatic braking can add several steps.

## swaps and compression plan
Try simultaneous target swaps with arm-specific IK replacement and cooler annealing. Fresh 134/136/146/148/158/160 and 195/197/207/209/219/221 unchanged coverage, 10.67/12.47 -> 10.73/12.28. Replicate on 170/172/182/184/231/233/243/245, 12.15/12.10 -> 12.23/12.35. No reproducible gain. Discard after three ideas without consistent improvement. Shorten midway by factoring the rotations and path joins, removing diagnostics and unused state, caching trapezoid weights. Keep replay. Earlier deadlines on slow machines.

## short
18,904 bytes / 591 lines -> 17,532 / 581. Quick comparison across 14 seeds incl. 266/652 takeover cases, identical solve counts and makespans on all, zero contacts, max home error 1.9e-6. Freeze short. Holdout fixed before running: 3000 through 3039 inclusive, PYTHONHASHSEED=10, arena.py --out raw/held.jsonl, batches under ten minutes. No tuning on these.

## Held-out evaluation
First batch 3000,3002,...,3010: 220/240 low, 10.95 s mean, 10.79 s max planning. 6/6 clean home. Running two arena workers per batch, one planner per worker when applicable. Environment construction takes most of the wall time. Moved diagnostic scripts into dev/ and removed generated model caches. dev/summary.py reads the raw rows, dev/report.py checks the code snapshot and builds the report.
Lifted 3001 through 3015 odd: 275/320, 12.36 s, max plan 8.54, 8/8 clean home.
Low batch 3012..3030 evens stopped with BrokenProcessPool during system memory pressure after recording 3012,14,16,18 (142/160, all home, clean). No result returned for later seeds. Resumed with one worker starting at 3020. Keep every completed row.
Serial repeat 3020..3030 evens completed 214/240, 11.38 s, 10.62 s max planning; all home without contact.
