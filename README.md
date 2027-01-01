# eight-arms

Eight robot arms, one workpiece, 40 targets. A planner made of ordinary code decides which arm goes where, in what
order and along which path. It aims for an early finish and rejects every plan in which it finds a contact.

No neural network. No training. No GPU. AI agents wrote the code by running it, watching it fail and changing it.

<!-- table -->
| | lines | targets | mean finish | faster than cuArms | validation cells: targets | mean finish |
|---|---:|---:|---:|---:|---:|---:|
| **planner** | 1255 | 400/400 | 8.29 s | 10 of 10 | 435/484 | 9.72 s |
| **planner_short** | 243 | 400/400 | 13.27 s | 7 of 10 | 426/484 | 18.09 s |
| cuArms (NVIDIA, GPU) | library | 400/400 | 13.89 s | | not run | |

Contacts found in our 50 saved plans: 0.

Finish times are robot motion only, without the planning before it. For our planners they are means of 8 runs per episode, 200 runs of each planner; runs with a contact, an error or an arm not home: 0. Longest planning time: 42 s.
<!-- /table -->

Everything here is simulation. Nothing has been run on real arms.

## Reproduce it

Linux, `uv` and `g++`. No GPU.

```bash
make setup      # Python 3.10 environment in .venv
make verify     # replay every saved plan: targets, contacts, home and finish time must come out the same
make baseline   # replay the ten cuArms plans: targets, contacts, home and finish time must come out the same
make plan       # plan the ten benchmark episodes from scratch
make view       # watch a plan in the complete MuJoCo environment (make video writes a file instead)
```

The saved plans are the first of several passes, each run on 8 cloud cores. `results/planner_repeats.jsonl` and
`results/planner_short_repeats.jsonl` have the numbers of every pass, the commands are saved for the first one.

`make verify` does not depend on how fast your computer is: the saved commands are replayed step by step.
`make plan` does. The planner works against the clock (about 38 s, eight or more cores recommended), so a slower or busy
machine gives somewhat longer plans.

Every step, what it needs and what to expect: [REPRODUCE.md](REPRODUCE.md). One of your own: `.venv/bin/python bench/run.py plan cells --planner planner --name mine --episodes 100-105`

## What is compared, and what is not

- **The problem** is the 8-arm, 40-target benchmark of [cuArms](https://github.com/NVlabs/cuarms) (commit `6589fad0`),
  built on the cell of [RoboBallet](https://doi.org/10.1126/scirobotics.ads1204) (Science Robotics, 2025). A target
  counts when a tool tip is within 25 mm and 15 degrees and stays for 0.5 s. Contact and the way home are checked for
  both sides too. Our holds start at the simulator's 0.1 s steps, cuArms' are tracked every millisecond. Our planners use the tolerance fully to save time: the median stop is 24.9 mm and 15.0 degrees off (short planner 24.8 and 14.9),
  in cuArms' plans 3.4 mm and 0.03 degrees.
- **cuArms was run by us**, seed 0, 16 schedules per episode, on an RTX PRO 6000. It minimises a mix of costs, not time
  alone. These ten plans took it 123 s of planning on average, 111 to 160 s. The paper gives 0.87 s for its first plan, a much slower
  one, after 1.74 s of preparation that can be reused (medians, [Table II](https://arxiv.org/abs/2610.36250)). Our planner wants every target
  first, then an early finish, and takes about 38 s.
- **Speed limits differ in cuArms' favour.** The referee holds our joints to 2.175 rad/s and 8 rad/s². cuArms' plans reach
  2.61 rad/s in the last three joints and are replayed as they are.
- **Contact** is checked with the meshes every millisecond, for both sides. The original simulator looks only at the
  end of each step and misses contacts in between. This is dense sampling, not a proof.
- cuArms plans with its own robot model made of spheres, and its own check accepts all ten plans. With our meshes,
  eight of them touch something; the deepest contact found is 13.05 mm. That may come from the different models.
- **RoboBallet**: we found no released weights and no finish time for 8 arms and 40 targets, and did not run it, so it is not in the table.

`cells` are twelve generated problems the agents never saw while writing the code: the benchmark workpiece, moved and
tilted workpieces, 30 random boxes, random start postures and shifted bases. Not every target there can be reached.
We used these twelve to choose between versions, so treat them as a validation set.
The long planner reached 435 targets in every pass, the short one 424 to 426.

## How it works

1. Find several postures per target and arm, using the allowed tolerance. Keep looking for arms that can do a target too.
2. Connect them with motions that aim for 2 mm distance to everything, less where arms start closer. This is an aim of the search, not a
   guarantee: in a 1 ms replay of the saved plans the smallest measured gap is 1.832 mm for the long planner and 0.645 mm for the short one. Where the straight way is blocked, take any safe way and cut time out of it:
   join two of its points directly, at the speeds the arm has there.
3. Anneal who visits what, in which order. For a given order, a shortest path picks the best of the postures found.
4. Fit the arms into one timetable. An arm can wait at any stop or run its tour backwards.
5. Improve the finished timetable: change one or two arms, fit them between the others again, keep it if the end comes earlier.
6. Slide stops inside their tolerance towards the stops before and after them.
7. Replay the whole plan with the simulator's own rounding and look for contact every millisecond before returning it.

Six searches run side by side as threads and share the postures, links and plans they find. They run in a child process
that hands over every better plan at once, so after a crash or a timeout there is still a plan if one of those passes the last replay in time;
if none does, the planner reports an error. The C++ part is written
for this arm: it assumes the Panda's 14 collision shapes, these speed limits and this tolerance. The planner also knows that the
simulator drives every arm home by itself from 0.25 rad away once all targets are done, and plans its landing for that.

## Who wrote it

A project by [@CongWangAI](https://x.com/CongWangAI).

GPT-6.3 Astra wrote the first planner from a task description and the simulator, then repaired it under a stricter task. In another
session it wrote the short one, starting from three earlier programs ([tasks, prompts, start programs, logs](reproduce/authoring)). Claude then rewrote most of the long one's
search, steps 2 to 6 above, and removed parts that made no difference when switched off. In the short one Claude changed the time
limit, the number of searches, how it reacts when a search dies, the distance it keeps and its last check for contact.
The way of working is Heuristic Learning by Jiayi Weng, [Beating Neural Nets with Code](https://trinkle23897.github.io/beating-neural-nets/).

## What is where

| path | what |
|---|---|
| `planner/` | the fastest planner, Python and C++ |
| `planner_short/` | the short one, one Python file |
| `bench/run.py`, `bench/arena.py` | plan, replay, referee |
| `env/` | the complete RoboBallet MuJoCo environment with all meshes and test sets (code Apache-2.0, meshes and data CC BY 4.0) |
| `bench/sim/` | a light copy without display meshes, for speed; a test checks that contacts are the same |
| `bench/view.py` | watch, film or export a cell |
| `bench/cuarms/` | targets and cell as cuArms ships them, and the ten plans we got from it ([licences](bench/cuarms/README.md)) |
| `results/` | one row and the commands for every episode |
| `reproduce/` | run cuArms yourself, or let an agent write a planner from the same task |

## Licence

Our code, results and texts: Apache-2.0 (`LICENSE`). Not covered by it: `env/` and `bench/sim/` are the RoboBallet release
(code Apache-2.0, other material CC BY 4.0, see `env/roboballet/LICENSE` and its README). `bench/cuarms/` has the RoboBallet targets and
workpiece boxes that cuArms redistributes (Google LLC, CC BY 4.0) and material from cuArms itself (NVIDIA License: research and
evaluation only, no commercial use); see [its README](bench/cuarms/README.md).
