# eight-arms

Eight robot arms, one workpiece, 40 targets. A planner made of ordinary code decides which arm goes where, in what
order and along which path, so that all of them finish early and none touches anything.

No neural network. No training. No GPU. AI agents wrote the code by running it, watching it fail and changing it.

<!-- table -->
| | lines | targets | mean finish | faster than cuArms | validation cells: targets | mean finish |
|---|---:|---:|---:|---:|---:|---:|
| **planner** | 1256 | 400/400 | 8.27 s | 10 of 10 | 440/484 | 9.96 s |
| **planner_short** | 229 | 400/400 | 12.90 s | 7 of 10 | 425/484 | 15.23 s |
| cuArms (NVIDIA, GPU) | library | 400/400 | 13.89 s | | not run | |

Contacts found in our 50 saved plans: 0. Longest planning time: 39 s.

Finish times of **planner** are means of 8 runs per episode, 200 runs in all; runs with a contact, an error or an arm not home: 0.
<!-- /table -->

Everything here is simulation. Nothing has been run on real arms.

## Reproduce it

Linux, `uv` and `g++`. No GPU.

```bash
make setup      # Python 3.10 environment in .venv
make verify     # replay every saved plan in the simulator; all numbers must come out the same
make baseline   # replay cuArms' own ten plans under the same checks
make plan       # plan the ten benchmark episodes from scratch
make view       # watch a plan in the complete MuJoCo environment (make video writes a file instead)
```

The saved plans are the first of several passes, each run on 8 cloud cores. `results/planner_repeats.jsonl` has every run.

`make verify` does not depend on how fast your computer is: the saved commands are replayed step by step.
`make plan` does. The planner works against the clock (38 s, eight or more cores recommended), so a slower or busy
machine gives somewhat longer plans.

Every step, what it needs and what to expect: [REPRODUCE.md](REPRODUCE.md). One of your own: `.venv/bin/python bench/run.py plan cells --planner planner --name mine --episodes 100-105`

## What is compared, and what is not

- **The problem** is the 8-arm, 40-target benchmark of [cuArms](https://github.com/NVlabs/cuarms) (commit `6589fad0`),
  built on the cell of [RoboBallet](https://doi.org/10.1126/scirobotics.ads1204) (Science Robotics, 2025). A target
  counts when a tool tip is within 25 mm and 15 degrees and stays for 0.5 s. The referee checks this for both sides.
- **cuArms was run by us**, seed 0, 16 schedules per episode, on an RTX PRO 6000. It minimises a mix of costs, not time
  alone. These ten plans took it 123 s of planning on average, 111 to 160 s. Its first plan, a much slower one, comes within
  a second ([paper](https://arxiv.org/abs/2610.36250), Table II). Our planner only chases time and always takes its 38 s.
- **Speed limits differ in cuArms' favour.** The referee holds our joints to 2.175 rad/s and 8 rad/s². cuArms' plans reach
  2.61 rad/s in the last three joints and are replayed as they are.
- **Contact** is checked with the meshes at 20 points inside every 0.1 s step. The original simulator looks only at the
  end of each step and misses contacts in between. This is dense sampling, not a proof.
- cuArms plans with its own robot model made of spheres, and its own check accepts all ten plans. With our meshes,
  eight of them touch something, by 13 mm at most. That may come from the different models.
- **RoboBallet** has no published weights, and we found no published finish time for 8 arms and 40 targets, so it is
  not in the table.

`cells` are twelve generated problems the agents never saw while writing the code: the benchmark workpiece, moved and
tilted workpieces, 30 random boxes, random start postures and shifted bases. Not every target there can be reached.
We used these twelve to choose between versions, so treat them as a validation set.

## How it works

1. Find several postures per target and arm, using the allowed tolerance. Keep looking for arms that can do a target too.
2. Connect them with motions that touch nothing. Where the straight way is blocked, take any safe way and cut time out of it:
   join two of its points directly, at the speeds the arm has there.
3. Anneal who visits what, in which order. The best postures for an order come from an exact shortest path.
4. Fit the arms into one timetable. An arm can wait at any stop or run its tour backwards.
5. Improve the finished timetable: change one or two arms, fit them between the others again, keep it if the end comes earlier.
6. Slide stops inside their tolerance towards the stops before and after them.
7. Replay the whole plan with the simulator's own rounding before returning it.

Six searches run side by side as threads and share the postures, links and plans they find. They run in a child process
that hands over every better plan at once, so a search that crashes or is late still leaves a plan. The C++ part is written
for this arm: it assumes the Panda's 14 collision shapes, these speed limits and this tolerance. The planner also knows that the
simulator drives every arm home by itself from 0.25 rad away once all targets are done, and plans its landing for that.

## Who wrote it

A project by [@wan73184085](https://x.com/wan73184085).

GPT-6.3 Astra wrote both planners in long unattended sessions with only a task description and the simulator
([tasks, prompts, start programs, logs](reproduce/authoring)). Claude then rewrote most of the long one's
search, steps 2 to 6 above, and removed parts that made no difference when switched off. In the short one Claude changed the time
limit, the number of searches and how it reacts when a search dies.
The way of working is Heuristic Learning by Jiayi Weng, [Beating Neural Nets with Code](https://trinkle23897.github.io/beating-neural-nets/).

## What is where

| path | what |
|---|---|
| `planner/` | the fastest planner, Python and C++ |
| `planner_short/` | the short one, one Python file |
| `bench/run.py`, `bench/arena.py` | plan, replay, referee |
| `env/` | the complete RoboBallet MuJoCo environment with all meshes and test sets (Apache-2.0) |
| `bench/sim/` | a light copy without display meshes, for speed; a test checks that contacts are the same |
| `bench/view.py` | watch, film or export a cell |
| `bench/cuarms/` | targets and cell from cuArms, and the ten plans we got from it ([NVIDIA License](bench/cuarms/LICENSE): research only, no commercial use) |
| `results/` | one row and the commands for every episode |
| `reproduce/` | run cuArms yourself, or let an agent write a planner from the same task |

## Licence

Our code, results and texts: Apache-2.0 (`LICENSE`). Not covered by it: `env/` and `bench/sim/` are the RoboBallet release
(code Apache-2.0, other material CC-BY-4.0, see `env/roboballet/LICENSE` and its README), and `bench/cuarms/` is NVIDIA's data, for
research and evaluation only, no commercial use.
