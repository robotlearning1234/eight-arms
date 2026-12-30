# Eight arms, forty targets

Eight 7-joint arms stand around one workpiece. Forty tool poses have the shape of its surface. Write a program
that makes the arms visit as many poses as possible, never touch anything, return home, and finish early.
Aim for the best result first, then for the shortest honest program that keeps it.

## The episode
| item | rule |
|---|---|
| cell | arm placement and home posture are fixed; the workpiece is approximated by 30 boxes whose exact sizes change a little with the seed, so read them from the model you are given |
| two cells | even seeds: "low" cell, the workpiece stands on the table and the poses float 0.6 m above their places on it. Odd seeds: "lifted" cell, workpiece and poses are both 0.6 m up, so tools must touch the real surface between its bars. One program must handle both by reading the geometry |
| targets | 40 new poses per seed; some may be out of reach for every arm |
| solved | any arm's tool tip within 25 mm and 15 degrees of the pose at the end of a 0.1 s step; one target at a time per arm |
| dwell | an arm that solves a target is frozen by the simulator for `dwell_steps` steps, whatever you command |
| commands | joint velocities, 0.1 s steps, |v| <= 2.175 rad/s, acceleration clamped to 8 rad/s^2 |
| collision | any contact at the end of a step, arm-arm, arm-workpiece or arm-floor, counts every arm involved, every step; an arm in collision is handled as sim/roboballet/environments/base_env.py says |
| end | 42 s, or earlier when all 40 are solved and all arms are home. After the last target is solved the simulator itself drives arms that are near home the rest of the way |

`sim/` is the complete simulator source; `arena.py` builds episodes and scores them. Do not change either.

## What you deliver
`freeze/policy.py` with `plan(p)`. `p` is what `arena.problem()` returns plus `p.model` (mujoco.MjModel).
Return an array (steps, 8, 7) of velocity commands. Each episode calls it once, in a fresh process.
Hard limit 60 s of wall time on a shared, busy machine: leave margin, stay valid when the machine is slow.
At most 8 processes. Python 3.10 with numpy, scipy, mujoco and ortools is available, and gcc; no GPU.
Extra files (tables, C source) may sit next to policy.py in `freeze/`; all of them count toward program size,
and the script that made any table must be delivered too.

## How it is judged
A separate judge runs the frozen program on episodes of both cells that you never see, once. Each cell is reported separately and both count equally. Order of importance:
1. zero collisions and every arm home, on every episode;
2. number of targets solved;
3. makespan: time until all arms are home and still;
4. planning time;
5. program size (lines and bytes).

## Rules
- No neural networks, no training by gradient descent, no external data, demonstrations or existing solutions.
  Classical numerical methods (Jacobian IK, search, graph algorithms, combinatorial optimisation) are fine.
- Work only inside this directory. No web, no other projects, no earlier results, no other models or agents.
  If you come across such material, stop reading it and record it.
- There is no reward: design your own measurements from what the simulator shows you.
- Use development seeds 0-4999. Never run seeds >= 5000.
- At most 4 busy processes at any time in total. The machine is shared.
- Keep `LOG.md` as you go: each experiment, why, the numbers, what you concluded, failures included.
  Keep raw results as JSON lines (`arena.py --out`). Save each version worth comparing under `versions/`.
- Commands you start must end before you finish. Break long experiments into pieces under ten minutes.
- At the end write `freeze/README.md`: how it works, results on at least 20 development seeds per cell not used for
  tuning, known failures, file sizes and SHA-256.
