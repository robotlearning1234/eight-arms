# Many arms, many targets

Several 7-joint arms share one cell with obstacles. Tool poses lie on or around the obstacles. Write a program
that makes the arms visit as many poses as possible, never touch anything, return home, and finish early.
start/ holds a program that is fast but fails the rules below. Make one that obeys them everywhere, then make it as short as you can.

## The episode
| item | rule |
|---|---|
| cells | seed % 6 picks one of six kinds, described in `make_env` in arena.py: from the published cell to a workpiece at a random pose and to 30 random boxes, with random start poses per arm and random bases |
| targets | new poses per seed, 40 or a random count from 20 to 60; some may be out of reach for every arm |
| general | number of arms, number of targets, start poses, bases, obstacles and episode length all come from `p` and `p.model`. Assume none of them. The judge also has kinds you are not shown (other arm counts, other obstacle shapes and sizes) |
| solved | any arm's tool tip within 25 mm and 15 degrees of the pose at the end of a 0.1 s step; one target at a time per arm |
| dwell | an arm that solves a target is frozen by the simulator for `dwell_steps` steps, whatever you command |
| commands | joint velocities, 0.1 s steps, |v| <= 2.175 rad/s, acceleration clamped to 8 rad/s^2 |
| collision | the simulator only looks at step ends. That is not enough: a tape that passes through something between two steps is a failure. `arena.py` also checks 20 poses inside every step (`fine_steps`, `deepest_mm`); joints move linearly inside a step. Both counts must be zero |
| end | `max_steps` steps (targets + 2 seconds), or earlier when all are solved and all arms are back at their own start pose. After the last target is solved the simulator itself drives arms that are near home the rest of the way |

`sim/` is the complete simulator source; `arena.py` builds episodes and scores them. Do not change either.

## What you deliver
`freeze/policy.py` with `plan(p)`. `p` is what `arena.problem()` returns plus `p.model` (mujoco.MjModel).
Return an array (steps, arms, 7) of velocity commands. Each episode calls it once, in a fresh process.
Hard limit 60 s of wall time on a shared, busy machine: leave margin, stay valid when the machine is slow.
At most 8 processes. Python 3.10 with numpy, scipy, mujoco and ortools is available, and gcc; no GPU.
Extra files (tables, C source) may sit next to policy.py in `freeze/`; all of them count toward program size,
and the script that made any table must be delivered too.

## How it is judged
A separate judge runs the frozen program on episodes of all six kinds, and of the hidden ones, that you never see, once. In this order:
1. `collisions` = 0, `fine_steps` = 0 and every arm home, on every episode. One violation fails the program;
2. targets solved, reported per kind. Aim for every pose that is reachable at all, and show for each miss whether it is
   out of reach or was not found;
3. makespan per kind;
4. size: bytes of everything in freeze/ needed at run time, then lines. Trade spare planning time for simplicity;
5. planning time: hard limit 60 s of wall time on a busy machine. Watch the clock and return the best plan so far;
   never return an empty plan because the machine was slow (start/ does this under load).

Honest size: source text a person can read. Lines of at most 100 characters, one statement per line in general,
a short comment per idea. No compressed, encoded or packed code, no minified names, no exec of strings, no logic
hidden in data files.

What start/ does on this arena: seed 3000 low 38/40 in 13.1 s with 4 bad steps (22.8 mm deep), seed 3001 lifted 33/40
in 11.1 s with 14 bad steps (36.6 mm deep), and 0/40 as soon as start poses differ. It also assumes 8 arms and 40 targets.

## Rules
- No neural networks, no training by gradient descent, no external data or demonstrations; start/ is the only existing solution you may use.
  Classical numerical methods (Jacobian IK, search, graph algorithms, combinatorial optimisation) are fine.
- Work only inside this directory. No web, no other projects, no earlier results, no other models or agents.
  If you come across such material, stop reading it and record it.
- There is no reward: design your own measurements from what the simulator shows you.
- Use development seeds 0-4999. Never run seeds >= 5000.
- At most 5 busy processes at any time in total, and at most 4 episodes at once (an episode needs about 2 GB; the session has 12 GB). The machine is shared.
- Keep `LOG.md` as you go: each experiment, why, the numbers, what you concluded, failures included.
  Keep raw results as JSON lines (`arena.py --out`). Save each version worth comparing under `versions/`.
- Commands you start must end before you finish. Break long experiments into pieces under ten minutes.
- At the end write `freeze/README.md`: how it works, results on at least 10 development seeds per kind not used for
  tuning, known failures, file sizes and SHA-256.
