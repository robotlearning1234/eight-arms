# Reproduce everything

| step | command | needs | time | what must come out |
|---|---|---|---|---|
| 1. environment | `make setup` | Linux, uv, g++ | a few minutes, about 250 MB to download | every package at its locked version and hash |
| 2. the checks work | `make check` | | 2 to 5 min | all tests pass |
| 3. our results | `make verify` | | 1 to 2 min | `every replay gives the saved result`, twice |
| 4. cuArms' results | `make baseline` | | seconds | 400/400, 13.89 s, `every replay gives the saved result` |
| 5. the table | `.venv/bin/python bench/table.py --check` | | seconds | no output |
| 6. plan again | `make plan`, `make plan-short` | 8 cores or more, idle | 10 min each | 400/400, no contact, a finish time close to ours |
| 7. all sets | `.venv/bin/python bench/run.py plan cells --planner planner --name mine`, same with `four` | as above | 10 min | about 435/484 and 92/120, no contact |
| 8. cuArms from source | `reproduce/cuarms/run.sh /tmp/cuarms` | NVIDIA GPU | about 30 min | about 13.9 s |
| 9. let an agent write it | `reproduce/authoring/run.sh 2-repair /tmp/work` | a coding agent | hours | a different program; score it with `.venv/bin/python bench/run.py plan cuarms --planner /tmp/work/freeze --name mine` |

Step 3 replays our 50 saved plans, step 4 the ten from cuArms: solved targets, contacts, home and finish time must come out the same.
Step 5 replays nothing: it checks that the table fits the saved rows, the rows of all passes and the line counts. Planning times
are as recorded on our machines. Step 2 also runs the planner itself for a short time.

Step 6 and 7 are not: the planner searches until its time is up, so results move with the speed and load of the
machine. Contacts must still be zero and every arm must return home; `bench/run.py` ends with an error otherwise.
Step 8 is cuArms' own anytime search and moves for the same reason. Step 9 is an AI session: expect another program each time.

The complete MuJoCo environment is in `env/`. In Python, started with
`PYTHONHASHSEED=0` (the simulator draws targets in the order of a Python set, so another hash seed gives another
problem; without it `make_env` stops with an error):

```python
import os, sys
os.environ['ARENA_SIM'] = 'env'
sys.path.insert(0, 'bench')
import numpy as np, run
env = run.build('cuarms', 0)                              # or 'cells', 9000 to 9011, or 'four', 9100 to 9102
env.step(np.zeros((len(env._robots), 7), np.float32))     # joint velocities, one 0.1 s step
model, data = env.world._model, env.world._data           # plain MuJoCo from here
```

`.venv/bin/python bench/view.py cuarms 0 --export cell.mjb` saves the compiled model, tested with the MuJoCo 3.3.4 that `make setup` installs.
