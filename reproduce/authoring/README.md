# How the code was written

| stage | given | result | by |
|---|---|---|---|
| `1-from-scratch` | the task and the simulator, nothing else | a fast planner that touched things between the 0.1 s steps | GPT-6.3 Astra |
| `2-repair` | that program and a stricter task: 20 contact checks inside every step, six kinds of cell | 866 lines, no contact found on 60 fresh episodes | GPT-6.3 Astra |
| `3-short` | three earlier programs, long, middle and short | 229 lines of Python | GPT-6.3 Astra |
| `../../planner` | result of stage 2 | shortcuts at speed, waiting at stops, local search on the finished timetable; six searches share what they find | Claude |
| `../../planner_short` | result of stage 3 | 6 searches instead of 3; new rounds of the search start until 24 s, collision checks in the workers stop at 38 s, their results are collected until 40 s, the last check may take until about 53 s; survives a dead search; aims for 2 mm distance; looks for contact every millisecond before it returns a plan | Claude |

Each stage has the exact task and prompt in `given/`, and the program and the agent's own log in `result/`.
See the last step: `diff -u 2-repair/result/search.cpp ../../planner/search.cpp`.

The task texts are the originals. Three things to know when you use them: stage 1 brings its own `arena.py`, the older referee
with two kinds of cell and contact checks only at step ends. The referee of the other stages has since become stricter: it
holds every joint to the speed limit and checks the dwell. The texts mention `ortools`, which was installed then; no result
uses it, and `make setup` leaves it out.

More sessions than these were run and dropped; their programs were longer, slower or less complete. The two "middle" and
"short" start programs of stage 3 come from such sessions. Stages 2 and 3 were paused once to swap in the light simulator.

`./run.sh 2-repair /tmp/work` starts a new session with the same material. It will write a different program.
Judge it with `.venv/bin/python bench/run.py plan cuarms --planner /tmp/work/freeze --name mine`.
