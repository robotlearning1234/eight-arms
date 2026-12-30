# How the code was written

| stage | given | result | by |
|---|---|---|---|
| `1-from-scratch` | the task and the simulator, nothing else | a fast planner that touched things between the 0.1 s steps | GPT-6.3 Astra |
| `2-repair` | that program and a stricter task: 20 contact checks inside every step, six kinds of cell | 866 lines, no contact found on 60 fresh episodes | GPT-6.3 Astra |
| `3-short` | three earlier programs, long, middle and short | 229 lines of Python | GPT-6.3 Astra |
| `../../planner` | result of stage 2 | six searches share postures, links and tours; stops slide inside their tolerance | Claude |
| `../../planner_short` | result of stage 3 | 6 searches instead of 3, time limit 38 s instead of 25 s | Claude |

Each stage has the exact task and prompt in `given/`, and the program and the agent's own log in `result/`.
See the last step: `diff -u 2-repair/result/search.cpp ../../planner/search.cpp`.

More sessions than these were run and dropped; their programs were longer, slower or less complete. The two "middle" and
"short" start programs of stage 3 come from such sessions. Stages 2 and 3 were paused once to swap in the light simulator.

`./run.sh 2-repair /tmp/work` starts a new session with the same material. It will write a different program.
Judge it with `python bench/run.py plan cuarms --planner /tmp/work/freeze --name mine`.
