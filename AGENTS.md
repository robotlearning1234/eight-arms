# eight-arms

Release repo: planner, benchmark and saved plans. Read `README.md` first.

- Check: `make check` (three to eight minutes). Before a release: `make verify` and `make baseline`.
- The table in `README.md` comes from `results/`; `python bench/table.py` prints it and
  `python bench/table.py --check` fails when the README's table differs. Numbers in the text are not checked.
- A planner change needs new results: `python bench/run.py plan SET --planner planner --name planner` for all three
  sets (cuarms, cells, four), and new rows of repeated passes in `results/planner_repeats.jsonl`. Any contact or failed plan rejects the change.
- `bench/sim/` is upstream code; do not edit it.
- Develop planners on seeds 0-4999. `cells` and `four` are for judging only.
